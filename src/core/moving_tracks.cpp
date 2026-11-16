#include "librecam/moving_tracks.hpp"

#include <algorithm>
#include <map>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

namespace librecam {

namespace {

struct Stat {
  int tests = 0;
  int outside = 0;
  std::vector<std::pair<int, int>> flagged;  // the frame pairs the track fell outside the fit in
};

}  // namespace

Result<MovingTrackReport> detect_moving_tracks(const Project& project, const MovingTrackOptions& options) {
  MovingTrackReport report;
  std::map<int, std::map<int, Vec2>> by_frame;  // frame -> track -> position
  for (const Track& t : project.tracks) {
    if (t.weight <= 0.0) {
      continue;
    }
    for (const Observation& o : t.observations) {
      by_frame[o.frame][t.id] = o.uv;
    }
  }
  std::vector<int> frames;
  for (const auto& [frame, tracks] : by_frame) {
    frames.push_back(frame);
  }
  const int n = static_cast<int>(frames.size());
  if (n < 8) {
    report.note = "too few frames with tracks to tell";
    return report;
  }
  // The two frames of a pair are far enough apart for parallax and close enough to share tracks.
  const int gap = std::clamp(n / 6, 3, 40);
  const int span = n - 1 - gap;
  const int pairs = std::min(options.pairs, span + 1);

  cv::setRNGSeed(static_cast<int>(options.seed));
  std::map<int, Stat> stats;
  for (int k = 0; k < pairs; ++k) {
    const int ia = pairs > 1 ? span * k / (pairs - 1) : 0;
    const int fa = frames[static_cast<std::size_t>(ia)];
    const int fb = frames[static_cast<std::size_t>(ia + gap)];
    std::vector<int> ids;
    std::vector<cv::Point2d> pa;
    std::vector<cv::Point2d> pb;
    const auto& in_a = by_frame[fa];
    const auto& in_b = by_frame[fb];
    for (const auto& [id, uv] : in_a) {
      const auto other = in_b.find(id);
      if (other != in_b.end()) {
        ids.push_back(id);
        pa.emplace_back(uv.x(), uv.y());
        pb.emplace_back(other->second.x(), other->second.y());
      }
    }
    if (static_cast<int>(ids.size()) < std::max(options.min_pair_tracks, 8)) {
      ++report.pairs_skipped;
      continue;
    }
    std::vector<unsigned char> mask;
    const cv::Mat fundamental = cv::findFundamentalMat(pa, pb, cv::FM_RANSAC, options.threshold_px, 0.999, mask);
    if (fundamental.empty() || fundamental.rows != 3 || mask.size() != ids.size()) {
      ++report.pairs_skipped;
      continue;
    }
    const auto inliers = std::count(mask.begin(), mask.end(), static_cast<unsigned char>(1));
    if (static_cast<double>(inliers) / static_cast<double>(ids.size()) < options.min_inlier_fraction) {
      ++report.pairs_skipped;  // no single geometry explains the pair: nothing can be said from it
      continue;
    }
    ++report.pairs_used;
    for (std::size_t i = 0; i < ids.size(); ++i) {
      Stat& s = stats[ids[i]];
      ++s.tests;
      if (mask[i] == 0) {
        ++s.outside;
        s.flagged.emplace_back(fa, fb);
      }
    }
  }
  if (report.pairs_used == 0) {
    report.note = "no frame pair shared enough tracks with one consistent camera geometry";
    return report;
  }

  for (auto& [id, s] : stats) {
    if (s.tests < options.min_tests) {
      continue;
    }
    ++report.tracks_tested;
    MovingTrack m;
    m.track_id = id;
    m.tests = s.tests;
    m.outlier_fraction = static_cast<double>(s.outside) / static_cast<double>(s.tests);
    if (m.outlier_fraction >= options.outlier_fraction) {
      m.whole = true;
      report.moving.push_back(std::move(m));
      continue;
    }
    // A stretch: bad pairs that overlap one another, at least `min_flagged_pairs` of them.
    std::sort(s.flagged.begin(), s.flagged.end());
    int lo = 0;
    int hi = 0;
    int count = 0;
    const auto close = [&] {
      if (count >= options.min_flagged_pairs) {
        m.frames.push_back(FrameRange{lo, hi});
      }
    };
    for (const auto& [a, b] : s.flagged) {
      if (count > 0 && a <= hi) {
        hi = std::max(hi, b);
        ++count;
      } else {
        close();
        lo = a;
        hi = b;
        count = 1;
      }
    }
    close();
    if (!m.frames.empty()) {
      report.moving.push_back(std::move(m));
    }
  }
  if (report.tracks_tested > 0 &&
      static_cast<double>(report.moving.size()) / static_cast<double>(report.tracks_tested) >
          options.max_flagged_fraction) {
    report.note = "so many tracks disagree with the camera model (" + std::to_string(report.moving.size()) +
                  " of " + std::to_string(report.tracks_tested) +
                  ") that it cannot be trusted; nothing was switched off";
    report.moving.clear();
    return report;
  }
  report.note = std::to_string(report.moving.size()) + " of " + std::to_string(report.tracks_tested) +
                " tracks move by themselves";
  return report;
}

}  // namespace librecam
