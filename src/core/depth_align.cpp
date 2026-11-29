#include "librecam/depth_align.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <unordered_map>

namespace librecam {

namespace {

constexpr int kMinSamplesOne = 6;
constexpr int kMinSamplesTwo = 8;
constexpr double kInlierSigmas = 3.0;
constexpr double kMadToSigma = 1.4826;
// The smallest spread an inlier test will use, as a fraction of the typical value: float files and the nearest-pixel
// sampling never match to better than this.
constexpr double kSigmaFloor = 1e-4;
// Estimated thresholds (not measured on real plates yet; see docs/likelyFailures.md).
constexpr double kWanderSpread = 0.10;         // ln-scale spread over the shot called "wanders"
constexpr double kJumpMinLog = 0.15;           // a frame this far (in ln) from the shot's scale is a jump
constexpr double kPoorFit = 0.15;              // median relative residual called a poor agreement
constexpr double kMislabelDeclaredMin = 0.02;  // declared meaning must be at least this bad to look for another
constexpr double kMislabelAltMax = 0.05;       // the alternative must fit this well
constexpr double kMislabelBetterBy = 0.5;      // and be at least twice as good

bool two_parameters(DepthMeaning m) {
  return m == DepthMeaning::kInverse || m == DepthMeaning::kRelative;
}

double model_of(DepthMeaning m, const DepthSample& s) {
  switch (m) {
    case DepthMeaning::kRayDistance:
      return s.ray;
    case DepthMeaning::kInverse:
      return 1.0 / s.z;
    case DepthMeaning::kZ:
    case DepthMeaning::kRelative:
      break;
  }
  return s.z;
}

double median_of(std::vector<double> v) {
  if (v.empty()) {
    return 0.0;
  }
  const std::size_t mid = v.size() / 2;
  std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(mid), v.end());
  const double hi = v[mid];
  if (v.size() % 2 == 1) {
    return hi;
  }
  const double lo = *std::max_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(mid));
  return 0.5 * (lo + hi);
}

struct Line {
  double a = 0.0;
  double b = 0.0;
};

// Least squares of v = a m (b = 0) or v = a m + b over the chosen points.
bool least_squares(const std::vector<double>& m, const std::vector<double>& v, const std::vector<char>& use, bool two,
                   Line& out) {
  double sw = 0.0;
  double sm = 0.0;
  double sv = 0.0;
  double smm = 0.0;
  double smv = 0.0;
  for (std::size_t i = 0; i < m.size(); ++i) {
    if (use[i] == 0) {
      continue;
    }
    sw += 1.0;
    sm += m[i];
    sv += v[i];
    smm += m[i] * m[i];
    smv += m[i] * v[i];
  }
  if (sw < 2.0) {
    return false;
  }
  if (!two) {
    if (!(smm > 0.0)) {
      return false;
    }
    out = {smv / smm, 0.0};
    return true;
  }
  const double det = sw * smm - sm * sm;
  if (!(std::abs(det) > 1e-12 * std::max(1e-12, sw * smm))) {
    return false;
  }
  out.a = (sw * smv - sm * sv) / det;
  out.b = (sv - out.a * sm) / sw;
  return true;
}

// A start that survives a good share of gross outliers: the median ratio, or the median of slopes between points half
// a sorted list apart. Deterministic.
bool robust_start(const std::vector<double>& m, const std::vector<double>& v, bool two, Line& out) {
  const std::size_t n = m.size();
  if (!two) {
    std::vector<double> ratio;
    for (std::size_t i = 0; i < n; ++i) {
      if (m[i] > 0.0) {
        ratio.push_back(v[i] / m[i]);
      }
    }
    if (ratio.empty()) {
      return false;
    }
    out = {median_of(ratio), 0.0};
    return true;
  }
  std::vector<std::size_t> order(n);
  for (std::size_t i = 0; i < n; ++i) {
    order[i] = i;
  }
  std::sort(order.begin(), order.end(), [&](std::size_t x, std::size_t y) { return m[x] < m[y]; });
  std::vector<double> slopes;
  const std::size_t half = n / 2;
  for (std::size_t i = 0; i + half < n; ++i) {
    const double dm = m[order[i + half]] - m[order[i]];
    if (std::abs(dm) > 1e-12) {
      slopes.push_back((v[order[i + half]] - v[order[i]]) / dm);
    }
  }
  if (slopes.empty()) {
    return false;
  }
  out.a = median_of(slopes);
  std::vector<double> offsets(n);
  for (std::size_t i = 0; i < n; ++i) {
    offsets[i] = v[i] - out.a * m[i];
  }
  out.b = median_of(offsets);
  return true;
}

DepthFit refuse(int samples, const std::string& note) {
  DepthFit f;
  f.samples = samples;
  f.note = note;
  return f;
}

const char* meaning_words(DepthMeaning m) {
  switch (m) {
    case DepthMeaning::kZ:
      return "depth along the optical axis (Z)";
    case DepthMeaning::kRayDistance:
      return "distance along the ray";
    case DepthMeaning::kInverse:
      return "inverse depth or disparity";
    case DepthMeaning::kRelative:
      return "relative depth";
  }
  return "depth";
}

std::string percent(double fraction) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.0f %%", fraction * 100.0);
  return buf;
}

double median_residual(const DepthAlignment& a) {
  std::vector<double> r;
  for (const auto& f : a.frames) {
    if (f.fit.ok) {
      r.push_back(f.fit.relative_residual);
    }
  }
  return r.empty() ? std::numeric_limits<double>::infinity() : median_of(r);
}

struct RawObservation {
  Vec2 uv;
  double z = 0.0;
  double ray = 0.0;
  int track = -1;
};

// Every usable observation of a solved point, by frame, with its depth in that frame's camera.
std::map<int, std::vector<RawObservation>> observations_by_frame(const Project& project) {
  std::unordered_map<int, Vec3> point;
  for (const auto& p : project.points) {
    point[p.track_id] = p.position;
  }
  std::unordered_map<int, Sophus::SE3d> pose;
  for (const auto& p : project.poses) {
    pose[p.frame] = p.camera_from_world;
  }
  std::map<int, std::vector<RawObservation>> out;
  for (const auto& t : project.tracks) {
    if (!(t.weight > 0.0)) {
      continue;
    }
    const auto pt = point.find(t.id);
    if (pt == point.end()) {
      continue;
    }
    for (const auto& o : t.observations) {
      const auto ps = pose.find(o.frame);
      if (ps == pose.end()) {
        continue;
      }
      const Vec3 c = ps->second * pt->second;
      if (!(c.z() > 0.0) || !std::isfinite(c.z())) {
        continue;
      }
      out[o.frame].push_back({o.uv, c.z(), c.norm(), t.id});
    }
  }
  return out;
}

std::vector<DepthSample> samples_from(const std::vector<RawObservation>& raw, const DepthMap& map, int plate_width,
                                      int plate_height) {
  std::vector<DepthSample> out;
  out.reserve(raw.size());
  for (const auto& r : raw) {
    float v = 0.0F;
    if (!map.sample(r.uv.x(), r.uv.y(), plate_width, plate_height, v) || !std::isfinite(v)) {
      continue;
    }
    DepthSample s;
    s.x = r.uv.x();
    s.y = r.uv.y();
    s.z = r.z;
    s.ray = r.ray;
    s.value = static_cast<double>(v);
    s.track_id = r.track;
    out.push_back(s);
  }
  return out;
}

// Pass frames are read once per meaning; with a handful of meanings that is cheap next to the solve.
DepthAlignment align_with(DepthMeaning meaning, const DepthPass& pass, int plate_width, int plate_height,
                          const std::map<int, std::vector<RawObservation>>& raw) {
  std::vector<DepthFrameReport> reports;
  for (const auto& [frame, obs] : raw) {
    if (!pass.has_frame(frame)) {
      continue;
    }
    auto map = pass.frame(frame);
    if (!map.ok()) {
      continue;
    }
    const auto samples = samples_from(obs, *map.value(), plate_width, plate_height);
    if (samples.empty()) {
      continue;
    }
    DepthFrameReport r;
    r.frame = frame;
    r.fit = fit_depth_frame(meaning, samples);
    reports.push_back(std::move(r));
  }
  return summarise_depth_fits(meaning, std::move(reports));
}

}  // namespace

DepthFit fit_depth_frame(DepthMeaning meaning, const std::vector<DepthSample>& samples) {
  const bool two = two_parameters(meaning);
  std::vector<double> m;
  std::vector<double> v;
  for (const auto& s : samples) {
    if (!(s.z > 0.0) || !(s.ray > 0.0) || !std::isfinite(s.value)) {
      continue;
    }
    m.push_back(model_of(meaning, s));
    v.push_back(s.value);
  }
  const int n = static_cast<int>(m.size());
  if (n < (two ? kMinSamplesTwo : kMinSamplesOne)) {
    return refuse(n, "too few solved points fall on valid pixels of the pass in this frame");
  }

  std::vector<double> absv(v.size());
  for (std::size_t i = 0; i < v.size(); ++i) {
    absv[i] = std::abs(v[i]);
  }
  const double typical = median_of(absv);
  if (!(typical > 0.0)) {
    return refuse(n, "the pass is zero at every solved point");
  }

  Line line;
  if (!robust_start(m, v, two, line)) {
    return refuse(n, "the solved points do not vary in depth, so a scale cannot be told apart");
  }

  std::vector<char> inlier(m.size(), 1);
  for (int iter = 0; iter < 12; ++iter) {
    std::vector<double> absr(m.size());
    for (std::size_t i = 0; i < m.size(); ++i) {
      absr[i] = std::abs(v[i] - (line.a * m[i] + line.b));
    }
    const double sigma = std::max(kMadToSigma * median_of(absr), kSigmaFloor * typical);
    std::vector<char> next(m.size());
    for (std::size_t i = 0; i < m.size(); ++i) {
      next[i] = absr[i] <= kInlierSigmas * sigma ? 1 : 0;
    }
    Line refit;
    if (!least_squares(m, v, next, two, refit)) {
      break;
    }
    const bool same = next == inlier;
    inlier = next;
    line = refit;
    if (same) {
      break;
    }
  }

  std::vector<double> absr(m.size());
  int inliers = 0;
  for (std::size_t i = 0; i < m.size(); ++i) {
    absr[i] = std::abs(v[i] - (line.a * m[i] + line.b));
    inliers += inlier[i] != 0 ? 1 : 0;
  }
  DepthFit fit;
  fit.samples = n;
  fit.inliers = inliers;
  fit.scale = line.a;
  fit.shift = line.b;
  fit.relative_residual = kMadToSigma * median_of(absr) / typical;
  if (!(line.a > 0.0)) {
    fit.note = "the pass runs the wrong way against the solve (it gets larger where the solve says farther)";
    return fit;
  }
  if (inliers * 2 < n) {
    fit.note = "the pass agrees with fewer than half of the solved points";
    return fit;
  }
  fit.ok = true;
  return fit;
}

DepthAlignment summarise_depth_fits(DepthMeaning meaning, std::vector<DepthFrameReport> frames) {
  DepthAlignment a;
  a.meaning = meaning;
  a.frames = std::move(frames);
  std::vector<double> logs;
  for (const auto& f : a.frames) {
    if (f.fit.ok) {
      logs.push_back(std::log(f.fit.scale));
    }
  }
  a.frames_ok = static_cast<int>(logs.size());
  const int bad = static_cast<int>(a.frames.size()) - a.frames_ok;
  if (bad > 0) {
    a.findings.push_back(std::to_string(bad) + " of " + std::to_string(a.frames.size()) +
                         " frames could not be fitted to the solve (too few points on valid pixels, or the pass "
                         "disagrees with the solve there).");
  }
  if (logs.empty()) {
    return a;
  }
  const double med_log = median_of(logs);
  a.median_scale = std::exp(med_log);
  if (logs.size() >= 3) {
    std::vector<double> dev;
    for (double l : logs) {
      dev.push_back(std::abs(l - med_log));
    }
    a.scale_spread = kMadToSigma * median_of(dev);
    const double limit = std::max(3.0 * a.scale_spread, kJumpMinLog);
    std::vector<int> jumps;
    for (auto& f : a.frames) {
      if (f.fit.ok && std::abs(std::log(f.fit.scale) - med_log) > limit) {
        f.scale_jump = true;
        jumps.push_back(f.frame);
      }
    }
    if (!jumps.empty()) {
      std::string list;
      for (std::size_t i = 0; i < jumps.size() && i < 6; ++i) {
        list += (i == 0 ? "" : ", ") + std::to_string(jumps[i]);
      }
      if (jumps.size() > 6) {
        list += ", ...";
      }
      a.findings.push_back("The pass's scale jumps against the solve at frame " + list +
                           ": a flickering pass, a cut, or a solve slip there.");
    }
    if (a.scale_spread > kWanderSpread) {
      if (meaning == DepthMeaning::kRelative) {
        a.findings.push_back("The scale of this relative pass changes by about " + percent(a.scale_spread) +
                             " from frame to frame, as relative depth does; each frame is aligned on its own.");
      } else {
        a.scale_wanders = true;
        a.findings.push_back("The pass's scale wanders by about " + percent(a.scale_spread) +
                             " over the shot. A steady pass should not; it can be smoothed over time or refused.");
      }
    }
  }
  const double residual = median_residual(a);
  if (residual > kPoorFit) {
    a.findings.push_back("The pass and the solve disagree strongly (typical mismatch " + percent(residual) +
                         "): check what the numbers mean, the unit, the frame offset, and the solve itself.");
  }
  return a;
}

std::vector<DepthSample> depth_samples_for_frame(const Project& project, int frame, const DepthMap& map,
                                                 int plate_width, int plate_height) {
  Project one;
  one.points = project.points;
  for (const auto& p : project.poses) {
    if (p.frame == frame) {
      one.poses.push_back(p);
    }
  }
  for (const auto& t : project.tracks) {
    Track copy;
    copy.id = t.id;
    copy.weight = t.weight;
    for (const auto& o : t.observations) {
      if (o.frame == frame) {
        copy.observations.push_back(o);
      }
    }
    if (!copy.observations.empty()) {
      one.tracks.push_back(std::move(copy));
    }
  }
  const auto raw = observations_by_frame(one);
  const auto it = raw.find(frame);
  if (it == raw.end()) {
    return {};
  }
  return samples_from(it->second, map, plate_width, plate_height);
}

std::optional<DepthMeaning> pick_depth_meaning(const std::vector<DepthAlignment>& candidates) {
  constexpr double kTwoParameterBetterBy = 0.7;
  const auto residual = [](const DepthAlignment& a) {
    if (a.frames.empty() || a.frames_ok * 2 < static_cast<int>(a.frames.size()) || a.frames_ok < 3) {
      return std::numeric_limits<double>::infinity();
    }
    return median_residual(a);
  };
  std::optional<DepthMeaning> one;
  double one_r = std::numeric_limits<double>::infinity();
  std::optional<DepthMeaning> two;
  double two_r = std::numeric_limits<double>::infinity();
  for (const DepthAlignment& a : candidates) {
    const double r = residual(a);
    if (!std::isfinite(r)) {
      continue;
    }
    if (two_parameters(a.meaning)) {
      if (r < two_r) {
        two_r = r;
        two = a.meaning;
      }
    } else if (r < one_r) {
      one_r = r;
      one = a.meaning;
    }
  }
  // Mismatches under 1 % are all as good as a pass gets (its own noise): the simpler meaning is kept then.
  constexpr double kFloor = 0.01;
  if (two && (!one || std::max(two_r, kFloor) < kTwoParameterBetterBy * std::max(one_r, kFloor))) {
    return two;
  }
  return one;
}

DepthAlignment detect_depth_meaning(const Project& project, const DepthPass& pass, int plate_width, int plate_height) {
  const auto raw = observations_by_frame(project);
  std::vector<DepthAlignment> all;
  for (const DepthMeaning m :
       {DepthMeaning::kZ, DepthMeaning::kRayDistance, DepthMeaning::kInverse, DepthMeaning::kRelative}) {
    all.push_back(align_with(m, pass, plate_width, plate_height, raw));
  }
  const auto chosen = pick_depth_meaning(all);
  if (!chosen) {
    for (DepthAlignment& a : all) {
      if (a.meaning == pass.spec().meaning) {
        a.findings.push_back("The pass's meaning could not be worked out: it fits the solve under none of them.");
        return a;
      }
    }
    return all.front();
  }
  for (DepthAlignment& a : all) {
    if (a.meaning == *chosen) {
      a.findings.insert(a.findings.begin(), std::string("Detected: the pass holds ") + meaning_words(*chosen) + " (" +
                                                percent(median_residual(a)) + " typical mismatch with the solve).");
      return a;
    }
  }
  return all.front();
}

DepthAlignment align_depth_pass(const Project& project, const DepthPass& pass, int plate_width, int plate_height) {
  if (pass.spec().detect) {
    return detect_depth_meaning(project, pass, plate_width, plate_height);
  }
  const auto raw = observations_by_frame(project);
  DepthAlignment declared = align_with(pass.spec().meaning, pass, plate_width, plate_height, raw);
  if (declared.frames.empty()) {
    return declared;
  }
  const double declared_residual = median_residual(declared);
  // Nothing to compare against when the declared meaning fits no frame at all: still look for a better one.
  if (declared_residual > kMislabelDeclaredMin) {
    const DepthMeaning all[] = {DepthMeaning::kZ, DepthMeaning::kRayDistance, DepthMeaning::kInverse,
                                DepthMeaning::kRelative};
    double best = std::numeric_limits<double>::infinity();
    std::optional<DepthMeaning> best_meaning;
    for (const DepthMeaning other : all) {
      if (other == pass.spec().meaning) {
        continue;
      }
      const DepthAlignment alt = align_with(other, pass, plate_width, plate_height, raw);
      if (alt.frames_ok * 2 < static_cast<int>(alt.frames.size())) {
        continue;
      }
      const double r = median_residual(alt);
      if (r < best) {
        best = r;
        best_meaning = other;
      }
    }
    const double declared_cmp = std::isfinite(declared_residual) ? declared_residual : 1.0;
    if (best_meaning && best < kMislabelAltMax && best < kMislabelBetterBy * declared_cmp) {
      declared.likely_meaning = best_meaning;
      declared.findings.push_back(std::string("The pass was set up as ") + meaning_words(pass.spec().meaning) +
                                  " but it fits the solve much better as " + meaning_words(*best_meaning) + " (" +
                                  percent(best) + " mismatch against " + percent(declared_cmp) +
                                  "). The meaning may be mislabelled.");
    }
  }
  return declared;
}

DepthTrackCues depth_track_cues(const Project& project, const DepthPass& pass, int plate_width, int plate_height,
                                const DepthAlignment& alignment) {
  constexpr std::size_t kMinFrames = 5;
  constexpr std::size_t kMinFramesDrift = 9;
  constexpr double kTrackMin = 0.08;  // estimated: a track must be off by this much of the typical depth to count
  DepthTrackCues out;
  const auto raw = observations_by_frame(project);
  std::vector<double> frame_sigmas;
  for (const auto& f : alignment.frames) {
    if (f.fit.ok) {
      frame_sigmas.push_back(f.fit.relative_residual);
    }
  }
  out.threshold = std::max(3.0 * median_of(frame_sigmas), kTrackMin);
  // Per track: (frame, mismatch) in frame order, because the frames come in order.
  std::map<int, std::vector<std::pair<int, double>>> by_track;
  for (const auto& f : alignment.frames) {
    if (!f.fit.ok || !pass.has_frame(f.frame)) {
      continue;
    }
    const auto obs = raw.find(f.frame);
    auto map = pass.frame(f.frame);
    if (obs == raw.end() || !map.ok()) {
      continue;
    }
    const auto samples = samples_from(obs->second, *map.value(), plate_width, plate_height);
    std::vector<double> absv;
    for (const auto& s : samples) {
      absv.push_back(std::abs(s.value));
    }
    const double typical = median_of(absv);
    if (!(typical > 0.0)) {
      continue;
    }
    for (const auto& s : samples) {
      const double predicted = f.fit.scale * model_of(alignment.meaning, s) + f.fit.shift;
      by_track[s.track_id].push_back({f.frame, (s.value - predicted) / typical});
    }
  }
  for (const auto& [id, list] : by_track) {
    if (list.size() < kMinFrames) {
      continue;
    }
    DepthTrackCue cue;
    cue.track_id = id;
    cue.frames = static_cast<int>(list.size());
    std::vector<double> signed_off;
    std::vector<double> abs_off;
    for (const auto& p : list) {
      signed_off.push_back(p.second);
      abs_off.push_back(std::abs(p.second));
    }
    cue.median_offset = median_of(signed_off);
    cue.disagrees = median_of(abs_off) > out.threshold;
    if (list.size() >= kMinFramesDrift) {
      const std::size_t third = list.size() / 3;
      const double early = median_of(std::vector<double>(signed_off.begin(), signed_off.begin() + third));
      const double late = median_of(std::vector<double>(signed_off.end() - third, signed_off.end()));
      cue.moving_like = std::abs(late - early) > out.threshold;
    }
    if (cue.moving_like) {
      cue.note = "its depth changes against the static scene over the shot (" + percent(std::abs(cue.median_offset)) +
                 " typical mismatch): it may be a moving object, or a track sliding on the picture";
    } else if (cue.disagrees) {
      cue.note = "the pass puts it " + std::string(cue.median_offset > 0.0 ? "farther" : "nearer") +
                 " than the solve does in most frames (" + percent(std::abs(cue.median_offset)) +
                 "): a wrong match, glass or a reflection, or the pass is wrong there";
    }
    out.disagreeing += cue.disagrees ? 1 : 0;
    out.moving_like += cue.moving_like ? 1 : 0;
    out.tracks.push_back(std::move(cue));
  }
  return out;
}

}  // namespace librecam
