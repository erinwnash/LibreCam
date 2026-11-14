// librecam-grid-check: run grid detection and calibration over a folder of real checkerboard images.
//
//   librecam-grid-check <dir> --scan | --cols N --rows N [--scale S] [--max N] [--spacing X]
//                       [--profile-out FILE]
//
// <dir> holds the images (any format OpenImageIO reads, searched recursively). Detection runs on
// the frame reduced by --scale (default 4) for speed and the corners are mapped back to full size.
// --scan tries board sizes (inner corners) on the first few images and uses the one found most.
// Prints one JSON object: per-image detection, then the calibration (RMS, focal, k1, k2) of the
// views found. With --profile-out the calibration is also written as a calibration profile file
// that `librecam run --lens-profile` and the desktop window load. A plumbing check, not an accuracy gate: the data has no true lens parameters.

#include <OpenImageIO/imageio.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <iostream>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "calib/grid_calib.hpp"
#include "librecam/calib_profile.hpp"

namespace fs = std::filesystem;
using nlohmann::json;

namespace {

struct Loaded {
  librecam::GridImage image;
  int full_width = 0;
  int full_height = 0;
};

// Gray 8-bit image reduced by `scale` (box average), plus the full size.
bool load_gray(const fs::path& path, int scale, Loaded& out) {
  auto in = OIIO::ImageInput::open(path.string());
  if (!in) {
    return false;
  }
  const OIIO::ImageSpec& spec = in->spec();
  const int w = spec.width;
  const int h = spec.height;
  const int c = spec.nchannels;
  std::vector<unsigned char> px(static_cast<std::size_t>(w) * static_cast<std::size_t>(h) *
                                static_cast<std::size_t>(c));
  if (!in->read_image(0, 0, 0, c, OIIO::TypeDesc::UINT8, px.data())) {
    return false;
  }
  out.full_width = w;
  out.full_height = h;
  out.image.width = w / scale;
  out.image.height = h / scale;
  out.image.pixels.assign(static_cast<std::size_t>(out.image.width) *
                              static_cast<std::size_t>(out.image.height),
                          0);
  for (int y = 0; y < out.image.height; ++y) {
    for (int x = 0; x < out.image.width; ++x) {
      long sum = 0;
      for (int dy = 0; dy < scale; ++dy) {
        for (int dx = 0; dx < scale; ++dx) {
          const std::size_t i = (static_cast<std::size_t>(y * scale + dy) * static_cast<std::size_t>(w) +
                                 static_cast<std::size_t>(x * scale + dx)) *
                                static_cast<std::size_t>(c);
          sum += c >= 3 ? (px[i] * 299L + px[i + 1] * 587L + px[i + 2] * 114L) / 1000 : px[i];
        }
      }
      out.image.pixels[static_cast<std::size_t>(y) * static_cast<std::size_t>(out.image.width) +
                       static_cast<std::size_t>(x)] =
          static_cast<unsigned char>(sum / (static_cast<long>(scale) * scale));
    }
  }
  return true;
}

}  // namespace

int run(int argc, char** argv) {
  std::vector<std::string> args(argv + 1, argv + argc);
  if (args.empty()) {
    std::cerr << "usage: librecam-grid-check <dir> --scan | --cols N --rows N [--scale S] [--max N]\n";
    return 2;
  }
  fs::path dir = args[0];
  int cols = 0;
  int rows = 0;
  int scale = 4;
  std::size_t max_images = 0;
  double spacing = 1.0;
  bool scan = false;
  std::string profile_out;
  for (std::size_t i = 1; i < args.size(); ++i) {
    const auto next = [&](auto& v) {
      if (i + 1 < args.size()) {
        v = static_cast<std::decay_t<decltype(v)>>(std::stod(args[++i]));
      }
    };
    if (args[i] == "--scan") {
      scan = true;
    } else if (args[i] == "--cols") {
      next(cols);
    } else if (args[i] == "--rows") {
      next(rows);
    } else if (args[i] == "--scale") {
      next(scale);
    } else if (args[i] == "--max") {
      next(max_images);
    } else if (args[i] == "--spacing") {
      next(spacing);
    } else if (args[i] == "--profile-out" && i + 1 < args.size()) {
      profile_out = args[++i];
    }
  }
  std::vector<fs::path> files;
  for (const auto& e : fs::recursive_directory_iterator(dir)) {
    if (e.is_regular_file()) {
      files.push_back(e.path());
    }
  }
  std::sort(files.begin(), files.end());
  if (max_images > 0 && files.size() > max_images) {
    files.resize(max_images);
  }
  if (files.empty() || scale < 1) {
    std::cerr << "no images, or a bad --scale\n";
    return 2;
  }

  if (scan) {
    std::vector<Loaded> sample(std::min<std::size_t>(3, files.size()));
    for (std::size_t k = 0; k < sample.size(); ++k) {
      if (!load_gray(files[k], 8, sample[k])) {
        sample[k].image = {};
      }
    }
    int best_hits = 0;
    for (int c = 5; c <= 32; ++c) {
      for (int r = 4; r <= 24; ++r) {
        if (c == r) {
          continue;
        }
        const librecam::GridSpec spec{librecam::GridKind::kCheckerboard, c, r, spacing, 0.7};
        int hits = 0;
        for (const Loaded& img : sample) {
          hits += (img.image.width > 0 && librecam::detect_grid(img.image, spec).found) ? 1 : 0;
        }
        if (hits > best_hits) {
          best_hits = hits;
          cols = c;
          rows = r;
        }
      }
    }
    std::cerr << "scan: " << cols << " x " << rows << " inner corners found in " << best_hits
              << " of " << sample.size() << " images\n";
    if (best_hits == 0) {
      return 1;
    }
  }
  if (cols < 2 || rows < 2) {
    std::cerr << "give --cols and --rows, or --scan\n";
    return 2;
  }

  const librecam::GridSpec spec{librecam::GridKind::kCheckerboard, cols, rows, spacing, 0.7};
  json report = {{"dir", dir.string()}, {"cols", cols}, {"rows", rows}, {"images", json::array()}};
  std::vector<librecam::GridDetection> views;
  int width = 0;
  int height = 0;
  for (const fs::path& f : files) {
    Loaded img;
    json entry = {{"file", f.filename().string()}};
    if (!load_gray(f, scale, img)) {
      entry["error"] = "could not read";
      report["images"].push_back(entry);
      continue;
    }
    if (width != 0 && (img.full_width != width || img.full_height != height)) {
      entry["error"] = "size differs from the first image";
      report["images"].push_back(entry);
      continue;
    }
    width = img.full_width;
    height = img.full_height;
    librecam::GridDetection d = librecam::detect_grid(img.image, spec);
    entry["found"] = d.found;
    if (d.found) {
      for (librecam::Vec2& p : d.corners) {  // back to full-size pixel coordinates
        p = (p + librecam::Vec2(0.5, 0.5)) * scale - librecam::Vec2(0.5, 0.5);
      }
      views.push_back(std::move(d));
    }
    report["images"].push_back(entry);
  }
  report["detected"] = views.size();
  report["total"] = files.size();
  if (views.size() >= 3) {
    const auto cal = librecam::calibrate_grid(views, spec, width, height);
    if (cal.ok()) {
      const auto& c = cal.value();
      report["calibration"] = {{"views_used", c.views_used},
                               {"rms_px", c.rms_px},
                               {"fx", c.intrinsics.fx},
                               {"fy", c.intrinsics.fy},
                               {"cx", c.intrinsics.cx},
                               {"cy", c.intrinsics.cy},
                               {"model", c.profile.model_id},
                               {"params", c.profile.parameters}};
      std::vector<double> sigma;  // how well each lens parameter is pinned by these views
      for (std::size_t i = 0; i < c.profile.covariance.size(); ++i) {
        sigma.push_back(std::sqrt(std::max(0.0, c.profile.covariance[i][i])));
      }
      report["calibration"]["params_sigma"] = sigma;
      if (!profile_out.empty()) {
        librecam::CalibrationProfile file;
        file.profile = c.profile;
        file.software = "librecam-grid-check";
        file.notes = "Distortion parameters from " + std::to_string(c.views_used) +
                     " views of a flat target. Normalised by the focal length of the grid shots; "
                     "the principal point and focal length of the grid session are not part of "
                     "the profile. A lens re-mounted since is allowed to move away from it.";
        for (const fs::path& f : files) {
          file.source_files.push_back(f.filename().string());
        }
        file.created = "";
        const auto saved = librecam::save_calibration_profile(profile_out, file);
        if (!saved.ok()) {
          std::cerr << "could not write " << profile_out << ": " << saved.error().message << "\n";
          return 2;
        }
        report["profile_out"] = profile_out;
      }
    } else {
      report["calibration_error"] = cal.error().message;
    }
  }
  std::cout << report.dump(1) << "\n";
  return views.empty() ? 1 : 0;
}

int main(int argc, char** argv) {
  try {
    return run(argc, argv);
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 2;
  }
}
