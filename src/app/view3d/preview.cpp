#include "view3d/preview.hpp"

#include <OpenImageIO/imageio.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "librecam/alignment.hpp"
#include "librecam/camera_model.hpp"
#include "librecam/geometry.hpp"
#include "librecam/image_source.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "view3d/view3d.hpp"

namespace librecam {

namespace {

[[nodiscard]] Error fail(const std::string& msg) {
  return Error{.message = msg};
}

[[nodiscard]] const FramePose* find_pose(const Project& project, int frame) {
  for (const auto& p : project.poses) {
    if (p.frame == frame) {
      return &p;
    }
  }
  return nullptr;
}

[[nodiscard]] std::string format_frame_filename(const std::string& pattern, int frame) {
  if (pattern.find("####") != std::string::npos) {
    std::string res = pattern;
    const std::string num = std::format("{:04d}", frame);
    const auto pos = res.find("####");
    res.replace(pos, 4, num);
    return res;
  }
  if (pattern.find('%') != std::string::npos) {
    std::array<char, 1024> buf{};
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg)
    std::snprintf(buf.data(), buf.size(), pattern.c_str(), frame);
    return {buf.data()};
  }
  return pattern + "_" + std::to_string(frame);
}

void rasterize_line(ImageFrame& frame, const ProjectedSegment2D& seg) {
  const auto x0 = static_cast<float>(seg.p0.x());
  const auto y0 = static_cast<float>(seg.p0.y());
  const auto x1 = static_cast<float>(seg.p1.x());
  const auto y1 = static_cast<float>(seg.p1.y());

  const float vx = x1 - x0;
  const float vy = y1 - y0;
  const float len_sq = vx * vx + vy * vy;

  const float r = std::max(0.5f, seg.width * 0.5f);
  const float r_pad = r + 1.0f;

  const int x_min = std::max(0, static_cast<int>(std::floor(std::min(x0, x1) - r_pad)));
  const int x_max =
      std::min(frame.width - 1, static_cast<int>(std::ceil(std::max(x0, x1) + r_pad)));
  const int y_min = std::max(0, static_cast<int>(std::floor(std::min(y0, y1) - r_pad)));
  const int y_max =
      std::min(frame.height - 1, static_cast<int>(std::ceil(std::max(y0, y1) + r_pad)));

  if (x_min > x_max || y_min > y_max) {
    return;
  }

  const float inv_len_sq = len_sq > 1e-6f ? 1.0f / len_sq : 0.0f;

  for (int y = y_min; y <= y_max; ++y) {
    const float py = static_cast<float>(y) + 0.5f;
    for (int x = x_min; x <= x_max; ++x) {
      const float px = static_cast<float>(x) + 0.5f;

      const float dx = px - x0;
      const float dy = py - y0;

      float t = (dx * vx + dy * vy) * inv_len_sq;
      t = std::clamp(t, 0.0f, 1.0f);

      const float qx = x0 + t * vx;
      const float qy = y0 + t * vy;

      const float dist_sq = (px - qx) * (px - qx) + (py - qy) * (py - qy);
      const float dist = std::sqrt(dist_sq);

      float cov = 0.0f;
      if (dist <= r - 0.5f) {
        cov = 1.0f;
      } else if (dist < r + 0.5f) {
        cov = (r + 0.5f) - dist;
      }

      if (cov > 0.0f) {
        const float alpha = seg.color.a * cov;
        const auto idx = (static_cast<std::size_t>(y) * static_cast<std::size_t>(frame.width) +
                          static_cast<std::size_t>(x)) *
                         4;
        float* p = &frame.rgba[idx];
        p[0] = p[0] * (1.0f - alpha) + seg.color.r * alpha;
        p[1] = p[1] * (1.0f - alpha) + seg.color.g * alpha;
        p[2] = p[2] * (1.0f - alpha) + seg.color.b * alpha;
        p[3] = std::min(1.0f, p[3] + alpha * (1.0f - p[3]));
      }
    }
  }
}

}  // namespace

// ---------------------------------------------------------------------------
// PreviewRenderer Implementation
// ---------------------------------------------------------------------------

PreviewRenderer::PreviewRenderer(const Project* project, PreviewOptions options)
    : project_(project), options_(std::move(options)) {}

void PreviewRenderer::set_project(const Project* project) {
  project_ = project;
}

void PreviewRenderer::set_options(PreviewOptions options) {
  options_ = std::move(options);
}

void PreviewRenderer::set_image_source(std::shared_ptr<const ImageSource> source) {
  image_source_ = std::move(source);
}

std::pair<std::shared_ptr<const LensModel>, std::vector<double>>
PreviewRenderer::resolve_lens_model() const {
  if (options_.lens_model != nullptr) {
    std::vector<double> params = options_.lens_params;
    if (params.size() != static_cast<std::size_t>(options_.lens_model->parameter_count())) {
      params = options_.lens_model->default_parameters();
    }
    return {options_.lens_model, std::move(params)};
  }

  if (project_ != nullptr) {
    std::string model_id = "identity";
    if (project_->camera.extra.contains("lens_model")) {
      model_id = project_->camera.extra["lens_model"].get<std::string>();
    }
    if (model_id == "pinhole") {
      model_id = "identity";
    }

    auto created = make_lens_model(model_id);
    std::shared_ptr<const LensModel> model;
    if (created.ok()) {
      model = std::move(created.value());
    } else {
      model = make_identity_lens_model();
    }

    const int np = model->parameter_count();
    std::vector<double> params = model->default_parameters();

    if (project_->camera.extra.contains("lens_params") &&
        project_->camera.extra["lens_params"].is_array()) {
      const auto& arr = project_->camera.extra["lens_params"];
      for (std::size_t i = 0; i < arr.size() && i < params.size(); ++i) {
        params[i] = arr[i].get<double>();
      }
    } else {
      // Check whole "lens" block prior first
      const auto it_lens = project_->priors.find("lens");
      if (it_lens != project_->priors.end() &&
          it_lens->second.value.size() >= static_cast<Eigen::Index>(np)) {
        for (int i = 0; i < np; ++i) {
          params[static_cast<std::size_t>(i)] = it_lens->second.value[i];
        }
      } else {
        for (int i = 0; i < np; ++i) {
          const std::string name = std::string(model->parameter_name(i));
          if (project_->camera.extra.contains(name)) {
            params[static_cast<std::size_t>(i)] = project_->camera.extra[name].get<double>();
          } else {
            auto it = project_->priors.find("lens_" + name);
            if (it != project_->priors.end() && it->second.value.size() > 0) {
              params[static_cast<std::size_t>(i)] = it->second.value[0];
            } else {
              it = project_->priors.find(name);
              if (it != project_->priors.end() && it->second.value.size() > 0) {
                params[static_cast<std::size_t>(i)] = it->second.value[0];
              }
            }
          }
        }
      }
    }

    return {std::move(model), std::move(params)};
  }

  return {make_identity_lens_model(), {}};
}

bool PreviewRenderer::project_world_point(const Vec3& world_point,
                                          const Sophus::SE3d& camera_from_world,
                                          const Intrinsics& intrinsics, const LensModel* lens,
                                          std::span<const double> lens_params, Vec2& out_pixel,
                                          double& out_depth) const {
  const Vec3 cam_pt = camera_from_world * world_point;
  out_depth = cam_pt.z();
  if (out_depth <= options_.near_clip) {
    return false;
  }
  const Vec2 u_norm(cam_pt.x() / out_depth, cam_pt.y() / out_depth);
  Vec2 d_norm = u_norm;
  if (lens != nullptr && lens->id() != "identity") {
    if (!lens->distort(lens_params.data(), u_norm, d_norm)) {
      return false;
    }
  }
  out_pixel.x() = intrinsics.fx * d_norm.x() + intrinsics.cx;
  out_pixel.y() = intrinsics.fy * d_norm.y() + intrinsics.cy;
  return true;
}

std::vector<LineSegment3D> PreviewRenderer::generate_grid_lines() const {
  std::vector<LineSegment3D> lines;
  if (!options_.grid.visible) {
    return lines;
  }
  const double extent = options_.grid.extent;
  const double spacing = options_.grid.spacing > 0.0 ? options_.grid.spacing : 1.0;
  const double y = options_.grid.y_level;
  const int steps = static_cast<int>(std::ceil(extent / spacing));

  for (int i = -steps; i <= steps; ++i) {
    const double pos = static_cast<double>(i) * spacing;
    if (i != 0) {
      lines.push_back(LineSegment3D{
          .p0 = Vec3(pos, y, -extent),
          .p1 = Vec3(pos, y, extent),
          .color = options_.grid.grid_color,
      });
      lines.push_back(LineSegment3D{
          .p0 = Vec3(-extent, y, pos),
          .p1 = Vec3(extent, y, pos),
          .color = options_.grid.grid_color,
      });
    }
  }

  // Primary ground axes
  lines.push_back(LineSegment3D{
      .p0 = Vec3(0.0, y, 0.0),
      .p1 = Vec3(extent, y, 0.0),
      .color = options_.grid.x_axis_color,
      .width = 2.0f,
  });
  lines.push_back(LineSegment3D{
      .p0 = Vec3(0.0, y, 0.0),
      .p1 = Vec3(0.0, y, extent),
      .color = options_.grid.z_axis_color,
      .width = 2.0f,
  });
  lines.push_back(LineSegment3D{
      .p0 = Vec3(0.0, y, 0.0),
      .p1 = Vec3(0.0, y + spacing * 2.0, 0.0),
      .color = options_.grid.y_axis_color,
      .width = 2.0f,
  });

  return lines;
}

std::vector<LineSegment3D> PreviewRenderer::generate_dummy_lines() const {
  std::vector<LineSegment3D> lines;
  if (!options_.dummies.visible) {
    return lines;
  }

  std::vector<Dummy> all_dummies = options_.custom_dummies;
  if (all_dummies.empty() && project_ != nullptr) {
    all_dummies = dummies_of(*project_);
  }

  for (const auto& dummy : all_dummies) {
    const ColorRGBA color = options_.dummies.default_color;
    const Vec3 origin = dummy.world_from_dummy.translation();
    const Eigen::Matrix3d rot = dummy.world_from_dummy.rotationMatrix();

    if (dummy.kind == "locator") {
      const double sz = std::max(dummy.size.x(), 0.2);
      lines.push_back(LineSegment3D{
          .p0 = origin - rot.col(0) * sz, .p1 = origin + rot.col(0) * sz, .color = color});
      lines.push_back(LineSegment3D{
          .p0 = origin - rot.col(1) * sz, .p1 = origin + rot.col(1) * sz, .color = color});
      lines.push_back(LineSegment3D{
          .p0 = origin - rot.col(2) * sz, .p1 = origin + rot.col(2) * sz, .color = color});
    } else if (dummy.kind == "plane") {
      const double hx = dummy.size.x() * 0.5;
      const double hz = dummy.size.z() * 0.5;
      const Vec3 v0 = origin + rot * Vec3(-hx, 0.0, -hz);
      const Vec3 v1 = origin + rot * Vec3(hx, 0.0, -hz);
      const Vec3 v2 = origin + rot * Vec3(hx, 0.0, hz);
      const Vec3 v3 = origin + rot * Vec3(-hx, 0.0, hz);

      lines.push_back(LineSegment3D{.p0 = v0, .p1 = v1, .color = color});
      lines.push_back(LineSegment3D{.p0 = v1, .p1 = v2, .color = color});
      lines.push_back(LineSegment3D{.p0 = v2, .p1 = v3, .color = color});
      lines.push_back(LineSegment3D{.p0 = v3, .p1 = v0, .color = color});
      lines.push_back(LineSegment3D{.p0 = v0, .p1 = v2, .color = color});
      lines.push_back(LineSegment3D{.p0 = v1, .p1 = v3, .color = color});
    } else {
      // "box"
      const double hx = dummy.size.x() * 0.5;
      const double hy = dummy.size.y() * 0.5;
      const double hz = dummy.size.z() * 0.5;

      std::array<Vec3, 8> corners{};
      int c = 0;
      for (int sx : {-1, 1}) {
        for (int sy : {-1, 1}) {
          for (int sz : {-1, 1}) {
            corners[static_cast<std::size_t>(c++)] =
                origin + rot * Vec3(static_cast<double>(sx) * hx, static_cast<double>(sy) * hy,
                                    static_cast<double>(sz) * hz);
          }
        }
      }
      constexpr std::array<std::pair<int, int>, 12> kEdges = {{
          {0, 1},
          {2, 3},
          {4, 5},
          {6, 7},
          {0, 2},
          {1, 3},
          {4, 6},
          {5, 7},
          {0, 4},
          {1, 5},
          {2, 6},
          {3, 7},
      }};
      for (const auto& [i0, i1] : kEdges) {
        lines.push_back(LineSegment3D{
            .p0 = corners[static_cast<std::size_t>(i0)],
            .p1 = corners[static_cast<std::size_t>(i1)],
            .color = color,
        });
      }
    }
  }

  return lines;
}

std::vector<ProjectedSegment2D> PreviewRenderer::project_lines_for_frame(int frame) const {
  if (project_ == nullptr) {
    return {};
  }
  const FramePose* pose = find_pose(*project_, frame);
  if (pose == nullptr) {
    return {};
  }

  const auto [lens, lens_params] = resolve_lens_model();
  const Intrinsics k{
      .fx = project_->camera.fx > 0.0 ? project_->camera.fx : 1000.0,
      .fy = project_->camera.fy > 0.0 ? project_->camera.fy : 1000.0,
      .cx = project_->camera.cx > 0.0 ? project_->camera.cx : 960.0,
      .cy = project_->camera.cy > 0.0 ? project_->camera.cy : 540.0,
  };

  std::vector<LineSegment3D> lines_3d = generate_grid_lines();
  const auto dummy_lines = generate_dummy_lines();
  lines_3d.insert(lines_3d.end(), dummy_lines.begin(), dummy_lines.end());

  std::vector<ProjectedSegment2D> result;
  result.reserve(lines_3d.size() * 16);

  const Sophus::SE3d& c_from_w = pose->camera_from_world;
  const double near_clip = options_.near_clip;

  for (const auto& line : lines_3d) {
    Vec3 p0_c = c_from_w * line.p0;
    Vec3 p1_c = c_from_w * line.p1;

    // Line clipping against near plane
    if (p0_c.z() <= near_clip && p1_c.z() <= near_clip) {
      continue;
    }
    if (p0_c.z() <= near_clip) {
      const double t = (near_clip - p0_c.z()) / (p1_c.z() - p0_c.z());
      p0_c = p0_c + t * (p1_c - p0_c);
    } else if (p1_c.z() <= near_clip) {
      const double t = (near_clip - p1_c.z()) / (p0_c.z() - p1_c.z());
      p1_c = p1_c + t * (p0_c - p1_c);
    }

    // Determine subdivision steps to curve lines under lens distortion
    int steps = options_.grid.subdivision_steps;
    if (steps < 1) {
      steps = 1;
    }

    std::optional<Vec2> prev_screen;
    for (int s = 0; s <= steps; ++s) {
      const double frac = static_cast<double>(s) / static_cast<double>(steps);
      const Vec3 pt_c = p0_c + frac * (p1_c - p0_c);
      if (pt_c.z() <= near_clip) {
        prev_screen.reset();
        continue;
      }

      const Vec2 u_norm(pt_c.x() / pt_c.z(), pt_c.y() / pt_c.z());
      Vec2 d_norm = u_norm;
      bool valid = true;
      if (lens != nullptr && lens->id() != "identity") {
        valid = lens->distort(lens_params.data(), u_norm, d_norm);
      }
      if (!valid) {
        prev_screen.reset();
        continue;
      }

      const Vec2 screen(k.fx * d_norm.x() + k.cx, k.fy * d_norm.y() + k.cy);
      if (prev_screen.has_value()) {
        result.push_back(ProjectedSegment2D{
            .p0 = *prev_screen,
            .p1 = screen,
            .color = line.color,
            .width = line.width > 0.0f ? line.width : options_.line_width,
        });
      }
      prev_screen = screen;
    }
  }

  return result;
}

Result<ImageFrame> PreviewRenderer::render_frame(int frame, const ImageFrame* plate) const {
  if (project_ == nullptr) {
    return fail("No project set on preview renderer");
  }

  int width = project_->camera.image_width > 0 ? project_->camera.image_width : 1920;
  int height = project_->camera.image_height > 0 ? project_->camera.image_height : 1080;

  ImageFrame output;
  if (plate != nullptr && plate->width > 0 && plate->height > 0 && !plate->rgba.empty()) {
    output = *plate;
    width = output.width;
    height = output.height;
  } else if (image_source_ != nullptr && image_source_->has_frame(frame)) {
    auto frame_res = image_source_->frame(frame);
    if (frame_res.ok() && frame_res.value() != nullptr) {
      output = *frame_res.value();
      width = output.width;
      height = output.height;
    } else {
      output.width = width;
      output.height = height;
      output.rgba.resize(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4);
      for (std::size_t i = 0; i < output.rgba.size(); i += 4) {
        output.rgba[i] = options_.background_color.r;
        output.rgba[i + 1] = options_.background_color.g;
        output.rgba[i + 2] = options_.background_color.b;
        output.rgba[i + 3] = options_.background_color.a;
      }
    }
  } else {
    output.width = width;
    output.height = height;
    output.rgba.resize(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4);
    for (std::size_t i = 0; i < output.rgba.size(); i += 4) {
      output.rgba[i] = options_.background_color.r;
      output.rgba[i + 1] = options_.background_color.g;
      output.rgba[i + 2] = options_.background_color.b;
      output.rgba[i + 3] = options_.background_color.a;
    }
  }

  const auto segments = project_lines_for_frame(frame);
  for (const auto& seg : segments) {
    rasterize_line(output, seg);
  }

  return output;
}

Result<PreviewExportResult> PreviewRenderer::export_sequence(
    const PreviewExportOptions& export_opts) const {
  if (project_ == nullptr) {
    return fail("No project set for preview export");
  }

  std::vector<int> frames = export_opts.explicit_frames;
  if (frames.empty()) {
    if (export_opts.start_frame.has_value() && export_opts.end_frame.has_value()) {
      const int start = *export_opts.start_frame;
      const int end = *export_opts.end_frame;
      for (int f = start; f <= end; ++f) {
        frames.push_back(f);
      }
    } else if (export_opts.image_source != nullptr) {
      const int start = export_opts.image_source->first_frame();
      const int end = export_opts.image_source->last_frame();
      for (int f = start; f <= end; ++f) {
        if (export_opts.image_source->has_frame(f)) {
          frames.push_back(f);
        }
      }
    } else {
      for (const auto& pose : project_->poses) {
        frames.push_back(pose.frame);
      }
      std::ranges::sort(frames);
      const auto [first, last] = std::ranges::unique(frames);
      frames.erase(first, last);
    }
  }

  if (frames.empty()) {
    return fail("No frames found to export");
  }

  const auto start_time = std::chrono::steady_clock::now();
  PreviewExportResult result;

  const int total_count = static_cast<int>(frames.size());
  for (int idx = 0; idx < total_count; ++idx) {
    const int frame_id = frames[static_cast<std::size_t>(idx)];

    // Check progress callback
    if (export_opts.progress_callback) {
      const bool keep_going = export_opts.progress_callback(frame_id, idx, total_count);
      if (!keep_going) {
        break;
      }
    }

    // Determine output file path
    std::filesystem::path file_path;
    const std::string pat = export_opts.filename_pattern;
    const std::string formatted_name = format_frame_filename(pat, frame_id);
    if (export_opts.output_directory.empty()) {
      file_path = formatted_name;
    } else {
      file_path = export_opts.output_directory / formatted_name;
    }

    // Render frame
    Result<ImageFrame> rendered = render_frame(frame_id);
    if (!rendered.ok()) {
      return rendered.error();
    }

    // Write image
    Status write_st = write_preview_image(file_path, rendered.value());
    if (!write_st.ok()) {
      return write_st.error();
    }

    result.exported_files.push_back(file_path);
    result.frames_exported++;
  }

  const auto end_time = std::chrono::steady_clock::now();
  result.elapsed_seconds = std::chrono::duration<double>(end_time - start_time).count();

  return result;
}

// ---------------------------------------------------------------------------
// Standalone Functions
// ---------------------------------------------------------------------------

Status write_preview_image(const std::filesystem::path& path, const ImageFrame& frame) {
  if (frame.width <= 0 || frame.height <= 0 || frame.rgba.empty()) {
    return fail("Invalid image dimensions or empty pixel data");
  }

  std::filesystem::path parent = path.parent_path();
  if (!parent.empty()) {
    std::error_code ec;
    std::filesystem::create_directories(parent, ec);
    if (ec) {
      return fail("Failed to create parent directory: " + ec.message());
    }
  }

  const std::string path_str = path.string();
  std::unique_ptr<OIIO::ImageOutput> out = OIIO::ImageOutput::create(path_str);
  if (!out) {
    return fail("Cannot create writer for '" + path_str + "': " + OIIO::geterror());
  }

  std::string ext = path.extension().string();
  std::ranges::transform(ext, ext.begin(),
                         [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

  const bool is_exr = (ext == ".exr");
  if (is_exr) {
    OIIO::ImageSpec spec(frame.width, frame.height, 4, OIIO::TypeDesc::FLOAT);
    spec.channelnames = {"R", "G", "B", "A"};
    spec.alpha_channel = 3;
    spec.attribute("compression", "zip");
    if (!out->open(path_str, spec)) {
      return fail("Cannot open '" + path_str + "': " + out->geterror());
    }
    if (!out->write_image(OIIO::TypeDesc::FLOAT, frame.rgba.data())) {
      const std::string err = out->geterror();
      out->close();
      return fail("Write failed for '" + path_str + "': " + err);
    }
  } else {
    std::vector<uint8_t> u8_data(static_cast<std::size_t>(frame.width) *
                                 static_cast<std::size_t>(frame.height) * 4);
    for (std::size_t i = 0; i < frame.rgba.size(); ++i) {
      u8_data[i] = static_cast<uint8_t>(std::clamp(frame.rgba[i] * 255.0f + 0.5f, 0.0f, 255.0f));
    }
    OIIO::ImageSpec spec(frame.width, frame.height, 4, OIIO::TypeDesc::UINT8);
    spec.channelnames = {"R", "G", "B", "A"};
    spec.alpha_channel = 3;
    if (!out->open(path_str, spec)) {
      return fail("Cannot open '" + path_str + "': " + out->geterror());
    }
    if (!out->write_image(OIIO::TypeDesc::UINT8, u8_data.data())) {
      const std::string err = out->geterror();
      out->close();
      return fail("Write failed for '" + path_str + "': " + err);
    }
  }

  if (!out->close()) {
    return fail("Close failed for '" + path_str + "': " + out->geterror());
  }
  return ok_status();
}

Result<PreviewExportResult> export_preview_sequence(const Project& project,
                                                    const PreviewOptions& preview_opts,
                                                    const PreviewExportOptions& export_opts) {
  PreviewRenderer renderer(&project, preview_opts);
  return renderer.export_sequence(export_opts);
}

}  // namespace librecam
