#include "extra_tools.hpp"

#include <QCoreApplication>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "librecam/filmback.hpp"
#include "graph/stabilise_panel.hpp"
#include "librecam/lens_model.hpp"
#include "view3d/preview.hpp"

namespace LibreCam {

namespace {

QString tr(const char* text) {
  return QCoreApplication::translate("ExtraTools", text);
}

QString source_of(librecam::ParamSource s) {
  return s == librecam::ParamSource::kKnown    ? tr("given")
         : s == librecam::ParamSource::kSolved ? tr("solved")
                                               : tr("estimated");
}

}  // namespace

librecam::Result<int> write_preview_frames(const librecam::Session& session, const std::filesystem::path& directory,
                                           const PreviewChoices& choices, const librecam::Session::Progress& progress,
                                           const std::atomic<bool>* cancel) {
  if (session.project().poses.empty()) {
    return librecam::Error{"nothing is solved yet"};
  }
  std::error_code ec;
  std::filesystem::create_directories(directory, ec);
  librecam::PreviewOptions options;
  options.grid.visible = choices.grid;
  options.grid.extent = choices.grid_extent;
  options.grid.spacing = choices.grid_spacing;
  options.show_points = choices.points;
  const librecam::Project project = session.project();
  const librecam::PreviewRenderer renderer(&project, options);
  int written = 0;
  const int total = std::max(1, choices.last - choices.first + 1);
  for (int f = choices.first; f <= choices.last; ++f) {
    if (cancel != nullptr && cancel->load()) {
      return librecam::Error{"cancelled after " + std::to_string(written) + " preview frames"};
    }
    const auto plate = session.frame(f);
    if (!plate.ok()) {
      continue;
    }
    const auto drawn = renderer.render_frame(f, plate.value().get());
    if (!drawn.ok()) {
      continue;
    }
    char name[64];
    std::snprintf(name, sizeof(name), "preview.%04d.png", f);
    if (const auto saved = librecam::write_preview_image(directory / name, drawn.value()); !saved.ok()) {
      return saved.error();
    }
    ++written;
    if (progress) {
      progress("writing the preview", static_cast<double>(f - choices.first + 1) / total);
    }
  }
  return written;
}

librecam::Result<int> write_stabilised_frames(const librecam::Session& session, const std::filesystem::path& directory,
                                              const StabiliseChoices& choices,
                                              const librecam::Session::Progress& progress,
                                              const std::atomic<bool>* cancel, std::string* note) {
  auto model = librecam::StabilisePanelModel::create(session.project(), {choices.position, choices.rotation, 0.0},
                                                     choices.points);
  if (!model.ok()) {
    return model.error();
  }
  if (note != nullptr) {
    *note = std::to_string(model.value().stabilising_ids().size()) + " point(s) held steady" +
            (model.value().oversmoothed() ? "; the smoothed path moves far from the solved one (over-smoothed)" : "");
  }
  std::error_code ec;
  std::filesystem::create_directories(directory, ec);
  int written = 0;
  const int total = std::max(1, choices.last - choices.first + 1);
  for (int f = choices.first; f <= choices.last; ++f) {
    if (cancel != nullptr && cancel->load()) {
      return librecam::Error{"cancelled after " + std::to_string(written) + " stabilised frames"};
    }
    if (!model.value().params_for_frame(f).valid) {
      continue;  // not on the solved path
    }
    const auto plate = session.frame(f);
    if (!plate.ok()) {
      continue;
    }
    const auto steady = model.value().preview(*plate.value(), f);
    if (!steady.ok()) {
      return steady.error();
    }
    const std::filesystem::path source = session.frame_path(f);
    const std::filesystem::path name = source.empty() ? std::filesystem::path("stabilised." + std::to_string(f) + ".exr")
                                                      : source.filename();
    if (directory / name == source) {
      return librecam::Error{"refusing to write over the plate itself; choose another folder"};
    }
    if (const auto saved = librecam::write_preview_image(directory / name, steady.value()); !saved.ok()) {
      return saved.error();
    }
    ++written;
    if (progress) {
      progress("stabilising", static_cast<double>(f - choices.first + 1) / total);
    }
  }
  return written;
}

QString camera_details_html(const librecam::Session& session) {
  const librecam::Project& copy = session.project();
  const librecam::CameraDef& cam = copy.camera;
  QString text = QStringLiteral("<table cellpadding='3'>");
  const auto row = [&text](const QString& name, const QString& value) {
    text += QStringLiteral("<tr><td>%1</td><td>%2</td></tr>").arg(name.toHtmlEscaped(), value.toHtmlEscaped());
  };
  const int w = cam.image_width;
  const int h = cam.image_height;
  row(tr("Image"), tr("%1 x %2 px").arg(w).arg(h));
  row(tr("Focal length"), tr("%1 x %2 px (%3)").arg(cam.fx, 0, 'f', 2).arg(cam.fy, 0, 'f', 2).arg(source_of(cam.source)));
  row(tr("Pixel aspect"), QString::number(cam.fx > 0.0 ? cam.fy / cam.fx : 1.0, 'f', 4));
  // The angles come from the image and the focal length in pixels: they need no filmback.
  constexpr double kDeg = 180.0 / 3.14159265358979323846;
  if (cam.fx > 0.0 && cam.fy > 0.0 && w > 0 && h > 0) {
    row(tr("Horizontal / vertical angle"), tr("%1 / %2 degrees")
                                               .arg(2.0 * std::atan(w / (2.0 * cam.fx)) * kDeg, 0, 'f', 3)
                                               .arg(2.0 * std::atan(h / (2.0 * cam.fy)) * kDeg, 0, 'f', 3));
  }
  row(tr("Lens centre"), tr("%1, %2 px (%3, %4 px from the middle)")
                             .arg(cam.cx, 0, 'f', 2)
                             .arg(cam.cy, 0, 'f', 2)
                             .arg(cam.cx - 0.5 * (w - 1), 0, 'f', 2)
                             .arg(cam.cy - 0.5 * (h - 1), 0, 'f', 2));
  // The filmback the exports use: the sensor entered in the Solve panel, or else a guess from the image shape.
  const librecam::Session::CameraEntry entry = session.camera_entry();
  double fb_w = 0.0;
  double fb_h = 0.0;
  QString fb_source;
  if (entry.sensor_width_mm > 0.0) {
    fb_w = entry.sensor_width_mm;
    fb_h = entry.sensor_height_mm > 0.0 ? entry.sensor_height_mm : (w > 0 && h > 0 ? fb_w * h / w : 0.0);
    fb_source = tr("entered in the Solve panel");
  } else if (w > 0 && h > 0) {
    librecam::FilmbackHints hints;
    hints.image_width = w;
    hints.image_height = h;
    if (const auto candidates = librecam::candidate_filmbacks(hints); candidates.ok() && !candidates.value().empty()) {
      const librecam::Filmback& guess = candidates.value().front().filmback;
      fb_w = guess.width_mm();
      fb_h = guess.height_mm();
      fb_source = tr("estimated from the image shape: %1").arg(QString::fromStdString(guess.source()));
    }
  }
  if (fb_w > 0.0 && fb_h > 0.0) {
    row(tr("Filmback"), tr("%1 x %2 mm (%3)").arg(fb_w, 0, 'f', 2).arg(fb_h, 0, 'f', 2).arg(fb_source));
    row(tr("Film aspect"), QString::number(fb_w / fb_h, 'f', 4));
    if (cam.fx > 0.0 && w > 0) {
      row(tr("Focal length in mm"), tr("%1 mm, on that filmback").arg(cam.fx * fb_w / w, 0, 'f', 2));
    }
  } else {
    row(tr("Filmback"), tr("unknown"));
  }
  if (copy.lens) {
    row(tr("Lens model"), tr("%1 (%2)").arg(QString::fromStdString(copy.lens->model)).arg(source_of(copy.lens->source)));
    const auto model = librecam::make_lens_model(copy.lens->model, copy.lens->version);
    for (std::size_t i = 0; i < copy.lens->params.size(); ++i) {
      QString name = QStringLiteral("p%1").arg(i);
      if (model.ok() && static_cast<int>(i) < model.value()->parameter_count()) {
        name = QString::fromStdString(std::string(model.value()->parameter_name(static_cast<int>(i))));
      }
      row(QStringLiteral("  ") + name, QString::number(copy.lens->params[i], 'g', 8));
    }
  } else {
    row(tr("Lens model"), tr("none: an ideal lens"));
  }
  text += QStringLiteral("</table><p>");
  text += tr("Values marked estimated were guessed or fitted from the shot, not measured. The focal length, sensor and "
             "lens are set in the Solve panel and Calc &gt; Lens; the solve keeps square pixels and the lens centre it "
             "is given.");
  text += QStringLiteral("</p>");
  return text;
}

}  // namespace LibreCam
