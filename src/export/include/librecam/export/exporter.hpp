#pragma once

// Exporter interface and the export report (chunk 12A).
//
// An exporter turns a solved project into files for another program. Every export comes with a
// report that says which lens model was used and whether the sensor size was known, estimated or
// typed in by the user, so nobody downstream mistakes a guess for a measurement. The report is
// written next to the files, and exporters of text formats can also embed it as comments.
//
// Exporters register by id. A callback exporter lets a plugin (the Python binding supplies the
// callback) add one without C++; whatever it throws or returns badly is turned into an error.

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "librecam/filmback.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/project.hpp"
#include "librecam/provenance.hpp"
#include "librecam/result.hpp"
#include "librecam/stmap.hpp"
#include "librecam/zoom.hpp"

namespace librecam {

/// An object to write beside the camera: the ground, or a proxy. Its vertices are in its own space (with its size
/// applied) and `world_from_local` (a rotation and a translation) puts it in the world `ExportInput::project` is in,
/// so in the file it keeps its pivot. Triangles face outwards: anticlockwise seen from the front.
struct ExportGeometry {
  std::string name;  ///< Unique among the objects, letters, digits and _ only.
  std::string kind;  ///< "ground", or the proxy's kind ("locator", "box", "plane", "mesh", ...).
  Eigen::Matrix4d world_from_local = Eigen::Matrix4d::Identity();
  std::vector<Eigen::Vector3d> vertices;  ///< Empty for a locator: the object is its transform only.
  std::vector<std::array<int, 3>> triangles;
};

/// A rigid object that moves by itself (an object group solved against the camera, object_group.hpp): its path in the
/// world `ExportInput::project` is in, frame by frame, and its points in its own frame. The exporters that write a 3D
/// scene key a transform with the points under it, so whatever is attached to it in the package follows the object.
struct ExportMovingObject {
  std::string name;  ///< Unique among the moving objects, letters, digits and _ only.
  /// Rotation and translation by (exported) frame number.
  std::map<int, Eigen::Matrix4d> world_from_object;
  std::vector<std::pair<int, Eigen::Vector3d>> points;  ///< Track id, position in the object's frame.
};

/// What an exporter may use. The project holds the camera path, points and trackers; the lens and
/// the filmback are given separately because the project does not carry their provenance.
struct ExportInput {
  const Project* project = nullptr;
  /// Null means an ideal pinhole camera (no lens model).
  std::shared_ptr<const LensModel> lens;
  std::vector<double> lens_params;  ///< Length lens->parameter_count().
  /// Per parameter; empty means all estimated. A guessed value must stay flagged.
  std::vector<bool> lens_estimated;
  Provenance lens_provenance = Provenance::kEstimated;
  /// Zoom and focus shots: the lens parameters of the frames where they differ from `lens_params`
  /// (frame -> full parameter vector). A frame not listed uses `lens_params`.
  std::map<int, std::vector<double>> lens_params_by_frame;
  /// Focal length in pixels by frame for a zoom shot; empty means the project camera's.
  ZoomCurve zoom;
  Filmback filmback;             ///< Its state says known, estimated or user.
  std::vector<int> tracker_ids;  ///< The selection; empty means all.
  /// Things the caller did to the data that the person reading the files must know (a squeezed plate exported
  /// desqueezed, for example). They go into the report's warnings, so every exporter's output carries them.
  std::vector<std::string> notes;
  /// Which way is up in `project`: 'y' (+Y up, the default) or 'z'. Session::export_to levels the world to it;
  /// the exporters for a package with the other up turn it.
  char up_axis = 'y';
  /// The ground and the proxies, for the exporters that write geometry (USD and Alembic). Empty: none.
  std::vector<ExportGeometry> geometry;
  /// The solved moving objects, for the exporters that write a 3D scene (Maya, Blender, Houdini, Nuke). Empty: none.
  std::vector<ExportMovingObject> moving_objects;
  /// The name every file of the export starts with ("astro_v004" gives astro_v004.nk, astro_v004_undistort.exr):
  /// letters, digits, '.', '-' and '_' only. Empty: the fixed names (scene.nk, stmap_undistort.exr, camera.usda).
  std::string file_stem;
  /// The folder the export is written to, absolute, with forward slashes (set by run_export). Scripts that read the
  /// files they come with (a Nuke script's Read and ReadGeo nodes) name them by full path in it. Empty: unknown.
  std::string directory;
  /// The margins of the undistorted, overscanned frame the export's renders are made at (Session::export_to sets
  /// the project's when a lens is solved; none without a lens). The camera exporters for 3D packages are handed the
  /// camera already grown to it; the Nuke exporters build their render camera and STMap setup from it when their
  /// settings do not name an overscan.
  Overscan overscan;
  /// Write a setup sheet (setup_sheet.hpp) beside the camera: how to load it, render with it and comp the render.
  bool setup_sheet = false;
  /// The files of the overscan camera exported beside this one (the camera grown to the overscan, for renderers that
  /// cannot put the overscan in the EXR data window), for the setup sheet to name. Empty: none.
  std::vector<std::string> overscan_camera_files;
};

/// The "overscan" setting as the exporters take it, resolved against a `width` x `height` plate: a whole number of
/// pixels on every side, {"mode": "pixels" or "percent", "amount": n} or {"mode": "size", "width": w, "height": h}.
/// `fallback` when `settings` has no "overscan".
[[nodiscard]] Result<Overscan> overscan_setting(const nlohmann::json& settings, int width, int height,
                                                const Overscan& fallback = Overscan{});

/// The name of one file of an export: the export's name followed by `suffix` when it has one, else `fixed`.
[[nodiscard]] inline std::string export_file_name(const ExportInput& input, const std::string& fixed,
                                                  const std::string& suffix) {
  return input.file_stem.empty() ? fixed : input.file_stem + suffix;
}

struct ExportFile {
  std::string name;   ///< A plain file name: no directory, no "..".
  std::string bytes;  ///< Text or binary.
  bool sidecar = false;  ///< Supporting data (a check file, the lens profile): written in the export's .data folder.
};

struct ReportLensParam {
  std::string name;
  double value = 0.0;
  bool estimated = true;
};

/// What an export says about itself.
struct ExportReport {
  std::string exporter;
  std::string software;  ///< "LibreCam <version>".
  /// What the file is for, such as a target program version. Empty when not applicable.
  std::string target;
  /// False when the output for `target` has not been checked against a real file from that
  /// program. Exporters that cannot say leave it true.
  bool target_verified = true;

  bool has_lens = false;
  std::string lens_model_id;
  int lens_model_version = 0;
  Provenance lens_provenance = Provenance::kEstimated;
  std::vector<ReportLensParam> lens_params;

  double filmback_width_mm = 0.0;
  double filmback_height_mm = 0.0;
  FilmbackState filmback_state = FilmbackState::kEstimated;
  std::string filmback_source;

  std::vector<std::string> files;
  std::vector<std::string> warnings;

  [[nodiscard]] nlohmann::json to_json() const;
  /// Plain-language lines, for the user and for embedding.
  [[nodiscard]] std::vector<std::string> to_lines() const;
  /// The lines prefixed with `comment_prefix` ("# ", "// ", "; ").
  [[nodiscard]] std::string as_comment_block(const std::string& comment_prefix) const;
};

/// Fills the lens, filmback and warning parts of a report from the input. Warnings: a guessed
/// sensor size, guessed lens parameters, a lens model with no provenance beyond a guess.
[[nodiscard]] ExportReport make_report(const ExportInput& input, const std::string& exporter_id);

struct ExportResult {
  std::vector<ExportFile> files;
  /// The exporter's own additions: `target`, `target_verified` and extra warnings. The common
  /// parts are filled in by `run_export`.
  ExportReport report;
};

class Exporter {
 public:
  Exporter() = default;
  Exporter(const Exporter&) = delete;
  Exporter& operator=(const Exporter&) = delete;
  virtual ~Exporter() = default;

  [[nodiscard]] virtual std::string id() const = 0;
  [[nodiscard]] virtual std::string title() const = 0;
  /// File extensions it writes, without the dot.
  [[nodiscard]] virtual std::vector<std::string> extensions() const = 0;
  /// `settings` are the exporter's own options (a target version, a coordinate convention).
  [[nodiscard]] virtual Result<ExportResult> run(const ExportInput& input,
                                                 const nlohmann::json& settings) const = 0;
};

/// An exporter whose work is a callback: how plugins add one.
class CallbackExporter final : public Exporter {
 public:
  using Fn = std::function<Result<ExportResult>(const ExportInput&, const nlohmann::json&)>;
  CallbackExporter(std::string id, std::string title, std::vector<std::string> extensions, Fn fn)
      : id_(std::move(id)),
        title_(std::move(title)),
        extensions_(std::move(extensions)),
        fn_(std::move(fn)) {}

  [[nodiscard]] std::string id() const override {
    return id_;
  }
  [[nodiscard]] std::string title() const override {
    return title_;
  }
  [[nodiscard]] std::vector<std::string> extensions() const override {
    return extensions_;
  }
  /// Anything the callback throws becomes an error.
  [[nodiscard]] Result<ExportResult> run(const ExportInput& input,
                                         const nlohmann::json& settings) const override;

 private:
  std::string id_;
  std::string title_;
  std::vector<std::string> extensions_;
  Fn fn_;
};

class ExporterRegistry {
 public:
  /// Fails on an empty id or an id that is already taken.
  [[nodiscard]] Status add(std::unique_ptr<Exporter> exporter);
  [[nodiscard]] const Exporter* find(const std::string& id) const;
  /// Alphabetical.
  [[nodiscard]] std::vector<std::string> ids() const;

 private:
  std::map<std::string, std::unique_ptr<Exporter>> exporters_;
};

/// The name of the report file written next to an export.
inline constexpr const char* kReportFileName = "export_report.json";

struct ExportOutcome {
  std::vector<std::filesystem::path> files;  ///< Written, including the report.
  ExportReport report;
};

/// Runs an exporter and writes its files and the report into `directory` (created if needed).
/// Names must be plain file names and unique; nothing is written when the exporter fails or
/// returns a bad name. Files are written to a temporary name and renamed.
[[nodiscard]] Result<ExportOutcome> run_export(const ExporterRegistry& registry,
                                               const std::string& exporter_id,
                                               const ExportInput& input,
                                               const nlohmann::json& settings,
                                               const std::filesystem::path& directory);

}  // namespace librecam
