// Run files for batch tracking: which plates to track and solve, how, and where to save.
//
// A run file is JSON or XML with the same content (see docs/batch.md): a `defaults` block and a list
// of `jobs`; a job's settings are the defaults with its own on top. Reading one gives, for every job,
// everything resolved: the image spec as a path, the folder the project is saved into (by default
// `.autotracking` next to the plate), and the settings merged and type checked. Unknown keys are not
// fatal (they are reported as warnings, so a typo is seen), wrong types and missing images are.
#pragma once

#include <filesystem>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "librecam/result.hpp"

namespace librecam::batch {

/// One plate to track and solve.
struct Job {
  std::string name;                   ///< Names the project and the log; made safe for a file name.
  std::string images;                 ///< The image spec as a path (a folder, a pattern, or one file).
  std::filesystem::path plate_dir;    ///< The folder holding the frames.
  std::filesystem::path output_path;  ///< The project file written.
  std::filesystem::path log_path;     ///< The progress log written beside it.
  bool enabled = true;
  bool overwrite = false;  ///< Run again even when the project already exists.
  /// The merged, validated settings: job keys, plus the `tracking` and `solve` objects.
  nlohmann::json settings;
  std::vector<std::string> exports;  ///< Exporter ids to run after the solve (reserved: see docs/batch.md).
};

struct BatchFile {
  std::filesystem::path path;  ///< The run file; empty when built in memory.
  std::vector<Job> jobs;
  std::vector<std::string> warnings;  ///< Keys nobody reads, and the like.
};

/// Reads a run file: XML when the extension is .xml or the text starts with `<`, otherwise JSON
/// (comments allowed). Relative image, matte and lens paths are taken from the run file's folder.
[[nodiscard]] Result<BatchFile> load_batch_file(const std::filesystem::path& path);

/// The same from a JSON document already in memory; `base_dir` resolves relative paths. A document
/// with `images` and no `jobs` is a single job.
[[nodiscard]] Result<BatchFile> parse_batch(const nlohmann::json& document,
                                            const std::filesystem::path& base_dir);

/// The JSON document an XML run file stands for.
///   <librecam_batch version="1"> <defaults output_dir=".autotracking"> <tracking .../> <solve .../>
///   </defaults> <job name=".." images=".." first=".." last=".."> <tracking .../> <export id=".."/>
///   </job> </librecam_batch>
/// Attributes are the keys (true/false, whole numbers and decimals are typed; names, paths and ids
/// stay text), `defaults`, `tracking` and `solve` are objects, each `job` joins `jobs`, each
/// `export` adds its `id` to `exports`.
[[nodiscard]] Result<nlohmann::json> xml_to_json(const std::string& xml);

/// The arguments, after the command word, that carry a job out with `librecam track` or
/// `librecam run` (the latter when `solve.enabled`, which is the default).
[[nodiscard]] std::vector<std::string> job_arguments(const Job& job);

/// Whether the job solves (otherwise it only tracks).
[[nodiscard]] bool job_solves(const Job& job);

/// The folder holding the frames of an image spec (a folder, a pattern or one file).
[[nodiscard]] std::filesystem::path plate_directory(const std::string& images);

/// A short name for a plate: the shot name of `shot.%04d.exr` or `shot_0001.exr` ("shot"), or the
/// folder's name for a folder.
[[nodiscard]] std::string derive_name(const std::string& images);

}  // namespace librecam::batch
