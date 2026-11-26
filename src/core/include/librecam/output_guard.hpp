#pragma once

// The only way LibreCam puts files on disk. The rules, from the top:
//
//   1. Nothing is ever written to a path that is an input (the frames or the movie of an open sequence), however
//      it is spelled (case, ./.., hard links). No output image goes into a folder that holds an input either.
//   2. A file that exists is never replaced unless LibreCam can show it made that file:
//        images     carry a tag (Software, and "librecam:output" holding the stored pixel type and a SHA-256 of the
//                   stored pixels). The tag is read and the pixels are hashed again before the file is replaced, so
//                   a file somebody else wrote, edited, or re-rendered (even by a program that kept our metadata) is
//                   left alone. A format that cannot be verified (lossy) is never replaced.
//        exports    sit in a folder with a manifest of what LibreCam wrote and the SHA-256 of each file; a file is
//                   replaced only if it is listed and still unchanged. All files are checked before any is written.
//        projects and profiles are self-describing: the existing file must parse as one.
//   3. A path that is a symbolic link or a folder is never written.
//   4. Every write goes to a temporary file first; a new file is committed with a rename that fails if the target
//      has appeared in the meantime (no replace), a replacement only after the check above was repeated.
//
// Files in the application's own places (settings, caches, crash reports) are `kAppOwned`: rules 1 and 3 only.

#include <filesystem>
#include <functional>
#include <map>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/image_source.hpp"
#include "librecam/result.hpp"

namespace librecam {

// ---- Inputs ----

/// Registers the files an owner (an open sequence) reads. Calling it again for the same owner replaces its set.
void protect_inputs(const std::string& owner, const std::vector<std::filesystem::path>& files);
void release_inputs(const std::string& owner);
/// True when `path` is one of the registered input files (same spelling, or the same file on disk).
[[nodiscard]] bool is_protected_input(const std::filesystem::path& path);
/// True when a registered input file lives directly in `directory`.
[[nodiscard]] bool directory_holds_inputs(const std::filesystem::path& directory);

// ---- What may be written where ----

enum class OutputKind {
  kImage,     ///< An image: replaced only if it carries our tag and its pixels still match.
  kProject,   ///< A project file: replaced only if it is one (see `recognise`).
  kProfile,   ///< A lens or calibration profile: the same.
  kExport,    ///< A file of an export: replaced only if the folder's manifest lists it unchanged.
  kAppOwned,  ///< The application's own settings, caches and logs: inputs and links only.
};

/// Whether `path` may be written now. For a file that exists, `recognise` says if it is one of ours
/// (needed for kProject and kProfile; kImage uses the image tag; kAppOwned needs nothing).
[[nodiscard]] Status check_output_path(const std::filesystem::path& path, OutputKind kind,
                                       const std::function<bool(const std::filesystem::path&)>& recognise = {});

// ---- Images ----

struct ImageWriteOptions {
  std::string compression = "zip";  ///< EXR compression.
  /// Stored as 32-bit float in EXR (true) or 16-bit half (false). Other formats store 16 bits (PNG, TIFF, DPX)
  /// or 8 bits.
  bool float32 = true;
  /// Further string attributes to carry in the file (the STMap metadata, for example).
  std::map<std::string, std::string> attributes;
};

/// Writes RGBA float pixels (row by row, 4 values per pixel) as an image, tagged as ours. Fails, writing nothing,
/// when the path is not allowed (see the top of this file).
[[nodiscard]] Status write_tagged_pixels(const std::filesystem::path& path, int width, int height,
                                         const std::vector<float>& rgba, const ImageWriteOptions& options = {});
[[nodiscard]] Status write_tagged_image(const std::filesystem::path& path, const ImageFrame& frame,
                                        const ImageWriteOptions& options = {});
/// Whether the file is an image LibreCam made and nobody has changed since. `why` says what is wrong when not.
[[nodiscard]] bool is_librecam_image(const std::filesystem::path& path, std::string* why = nullptr);

// ---- Other files ----

[[nodiscard]] std::string content_sha256(std::string_view bytes);

/// Writes one file (temporary file, then commit) under the rules above. `recognise` as in check_output_path.
[[nodiscard]] Status write_file_guarded(const std::filesystem::path& path, std::string_view bytes, OutputKind kind,
                                        const std::function<bool(const std::filesystem::path&)>& recognise = {});

struct ManagedFile {
  std::string name;  ///< A plain file name.
  std::string bytes;
  bool sidecar = false;  ///< write_export_files puts it in kDataFolder.
};
/// Writes the files of an export into `directory`: every file is checked first (listed in the folder's manifest and
/// unchanged, or new), then all are written, then the manifest is updated. Nothing is written if any check fails.
[[nodiscard]] Status write_managed_files(const std::filesystem::path& directory, const std::vector<ManagedFile>& files);

/// Exports keep their sidecar files (the export report, check files, the lens profile) in this folder inside the
/// export folder. What the user exports on purpose (cameras, scripts, JSON data, maps, the OFX lens file) stays in
/// the export folder.
inline constexpr const char* kDataFolder = ".data";

/// Where an export file lands, relative to the export folder: "<kDataFolder>/name" for a sidecar.
[[nodiscard]] inline std::string export_relative_path(const std::string& name, bool sidecar) {
  return sidecar ? std::string(kDataFolder) + "/" + name : name;
}

/// write_managed_files for an export: files marked sidecar go to directory/kDataFolder (made when missing), the rest to
/// directory. Every file in both folders is checked before any is written.
[[nodiscard]] Status write_export_files(const std::filesystem::path& directory, const std::vector<ManagedFile>& files);

/// Removes a file LibreCam made (see the rules for replacing); anything else is refused.
[[nodiscard]] Status remove_own_file(const std::filesystem::path& path, OutputKind kind,
                                     const std::function<bool(const std::filesystem::path&)>& recognise = {});

/// True when the file is JSON, an object holding every one of `keys` (how projects and profiles are recognised).
[[nodiscard]] bool is_json_with_keys(const std::filesystem::path& path, const std::vector<std::string>& keys);

}  // namespace librecam
