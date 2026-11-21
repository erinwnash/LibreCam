#pragma once

#include <cstddef>
#include <filesystem>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <utility>
#include <string>
#include <vector>

#include "librecam/result.hpp"

namespace librecam {

/// One decoded frame: float RGBA, row-major from the top-left pixel, values as stored in the file
/// (no colour conversion), colour premultiplied by alpha. A file without alpha gets alpha 1; a
/// single-channel file fills R, G and B alike.
struct ImageFrame {
  int width = 0;
  int height = 0;
  std::vector<float> rgba;  ///< 4 floats per pixel.

  /// Every attribute the file carries, by the reader's name for it; numbers stay numbers.
  nlohmann::json metadata = nlohmann::json::object();
  /// Picked out of the metadata when the file has them.
  std::optional<std::string> timecode;  ///< "HH:MM:SS:FF".
  std::optional<double> focal_length_mm;
  std::optional<double> aperture_f_number;
  std::optional<double> focus_distance_m;

  /// The four values of a pixel.
  [[nodiscard]] const float* pixel(int x, int y) const {
    return rgba.data() + 4 * (static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                              static_cast<std::size_t>(x));
  }
};

struct ImageSourceOptions {
  std::size_t cache_frames = 16;  ///< Decoded frames kept; 0 keeps none.
  /// Keep only the frames numbered first..last (inclusive) of the run: a slate or a handle left
  /// out at the door. A range past the ends keeps what exists; one that keeps nothing, or runs
  /// backwards, is an error from `open_image_source`.
  std::optional<std::pair<int, int>> frame_range;
};

struct ImageCacheStats {
  std::size_t hits = 0;
  std::size_t misses = 0;  ///< Frames decoded.
  std::size_t evictions = 0;
  std::size_t held = 0;  ///< Frames in the cache now.
};

/// A numbered run of image files read by frame number. Any thread may ask for any frame at any
/// time; decoded frames are kept in a least-recently-used cache.
class ImageSource {
 public:
  /// `files` maps frame number to file; it must not be empty.
  ImageSource(std::map<int, std::filesystem::path> files, const ImageSourceOptions& options);
  /// The files of an open sequence are inputs: while it exists, nothing is ever written to them (output_guard.hpp).
  ~ImageSource();
  ImageSource(const ImageSource&) = delete;
  ImageSource& operator=(const ImageSource&) = delete;

  [[nodiscard]] int first_frame() const;
  [[nodiscard]] int last_frame() const;
  /// Files present (frame numbers may have gaps: see `has_frame`).
  [[nodiscard]] int frame_count() const;
  [[nodiscard]] bool has_frame(int frame) const;
  /// The file of a frame, or an empty path when the sequence has no such frame.
  [[nodiscard]] std::filesystem::path path_of(int frame) const;

  /// The decoded frame. Shared with the cache, so it stays valid after eviction.
  [[nodiscard]] Result<std::shared_ptr<const ImageFrame>> frame(int frame) const;

  [[nodiscard]] ImageCacheStats stats() const;

 private:
  using Entry = std::pair<int, std::shared_ptr<const ImageFrame>>;

  std::map<int, std::filesystem::path> files_;
  std::string guard_owner_;  ///< Name under which the files are registered as inputs.
  std::size_t capacity_;
  mutable std::mutex mutex_;
  mutable std::list<Entry> recent_;  ///< Most recently used first.
  mutable std::map<int, std::list<Entry>::iterator> index_;
  mutable ImageCacheStats stats_;
};

/// Decode one image file (EXR, DPX, TIFF, JPEG, PNG and whatever else the image library reads).
[[nodiscard]] Result<ImageFrame> read_image_file(const std::filesystem::path& path);

/// Open a sequence from any of:
///   a directory        every image file in it, which must form one numbered run;
///   a pattern          `shot.%04d.exr`, `shot.%d.exr` or `shot.####.exr`;
///   one file of a run  `shot.0101.exr` opens all of `shot.NNNN.exr` beside it;
///   a lone image       a single frame, numbered 0.
/// Movie containers are recognised and refused: no movie decoder is built in yet.
[[nodiscard]] Result<std::unique_ptr<ImageSource>> open_image_source(
    const std::filesystem::path& spec, const ImageSourceOptions& options = {});

/// Writes a frame as float RGBA to `path`; the format follows the extension (".exr" keeps the
/// floats whole, values over 1 included). Creates the folder if it is missing.
[[nodiscard]] Status write_image(const std::filesystem::path& path, const ImageFrame& frame);

}  // namespace librecam
