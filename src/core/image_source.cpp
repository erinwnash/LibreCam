#include "librecam/image_source.hpp"

#include <OpenImageIO/imageio.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <string_view>
#include <system_error>
#include <utility>

namespace librecam {

namespace {

namespace fs = std::filesystem;

Error fail(const std::string& message) {
  return Error{message};
}

// UTF-8 text of a path, which is what the image library takes on every platform.
std::string utf8(const fs::path& path) {
  const std::u8string text = path.u8string();
  return {text.begin(), text.end()};
}

std::string lower_extension(const fs::path& path) {
  std::string ext = utf8(path.extension());
  std::transform(ext.begin(), ext.end(), ext.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return ext;
}

bool has_extension(const fs::path& path, std::initializer_list<std::string_view> extensions) {
  const std::string ext = lower_extension(path);
  return std::any_of(extensions.begin(), extensions.end(),
                     [&](std::string_view e) { return ext == e; });
}

bool is_image(const fs::path& path) {
  return has_extension(path, {".exr", ".dpx", ".tif", ".tiff", ".jpg", ".jpeg", ".png", ".cin",
                              ".tga", ".bmp", ".hdr", ".sgi", ".jp2", ".j2c"});
}

bool is_movie(const fs::path& path) {
  return has_extension(path,
                       {".mov", ".mp4", ".m4v", ".mkv", ".avi", ".mxf", ".webm", ".mpg", ".mts"});
}

// Larger frame numbers are not frames of a shot: callers size tables by the last frame number, so a
// stray file named f.999999999.png must not ask for gigabytes.
constexpr int kMaxFrameNumber = 1000000;

// A file name as text before a frame number, the number, and text after it.
struct NumberedName {
  std::string prefix;
  std::string suffix;
  int frame = 0;
  std::size_t digits = 0;
};

// Split at the last run of digits in the stem.
bool split_numbered(const std::string& name, NumberedName& out) {
  const std::size_t dot = name.rfind('.');
  const std::size_t stem_end = dot == std::string::npos ? name.size() : dot;
  std::size_t end = stem_end;
  while (end > 0 && std::isdigit(static_cast<unsigned char>(name[end - 1])) == 0) {
    --end;
  }
  std::size_t begin = end;
  while (begin > 0 && std::isdigit(static_cast<unsigned char>(name[begin - 1])) != 0) {
    --begin;
  }
  if (begin == end || end - begin > 9) {
    return false;
  }
  out.prefix = name.substr(0, begin);
  out.suffix = name.substr(end);
  out.digits = end - begin;
  return std::from_chars(name.data() + begin, name.data() + end, out.frame).ec == std::errc() &&
         out.frame <= kMaxFrameNumber;
}

// Turn `%04d`, `%d` or a run of `#` into prefix and suffix. False when the name has none.
bool split_pattern(const std::string& name, std::string& prefix, std::string& suffix) {
  const std::size_t hash = name.find('#');
  if (hash != std::string::npos) {
    const std::size_t end = name.find_first_not_of('#', hash);
    prefix = name.substr(0, hash);
    suffix = end == std::string::npos ? std::string() : name.substr(end);
    return true;
  }
  const std::size_t percent = name.find('%');
  if (percent == std::string::npos) {
    return false;
  }
  std::size_t end = percent + 1;
  while (end < name.size() && std::isdigit(static_cast<unsigned char>(name[end])) != 0) {
    ++end;
  }
  if (end >= name.size() || name[end] != 'd') {
    return false;
  }
  prefix = name.substr(0, percent);
  suffix = name.substr(end + 1);
  return true;
}

// Every file in `directory` named prefix + digits + suffix, by frame number.
std::map<int, fs::path> collect(const fs::path& directory, const std::string& prefix,
                                const std::string& suffix) {
  std::map<int, fs::path> files;
  std::error_code ec;
  for (fs::directory_iterator it(directory, ec), end; !ec && it != end; it.increment(ec)) {
    if (!it->is_regular_file(ec)) {
      continue;
    }
    NumberedName name;
    const std::string text = utf8(it->path().filename());
    if (text.size() > prefix.size() + suffix.size() && text.starts_with(prefix) &&
        text.ends_with(suffix)) {
      const std::string_view number(text.data() + prefix.size(),
                                    text.size() - prefix.size() - suffix.size());
      const bool digits = std::all_of(number.begin(), number.end(),
                                      [](unsigned char c) { return std::isdigit(c) != 0; });
      if (digits && number.size() <= 9 &&
          std::from_chars(number.data(), number.data() + number.size(), name.frame).ec ==
              std::errc() &&
          name.frame <= kMaxFrameNumber) {
        files.emplace(name.frame, it->path());
      }
    }
  }
  return files;
}

void set_number(const OIIO::ImageSpec& spec, std::string_view name, std::optional<double>& out) {
  const OIIO::ParamValue* value = spec.find_attribute(name);
  if (value != nullptr && value->type().basetype != OIIO::TypeDesc::STRING) {
    const float number = value->get_float(-1.0F);
    if (number > 0.0F) {
      out = number;
    }
  }
}

void read_metadata(const OIIO::ImageSpec& spec, ImageFrame& frame) {
  for (const OIIO::ParamValue& value : spec.extra_attribs) {
    const std::string name(value.name().string());
    const OIIO::TypeDesc type = value.type();
    const bool scalar = type.aggregate == OIIO::TypeDesc::SCALAR && type.arraylen == 0;
    if (scalar &&
        (type.basetype == OIIO::TypeDesc::FLOAT || type.basetype == OIIO::TypeDesc::DOUBLE ||
         type.basetype == OIIO::TypeDesc::HALF)) {
      frame.metadata[name] = static_cast<double>(value.get_float());
    } else if (scalar && type.basetype != OIIO::TypeDesc::STRING &&
               type.basetype != OIIO::TypeDesc::PTR) {
      frame.metadata[name] = value.get_int();
    } else {
      frame.metadata[name] = value.get_string();
    }
  }
  for (const char* name : {"smpte:TimeCode", "dpx:TimeCode", "timeCode"}) {
    const OIIO::ParamValue* value = spec.find_attribute(name);
    if (value != nullptr && !frame.timecode) {
      const std::string text = value->get_string();
      if (!text.empty()) {
        frame.timecode = text;
      }
    }
  }
  for (const char* name : {"Exif:FocalLength", "focalLength", "FocalLength"}) {
    if (!frame.focal_length_mm) {
      set_number(spec, name, frame.focal_length_mm);
    }
  }
  for (const char* name : {"FNumber", "Exif:FNumber", "aperture"}) {
    if (!frame.aperture_f_number) {
      set_number(spec, name, frame.aperture_f_number);
    }
  }
  for (const char* name : {"Exif:SubjectDistance", "focus"}) {
    if (!frame.focus_distance_m) {
      set_number(spec, name, frame.focus_distance_m);
    }
  }
}

}  // namespace

Result<ImageFrame> read_image_file(const fs::path& path) {
  const std::string name = utf8(path);
  const std::unique_ptr<OIIO::ImageInput> input = OIIO::ImageInput::open(name);
  if (!input) {
    return fail("cannot read image " + name + ": " + OIIO::geterror());
  }
  const OIIO::ImageSpec& spec = input->spec();
  if (spec.width <= 0 || spec.height <= 0 || spec.nchannels <= 0) {
    return fail("image " + name + " has no pixels");
  }
  const auto channels = static_cast<std::size_t>(spec.nchannels);
  const std::size_t count =
      static_cast<std::size_t>(spec.width) * static_cast<std::size_t>(spec.height);
  std::vector<float> raw(count * channels);
  if (!input->read_image(0, 0, 0, spec.nchannels, OIIO::TypeDesc::FLOAT, raw.data())) {
    return fail("cannot decode image " + name + ": " + input->geterror());
  }

  ImageFrame frame;
  frame.width = spec.width;
  frame.height = spec.height;
  frame.rgba.resize(count * 4);
  // Which stored channel feeds each of R, G, B, A; none for alpha means opaque.
  const bool colour = channels >= 3;
  const std::size_t alpha = spec.alpha_channel >= 0 && spec.alpha_channel < spec.nchannels
                                ? static_cast<std::size_t>(spec.alpha_channel)
                                : (channels == 2 || channels == 4 ? channels - 1 : channels);
  const std::array<std::size_t, 3> rgb = {0, colour ? std::size_t{1} : std::size_t{0},
                                          colour ? std::size_t{2} : std::size_t{0}};
  for (std::size_t i = 0; i < count; ++i) {
    const float* in = raw.data() + i * channels;
    float* out = frame.rgba.data() + i * 4;
    out[0] = in[rgb[0]];
    out[1] = in[rgb[1]];
    out[2] = in[rgb[2]];
    out[3] = alpha < channels ? in[alpha] : 1.0F;
  }
  read_metadata(spec, frame);
  input->close();
  return frame;
}

ImageSource::ImageSource(std::map<int, fs::path> files, const ImageSourceOptions& options)
    : files_(std::move(files)), capacity_(options.cache_frames) {}

int ImageSource::first_frame() const {
  return files_.empty() ? 0 : files_.begin()->first;
}

int ImageSource::last_frame() const {
  return files_.empty() ? -1 : files_.rbegin()->first;
}

int ImageSource::frame_count() const {
  return static_cast<int>(files_.size());
}

bool ImageSource::has_frame(int frame) const {
  return files_.contains(frame);
}

fs::path ImageSource::path_of(int frame) const {
  const auto found = files_.find(frame);
  return found == files_.end() ? fs::path() : found->second;
}

Result<std::shared_ptr<const ImageFrame>> ImageSource::frame(int frame) const {
  const auto file = files_.find(frame);
  if (file == files_.end()) {
    return fail("the sequence has no frame " + std::to_string(frame));
  }
  {
    const std::scoped_lock lock(mutex_);
    const auto found = index_.find(frame);
    if (found != index_.end()) {
      recent_.splice(recent_.begin(), recent_, found->second);
      ++stats_.hits;
      return found->second->second;
    }
  }
  // Decode outside the lock so other frames stay available meanwhile. Two threads asking for
  // the same new frame both decode it; the second result is dropped below.
  Result<ImageFrame> decoded = read_image_file(file->second);
  if (!decoded.ok()) {
    return fail(decoded.error().message);
  }
  std::shared_ptr<const ImageFrame> shared =
      std::make_shared<const ImageFrame>(std::move(decoded.value()));
  const std::scoped_lock lock(mutex_);
  ++stats_.misses;
  const auto found = index_.find(frame);
  if (found != index_.end()) {
    return found->second->second;
  }
  if (capacity_ == 0) {
    return shared;
  }
  recent_.emplace_front(frame, shared);
  index_[frame] = recent_.begin();
  while (recent_.size() > capacity_) {
    index_.erase(recent_.back().first);
    recent_.pop_back();
    ++stats_.evictions;
  }
  stats_.held = recent_.size();
  return shared;
}

ImageCacheStats ImageSource::stats() const {
  const std::scoped_lock lock(mutex_);
  ImageCacheStats out = stats_;
  out.held = recent_.size();
  return out;
}

namespace {

// The run found on disk, narrowed to the requested frame range.
Result<std::unique_ptr<ImageSource>> finish(std::map<int, fs::path> files,
                                            const ImageSourceOptions& options) {
  if (options.frame_range.has_value()) {
    const auto [first, last] = *options.frame_range;
    if (last < first) {
      return fail("the frame range " + std::to_string(first) + " to " + std::to_string(last) +
                  " runs backwards");
    }
    std::erase_if(files, [&](const auto& entry) { return entry.first < first || entry.first > last; });
    if (files.empty()) {
      return fail("no frames of the sequence fall in the range " + std::to_string(first) + " to " +
                  std::to_string(last));
    }
  }
  return std::make_unique<ImageSource>(std::move(files), options);
}

}  // namespace

Result<std::unique_ptr<ImageSource>> open_image_source(const fs::path& spec,
                                                       const ImageSourceOptions& options) {
  const std::string shown = utf8(spec);
  if (is_movie(spec)) {
    return fail("cannot open " + shown +
                ": movie files are not supported yet; convert it to an image sequence");
  }
  std::error_code ec;
  std::map<int, fs::path> files;
  if (fs::is_directory(spec, ec)) {
    // Every image in the directory must belong to one numbered run.
    std::string prefix;
    std::string suffix;
    bool have_run = false;
    for (fs::directory_iterator it(spec, ec), end; !ec && it != end; it.increment(ec)) {
      if (!it->is_regular_file(ec) || !is_image(it->path())) {
        continue;
      }
      NumberedName name;
      const std::string text = utf8(it->path().filename());
      if (!split_numbered(text, name)) {
        return fail("directory " + shown + " holds an image without a frame number: " + text);
      }
      if (have_run && (name.prefix != prefix || name.suffix != suffix)) {
        return fail("directory " + shown +
                    " holds more than one image sequence; name one of its files instead");
      }
      prefix = name.prefix;
      suffix = name.suffix;
      have_run = true;
      files.emplace(name.frame, it->path());
    }
    if (files.empty()) {
      return fail("directory " + shown + " holds no image files");
    }
    return finish(std::move(files), options);
  }

  const fs::path directory = spec.has_parent_path() ? spec.parent_path() : fs::path(".");
  const std::string name = utf8(spec.filename());
  std::string prefix;
  std::string suffix;
  if (split_pattern(name, prefix, suffix)) {
    files = collect(directory, prefix, suffix);
    if (files.empty()) {
      return fail("no files match the sequence pattern " + shown);
    }
    return finish(std::move(files), options);
  }
  if (!fs::is_regular_file(spec, ec)) {
    return fail("cannot open " + shown + ": no such file or directory");
  }
  NumberedName numbered;
  if (split_numbered(name, numbered)) {
    files = collect(directory, numbered.prefix, numbered.suffix);
  }
  if (files.empty()) {
    files.emplace(0, spec);
  }
  return finish(std::move(files), options);
}

Status write_image(const std::filesystem::path& path, const ImageFrame& frame) {
  if (frame.width <= 0 || frame.height <= 0 ||
      frame.rgba.size() != static_cast<std::size_t>(frame.width) * static_cast<std::size_t>(frame.height) * 4U) {
    return Error{"cannot write an empty or inconsistent image"};
  }
  std::error_code ec;
  if (path.has_parent_path()) {
    std::filesystem::create_directories(path.parent_path(), ec);
    if (ec) {
      return Error{"cannot create " + path.parent_path().string() + ": " + ec.message()};
    }
  }
  const std::string name = path.string();
  std::unique_ptr<OIIO::ImageOutput> out = OIIO::ImageOutput::create(name);
  if (!out) {
    return Error{"cannot write '" + name + "': " + OIIO::geterror()};
  }
  OIIO::ImageSpec spec(frame.width, frame.height, 4, OIIO::TypeDesc::FLOAT);
  spec.channelnames = {"R", "G", "B", "A"};
  spec.alpha_channel = 3;
  if (!out->open(name, spec)) {
    return Error{"cannot open '" + name + "': " + out->geterror()};
  }
  if (!out->write_image(OIIO::TypeDesc::FLOAT, frame.rgba.data())) {
    const std::string why = out->geterror();
    out->close();
    return Error{"writing '" + name + "' failed: " + why};
  }
  if (!out->close()) {
    return Error{"closing '" + name + "' failed: " + out->geterror()};
  }
  return ok_status();
}

}  // namespace librecam
