#include "librecam/clip_metadata.hpp"

#include <OpenImageIO/imageio.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <map>
#include <memory>
#include <regex>
#include <vector>

namespace librecam {

namespace {

constexpr double kFullFrameDiagonalMm = 43.2666;  // 36 x 24 mm

std::uint32_t be32(const char* p) {
  const auto* u = reinterpret_cast<const unsigned char*>(p);
  return (std::uint32_t{u[0]} << 24) | (std::uint32_t{u[1]} << 16) | (std::uint32_t{u[2]} << 8) | std::uint32_t{u[3]};
}

std::uint64_t be64(const char* p) {
  return (std::uint64_t{be32(p)} << 32) | be32(p + 4);
}

struct Box {
  std::string_view type;
  std::string_view body;
};

// The boxes directly inside `bytes`, in order. Stops at the first one that does not fit.
std::vector<Box> boxes(std::string_view bytes) {
  std::vector<Box> out;
  std::size_t at = 0;
  while (at + 8 <= bytes.size()) {
    std::uint64_t size = be32(bytes.data() + at);
    std::size_t header = 8;
    if (size == 1) {
      if (at + 16 > bytes.size()) {
        break;
      }
      size = be64(bytes.data() + at + 8);
      header = 16;
    } else if (size == 0) {
      size = bytes.size() - at;
    }
    if (size < header || at + size > bytes.size()) {
      break;
    }
    out.push_back({bytes.substr(at + 4, 4), bytes.substr(at + header, static_cast<std::size_t>(size) - header)});
    at += static_cast<std::size_t>(size);
  }
  return out;
}

// A QuickTime 'meta' box holds its children directly; an ISO one starts with four bytes of version and flags.
std::string_view meta_children(std::string_view body) {
  if (body.size() >= 12 && be32(body.data()) == 0) {
    const std::uint32_t inner = be32(body.data() + 4);
    if (inner >= 8 && inner <= body.size() - 4) {
      return body.substr(4);
    }
  }
  return body;
}

// The keys and values of one QuickTime metadata box ('keys' names them, 'ilst' holds them by 1-based index).
void read_meta(std::string_view body, std::map<std::string, std::string>& text, std::map<std::string, double>& numbers) {
  std::vector<std::string> keys;
  std::string_view items;
  for (const Box& b : boxes(meta_children(body))) {
    if (b.type == "keys" && b.body.size() >= 8) {
      const std::uint32_t count = be32(b.body.data() + 4);
      std::size_t at = 8;
      for (std::uint32_t i = 0; i < count && at + 8 <= b.body.size(); ++i) {
        const std::uint32_t size = be32(b.body.data() + at);
        if (size < 8 || at + size > b.body.size()) {
          break;
        }
        keys.emplace_back(b.body.substr(at + 8, size - 8));
        at += size;
      }
    } else if (b.type == "ilst") {
      items = b.body;
    }
  }
  for (const Box& item : boxes(items)) {
    const std::uint32_t index = be32(item.type.data());
    if (index == 0 || index > keys.size()) {
      continue;
    }
    const std::string& key = keys[index - 1];
    for (const Box& data : boxes(item.body)) {
      if (data.type != "data" || data.body.size() < 8) {
        continue;
      }
      const std::uint32_t kind = be32(data.body.data()) & 0x00FFFFFFU;
      const std::string_view value = data.body.substr(8);
      if (kind == 1) {  // UTF-8
        text[key] = std::string(value);
      } else if ((kind == 21 || kind == 22) && !value.empty() && value.size() <= 8) {  // signed / unsigned integer
        std::int64_t v = (kind == 21 && (static_cast<unsigned char>(value[0]) & 0x80U) != 0) ? -1 : 0;
        for (const char c : value) {
          v = static_cast<std::int64_t>((static_cast<std::uint64_t>(v) << 8) | static_cast<unsigned char>(c));
        }
        numbers[key] = static_cast<double>(v);
      } else if (kind == 23 && value.size() == 4) {  // float32
        const std::uint32_t bits = be32(value.data());
        float f = 0.0F;
        std::memcpy(&f, &bits, 4);
        numbers[key] = f;
      } else if (kind == 24 && value.size() == 8) {  // float64
        const std::uint64_t bits = be64(value.data());
        double d = 0.0;
        std::memcpy(&d, &bits, 8);
        numbers[key] = d;
      }
    }
  }
}

void walk(std::string_view bytes, std::map<std::string, std::string>& text, std::map<std::string, double>& numbers) {
  for (const Box& b : boxes(bytes)) {
    if (b.type == "meta") {
      read_meta(b.body, text, numbers);
    } else if (b.type == "moov" || b.type == "trak" || b.type == "udta" || b.type == "mdia") {
      walk(b.body, text, numbers);
    }
  }
}

std::optional<double> parse_number(std::string_view text) {
  try {
    std::size_t used = 0;
    const double v = std::stod(std::string(text), &used);
    return used > 0 ? std::optional<double>(v) : std::nullopt;
  } catch (...) {
    return std::nullopt;
  }
}

std::string lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return s;
}

}  // namespace

std::optional<Filmback> ClipCameraMetadata::filmback(int width, int height) const {
  if (!has_focal_pair() || width <= 0 || height <= 0) {
    return std::nullopt;
  }
  const double aspect = static_cast<double>(width) / height;
  const double crop = *focal_length_35mm_equivalent / *focal_length_mm;
  const double diagonal = kFullFrameDiagonalMm / crop;
  const double h = diagonal / std::sqrt(1.0 + aspect * aspect);
  return Filmback::estimated(h * aspect, h, "focal length and 35 mm equivalent in the clip's " + read_from);
}

void parse_lens_model_text(std::string_view text, ClipCameraMetadata& out) {
  static const std::regex mm(R"(([0-9]+(?:\.[0-9]+)?)\s*mm)", std::regex::icase);
  static const std::regex fnum(R"(f\s*/\s*([0-9]+(?:\.[0-9]+)?))", std::regex::icase);
  const std::string s(text);
  std::smatch m;
  if (!out.focal_length_mm && std::regex_search(s, m, mm)) {
    out.focal_length_mm = parse_number(m[1].str());
  }
  if (!out.f_number && std::regex_search(s, m, fnum)) {
    out.f_number = parse_number(m[1].str());
  }
}

ClipCameraMetadata parse_quicktime_camera_metadata(std::string_view bytes) {
  std::map<std::string, std::string> text;
  std::map<std::string, double> numbers;
  walk(bytes, text, numbers);
  ClipCameraMetadata out;
  out.read_from = "QuickTime metadata";
  const auto get_text = [&](const char* key) -> std::optional<std::string> {
    const auto it = text.find(key);
    return it == text.end() ? std::nullopt : std::optional<std::string>(it->second);
  };
  out.make = get_text("com.apple.quicktime.make");
  out.model = get_text("com.apple.quicktime.model");
  out.lens_model = get_text("com.apple.quicktime.camera.lens_model");
  if (const auto it = numbers.find("com.apple.quicktime.camera.focal_length.35mm_equivalent"); it != numbers.end()) {
    out.focal_length_35mm_equivalent = it->second;
  } else if (const auto t = get_text("com.apple.quicktime.camera.focal_length.35mm_equivalent")) {
    out.focal_length_35mm_equivalent = parse_number(*t);
  }
  if (out.lens_model) {
    parse_lens_model_text(*out.lens_model, out);
  }
  return out;
}

Result<ClipCameraMetadata> read_clip_camera_metadata(const std::filesystem::path& path) {
  const std::string ext = lower(path.extension().string());
  if (ext == ".mov" || ext == ".mp4" || ext == ".m4v" || ext == ".qt") {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
      return Error{"cannot open '" + path.string() + "'"};
    }
    // Only the moov box is read: the media (mdat) can be gigabytes and is skipped.
    while (in) {
      char header[16];
      if (!in.read(header, 8)) {
        break;
      }
      std::uint64_t size = be32(header);
      std::uint64_t header_size = 8;
      if (size == 1) {
        if (!in.read(header + 8, 8)) {
          break;
        }
        size = be64(header + 8);
        header_size = 16;
      }
      if (size == 0 || size < header_size) {
        break;
      }
      if (std::string_view(header + 4, 4) == "moov") {
        constexpr std::uint64_t kMaxMoov = 256ULL << 20;
        if (size > kMaxMoov) {
          return Error{"the movie's index (moov) is too large to read"};
        }
        std::string moov(static_cast<std::size_t>(size), '\0');
        std::memcpy(moov.data(), header, static_cast<std::size_t>(header_size));
        if (!in.read(moov.data() + header_size, static_cast<std::streamsize>(size - header_size))) {
          return Error{"the movie '" + path.string() + "' is cut short"};
        }
        return parse_quicktime_camera_metadata(moov);
      }
      in.seekg(static_cast<std::streamoff>(size - header_size), std::ios::cur);
    }
    return Error{"no movie index (moov) found in '" + path.string() + "'"};
  }
  // An image: its EXIF, through the image reader, without decoding the pixels.
  const std::unique_ptr<OIIO::ImageInput> input = OIIO::ImageInput::open(path.string());
  if (!input) {
    return Error{"cannot read '" + path.string() + "': " + OIIO::geterror()};
  }
  const OIIO::ImageSpec& spec = input->spec();
  ClipCameraMetadata out;
  out.read_from = "EXIF";
  const auto text = [&](const char* name) -> std::optional<std::string> {
    const std::string v = spec.get_string_attribute(name);
    return v.empty() ? std::nullopt : std::optional<std::string>(v);
  };
  const auto number = [&](const char* name) -> std::optional<double> {
    const float v = spec.get_float_attribute(name, -1.0F);
    return v > 0.0F ? std::optional<double>(v) : std::nullopt;
  };
  out.make = text("Make");
  out.model = text("Model");
  out.lens_model = text("Exif:LensModel");
  out.focal_length_mm = number("Exif:FocalLength");
  out.focal_length_35mm_equivalent = number("Exif:FocalLengthIn35mmFilm");
  out.f_number = number("Exif:FNumber");
  input->close();
  if (out.lens_model) {
    parse_lens_model_text(*out.lens_model, out);
  }
  return out;
}

}  // namespace librecam
