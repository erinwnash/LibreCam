#include "librecam/output_guard.hpp"

#include "librecam/parallel.hpp"

#include <OpenImageIO/filesystem.h>
#include <OpenImageIO/imageio.h>
#include <picosha2.h>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <random>
#include <set>
#include <sstream>
#include <system_error>
#include <utility>

#include "librecam/version.hpp"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace librecam {

namespace fs = std::filesystem;

namespace {

constexpr const char* kManifestName = ".librecam_manifest.json";
constexpr const char* kTagAttribute = "librecam:output";
constexpr int kMaxSide = 65536;

// ---- Inputs ----------------------------------------------------------------------------------------------------
// One registry for the whole process: the open sequences are registered here and every write consults it. A safety
// rule that has to hold wherever a file is written cannot depend on each caller having been handed the right object,
// so this is deliberately process-wide (and guarded by a mutex).

struct OwnerSet {
  std::set<std::string> keys;                           ///< Normalised path of every input file.
  std::map<std::string, std::vector<fs::path>> by_dir;  ///< Normalised folder -> the input files in it.
};

struct Registry {
  std::mutex mutex;
  std::map<std::string, OwnerSet> owners;
};

Registry& registry() {
  static Registry r;
  return r;
}

/// The same file always has the same key: absolute, "." and ".." resolved, links followed where they exist, one
/// kind of slash, and lower case on Windows.
std::string key_of(const fs::path& path) {
  std::error_code ec;
  fs::path c = fs::weakly_canonical(path, ec);
  if (ec) {
    c = fs::absolute(path, ec).lexically_normal();
    if (ec) {
      c = path.lexically_normal();
    }
  }
  std::string s = c.generic_string();
#ifdef _WIN32
  std::ranges::transform(s, s.begin(), [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
#endif
  while (s.size() > 1 && s.back() == '/') {
    s.pop_back();
  }
  return s;
}

/// A symbolic link, or on Windows a junction: the file it leads to may not be ours.
bool is_link_like(const fs::file_status& st) {
#ifdef _WIN32
  if (st.type() == fs::file_type::junction) {
    return true;
  }
#endif
  return fs::is_symlink(st);
}

std::string lower(std::string s) {
  std::ranges::transform(s, s.begin(), [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
  return s;
}

std::string extension_of(const fs::path& path) {
  return lower(path.extension().string());
}

std::string random_hex() {
  std::random_device rd;
  const std::uint64_t v = (static_cast<std::uint64_t>(rd()) << 32U) ^ static_cast<std::uint64_t>(rd());
  std::ostringstream s;
  s << std::hex << v;
  return s.str();
}

// ---- Committing a file -----------------------------------------------------------------------------------------

/// Moves `tmp` to `final`. With `replace` false the move fails if `final` exists (it appeared since the check).
Status commit_file(const fs::path& tmp, const fs::path& final_path, bool replace) {
#ifdef _WIN32
  const DWORD flags = replace ? (MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH) : MOVEFILE_WRITE_THROUGH;
  if (MoveFileExW(tmp.c_str(), final_path.c_str(), flags) == 0) {
    const DWORD e = GetLastError();
    if (!replace && (e == ERROR_ALREADY_EXISTS || e == ERROR_FILE_EXISTS)) {
      return Error{"refusing to write '" + final_path.string() + "': a file appeared there while it was being written"};
    }
    return Error{"cannot finish writing '" + final_path.string() + "' (error " + std::to_string(e) + ")"};
  }
  return ok_status();
#else
  std::error_code ec;
  if (replace) {
    fs::rename(tmp, final_path, ec);
    if (ec) {
      return Error{"cannot finish writing '" + final_path.string() + "': " + ec.message()};
    }
    return ok_status();
  }
  // link() fails if the target exists, which a rename would not.
  if (::link(tmp.c_str(), final_path.c_str()) != 0) {
    const bool exists = errno == EEXIST;
    return Error{exists ? "refusing to write '" + final_path.string() + "': a file appeared there while it was being written"
                        : "cannot finish writing '" + final_path.string() + "'"};
  }
  ::unlink(tmp.c_str());
  return ok_status();
#endif
}

void discard(const fs::path& tmp) {
  std::error_code ec;
  fs::remove(tmp, ec);
}

Status make_parent(const fs::path& path) {
  if (!path.has_parent_path()) {
    return ok_status();
  }
  std::error_code ec;
  fs::create_directories(path.parent_path(), ec);
  if (ec) {
    return Error{"cannot create '" + path.parent_path().string() + "': " + ec.message()};
  }
  return ok_status();
}

// ---- Image tags ------------------------------------------------------------------------------------------------

struct StoredType {
  const char* name;
  OIIO::TypeDesc type;
  std::size_t bytes;
};

const StoredType* stored_type(const std::string& name) {
  static const StoredType kTypes[] = {{"float", OIIO::TypeDesc::FLOAT, 4},
                                      {"half", OIIO::TypeDesc::HALF, 2},
                                      {"uint16", OIIO::TypeDesc::UINT16, 2},
                                      {"uint8", OIIO::TypeDesc::UINT8, 1}};
  for (const StoredType& t : kTypes) {
    if (name == t.name) {
      return &t;
    }
  }
  return nullptr;
}

std::string hash_pixels(int width, int height, const void* bytes, std::size_t size) {
  picosha2::hash256_one_by_one hasher;
  const std::string head = std::to_string(width) + "x" + std::to_string(height) + "x4;";
  hasher.process(head.begin(), head.end());
  const auto* p = static_cast<const unsigned char*>(bytes);
  hasher.process(p, p + size);
  hasher.finish();
  return picosha2::get_hash_hex_string(hasher);
}

/// The pixels fingerprinted in blocks on every core: SHA-256 of the size header and of the SHA-256 of each block, in
/// order. As strong as the single hash for telling a changed file (any changed byte changes its block's hash), about
/// as many times faster as there are cores. Tags written since 0.0.3-r2 carry it as "sha256b32"; older tags keep
/// "sha256" and are checked the old way.
constexpr std::size_t kHashBlocks = 32;
std::string hash_pixels_blocks(int width, int height, const void* bytes, std::size_t size) {
  const auto* p = static_cast<const unsigned char*>(bytes);
  const std::size_t block = (size + kHashBlocks - 1) / kHashBlocks;
  std::vector<std::string> parts(kHashBlocks);
  parallel_for(kHashBlocks, [&](std::size_t i) {
    const std::size_t from = std::min(size, i * block);
    const std::size_t to = std::min(size, from + block);
    parts[i] = picosha2::hash256_hex_string(p + from, p + to);
  });
  picosha2::hash256_one_by_one hasher;
  const std::string head = std::to_string(width) + "x" + std::to_string(height) + "x4;b" + std::to_string(kHashBlocks) + ";";
  hasher.process(head.begin(), head.end());
  for (const std::string& part : parts) {
    hasher.process(part.begin(), part.end());
  }
  hasher.finish();
  return picosha2::get_hash_hex_string(hasher);
}

/// Value of "key=" in a tag, up to the next space.
std::string field(const std::string& tag, const std::string& key) {
  const std::size_t at = tag.find(key + "=");
  if (at == std::string::npos) {
    return {};
  }
  const std::size_t from = at + key.size() + 1;
  const std::size_t to = tag.find(' ', from);
  return tag.substr(from, to == std::string::npos ? std::string::npos : to - from);
}

// EXR compressions that do not give back exactly the values written (DWAA, DWAB, B44, PXR24; "dwaa:45" too).
bool is_lossy_exr_compression(const std::string& compression) {
  std::string name = compression.substr(0, compression.find(':'));
  std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return name == "dwaa" || name == "dwab" || name == "b44" || name == "b44a" || name == "pxr24";
}

bool is_lossy(const std::string& ext) {
  return ext == ".jpg" || ext == ".jpeg" || ext == ".jpe" || ext == ".jfif" || ext == ".webp" || ext == ".gif";
}

}  // namespace

// ---- Inputs ----------------------------------------------------------------------------------------------------

void protect_inputs(const std::string& owner, const std::vector<fs::path>& files) {
  OwnerSet set;
  for (const fs::path& f : files) {
    set.keys.insert(key_of(f));
    set.by_dir[key_of(f.parent_path().empty() ? fs::path(".") : f.parent_path())].push_back(f);
  }
  Registry& r = registry();
  const std::lock_guard<std::mutex> lock(r.mutex);
  r.owners[owner] = std::move(set);
}

void release_inputs(const std::string& owner) {
  Registry& r = registry();
  const std::lock_guard<std::mutex> lock(r.mutex);
  r.owners.erase(owner);
}

bool is_protected_input(const fs::path& path) {
  if (path.empty()) {
    return false;
  }
  const std::string key = key_of(path);
  const std::string dir = key_of(path.parent_path().empty() ? fs::path(".") : path.parent_path());
  Registry& r = registry();
  const std::lock_guard<std::mutex> lock(r.mutex);
  if (r.owners.empty()) {
    return false;
  }
  std::error_code ec;
  const bool exists = fs::exists(path, ec);
  for (const auto& [owner, set] : r.owners) {
    if (set.keys.contains(key)) {
      return true;
    }
    if (!exists) {
      continue;
    }
    // The same file under another name: in the same folder, or (a hard link) anywhere.
    if (const auto it = set.by_dir.find(dir); it != set.by_dir.end()) {
      for (const fs::path& f : it->second) {
        if (fs::equivalent(f, path, ec)) {
          return true;
        }
      }
    }
  }
  if (exists && fs::is_regular_file(path, ec) && fs::hard_link_count(path, ec) > 1) {
    for (const auto& [owner, set] : r.owners) {
      for (const auto& [d, files] : set.by_dir) {
        for (const fs::path& f : files) {
          if (fs::equivalent(f, path, ec)) {
            return true;
          }
        }
      }
    }
  }
  return false;
}

bool directory_holds_inputs(const fs::path& directory) {
  const std::string key = key_of(directory.empty() ? fs::path(".") : directory);
  Registry& r = registry();
  const std::lock_guard<std::mutex> lock(r.mutex);
  return std::ranges::any_of(r.owners, [&](const auto& entry) { return entry.second.by_dir.contains(key); });
}

// ---- What may be written where ---------------------------------------------------------------------------------

Status check_output_path(const fs::path& path, OutputKind kind,
                         const std::function<bool(const fs::path&)>& recognise) {
  if (path.empty() || path.filename().empty()) {
    return Error{"there is no file to write"};
  }
  if (is_protected_input(path)) {
    return Error{"refusing to write '" + path.string() + "': it is an input of the open sequence"};
  }
  if (kind == OutputKind::kImage) {
    const fs::path parent = path.parent_path().empty() ? fs::path(".") : path.parent_path();
    if (directory_holds_inputs(parent)) {
      return Error{"refusing to write the image '" + path.string() +
                   "': that folder holds the open sequence. Outputs go to a folder of their own"};
    }
  }
  std::error_code ec;
  const fs::file_status st = fs::symlink_status(path, ec);
  if (is_link_like(st)) {
    return Error{"refusing to write '" + path.string() + "': it is a link, and the file it points to may not be ours"};
  }
  if (!fs::exists(st)) {
    return ok_status();
  }
  if (fs::is_directory(st)) {
    return Error{"refusing to write '" + path.string() + "': it is a folder"};
  }
  switch (kind) {
    case OutputKind::kAppOwned:
      return ok_status();
    case OutputKind::kImage: {
      std::string why;
      if (!is_librecam_image(path, &why)) {
        return Error{"refusing to overwrite '" + path.string() + "': it was not made by LibreCam (" + why + ")"};
      }
      return ok_status();
    }
    case OutputKind::kProject:
    case OutputKind::kProfile:
    case OutputKind::kExport:
      if (!recognise || !recognise(path)) {
        return Error{"refusing to overwrite '" + path.string() + "': it is not a file LibreCam made"};
      }
      return ok_status();
  }
  return Error{"refusing to write '" + path.string() + "'"};
}

// ---- Images ----------------------------------------------------------------------------------------------------

bool is_librecam_image(const fs::path& path, std::string* why) {
  const auto no = [&](const std::string& reason) {
    if (why != nullptr) {
      *why = reason;
    }
    return false;
  };
  if (is_lossy(extension_of(path))) {
    return no("a lossy format cannot be checked for changes");
  }
  // Read the stored values as they are: no conversion of alpha on the way in (the writer did none on the way out).
  OIIO::ImageSpec config;
  config.attribute("oiio:UnassociatedAlpha", 1);
  const std::unique_ptr<OIIO::ImageInput> in = OIIO::ImageInput::open(path.string(), &config);
  if (!in) {
    return no("it cannot be read as an image");
  }
  const OIIO::ImageSpec spec = in->spec();
  const std::string software = spec.get_string_attribute("Software");
  const std::string tag = spec.get_string_attribute(kTagAttribute);
  if (tag.empty() || tag.rfind("LibreCam/", 0) != 0 || software.find("LibreCam") == std::string::npos) {
    in->close();
    return no("it carries no LibreCam tag");
  }
  const StoredType* type = stored_type(field(tag, "type"));
  if (type == nullptr || spec.nchannels != 4 || spec.width <= 0 || spec.height <= 0) {
    in->close();
    return no("its tag is not one LibreCam writes");
  }
  const std::string size = field(tag, "size");
  if (size != std::to_string(spec.width) + "x" + std::to_string(spec.height)) {
    in->close();
    return no("its size is not the one it was written with");
  }
  std::vector<unsigned char> bytes(static_cast<std::size_t>(spec.width) * static_cast<std::size_t>(spec.height) * 4U *
                                   type->bytes);
  const bool read = in->read_image(0, 0, 0, 4, type->type, bytes.data());
  in->close();
  if (!read) {
    return no("its pixels cannot be read");
  }
  const std::string blocks = field(tag, "sha256b32");
  const std::string made = blocks.empty() ? hash_pixels(spec.width, spec.height, bytes.data(), bytes.size())
                                          : hash_pixels_blocks(spec.width, spec.height, bytes.data(), bytes.size());
  if (made != (blocks.empty() ? field(tag, "sha256") : blocks)) {
    return no("its pixels have changed since LibreCam wrote it");
  }
  return true;
}

Status write_tagged_pixels(const fs::path& path, int width, int height, const std::vector<float>& rgba,
                           const ImageWriteOptions& options) {
  if (width <= 0 || height <= 0 || width > kMaxSide || height > kMaxSide ||
      rgba.size() != static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4U) {
    return Error{"cannot write an empty or inconsistent image"};
  }
  const std::string ext = extension_of(path);
  if (ext.empty()) {
    return Error{"cannot write '" + path.string() + "': the name has no file extension to say which format"};
  }
  if (const Status allowed = check_output_path(path, OutputKind::kImage); !allowed.ok()) {
    return allowed;
  }
  if (const Status parent = make_parent(path); !parent.ok()) {
    return parent;
  }

  // What is stored, and its hash. 16 bits for the lossless integer formats, float or half for EXR, 8 bits otherwise.
  const char* type_name = ext == ".exr" ? (options.float32 ? "float" : "half")
                          : (ext == ".png" || ext == ".tif" || ext == ".tiff" || ext == ".dpx") ? "uint16"
                                                                                                 : "uint8";
  const StoredType* type = stored_type(type_name);
  const std::size_t count = rgba.size();
  std::vector<unsigned char> converted;
  const void* stored = rgba.data();
  std::size_t stored_size = count * sizeof(float);
  if (type->type != OIIO::TypeDesc::FLOAT) {
    converted.resize(count * type->bytes);
    if (!OIIO::convert_pixel_values(OIIO::TypeDesc::FLOAT, rgba.data(), type->type, converted.data(),
                                    static_cast<int>(count))) {
      return Error{"cannot convert the pixels of '" + path.string() + "'"};
    }
    stored = converted.data();
    stored_size = converted.size();
  }
  // The fingerprint of what the file will hold: these pixels for a lossless format, for a lossy one the pixels its
  // encoder gives back (below).
  const bool lossy = ext == ".exr" && is_lossy_exr_compression(options.compression);
  std::string hash = lossy ? std::string() : hash_pixels_blocks(width, height, stored, stored_size);
  const std::string version_text(version());
  const fs::path directory = path.parent_path().empty() ? fs::path(".") : path.parent_path();
  // A lossy EXR compression gives back other values than were written, so the hash is of what the file will hold:
  // the same pixels are encoded once into a probe (the encoder is deterministic: the same input and settings give
  // the same file data whatever the header says), read back, and hashed. The real file is then checked below as
  // any other, so a lossy file is held to the same "unchanged since LibreCam wrote it" rule.
  if (lossy) {
    // The probe is encoded and read back in memory: nothing goes to disk but the real file.
    const std::string probe = "probe" + ext;
    OIIO::Filesystem::IOVecOutput encoded;
    const std::unique_ptr<OIIO::ImageOutput> trial = OIIO::ImageOutput::create(probe, &encoded);
    if (!trial) {
      return Error{"cannot write '" + path.string() + "': " + OIIO::geterror()};
    }
    OIIO::ImageSpec probe_spec(width, height, 4, type->type);
    probe_spec.channelnames = {"R", "G", "B", "A"};
    probe_spec.alpha_channel = 3;
    probe_spec.attribute("compression", options.compression);
    const bool wrote = trial->open(probe, probe_spec) && trial->write_image(type->type, stored);
    const std::string trial_error = trial->geterror();
    trial->close();
    if (!wrote) {
      return Error{"writing '" + path.string() + "' failed: " + trial_error};
    }
    OIIO::ImageSpec config;
    config.attribute("oiio:UnassociatedAlpha", 1);
    std::vector<unsigned char> decoded(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4U *
                                       type->bytes);
    bool read = false;
    OIIO::Filesystem::IOMemReader back(encoded.buffer().data(), encoded.buffer().size());
    void* proxy = &back;  // some readers take the proxy only through the configuration
    config.attribute("oiio:ioproxy", OIIO::TypeDesc::PTR, &proxy);
    if (const std::unique_ptr<OIIO::ImageInput> in = OIIO::ImageInput::open(probe, &config, &back)) {
      read = in->read_image(0, 0, 0, 4, type->type, decoded.data());
      in->close();
    }
    if (!read) {
      return Error{"writing '" + path.string() + "' failed: the compressed pixels could not be read back"};
    }
    hash = hash_pixels_blocks(width, height, decoded.data(), decoded.size());
  }
  const std::string tag = "LibreCam/" + version_text + " type=" + type->name + " size=" + std::to_string(width) + "x" +
                          std::to_string(height) + " sha256b32=" + hash;

  const fs::path temp = directory / (".librecam-" + random_hex() + ext);
  const std::unique_ptr<OIIO::ImageOutput> out = OIIO::ImageOutput::create(temp.string());
  if (!out) {
    return Error{"cannot write '" + path.string() + "': " + OIIO::geterror()};
  }
  OIIO::ImageSpec spec(width, height, 4, type->type);
  spec.channelnames = {"R", "G", "B", "A"};
  spec.alpha_channel = 3;
  if (ext == ".exr") {
    spec.attribute("compression", options.compression);
  } else {
    // The integer formats store what is handed to them: no conversion of alpha, so the pixels read back are the
    // pixels that were hashed.
    spec.attribute("oiio:UnassociatedAlpha", 1);
  }
  spec.attribute("Software", "LibreCam " + version_text);
  spec.attribute(kTagAttribute, tag);
  for (const auto& [name, value] : options.attributes) {
    spec.attribute(name, value);
  }
  if (!out->open(temp.string(), spec)) {
    const std::string why = out->geterror();
    discard(temp);
    return Error{"cannot open '" + path.string() + "': " + why};
  }
  if (!out->write_image(type->type, stored)) {
    const std::string why = out->geterror();
    out->close();
    discard(temp);
    return Error{"writing '" + path.string() + "' failed: " + why};
  }
  if (!out->close()) {
    const std::string why = out->geterror();
    discard(temp);
    return Error{"closing '" + path.string() + "' failed: " + why};
  }
  // The tag must have survived the format (EXR and PNG keep it; others may not, and are then never replaced). The
  // header says so; the pixels it vouches for are checked in full whenever the file is to be replaced.
  if (ext == ".exr" || ext == ".png") {
    std::string kept;
    if (const std::unique_ptr<OIIO::ImageInput> in = OIIO::ImageInput::open(temp.string())) {
      kept = in->spec().get_string_attribute(kTagAttribute);
      in->close();
    }
    if (kept != tag) {
      discard(temp);
      return Error{"the tag of '" + path.string() + "' did not survive writing: nothing was kept"};
    }
  }
  // The check again, right before the file goes in: it may have changed while the picture was being written.
  std::error_code ec;
  const bool replacing = fs::exists(fs::symlink_status(path, ec));
  if (const Status again = check_output_path(path, OutputKind::kImage); !again.ok()) {
    discard(temp);
    return again;
  }
  const Status committed = commit_file(temp, path, replacing);
  if (!committed.ok()) {
    discard(temp);
  }
  return committed;
}

Status write_tagged_image(const fs::path& path, const ImageFrame& frame, const ImageWriteOptions& options) {
  return write_tagged_pixels(path, frame.width, frame.height, frame.rgba, options);
}

// ---- Other files -----------------------------------------------------------------------------------------------

std::string content_sha256(std::string_view bytes) {
  return picosha2::hash256_hex_string(bytes.begin(), bytes.end());
}

namespace {

Status write_temp(const fs::path& temp, std::string_view bytes) {
  std::ofstream out(temp, std::ios::binary | std::ios::trunc);
  if (!out) {
    return Error{"cannot write '" + temp.string() + "'"};
  }
  out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
  out.flush();
  if (!out) {
    return Error{"writing '" + temp.string() + "' failed"};
  }
  return ok_status();
}

std::string read_all(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}

bool plain_name(const std::string& name) {
  return !name.empty() && name != "." && name != ".." && name != kManifestName &&
         name.find_first_of("/\\:") == std::string::npos && name.find('\0') == std::string::npos;
}

bool manifest_is_ours(const nlohmann::json& m) {
  return m.is_object() && m.contains("generator") && m["generator"].is_string() &&
         m["generator"].get<std::string>().rfind("LibreCam", 0) == 0 && m.contains("files") && m["files"].is_object();
}

}  // namespace

Status write_file_guarded(const fs::path& path, std::string_view bytes, OutputKind kind,
                          const std::function<bool(const fs::path&)>& recognise) {
  if (const Status allowed = check_output_path(path, kind, recognise); !allowed.ok()) {
    return allowed;
  }
  if (const Status parent = make_parent(path); !parent.ok()) {
    return parent;
  }
  const fs::path directory = path.parent_path().empty() ? fs::path(".") : path.parent_path();
  const fs::path temp = directory / (".librecam-" + random_hex() + ".part");
  if (const Status written = write_temp(temp, bytes); !written.ok()) {
    discard(temp);
    return written;
  }
  std::error_code ec;
  const bool replacing = fs::exists(fs::symlink_status(path, ec));
  if (const Status again = check_output_path(path, kind, recognise); !again.ok()) {
    discard(temp);
    return again;
  }
  const Status committed = commit_file(temp, path, replacing);
  if (!committed.ok()) {
    discard(temp);
  }
  return committed;
}

namespace {

/// What a check of an export folder found: the manifest to update and which files replace earlier ones.
struct ManagedPlan {
  nlohmann::json manifest;
  bool manifest_exists = false;
  std::vector<bool> replacing;
};

/// Every rule of write_managed_files, checked without writing anything (a folder that does not exist yet passes).
Result<ManagedPlan> check_managed(const fs::path& directory, const std::vector<ManagedFile>& files) {
  std::set<std::string> seen;
  for (const ManagedFile& f : files) {
    if (!plain_name(f.name)) {
      return Error{"'" + f.name + "' is not a plain file name"};
    }
    if (!seen.insert(lower(f.name)).second) {
      return Error{"'" + f.name + "' is in the export twice"};
    }
  }
  std::error_code ec;
  const fs::file_status dir_status = fs::symlink_status(directory, ec);
  if (is_link_like(dir_status) || (fs::exists(dir_status) && !fs::is_directory(dir_status))) {
    return Error{"refusing to export into '" + directory.string() + "': it is a link or not a folder"};
  }

  // What this folder's manifest says LibreCam wrote here.
  const fs::path manifest_path = directory / kManifestName;
  nlohmann::json manifest = {{"generator", "LibreCam " + std::string(version())}, {"files", nlohmann::json::object()}};
  const bool manifest_exists = fs::exists(fs::symlink_status(manifest_path, ec));
  if (manifest_exists) {
    nlohmann::json parsed = nlohmann::json::parse(read_all(manifest_path), nullptr, false);
    if (!manifest_is_ours(parsed)) {
      return Error{"refusing to export into '" + directory.string() + "': '" + std::string(kManifestName) +
                   "' there is not one LibreCam wrote"};
    }
    manifest = std::move(parsed);
    manifest["generator"] = "LibreCam " + std::string(version());
  }
  if (const Status m = check_output_path(manifest_path, OutputKind::kAppOwned); !m.ok()) {
    return m.error();
  }

  // Every file is checked before any is written.
  std::vector<bool> replacing(files.size(), false);
  for (std::size_t i = 0; i < files.size(); ++i) {
    const fs::path target = directory / files[i].name;
    if (const Status allowed = check_output_path(target, OutputKind::kAppOwned); !allowed.ok()) {
      return allowed.error();
    }
    if (fs::exists(fs::symlink_status(target, ec))) {
      const auto listed = manifest["files"].find(files[i].name);
      if (listed == manifest["files"].end() || !listed->is_string()) {
        return Error{"refusing to overwrite '" + target.string() + "': LibreCam did not write it"};
      }
      if (content_sha256(read_all(target)) != listed->get<std::string>()) {
        return Error{"refusing to overwrite '" + target.string() + "': it has been changed since LibreCam wrote it"};
      }
      replacing[i] = true;
    }
  }
  return ManagedPlan{std::move(manifest), manifest_exists, std::move(replacing)};
}

/// Writes files a check_managed of the same folder passed.
Status write_checked(const fs::path& directory, const std::vector<ManagedFile>& files, ManagedPlan plan) {
  std::error_code ec;
  fs::create_directories(directory, ec);
  if (ec) {
    return Error{"cannot create '" + directory.string() + "': " + ec.message()};
  }
  nlohmann::json& manifest = plan.manifest;
  const bool manifest_exists = plan.manifest_exists;
  const std::vector<bool>& replacing = plan.replacing;
  const fs::path manifest_path = directory / kManifestName;

  // Write them all to temporary files, then put them in place.
  std::vector<fs::path> temps;
  for (const ManagedFile& f : files) {
    const fs::path temp = directory / (".librecam-" + random_hex() + ".part");
    if (const Status w = write_temp(temp, f.bytes); !w.ok()) {
      for (const fs::path& t : temps) {
        discard(t);
      }
      discard(temp);
      return w;
    }
    temps.push_back(temp);
  }
  for (std::size_t i = 0; i < files.size(); ++i) {
    const fs::path target = directory / files[i].name;
    const bool now_exists = fs::exists(fs::symlink_status(target, ec));
    if (now_exists != replacing[i]) {
      for (std::size_t j = i; j < temps.size(); ++j) {
        discard(temps[j]);
      }
      return Error{"refusing to write '" + target.string() + "': it changed while the export was being written"};
    }
    if (const Status c = commit_file(temps[i], target, replacing[i]); !c.ok()) {
      for (std::size_t j = i; j < temps.size(); ++j) {
        discard(temps[j]);
      }
      return c;
    }
    manifest["files"][files[i].name] = content_sha256(files[i].bytes);
  }
  const fs::path manifest_temp = directory / (".librecam-" + random_hex() + ".part");
  if (const Status w = write_temp(manifest_temp, manifest.dump(2) + "\n"); !w.ok()) {
    discard(manifest_temp);
    return w;
  }
  const Status committed = commit_file(manifest_temp, manifest_path, manifest_exists);
  if (!committed.ok()) {
    discard(manifest_temp);
  }
  return committed;
}

}  // namespace

Status write_managed_files(const fs::path& directory, const std::vector<ManagedFile>& files) {
  auto plan = check_managed(directory, files);
  if (!plan.ok()) {
    return Error{plan.error().message};
  }
  return write_checked(directory, files, std::move(plan.value()));
}

Status write_export_files(const fs::path& directory, const std::vector<ManagedFile>& files) {
  std::vector<ManagedFile> main;
  std::vector<ManagedFile> data;
  for (const ManagedFile& f : files) {
    (f.sidecar ? data : main).push_back(f);
  }
  const fs::path data_dir = directory / kDataFolder;
  // Both folders are checked before either is written: an export is written whole or not at all.
  auto main_plan = check_managed(directory, main);
  if (!main_plan.ok()) {
    return Error{main_plan.error().message};
  }
  auto data_plan = check_managed(data_dir, data);
  if (!data_plan.ok()) {
    return Error{data_plan.error().message};
  }
  if (!main.empty() || data.empty()) {
    if (const Status s = write_checked(directory, main, std::move(main_plan.value())); !s.ok()) {
      return s;
    }
  }
  if (!data.empty()) {
    return write_checked(data_dir, data, std::move(data_plan.value()));
  }
  return ok_status();
}

Status remove_own_file(const fs::path& path, OutputKind kind, const std::function<bool(const fs::path&)>& recognise) {
  if (is_protected_input(path)) {
    return Error{"refusing to remove '" + path.string() + "': it is an input of the open sequence"};
  }
  std::error_code ec;
  const fs::file_status st = fs::symlink_status(path, ec);
  if (!fs::exists(st)) {
    return ok_status();
  }
  if (is_link_like(st) || fs::is_directory(st)) {
    return Error{"refusing to remove '" + path.string() + "': it is a link or a folder"};
  }
  if (kind == OutputKind::kImage) {
    std::string why;
    if (!is_librecam_image(path, &why)) {
      return Error{"refusing to remove '" + path.string() + "': it was not made by LibreCam (" + why + ")"};
    }
  } else if (kind != OutputKind::kAppOwned && (!recognise || !recognise(path))) {
    return Error{"refusing to remove '" + path.string() + "': it is not a file LibreCam made"};
  }
  fs::remove(path, ec);
  if (ec) {
    return Error{"cannot remove '" + path.string() + "': " + ec.message()};
  }
  return ok_status();
}

bool is_json_with_keys(const fs::path& path, const std::vector<std::string>& keys) {
  std::error_code ec;
  if (!fs::is_regular_file(path, ec) || fs::file_size(path, ec) > (std::uintmax_t{256} << 20U)) {
    return false;
  }
  const nlohmann::json parsed = nlohmann::json::parse(read_all(path), nullptr, false);
  if (!parsed.is_object()) {
    return false;
  }
  return std::ranges::all_of(keys, [&](const std::string& k) { return parsed.contains(k); });
}

}  // namespace librecam
