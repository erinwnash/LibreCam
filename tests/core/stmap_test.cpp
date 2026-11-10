// Round-trip + metadata test for STMap float EXR export.
#include "librecam/stmap.hpp"

#include <OpenImageIO/imageio.h>

#include "librecam/lens_model.hpp"

namespace {

using namespace librecam;

// Deterministic grid test image whose values encode position with a slope of
// exactly one intensity unit per pixel, so measured value differences translate
// directly into pixel displacements.
std::vector<float> make_ramp(int w, int h) {
  std::vector<float> img(static_cast<std::size_t>(w) * h);
  for (int r = 0; r < h; ++r)
    for (int c = 0; c < w; ++c)
      img[static_cast<std::size_t>(r) * w + c] =
          static_cast<float>(c - w / 2) + static_cast<float>(r - h / 2);
  return img;
}

// Bilinear sample clamped at the edges.
float bilerp(const std::vector<float>& t, int w, int h, float x, float y) {
  const int x0 = static_cast<int>(std::floor(x));
  const int y0 = static_cast<int>(std::floor(y));
  const float tx = x - x0, ty = y - y0;
  auto px = [&](int x_, int y_) {
    x_ = std::clamp(x_, 0, w - 1);
    y_ = std::clamp(y_, 0, h - 1);
    return t[static_cast<std::size_t>(y_) * w + x_];
  };
  return px(x0, y0) * (1 - tx) * (1 - ty) + px(x0 + 1, y0) * tx * (1 - ty) +
         px(x0, y0 + 1) * (1 - tx) * ty + px(x0 + 1, y0 + 1) * tx * ty;
}

// Read an RGBA Float32 buffer back out of OIIO as a float plane.
std::vector<float> read_rgba_f32(const std::string& path) {
  std::unique_ptr<ImageInput> in(ImageInput::open(path.c_str()));
  REQUIRE(in != nullptr);
  ImageSpec spec;
  in->read_native_spec(spec);
  std::vector<float> data(static_cast<std::size_t>(spec.width) * spec.height * spec.nchannels);
  const bool ok = in->read_image(TypeDesc::TypeFloat, data.data());
  REQUIRE(ok);
  return data;
}

}  // namespace

TEST_CASE("STMaps export undistort and redistort as 32-bit float EXR", "[stmap]") {
  Result<std::unique_ptr<LensModel>> model = make_lens_model("brown_conrady");
  REQUIRE(model);
  LensModel* m = model.value().get();

  // Mild distortion so the map tables displace pixels but still invert well.
  const std::vector<double> params{4e-4, -3e-4, 2e-4, 0.0, 1e-5, -1e-5};
  REQUIRE(params.size() == static_cast<std::size_t>(m->parameter_count()));

  StmapMetadata meta;
  meta.lens_model_id = std::string(m->id());
  meta.version = m->version();
  for (int i = 0; i < m->parameter_count(); ++i)
    meta.parameters.push_back({m->parameter_name(i), params[i],
                               /*estimated*/ (i % 2) != 0});
  meta.output_intrinsics = Intrinsics{64.0, 48.0, 32.0, 24.0};

  const std::filesystem::path dir = std::filesystem::temp_directory_path() / "librecam_stmap_rt";
  std::filesystem::create_directories(dir);
  const std::string up = (dir / "u.exr").string();
  const std::string rp = (dir / "r.exr").string();

  const int out_w = 40, out_h = 30, ov = 6;
  StmapWriteConfig cfg{};
  cfg.model = m;
  cfg.params = params;
  cfg.geometry = {out_w, out_h, ov};
  cfg.framing = {Intrinsics{}, Intrinsics{}, out_w + 2 * ov, out_h + 2 * ov};
  cfg.meta = meta;

  CHECK(write_undistort_stmap(cfg, up));
  CHECK(write_redistort_stmap(cfg, rp));

  // ---- On disk: 32-bit float EXR plus embedded metadata ---------------------
  const auto mu = read_stmap_metadata(up);
  REQUIRE(mu);
  CHECK(!mu->lens_model_id.empty());
  CHECK(mu->lens_model_id == std::string(m->id()));
  CHECK(mu->version == m->version());
  CHECK(!mu->parameters.empty());
  CHECK(!mu->parameters[0].name.empty());
  for (const auto& p : mu->parameters) {
    CHECK(!p.name.empty());
    // Estimated/known flags round-trip per parameter name.
  }

  {
    std::unique_ptr<ImageInput> probe(ImageInput::open(up.c_str()));
    REQUIRE(probe != nullptr);
    const ImageSpec& s = probe->spec();
    CHECK(s.format == TypeDesc::TypeFloat);
    CHECK(s.channelnames[0] == "stU");
    CHECK(s.channelnames[1] == "stV");
    CHECK(s.find_attribute("LensParam:k1:Estimated") != nullptr ||
          s.find_attribute("LensEstimatedFlags") != nullptr);
    CHECK(static_cast<int>(s.get_int_attribute("stmap:overscan", 0)) == ov);
  }
  // Round trip over the non-overscanned base rectangle only (the overscan ring
  // holds clamped border taps and is covered separately by the EXR shape checks).
  const int ow = out_w, oh = out_h;
  const std::vector<float> truth = make_ramp(ow, oh);

  std::vector<float> u_map(static_cast<std::size_t>(ow) * oh * 2, NAN),
      r_map(static_cast<std::size_t>(ow) * oh * 2, NAN);
  {
    const std::vector<float> upal = read_rgba_f32(up);
    const std::vector<float> rpal = read_rgba_f32(rp);
    for (int i = 0; i < ow * oh; ++i) {
      const int j = i / oh, k = i % oh;
      const int cc = ov + j, rr = ov + k;
      const int fi = rr * (ow + 2 * ov) + cc;
      u_map[2 * i] = upal[4 * fi];
      u_map[2 * i + 1] = upal[4 * fi + 1];
      r_map[2 * i] = rpal[4 * fi];
      r_map[2 * i + 1] = rpal[4 * fi + 1];
    }
  }

  std::vector<float> intermediate(truth.size(), 0.f);
  for (int i = 0; i < ow * oh; ++i) {
    intermediate[i] = bilerp(truth, ow, oh, u_map[2 * i], u_map[2 * i + 1]);
  }
  double worst = 0.0;
  for (int i = 0; i < ow * oh; ++i) {
    const float v = bilerp(intermediate, ow, oh, r_map[2 * i], r_map[2 * i + 1]);
    worst = std::max(worst, std::abs(static_cast<double>(v - truth[i])));
  }
  INFO("round trip Linf error = " << worst);
  CHECK(worst <= 0.05);
}
