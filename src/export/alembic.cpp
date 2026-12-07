#include "librecam/export/alembic.hpp"

#include <Alembic/Abc/All.h>
#include <Alembic/AbcCoreOgawa/All.h>
#include <Alembic/AbcGeom/All.h>

#include <cmath>
#include <exception>
#include <memory>
#include <sstream>

#include "camera_io.hpp"
#include "librecam/export/dcc.hpp"

namespace librecam {

namespace {

namespace Abc = Alembic::Abc;
namespace Geom = Alembic::AbcGeom;

constexpr double kDefaultFps = 24.0;
constexpr double kCmPerMm = 0.1;
constexpr double kNearClip = 0.01;
constexpr double kFarClip = 100000.0;
constexpr const char* kCameraName = "camera";
constexpr const char* kXformName = "camera_xform";
constexpr const char* kPointsName = "points";
constexpr const char* kUserCompound = "librecam";
constexpr const char* kGeometryName = "geometry";
constexpr const char* kLocatorsName = "locators";
constexpr const char* kMeshName = "mesh";

Abc::M44d to_imath(const Eigen::Matrix4d& m) {
  Abc::M44d out;
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      out[row][col] = m(col, row);  // Imath is row-vector: the translation is the last row.
    }
  }
  return out;
}

Eigen::Matrix4d from_imath(const Abc::M44d& m) {
  Eigen::Matrix4d out;
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      out(col, row) = m[row][col];
    }
  }
  return out;
}

class AlembicExporter final : public Exporter {
 public:
  [[nodiscard]] std::string id() const override {
    return "alembic";
  }
  [[nodiscard]] std::string title() const override {
    return "Alembic (Ogawa)";
  }
  [[nodiscard]] std::vector<std::string> extensions() const override {
    return {"abc"};
  }

  [[nodiscard]] Result<ExportResult> run(const ExportInput& input,
                                         const nlohmann::json& settings) const override {
    auto baked = bake_dcc_camera(input, DccApp::kMaya, settings);
    if (!baked.ok()) {
      return Error{baked.error().message};
    }
    double fps = kDefaultFps;
    if (settings.is_object() && settings.contains("fps")) {
      if (!settings["fps"].is_number() || !(settings["fps"].get<double>() > 0.0) ||
          !std::isfinite(settings["fps"].get<double>())) {
        return Error{"The frame rate must be a positive number."};
      }
      fps = settings["fps"].get<double>();
    }
    const DccCamera& c = baked.value();

    std::vector<Eigen::Matrix4d> matrices;
    std::vector<double> times;
    for (const DccFrame& f : c.frames) {
      auto r = rotation_from_euler(f.rotation_deg, dcc_rotation_order(c.app));
      if (!r.ok()) {
        return Error{r.error().message};
      }
      Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
      m.topLeftCorner<3, 3>() = r.value();
      m.topRightCorner<3, 1>() = f.position;
      matrices.push_back(m);
      times.push_back(static_cast<double>(f.frame) / fps);
    }

    ExportReport report = make_report(input, id());
    report.target = "Alembic Ogawa, read back with the Alembic library by the project's test";
    report.target_verified = false;
    report.warnings.emplace_back(
        "The scale of a solve is arbitrary unless a survey constraint fixed it: the units are "
        "metres in name only (librecam scale_state = estimated).");
    report.warnings.emplace_back(
        "The file has not been opened in a compositing or 3D application; check the camera "
        "against the plate before relying on it.");

    std::ostringstream stream(std::ios::binary);
    try {
      Abc::OArchive archive(Alembic::AbcCoreOgawa::WriteArchive()(&stream, Abc::MetaData()),
                            Abc::kWrapExisting, Abc::ErrorHandler::kThrowPolicy);
      archive.addTimeSampling(
          Abc::TimeSampling(Abc::TimeSamplingType(Abc::TimeSamplingType::kAcyclic), times));
      const std::uint32_t ts_index = 1;
      Abc::OObject top = archive.getTop();
      Geom::OXform xform(top, kXformName, ts_index);
      Geom::OCamera camera(xform, kCameraName, ts_index);

      Geom::CameraSample cs;
      cs.setFocalLength(c.focal_mm);
      cs.setHorizontalAperture(c.sensor_width_mm * kCmPerMm);
      cs.setVerticalAperture(c.sensor_height_mm * kCmPerMm);
      // The film offsets move the frame, so the optical axis meets the image on the other side.
      cs.setHorizontalFilmOffset(-c.principal_offset_x_px * c.sensor_width_mm / c.width * kCmPerMm);
      cs.setVerticalFilmOffset(c.principal_offset_y_px * c.sensor_height_mm / c.height * kCmPerMm);
      cs.setNearClippingPlane(kNearClip);
      cs.setFarClippingPlane(kFarClip);

      Geom::OXformSchema& xs = xform.getSchema();
      for (std::size_t i = 0; i < matrices.size(); ++i) {
        Geom::XformSample sample;
        sample.setMatrix(to_imath(matrices[i]));
        xs.set(sample);
        if (i < c.frames.size() && c.frames[i].focal_mm > 0.0) {
          cs.setFocalLength(c.frames[i].focal_mm);  // the frame's own on a zoom
        }
        camera.getSchema().set(cs);
      }

      Abc::OCompoundProperty user = camera.getSchema().getUserProperties();
      Abc::OCompoundProperty lib(user, kUserCompound);
      Abc::OStringProperty(lib, "scale_state").set("estimated");
      Abc::OStringProperty(lib, "filmback_state").set(to_string(input.filmback.state()));
      if (input.lens) {
        Abc::OStringProperty(lib, "lens_model").set(std::string(input.lens->id()));
        Abc::OStringProperty(lib, "lens_provenance").set(to_string(input.lens_provenance));
        std::vector<double> values;
        for (int i = 0; i < input.lens->parameter_count(); ++i) {
          const auto idx = static_cast<std::size_t>(i);
          values.push_back(idx < input.lens_params.size() ? input.lens_params[idx] : 0.0);
        }
        Abc::ODoubleArrayProperty lens_values(lib, "lens_params");
        lens_values.set(Abc::DoubleArraySample(values));
      }

      Geom::OPoints points(top, kPointsName);
      std::vector<Abc::V3f> positions;
      std::vector<Abc::uint64_t> ids;
      for (const auto& [track_id, p] : c.points) {
        positions.emplace_back(static_cast<float>(p[0]), static_cast<float>(p[1]),
                               static_cast<float>(p[2]));
        ids.push_back(static_cast<Abc::uint64_t>(track_id));
      }
      const Abc::V3fArraySample position_samples(positions);
      const Abc::UInt64ArraySample id_samples(ids);
      const Geom::OPointsSchema::Sample ps{position_samples, id_samples};
      points.getSchema().set(ps);

      // A locator for each point ("locators": false leaves them out): an OXform named track_<id> on a layer of its
      // own. Alembic has no locator type; packages read these as empty transforms (nulls).
      if (!(settings.is_object() && settings.value("locators", true) == false) && !c.points.empty()) {
        Geom::OXform group(top, kLocatorsName);
        Geom::XformSample identity;
        group.getSchema().set(identity);
        for (const auto& [track_id, p] : c.points) {
          Geom::OXform locator(group, "track_" + std::to_string(track_id));
          Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
          m.topRightCorner<3, 1>() = p;
          Geom::XformSample placed;
          placed.setMatrix(to_imath(m));
          locator.getSchema().set(placed);
        }
      }
      // The ground and the proxies: an OXform each (its own pivot, in the package's axes) with an OPolyMesh under
      // it unless it is a locator. Alembic takes clockwise faces as the front, so each triangle is reversed.
      if (!input.geometry.empty()) {
        Geom::OXform group(top, kGeometryName);
        Geom::XformSample identity;
        group.getSchema().set(identity);
        for (const ExportGeometry& g : input.geometry) {
          Geom::OXform object(group, g.name);
          Geom::XformSample placed;
          placed.setMatrix(to_imath(dcc_object_matrix(c, g.world_from_local)));
          object.getSchema().set(placed);
          Abc::OCompoundProperty object_user(object.getSchema().getUserProperties(), kUserCompound);
          Abc::OStringProperty(object_user, "kind").set(g.kind);
          if (g.vertices.empty() || g.triangles.empty()) {
            continue;
          }
          std::vector<Abc::V3f> vertices;
          for (const Eigen::Vector3d& v : g.vertices) {
            vertices.emplace_back(static_cast<float>(v[0]), static_cast<float>(v[1]), static_cast<float>(v[2]));
          }
          std::vector<std::int32_t> indices;
          for (const auto& tri : g.triangles) {
            indices.insert(indices.end(), {tri[0], tri[2], tri[1]});
          }
          const std::vector<std::int32_t> counts(g.triangles.size(), 3);
          Geom::OPolyMesh mesh(object, kMeshName);
          mesh.getSchema().set(Geom::OPolyMeshSchema::Sample(
              Abc::V3fArraySample(vertices), Abc::Int32ArraySample(indices), Abc::Int32ArraySample(counts)));
        }
      }
    } catch (const std::exception& e) {
      return Error{std::string("Alembic could not write the file: ") + e.what()};
    }

    ExportResult result;
    result.report = std::move(report);
    result.files.push_back(ExportFile{.name = export_file_name(input, "camera.abc", ".abc"), .bytes = stream.str()});
    return result;
  }
};

}  // namespace

Status register_alembic_exporter(ExporterRegistry& registry) {
  return registry.add(std::make_unique<AlembicExporter>());
}

Result<AlembicScene> read_alembic(std::string_view bytes) {
  if (bytes.empty()) {
    return Error{"The Alembic data is empty."};
  }
  try {
    std::istringstream stream(std::string(bytes), std::ios::binary);
    std::vector<std::istream*> streams{&stream};
    // The file name is not opened: the reader takes its bytes from `streams`.
    Abc::IArchive archive(Alembic::AbcCoreOgawa::ReadArchive(streams), "memory.abc",
                          Abc::ErrorHandler::kThrowPolicy);
    Abc::IObject top = archive.getTop();
    AlembicScene scene;
    Geom::IXform xform(top, kXformName);
    Geom::ICamera camera(xform, kCameraName);
    const Abc::TimeSamplingPtr ts = xform.getSchema().getTimeSampling();
    const std::size_t n = xform.getSchema().getNumSamples();
    for (std::size_t i = 0; i < n; ++i) {
      const Abc::ISampleSelector sel(static_cast<Abc::index_t>(i));
      Geom::XformSample sample;
      xform.getSchema().get(sample, sel);
      scene.frames.push_back(
          AlembicFrame{.seconds = ts->getSampleTime(static_cast<Abc::index_t>(i)),
                       .world_from_camera = from_imath(sample.getMatrix())});
    }
    Geom::CameraSample cs;
    camera.getSchema().get(cs, Abc::ISampleSelector(Abc::index_t{0}));
    scene.focal_length_mm = cs.getFocalLength();
    scene.horizontal_aperture_cm = cs.getHorizontalAperture();
    scene.vertical_aperture_cm = cs.getVerticalAperture();
    scene.horizontal_offset_cm = cs.getHorizontalFilmOffset();
    scene.vertical_offset_cm = cs.getVerticalFilmOffset();

    Abc::ICompoundProperty user = camera.getSchema().getUserProperties();
    if (user.valid() && user.getPropertyHeader(kUserCompound) != nullptr) {
      Abc::ICompoundProperty lib(user, kUserCompound);
      if (lib.getPropertyHeader("scale_state") != nullptr) {
        scene.scale_state = Abc::IStringProperty(lib, "scale_state").getValue();
      }
      if (lib.getPropertyHeader("lens_model") != nullptr) {
        scene.lens_model = Abc::IStringProperty(lib, "lens_model").getValue();
      }
      if (lib.getPropertyHeader("lens_params") != nullptr) {
        Abc::IDoubleArrayProperty values(lib, "lens_params");
        Abc::DoubleArraySamplePtr sample;
        values.get(sample);
        scene.lens_params.assign(sample->get(), sample->get() + sample->size());
      }
    }

    Geom::IPoints points(top, kPointsName);
    Geom::IPointsSchema::Sample ps;
    points.getSchema().get(ps, Abc::ISampleSelector(Abc::index_t{0}));
    const auto* p = ps.getPositions()->get();
    const auto* ids = ps.getIds()->get();
    for (std::size_t i = 0; i < ps.getPositions()->size(); ++i) {
      scene.points.emplace_back(p[i].x, p[i].y, p[i].z);
      scene.point_ids.push_back(ids[i]);
    }
    if (top.getChildHeader(kLocatorsName) != nullptr) {
      Abc::IObject group(top, kLocatorsName);
      for (std::size_t i = 0; i < group.getNumChildren(); ++i) {
        Geom::IXform locator(group, group.getChildHeader(i).getName());
        Geom::XformSample placed;
        locator.getSchema().get(placed);
        const Eigen::Matrix4d m = from_imath(placed.getMatrix());
        scene.locators.emplace_back(locator.getName(), Eigen::Vector3d(m.topRightCorner<3, 1>()));
      }
    }
    if (top.getChildHeader(kGeometryName) != nullptr) {
      Abc::IObject group(top, kGeometryName);
      for (std::size_t i = 0; i < group.getNumChildren(); ++i) {
        Geom::IXform object(group, group.getChildHeader(i).getName());
        AlembicGeometry g;
        g.name = object.getName();
        Geom::XformSample placed;
        object.getSchema().get(placed);
        g.world_from_local = from_imath(placed.getMatrix());
        Abc::ICompoundProperty object_user = object.getSchema().getUserProperties();
        if (object_user.valid() && object_user.getPropertyHeader(kUserCompound) != nullptr) {
          Abc::ICompoundProperty lib(object_user, kUserCompound);
          if (lib.getPropertyHeader("kind") != nullptr) {
            g.kind = Abc::IStringProperty(lib, "kind").getValue();
          }
        }
        if (object.getChildHeader(kMeshName) != nullptr) {
          Geom::IPolyMesh mesh(object, kMeshName);
          Geom::IPolyMeshSchema::Sample ms;
          mesh.getSchema().get(ms);
          for (std::size_t k = 0; k < ms.getPositions()->size(); ++k) {
            const Abc::V3f& v = (*ms.getPositions())[k];
            g.points.emplace_back(v.x, v.y, v.z);
          }
          for (std::size_t k = 0; k < ms.getFaceIndices()->size(); ++k) {
            g.face_vertex_indices.push_back((*ms.getFaceIndices())[k]);
          }
        }
        scene.geometry.push_back(std::move(g));
      }
    }
    return scene;
  } catch (const std::exception& e) {
    return Error{std::string("Alembic could not read the data: ") + e.what()};
  }
}

}  // namespace librecam
