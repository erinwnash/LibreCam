// E57 scans: a file written with the library (two scans, one posed away from the origin, an invalid point) read back
// in one frame.

#include "librecam/scan.hpp"

#include <E57SimpleWriter.h>

#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <vector>

using namespace librecam;  // NOLINT(google-build-using-namespace)

TEST_CASE("scan: E57 scans are read into one frame, invalid points left out", "[scan][e57]") {
  const std::filesystem::path dir =
      std::filesystem::temp_directory_path() /
      ("librecam_e57_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  std::filesystem::create_directories(dir);
  const std::filesystem::path file = dir / "two.e57";
  {
    e57::Writer writer(file.string(), e57::WriterOptions{});
    for (int scan = 0; scan < 2; ++scan) {
      std::vector<double> x = {1.0, 2.0, 9.0};
      std::vector<double> y = {0.0, 0.5, 9.0};
      std::vector<double> z = {0.0, 1.0, 9.0};
      std::vector<std::int8_t> invalid = {0, 0, 2};
      e57::Data3D header;
      header.guid = "librecam-test-" + std::to_string(scan);
      header.pointCount = 3;
      header.pose.rotation = {1.0, 0.0, 0.0, 0.0};
      header.pose.translation = {scan * 10.0, 0.0, 0.0};
      header.pointFields.cartesianXField = true;
      header.pointFields.cartesianYField = true;
      header.pointFields.cartesianZField = true;
      header.pointFields.cartesianInvalidStateField = true;
      e57::Data3DPointsDouble data;
      data.cartesianX = x.data();
      data.cartesianY = y.data();
      data.cartesianZ = z.data();
      data.cartesianInvalidState = invalid.data();
      writer.WriteData3DData(header, data);
    }
  }
  const auto cloud = read_scan(file);
  INFO((cloud.ok() ? std::string() : cloud.error().message));
  REQUIRE(cloud.ok());
  REQUIRE(cloud.value().size() == 4);
  CHECK((cloud.value().point(0) - Vec3(1.0, 0.0, 0.0)).norm() < 1e-5);
  CHECK((cloud.value().point(3) - Vec3(12.0, 0.5, 1.0)).norm() < 1e-5);
  std::ofstream(dir / "bad.e57") << "this is not an E57 file";
  CHECK_FALSE(read_scan(dir / "bad.e57").ok());
  std::error_code ec;
  std::filesystem::remove_all(dir, ec);
}
