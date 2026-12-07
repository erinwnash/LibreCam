#include "librecam/pipeline_settings.hpp"

#include <catch2/catch_test_macros.hpp>

using namespace librecam;  // NOLINT(google-build-using-namespace)

TEST_CASE("pipeline settings: a name template fills its fields and pads numbers", "[pipeline_settings]") {
  const std::map<std::string, std::string> f = {{"shot", "sh010"}, {"task", "track"}, {"version", "7"}};
  CHECK(expand_name_template("{shot}_{task}_v{version:03}", f).value() == "sh010_track_v007");
  CHECK(expand_name_template("plain", f).value() == "plain");
  CHECK(expand_name_template("v{version:01}", f).value() == "v7");
  CHECK(expand_name_template("{date}", {}).value().size() == 8);
  CHECK(expand_name_template("{date}", {{"date", "x"}}).value() == "x");
}

TEST_CASE("pipeline settings: a missing field or a bad template is an error, never a half name",
          "[pipeline_settings]") {
  const std::map<std::string, std::string> f = {{"shot", "sh010"}, {"version", "a"}, {"empty", ""}};
  const auto missing = expand_name_template("{shot}_{task}", f);
  REQUIRE_FALSE(missing.ok());
  CHECK(missing.error().message.find("{task}") != std::string::npos);
  CHECK_FALSE(expand_name_template("{shot", f).ok());
  CHECK_FALSE(expand_name_template("shot}", f).ok());
  CHECK_FALSE(expand_name_template("{}", f).ok());
  CHECK_FALSE(expand_name_template("{empty}", f).ok());
  CHECK_FALSE(expand_name_template("{version:03}", f).ok());  // not a number
  CHECK_FALSE(expand_name_template("{shot:x}", f).ok());      // unknown format
}

TEST_CASE("pipeline settings: kept in the project and read back", "[pipeline_settings]") {
  Project p;
  CHECK(project_pipeline_settings(p).empty());
  PipelineSettings s;
  s.export_folder = "/jobs/show/{shot}/track";
  s.name_template = "{shot}_v{version:03}";
  s.fields = {{"shot", "sh020"}, {"version", "12"}};
  s.source = "plugin:test";
  set_project_pipeline_settings(p, s);
  const PipelineSettings back = project_pipeline_settings(p);
  CHECK(back.export_folder == s.export_folder);
  CHECK(back.fields == s.fields);
  CHECK(back.source == "plugin:test");
  CHECK(pipeline_export_name(back).value() == "sh020_v012");
  CHECK(pipeline_export_folder(back).value() == "/jobs/show/sh020/track");
  // A whole number field from JSON is read as text.
  CHECK(pipeline_settings_from_json(nlohmann::json{{"fields", {{"version", 3}}}}).value().fields.at("version") == "3");
  CHECK_FALSE(pipeline_settings_from_json(nlohmann::json{{"fields", {{"version", 1.5}}}}).ok());
  set_project_pipeline_settings(p, PipelineSettings{});
  CHECK_FALSE(p.extra.contains("pipeline"));
}
