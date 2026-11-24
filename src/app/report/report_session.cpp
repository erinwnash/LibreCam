#include "report/report_session.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace librecam::report {

using nlohmann::json;

std::map<int, std::map<int, double>> session_errors(const Session& session) {
  std::map<int, std::map<int, double>> out;
  for (const auto& t : session.track_errors()) {
    for (const auto& [frame, px] : t.by_frame) {
      out[t.id][frame] = px;
    }
  }
  return out;
}

json session_solve_state(const Session& session) {
  const Project& p = session.project();
  json out = {{"poses", p.poses.size()}, {"points", p.points.size()}, {"fx", p.camera.fx},
              {"kept_solves", session.solve_versions().size()}};
  if (!session.solve_versions().empty()) {
    const SolveVersion& v = session.solve_versions().back();
    out["last"] = {{"frames", v.frames}, {"registered_frames", v.registered_frames}, {"points", v.points},
                   {"rms_px", v.rms_px}};
  }
  if (const auto against = session.up_against_cameras_degrees()) {
    out["up_against_cameras_deg"] = std::round(*against * 100.0) / 100.0;
  }
  std::vector<double> all;
  for (const auto& t : session.track_errors()) {
    for (const auto& [frame, px] : t.by_frame) {
      all.push_back(px);
    }
  }
  if (all.empty()) {
    out["errors"] = {{"observations", 0}};
  } else {
    std::sort(all.begin(), all.end());
    const auto q = [&](double f) { return all[std::min(all.size() - 1, static_cast<std::size_t>(f * all.size()))]; };
    const auto r = [](double v) { return std::round(v * 1e4) / 1e4; };
    out["errors"] = {{"observations", all.size()}, {"median_px", r(q(0.5))}, {"p90_px", r(q(0.9))},
                     {"p99_px", r(q(0.99))},       {"max_px", r(all.back())}};
  }
  return out;
}

ReportInput session_report_input(const Session& session, bool with_frames) {
  ReportInput in;
  in.project = &session.project();
  in.environment = current_environment();
  if (session.has_sequence()) {
    in.first_frame = session.first_frame();
    in.last_frame = session.last_frame();
  }
  in.fps = session.fps();
  in.input_space = session.input_space();
  std::string ext = session.sequence_spec().extension().string();  // the extension only, never the name
  if (!ext.empty() && ext[0] == '.') {
    ext.erase(0, 1);
  }
  in.plate_format = ext;
  if (in.input_space.empty()) {
    const json& seq = session.project().provenance.value("sequence", json::object());
    in.input_space = seq.is_object() ? seq.value("input_space", std::string()) : std::string();
  }
  if (with_frames && session.has_sequence()) {
    in.frames = [&session](int frame) { return session.tracking_view(frame); };
  }
  in.errors = session_errors(session);
  in.solve = session_solve_state(session);
  return in;
}

}  // namespace librecam::report
