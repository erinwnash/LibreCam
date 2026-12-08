// The live connection's methods (Scripts > Live Connection): what a script or an AI assistant can ask of the open
// window. Each runs on the window's thread against the project that is open, through the same calls the menus use, so
// what it changes is what the person sees and can undo. Long steps (tracking, solving) start as they do from the menu
// and return at once: poll "app.status" until "busy" is false.

#include <algorithm>

#include <QAction>
#include <QBuffer>
#include <QImage>
#include <QMenu>
#include <QMenuBar>
#include <QPixmap>
#include <QSlider>
#include <nlohmann/json.hpp>

#include "librecam/pipeline_settings.hpp"
#include "live/live_server.hpp"
#include "main_window.hpp"

namespace LibreCam {

using nlohmann::json;
using librecam::Error;
using librecam::Result;
using librecam::live::Method;

namespace {

json schema(std::initializer_list<std::pair<const char*, json>> properties, std::vector<std::string> required = {}) {
  json p = json::object();
  for (const auto& [name, type] : properties) {
    p[name] = type;
  }
  json out = {{"type", "object"}, {"properties", p}};
  if (!required.empty()) {
    out["required"] = required;
  }
  return out;
}

const json kString = {{"type", "string"}};
const json kInteger = {{"type", "integer"}};
const json kObject = {{"type", "object"}};

void collect(const QMenu* menu, const QString& path, std::vector<std::pair<QString, QAction*>>& out) {
  for (QAction* a : menu->actions()) {
    QString name = a->text();
    name.remove(QLatin1Char('&'));
    if (a->menu() != nullptr) {
      collect(a->menu(), path.isEmpty() ? name : path + QStringLiteral(" > ") + name, out);
    } else if (!a->isSeparator() && !name.isEmpty()) {
      out.emplace_back(path.isEmpty() ? name : path + QStringLiteral(" > ") + name, a);
    }
  }
}

}  // namespace

std::vector<std::pair<QString, QAction*>> MainWindow::liveMenuActions() const {
  std::vector<std::pair<QString, QAction*>> out;
  for (QAction* top : menuBar()->actions()) {
    if (top->menu() != nullptr) {
      // Menus filled when they open (Scripts, recent files) are filled now, so their items can be named.
      emit top->menu()->aboutToShow();
      QString name = top->text();
      name.remove(QLatin1Char('&'));
      collect(top->menu(), name, out);
    }
  }
  return out;
}

void MainWindow::toggleLive(bool on) {
  if (!on) {
    if (m_live != nullptr) {
      m_live->stop();
    }
    statusLine(tr("live connection closed"));
    return;
  }
  if (m_live == nullptr) {
    m_live = new LiveServer(this);
    registerLiveMethods();
    connect(m_live, &LiveServer::clientsChanged, this, [this](int count) {
      statusLine(count > 0 ? tr("live connection: %n client(s) connected", nullptr, count)
                           : tr("live connection open, nobody connected"));
    });
  }
  if (const librecam::Status started = m_live->start(); !started.ok()) {
    statusLine(tr("could not open the live connection: %1").arg(QString::fromStdString(started.error().message)));
    if (m_liveAction != nullptr) {
      m_liveAction->setChecked(false);
    }
    return;
  }
  statusLine(tr("live connection open on this computer (port %1); scripts and assistants connect with %2")
                 .arg(m_live->port())
                 .arg(QString::fromStdWString(LiveServer::connectionFile().wstring())));
}

void MainWindow::registerLiveMethods() {
  librecam::live::Dispatcher& d = m_live->dispatcher();

  d.add("app.status", Method{"What the window has open and whether a step is running.", schema({}), [this](const json&) {
          json out = {{"busy", m_busy}, {"sequence_open", m_session.has_sequence()},
                      {"project_path", m_projectPath.toStdString()}};
          if (m_session.has_sequence()) {
            out["first_frame"] = m_session.first_frame();
            out["last_frame"] = m_session.last_frame();
            out["current_frame"] = m_slider->value();
          }
          out["solved_frames"] = m_session.project().poses.size();
          out["points"] = m_session.project().points.size();
          out["trackers"] = m_session.project().trackers.size();
          if (const auto& h = m_session.health()) {
            out["rms_px"] = h->rms_px;
          }
          return Result<json>(out);
        }});

  d.add("project.get", Method{"The open project as JSON (the project file's contents).", schema({}),
                              [this](const json&) {
                                return Result<json>(json::parse(librecam::serialize_project(m_session.project())));
                              }});

  d.add("project.open", Method{"Opens a project file, and its footage when it can be found.",
                               schema({{"path", kString}}, {"path"}), [this](const json& p) -> Result<json> {
                                 if (m_busy) {
                                   return Error{"a step is running: wait for it or cancel it"};
                                 }
                                 if (!openProject(QString::fromStdString(p.at("path").get<std::string>()))) {
                                   return Error{"the project could not be opened (the status bar says why)"};
                                 }
                                 return json{{"opened", true}};
                               }});

  d.add("project.save", Method{"Saves the project: to `path` when given, else over the file in use.",
                               schema({{"path", kString}}), [this](const json& p) -> Result<json> {
                                 const QString path = QString::fromStdString(p.value("path", std::string()));
                                 const QString target = path.isEmpty() ? m_projectPath : path;
                                 if (target.isEmpty()) {
                                   return Error{"the project has no file yet: give a path"};
                                 }
                                 if (!saveProjectTo(target)) {
                                   return Error{"the project could not be saved (the status bar says why)"};
                                 }
                                 return json{{"saved", target.toStdString()}};
                               }});

  d.add("sequence.open", Method{"Opens an image sequence (a file of it, or a pattern such as plate.####.exr).",
                                schema({{"spec", kString}, {"first", kInteger}, {"last", kInteger}}, {"spec"}),
                                [this](const json& p) -> Result<json> {
                                  if (m_busy) {
                                    return Error{"a step is running: wait for it or cancel it"};
                                  }
                                  std::optional<std::pair<int, int>> range;
                                  if (p.contains("first") && p.contains("last")) {
                                    range = std::make_pair(p["first"].get<int>(), p["last"].get<int>());
                                  }
                                  if (!openSequence(QString::fromStdString(p.at("spec").get<std::string>()), range)) {
                                    return Error{"the sequence could not be opened (the status bar says why)"};
                                  }
                                  return json{{"first_frame", m_session.first_frame()},
                                              {"last_frame", m_session.last_frame()}};
                                }});

  d.add("frame.show", Method{"Shows a frame in the viewer.", schema({{"frame", kInteger}}, {"frame"}),
                             [this](const json& p) -> Result<json> {
                               const int f = p.at("frame").get<int>();
                               if (!m_session.has_sequence() || f < m_session.first_frame() ||
                                   f > m_session.last_frame()) {
                                 return Error{"no frame " + std::to_string(f) + " in the open sequence"};
                               }
                               m_slider->setValue(f);
                               showFrame(f);
                               return json{{"frame", f}};
                             }});

  d.add("trackers.list", Method{"Every tracker: id, name, point group and the frames it has positions on.", schema({}),
                                [this](const json&) {
                                  json out = json::array();
                                  for (const librecam::Tracker& t : m_session.project().trackers) {
                                    const auto& samples = t.samples();  // by frame
                                    out.push_back({{"id", t.id},
                                                   {"name", t.name},
                                                   {"point_group", t.point_group},
                                                   {"samples", samples.size()},
                                                   {"first", samples.empty() ? 0 : samples.begin()->first},
                                                   {"last", samples.empty() ? 0 : samples.rbegin()->first}});
                                  }
                                  return Result<json>(out);
                                }});

  const auto step = [this](const char* what, void (MainWindow::*run)()) {
    return [this, what, run](const json&) -> Result<json> {
      if (m_busy) {
        return Error{"a step is running: wait for it or cancel it"};
      }
      if (!m_session.has_sequence()) {
        return Error{"open a sequence first"};
      }
      (this->*run)();
      return json{{"started", what}, {"poll", "app.status until busy is false"}};
    };
  };
  d.add("track", Method{"Tracks every tracker (as Track does). Returns at once.", schema({}),
                        step("track", &MainWindow::trackOnly)});
  d.add("solve", Method{"Solves the camera (as Solve does). Returns at once.", schema({}),
                        step("solve", &MainWindow::solveOnly)});
  d.add("track_and_solve", Method{"Tracks, then solves. Returns at once.", schema({}),
                                  step("track and solve", &MainWindow::trackAndSolve)});
  d.add("cancel", Method{"Stops the running step at its next check.", schema({}), [this](const json&) {
                           cancelStep();
                           return Result<json>(json{{"cancelling", m_busy}});
                         }});

  d.add("health", Method{"The last solve's health report: rms, frames, notes, the tracks judged bad.", schema({}),
                         [this](const json&) -> Result<json> {
                           const auto& h = m_session.health();
                           if (!h) {
                             return Error{"nothing is solved yet"};
                           }
                           json bad = json::array();
                           for (const auto& v : h->bad_tracks) {
                             bad.push_back(v.track_id);
                           }
                           return json{{"rms_px", h->rms_px},       {"frames", h->frames},
                                       {"registered_frames", h->registered_frames},
                                       {"points", h->points},       {"notes", h->notes},
                                       {"bad_tracks", bad}};
                         }});

  d.add("exporters", Method{"The export formats.", schema({}), [](const json&) {
                              return Result<json>(json(librecam::Session::exporter_ids()));
                            }});
  d.add("export", Method{"Writes the solved shot with an exporter into a folder. Settings as the exporter takes them.",
                         schema({{"exporter", kString}, {"folder", kString}, {"settings", kObject}},
                                {"exporter", "folder"}),
                         [this](const json& p) -> Result<json> {
                           const json settings = p.value("settings", json::object());
                           const auto written = m_session.export_to(p.at("exporter").get<std::string>(),
                                                                    p.at("folder").get<std::string>(), settings);
                           if (!written.ok()) {
                             return written.error();
                           }
                           json files = json::array();
                           for (const auto& f : written.value()) {
                             files.push_back(f.string());
                           }
                           return json{{"files", files}};
                         }});

  d.add("pipeline.get", Method{"The project's pipeline settings: folders, name template, fields.", schema({}),
                               [this](const json&) {
                                 return Result<json>(librecam::pipeline_settings_to_json(m_session.pipeline_settings()));
                               }});
  d.add("pipeline.set", Method{"Sets the project's pipeline settings (an empty object removes them).",
                               schema({{"settings", kObject}}, {"settings"}), [this](const json& p) -> Result<json> {
                                 auto s = librecam::pipeline_settings_from_json(p.at("settings"));
                                 if (!s.ok()) {
                                   return s.error();
                                 }
                                 if (const auto set = m_session.set_pipeline_settings(s.value()); !set.ok()) {
                                   return set.error();
                                 }
                                 updateWorkflow();  // the Export panel takes the new name and folder
                                 return json{{"export_name",
                                              librecam::pipeline_export_name(s.value()).ok()
                                                  ? librecam::pipeline_export_name(s.value()).value()
                                                  : std::string()}};
                               }});

  d.add("objects.list", Method{"The object groups solved as rigid hard surfaces and what the refinement found.",
                               schema({}), [this](const json&) {
                                 json out = json::array();
                                 for (const librecam::ObjectSolution& o : m_session.object_solutions()) {
                                   json gates = json::array();
                                   for (const auto& g : o.rigid.gate_proposals) {
                                     gates.push_back({{"track", g.track}, {"first", g.first}, {"last", g.last},
                                                      {"worst_px", g.worst_px}});
                                   }
                                   out.push_back({{"name", o.name},
                                                  {"rms_px", o.rms_px},
                                                  {"frames", o.motion.size()},
                                                  {"scale_known", o.scale_known},
                                                  {"refined", o.refined},
                                                  {"refine_note", o.refine_note},
                                                  {"placed_by_pnp", o.rigid.placed_by_pnp},
                                                  {"unplaced", o.rigid.unplaced},
                                                  {"gate_proposals", gates}});
                                 }
                                 return Result<json>(out);
                               }});

  d.add("planes.list", Method{"Object groups marked as flat surfaces, solved as planes in 2D: frames placed, rms, "
                              "observations set aside, gate proposals.",
                              schema({}), [this](const json&) {
                                json out = json::array();
                                for (const auto& p : m_session.planar_solutions()) {
                                  json gates = json::array();
                                  for (const auto& g : p.report.gate_proposals) {
                                    gates.push_back({{"track", g.track}, {"first", g.first}, {"last", g.last},
                                                     {"worst_px", g.worst_px}});
                                  }
                                  out.push_back({{"group", p.group},
                                                 {"name", p.name},
                                                 {"reference_frame", p.report.reference_frame},
                                                 {"frames", p.report.frames.size()},
                                                 {"unplaced", p.report.unplaced},
                                                 {"rms_px", p.report.rms_px},
                                                 {"outliers", p.report.outliers.size()},
                                                 {"gate_proposals", gates}});
                                }
                                const std::string note = m_session.planar_note();
                                return Result<json>(json{{"planes", out}, {"note", note}});
                              }});
  d.add("planes.set", Method{"Marks an object group as a flat surface (or not).",
                             schema({{"group", kInteger}, {"planar", {{"type", "boolean"}}}}, {"group", "planar"}),
                             [this](const json& p) -> Result<json> {
                               const auto done = m_session.set_group_planar(p.at("group").get<int>(),
                                                                            p.at("planar").get<bool>());
                               if (!done.ok()) {
                                 return done.error();
                               }
                               return json{{"planar_groups", m_session.planar_groups()}};
                             }});
  d.add("planes.corner_pin", Method{"Writes a planar group's corner pin as a Nuke CornerPin2D script into a folder.",
                                    schema({{"group", kInteger}, {"folder", kString}, {"frame_offset", kInteger}},
                                           {"group", "folder"}),
                                    [this](const json& p) -> Result<json> {
                                      const auto written = m_session.export_corner_pin(
                                          p.at("group").get<int>(), p.at("folder").get<std::string>(),
                                          {{"frame_offset", p.value("frame_offset", 0)}});
                                      if (!written.ok()) {
                                        return written.error();
                                      }
                                      return json{{"file", written.value().string()}};
                                    }});

  d.add("menu.list", Method{"Every menu command: its path (\"File > Save\"), whether it is enabled, and its check "
                            "state for the ones that toggle.",
                            schema({}), [this](const json&) {
                              json out = json::array();
                              for (const auto& [path, action] : liveMenuActions()) {
                                json item = {{"path", path.toStdString()}, {"enabled", action->isEnabled()}};
                                if (action->isCheckable()) {
                                  item["checked"] = action->isChecked();
                                }
                                out.push_back(item);
                              }
                              return Result<json>(out);
                            }});
  d.add("menu.trigger", Method{"Runs a menu command by its path, as a click would. A command that opens a dialog "
                               "waits for the person to close it.",
                               schema({{"path", kString}}, {"path"}), [this](const json& p) -> Result<json> {
                                 const QString wanted = QString::fromStdString(p.at("path").get<std::string>());
                                 for (const auto& [path, action] : liveMenuActions()) {
                                   if (path.compare(wanted, Qt::CaseInsensitive) == 0) {
                                     if (!action->isEnabled()) {
                                       return Error{"\"" + wanted.toStdString() + "\" is not available now"};
                                     }
                                     action->trigger();
                                     return json{{"triggered", path.toStdString()}};
                                   }
                                 }
                                 return Error{"no menu command \"" + wanted.toStdString() + "\" (see menu.list)"};
                               }});

  d.add("view.grab", Method{"A picture of the window as PNG (base64), at most `width` pixels wide (default 1280).",
                            schema({{"width", kInteger}}), [this](const json& p) {
                              QPixmap shot = grab();
                              const int width = std::clamp(p.value("width", 1280), 64, 4096);
                              if (shot.width() > width) {
                                shot = shot.scaledToWidth(width, Qt::SmoothTransformation);
                              }
                              QByteArray png;
                              QBuffer buffer(&png);
                              buffer.open(QBuffer::WriteOnly);  // memory only: the PNG goes back over the connection, never to disk
                              shot.save(&buffer, "PNG");
                              return Result<json>(json{{"mime", "image/png"},
                                                       {"width", shot.width()},
                                                       {"height", shot.height()},
                                                       {"base64", png.toBase64().toStdString()}});
                            }});
}

}  // namespace LibreCam
