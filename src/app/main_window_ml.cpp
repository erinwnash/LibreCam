// Scripts > ML Plugins: runs a landmarks plugin (librecam/ml_plugin.hpp, docs/ml/plugins.md) on the open shot and
// takes what it finds in as a proposal. The plugin is a separate program the person installed; LibreCam bundles no
// model and runs none itself. Plugins whose code or weights licence is not permissive are listed as refused, with the
// reason, and cannot be run.

#include <QCheckBox>
#include <QComboBox>
#include <QDesktopServices>
#include <QDialog>
#include <QDialogButtonBox>
#include <QCoreApplication>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileInfo>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QProcess>
#include <QProgressDialog>
#include <QPushButton>
#include <QSlider>
#include <QSpinBox>
#include <QStandardPaths>
#include <QUrl>

#include "librecam/ml_plugin.hpp"
#include "main_window.hpp"

namespace LibreCam {

QString MainWindow::mlPluginsDirectory() {
  if (const QByteArray env = qgetenv("LIBRECAM_ML_PLUGINS"); !env.isEmpty()) {
    return QString::fromLocal8Bit(env);
  }
  const QString dir = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + "/ml-plugins";
  QDir().mkpath(dir);
  return dir;
}

void MainWindow::mlPluginsDialog() {
  if (m_busy || !m_session.has_sequence()) {
    statusLine(tr("Open a sequence first"));
    return;
  }
  const librecam::MlDiscovery found =
      librecam::discover_ml_plugins(std::filesystem::path(mlPluginsDirectory().toStdWString()));

  QDialog dialog(this);
  dialog.setWindowTitle(tr("ML plugins"));
  auto* form = new QFormLayout(&dialog);
  auto* intro = new QLabel(tr("A plugin is a program you install in the plugins folder; it reads the frames and "
                              "proposes landmarks (a face's for head tracking, a car's wheel hubs). What it finds comes "
                              "in as estimated points in an object group of its own, solved as a rigid object, never "
                              "in the camera's solve. LibreCam ships no model: only plugins whose code and weights are "
                              "under a permissive licence are listed."),
                           &dialog);
  intro->setWordWrap(true);
  form->addRow(intro);
  auto* folder = new QPushButton(tr("Open the plugins folder"), &dialog);
  connect(folder, &QPushButton::clicked, &dialog,
          [] { QDesktopServices::openUrl(QUrl::fromLocalFile(mlPluginsDirectory())); });
  form->addRow(folder);
  if (!found.refused.empty()) {
    QString text = tr("Refused:");
    for (const auto& [path, why] : found.refused) {
      text += "\n  " + QString::fromStdWString(path.parent_path().filename().wstring()) + ": " +
              QString::fromStdString(why);
    }
    auto* refused = new QLabel(text, &dialog);
    refused->setWordWrap(true);
    form->addRow(refused);
  }
  if (found.plugins.empty()) {
    form->addRow(new QLabel(tr("No usable plugin in %1").arg(mlPluginsDirectory()), &dialog));
    auto* close = new QDialogButtonBox(QDialogButtonBox::Close, &dialog);
    connect(close, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(close);
    dialog.exec();
    return;
  }
  auto* which = new QComboBox(&dialog);
  for (const librecam::MlPlugin& p : found.plugins) {
    which->addItem(QString::fromStdString(p.name + "  (model " + p.model_name + ", " + p.model_licence + ")"));
  }
  form->addRow(tr("Plugin"), which);
  auto* first = new QSpinBox(&dialog);
  auto* last = new QSpinBox(&dialog);
  for (QSpinBox* b : {first, last}) {
    b->setRange(m_session.first_frame(), m_session.last_frame());
  }
  first->setValue(m_session.first_frame());
  last->setValue(m_session.last_frame());
  form->addRow(tr("From frame"), first);
  form->addRow(tr("To frame"), last);
  auto* confidence = new QDoubleSpinBox(&dialog);
  confidence->setRange(0.0, 1.0);
  confidence->setSingleStep(0.05);
  confidence->setValue(0.5);
  form->addRow(tr("Least confidence kept"), confidence);
  auto* rigid = new QCheckBox(tr("Only the landmarks the plugin marks rigid"), &dialog);
  rigid->setChecked(true);
  rigid->setToolTip(tr("For head tracking: eye corners, nose bridge and the like move with the skull; a mouth or a "
                       "jaw does not, and would pull the rigid solve"));
  form->addRow(rigid);
  auto* name = new QLineEdit(&dialog);
  name->setPlaceholderText(tr("the plugin's name"));
  form->addRow(tr("Object group"), name);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  buttons->button(QDialogButtonBox::Ok)->setText(tr("Run"));
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  form->addRow(buttons);
  if (dialog.exec() != QDialog::Accepted) {
    return;
  }
  const librecam::MlPlugin plugin = found.plugins[static_cast<std::size_t>(which->currentIndex())];
  std::vector<librecam::MlFrame> frames;
  for (int f = std::min(first->value(), last->value()); f <= std::max(first->value(), last->value()); ++f) {
    const std::filesystem::path path = m_session.frame_path(f);
    if (path.empty()) {
      statusLine(tr("frame %1 has no image file a plugin can read").arg(f));
      return;
    }
    frames.push_back({f, std::filesystem::absolute(path)});
  }
  const nlohmann::json request = librecam::ml_request(frames, m_session.project().camera.image_width,
                                                      m_session.project().camera.image_height, std::nullopt);

  // The program: a path inside the plugin's folder, else found on the PATH.
  QString program = QString::fromStdString(plugin.command.front());
  const QString local = QString::fromStdWString((plugin.folder / plugin.command.front()).wstring());
  if (QFileInfo(local).isFile()) {
    program = local;
  } else if (const QString onPath = QStandardPaths::findExecutable(program); !onPath.isEmpty()) {
    program = onPath;
  } else {
    statusLine(tr("the plugin's program \"%1\" was not found").arg(program));
    return;
  }
  QStringList arguments;
  for (std::size_t i = 1; i < plugin.command.size(); ++i) {
    arguments << QString::fromStdString(plugin.command[i]);
  }
  QProcess process;
  process.setWorkingDirectory(QString::fromStdWString(plugin.folder.wstring()));
  process.start(program, arguments);
  if (!process.waitForStarted(10000)) {
    statusLine(tr("the plugin did not start: %1").arg(process.errorString()));
    return;
  }
  process.write(QByteArray::fromStdString(request.dump()));
  process.closeWriteChannel();
  QProgressDialog progress(tr("Running %1 on %n frame(s)...", nullptr, static_cast<int>(frames.size()))
                               .arg(QString::fromStdString(plugin.name)),
                           tr("Cancel"), 0, 0, this);
  progress.setWindowModality(Qt::WindowModal);
  progress.setMinimumDuration(300);
  QByteArray output;
  QByteArray errors;
  while (!process.waitForFinished(100)) {
    output += process.readAllStandardOutput();
    errors += process.readAllStandardError();
    QCoreApplication::processEvents();
    if (progress.wasCanceled()) {
      process.kill();
      process.waitForFinished(3000);
      statusLine(tr("the plugin was stopped; nothing was taken in"));
      return;
    }
    if (process.state() == QProcess::NotRunning) {
      break;
    }
  }
  output += process.readAllStandardOutput();
  errors += process.readAllStandardError();
  progress.close();
  if (process.exitStatus() != QProcess::NormalExit || process.exitCode() != 0) {
    statusLine(tr("the plugin failed (exit %1): %2")
                   .arg(process.exitCode())
                   .arg(QString::fromLocal8Bit(errors).trimmed().right(300)));
    return;
  }
  nlohmann::json answer;
  try {
    answer = nlohmann::json::parse(output.toStdString());
  } catch (const nlohmann::json::exception& e) {
    statusLine(tr("the plugin's answer is not JSON: %1").arg(e.what()));
    return;
  }
  const auto parsed = librecam::parse_landmark_answer(answer, plugin, m_session.project().camera.image_width,
                                                      m_session.project().camera.image_height);
  if (!parsed.ok()) {
    statusLine(QString::fromStdString(parsed.error().message));
    return;
  }
  librecam::LandmarkTrackerOptions options;
  options.min_confidence = confidence->value();
  options.rigid_only = rigid->isChecked();
  const auto imported = m_session.import_landmarks(plugin, parsed.value(), name->text().trimmed().toStdString(), options);
  if (!imported.ok()) {
    statusLine(QString::fromStdString(imported.error().message));
    return;
  }
  refreshPanels();
  showFrame(m_slider->value());
  statusLine(tr("%1: %2 landmark point(s) proposed in a new object group (%3 with a template position); solve to "
                "place the object")
                 .arg(QString::fromStdString(plugin.name))
                 .arg(imported.value().trackers.size())
                 .arg(imported.value().known_points));
}

}  // namespace LibreCam
