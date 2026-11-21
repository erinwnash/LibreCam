#include "script_console.hpp"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProcess>
#include <QProcessEnvironment>
#include <QPushButton>
#include <QSettings>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QVBoxLayout>
#include <filesystem>
#include <string_view>

#include "librecam/output_guard.hpp"

namespace LibreCam {

namespace {

bool holds_module(const QDir& dir) {
  return !dir.entryList({"librecam.*.pyd", "librecam.*.so", "librecam.pyd", "librecam.so"}, QDir::Files).isEmpty();
}

constexpr const char* kPrelude =
    "import os\n"
    "import librecam\n"
    "s = librecam.Session()\n"
    "s.load(os.environ['LIBRECAM_PROJECT'])\n"
    "\n"
    "def keep():\n"
    "    \"\"\"Hand the session back to the window when this script ends.\"\"\"\n"
    "    s.save(os.environ['LIBRECAM_RESULT'])\n"
    "\n";

}  // namespace

QString findPythonModuleDir() {
  const QString app = QCoreApplication::applicationDirPath();
  const QSettings settings;
  const QString saved = settings.value("python/module_dir").toString();
  const QStringList candidates = {saved, app, app + "/python", app + "/../python/Release", app + "/../python",
                                  app + "/../../python/Release", app + "/../../python"};
  for (const QString& c : candidates) {
    if (!c.isEmpty() && holds_module(QDir(c))) {
      return QDir::cleanPath(c);
    }
  }
  return {};
}

QString scriptsDirectory() {
  const QString dir = QStandardPaths::writableLocation(QStandardPaths::AppConfigLocation) + "/scripts";
  QDir().mkpath(dir);
  return dir;
}

ScriptConsole::ScriptConsole(std::function<bool(const QString&)> saveProject, QWidget* parent)
    : QDialog(parent), m_saveProject(std::move(saveProject)) {
  setWindowTitle(tr("Script console"));
  resize(760, 560);
  auto* layout = new QVBoxLayout(this);
  auto* top = new QHBoxLayout();
  top->addWidget(new QLabel(tr("Python:"), this));
  m_python = new QLineEdit(QSettings().value("python/executable", "python").toString(), this);
  m_python->setToolTip(tr("The Python that has numpy and can import the librecam module. Scripts run in a "
                          "separate process, on a copy of the project."));
  top->addWidget(m_python, 1);
  layout->addLayout(top);
  const QString module = findPythonModuleDir();
  auto* hint = new QLabel(module.isEmpty()
                              ? tr("The librecam Python module was not found next to the application. Build it with "
                                   "-DLIBRECAM_BUILD_PYTHON=ON, or set python/module_dir in the settings.")
                              : tr("librecam module: %1").arg(QDir::toNativeSeparators(module)),
                          this);
  hint->setWordWrap(true);
  hint->setProperty("role", "caption");
  layout->addWidget(hint);
  layout->addWidget(new QLabel(tr("Code. `s` is a librecam.Session loaded with the current project; call keep() to hand "
                                  "it back to the window."),
                               this));
  m_code = new QPlainTextEdit(this);
  m_code->setPlaceholderText(tr("print(len(s.tracks()), 'tracks')\ns.solve()\nprint(s.health())"));
  m_code->setTabStopDistance(32);
  layout->addWidget(m_code, 2);
  auto* buttons = new QHBoxLayout();
  m_run = new QPushButton(tr("Run  (Ctrl+Enter)"), this);
  m_run->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_Return));
  m_stop = new QPushButton(tr("Stop"), this);
  m_stop->setEnabled(false);
  auto* openFile = new QPushButton(tr("Open script..."), this);
  auto* saveFile = new QPushButton(tr("Save script..."), this);
  buttons->addWidget(m_run);
  buttons->addWidget(m_stop);
  buttons->addStretch(1);
  buttons->addWidget(openFile);
  buttons->addWidget(saveFile);
  layout->addLayout(buttons);
  m_output = new QPlainTextEdit(this);
  m_output->setReadOnly(true);
  layout->addWidget(m_output, 1);

  connect(m_run, &QPushButton::clicked, this, [this] { runCode(); });
  connect(m_stop, &QPushButton::clicked, this, [this] {
    if (m_process != nullptr) {
      m_process->kill();
    }
  });
  connect(openFile, &QPushButton::clicked, this, [this] {
    const QString path = QFileDialog::getOpenFileName(this, tr("Open script"), scriptsDirectory(), "*.py");
    QFile f(path);
    if (!path.isEmpty() && f.open(QIODevice::ReadOnly)) {
      m_code->setPlainText(QString::fromUtf8(f.readAll()));
    }
  });
  connect(saveFile, &QPushButton::clicked, this, [this] {
    const QString path = QFileDialog::getSaveFileName(this, tr("Save script"), scriptsDirectory(), "*.py");
    if (!path.isEmpty()) {
      // The dialog has asked about replacing a file; the write goes through the output guard all the same (never an
      // input of an open sequence, never a link or a folder).
      const QByteArray text = m_code->toPlainText().toUtf8();
      const auto saved = librecam::write_file_guarded(
          std::filesystem::path(path.toStdWString()),
          std::string_view(text.constData(), static_cast<std::size_t>(text.size())), librecam::OutputKind::kAppOwned);
      if (!saved.ok()) {
        append(tr("the script was not saved: %1\n").arg(QString::fromStdString(saved.error().message)), true);
      }
    }
  });
}

void ScriptConsole::append(const QString& text, bool) {
  if (text.isEmpty()) {
    return;
  }
  m_output->moveCursor(QTextCursor::End);
  m_output->insertPlainText(text);
  m_output->moveCursor(QTextCursor::End);
}

void ScriptConsole::runCode() {
  static QTemporaryDir dir;  // lives for the session; each run overwrites its script
  if (!dir.isValid()) {
    append(tr("cannot make a temporary folder\n"), true);
    return;
  }
  const QString path = dir.path() + "/console.py";
  const QByteArray text = QByteArray(kPrelude) + m_code->toPlainText().toUtf8() + "\n";
  const auto written = librecam::write_file_guarded(
      std::filesystem::path(path.toStdWString()),
      std::string_view(text.constData(), static_cast<std::size_t>(text.size())), librecam::OutputKind::kAppOwned);
  if (!written.ok()) {
    append(tr("cannot write the script: %1\n").arg(QString::fromStdString(written.error().message)), true);
    return;
  }
  start(path);
}

void ScriptConsole::runFile(const QString& path) {
  show();
  raise();
  start(path);
}

void ScriptConsole::start(const QString& scriptPath) {
  if (m_process != nullptr) {
    append(tr("a script is already running\n"), true);
    return;
  }
  static QTemporaryDir dir;
  if (!dir.isValid()) {
    append(tr("cannot make a temporary folder\n"), true);
    return;
  }
  const QString project = dir.path() + "/project.json";
  m_resultPath = dir.path() + "/result.json";
  (void)librecam::remove_own_file(std::filesystem::path(m_resultPath.toStdWString()), librecam::OutputKind::kAppOwned);
  if (!m_saveProject(project)) {
    append(tr("the project could not be saved for the script\n"), true);
    return;
  }
  QSettings().setValue("python/executable", m_python->text());
  m_process = new QProcess(this);
  QProcessEnvironment env = QProcessEnvironment::systemEnvironment();
  env.insert("LIBRECAM_PROJECT", project);
  env.insert("LIBRECAM_RESULT", m_resultPath);
  const QString module = findPythonModuleDir();
  if (!module.isEmpty()) {
    const QString old = env.value("PYTHONPATH");
    env.insert("PYTHONPATH", old.isEmpty() ? module : module + QDir::listSeparator() + old);
  }
  env.insert("PYTHONUNBUFFERED", "1");
  m_process->setProcessEnvironment(env);
  m_process->setProcessChannelMode(QProcess::MergedChannels);
  connect(m_process, &QProcess::readyRead, this,
          [this] { append(QString::fromLocal8Bit(m_process->readAll())); });
  connect(m_process, &QProcess::errorOccurred, this, [this](QProcess::ProcessError e) {
    if (e == QProcess::FailedToStart) {
      append(tr("could not start '%1': is Python installed, and is the path above right?\n").arg(m_python->text()), true);
    }
  });
  connect(m_process, &QProcess::finished, this, [this](int code, QProcess::ExitStatus status) {
    append(status == QProcess::NormalExit
               ? tr("\n[finished, exit code %1]\n").arg(code)
               : tr("\n[stopped or crashed]\n"));
    m_process->deleteLater();
    m_process = nullptr;
    m_run->setEnabled(true);
    m_stop->setEnabled(false);
    if (QFileInfo::exists(m_resultPath) &&
        QMessageBox::question(this, tr("Script result"),
                              tr("The script handed a project back. Open it in the window?\n(The project you have "
                                 "open now is not changed on disk.)")) == QMessageBox::Yes) {
      emit resultReady(m_resultPath);
    }
  });
  m_run->setEnabled(false);
  m_stop->setEnabled(true);
  append(tr("> %1 %2\n").arg(m_python->text(), QFileInfo(scriptPath).fileName()));
  m_process->start(m_python->text(), {"-u", scriptPath});
}

}  // namespace LibreCam
