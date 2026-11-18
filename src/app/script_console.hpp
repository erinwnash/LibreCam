#pragma once

// Script console and Scripts menu support (PAR-80, PAR-81). Scripts are Python files that use the
// `librecam` module (Session bindings). They run in a separate Python process (argv spawning, no
// shell), so a script that hangs or crashes cannot take the window down, and the window and the
// script never touch the same Session at once: the script gets a copy of the project, and offers a
// result file the window can open when the script finishes.
//
// Environment given to a script:
//   LIBRECAM_PROJECT  the current project, saved to a temporary file
//   LIBRECAM_RESULT   where the script may write a project for the window to open
//   PYTHONPATH        extended with the folder holding the librecam module, when it is found

#include <QDialog>
#include <QString>
#include <QStringList>
#include <functional>

class QLineEdit;
class QPlainTextEdit;
class QProcess;
class QPushButton;

namespace LibreCam {

/// The folder holding the built `librecam` Python module, searched next to the application and in
/// the build layout; empty when not found.
[[nodiscard]] QString findPythonModuleDir();

/// Folder of user scripts (created on demand), listed in the Scripts menu.
[[nodiscard]] QString scriptsDirectory();

class ScriptConsole : public QDialog {
  Q_OBJECT

 public:
  /// `saveProject` writes the current project to the given path and returns whether it worked.
  explicit ScriptConsole(std::function<bool(const QString&)> saveProject, QWidget* parent = nullptr);

  /// Runs an existing script file (from the Scripts menu) and shows its output here.
  void runFile(const QString& path);

 signals:
  /// A script wrote a project to LIBRECAM_RESULT and the person wants it opened.
  void resultReady(const QString& path);

 private:
  void runCode();
  void start(const QString& scriptPath);
  void append(const QString& text, bool error = false);

  std::function<bool(const QString&)> m_saveProject;
  QLineEdit* m_python = nullptr;
  QPlainTextEdit* m_code = nullptr;
  QPlainTextEdit* m_output = nullptr;
  QPushButton* m_run = nullptr;
  QPushButton* m_stop = nullptr;
  QProcess* m_process = nullptr;
  QString m_resultPath;
};

}  // namespace LibreCam
