#include "report/report_dialog.hpp"

#include <QApplication>
#include <QCheckBox>
#include <QClipboard>
#include <QComboBox>
#include <QDate>
#include <QDialogButtonBox>
#include <QDir>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProgressDialog>
#include <QPushButton>
#include <QStackedWidget>
#include <QStandardPaths>
#include <QVBoxLayout>

#include <atomic>
#include <filesystem>
#include <chrono>
#include <future>

#include "librecam/report/probes.hpp"
#include "librecam/report/report.hpp"
#include "report/report_session.hpp"
#include "session/session.hpp"

namespace {

using nlohmann::json;
namespace report = librecam::report;

QString categoryLabel(const std::string& c) {
  if (c == "tracking") return QObject::tr("Tracking (tracks jump, drift or stop)");
  if (c == "solve") return QObject::tr("Solve (fails, or the camera comes out wrong)");
  if (c == "lens") return QObject::tr("Lens distortion");
  if (c == "export") return QObject::tr("Export");
  if (c == "crash") return QObject::tr("A crash");
  if (c == "performance") return QObject::tr("Slow");
  if (c == "interface") return QObject::tr("The interface");
  return QObject::tr("Something else");
}

}  // namespace

ReportDialog::ReportDialog(librecam::Session& session, const report::FlightRecorder& recorder, int frame,
                           std::vector<int> trackers, json crash, QWidget* parent)
    : QDialog(parent),
      m_session(session),
      m_recorder(recorder),
      m_frame(frame),
      m_trackers(std::move(trackers)),
      m_crash(std::move(crash)) {
  setWindowTitle(tr("Report a problem"));
  resize(640, 560);
  auto* outer = new QVBoxLayout(this);
  m_pages = new QStackedWidget(this);
  outer->addWidget(m_pages);

  // ---- Page 1: what happened ----
  auto* ask = new QWidget(m_pages);
  auto* form = new QFormLayout(ask);
  auto* intro = new QLabel(
      tr("A problem report is one file you e-mail to the LibreCam developers yourself (%1). LibreCam sends "
         "nothing.\n"
         "It holds no pixels of your plates and no names: tracks, the solve and the match scores at the frames that "
         "look wrong, with tracker names replaced by numbers and paths and notes left out. You see what it holds "
         "before you save it.")
          .arg(QString::fromUtf8(report::report_contact().data(), static_cast<int>(report::report_contact().size()))),
      ask);
  intro->setWordWrap(true);
  form->addRow(intro);

  m_category = new QComboBox(ask);
  for (std::string_view c : report::kCategories) {
    m_category->addItem(categoryLabel(std::string(c)), QString::fromUtf8(c.data(), static_cast<int>(c.size())));
  }
  if (!m_crash.empty()) {
    m_category->setCurrentIndex(m_category->findData(QStringLiteral("crash")));
  }
  form->addRow(tr("What went wrong"), m_category);

  m_aboutFrame = new QCheckBox(tr("It shows on frame %1").arg(m_frame), ask);
  m_aboutFrame->setChecked(m_session.has_sequence());
  m_aboutFrame->setEnabled(m_session.has_sequence());
  form->addRow(QString(), m_aboutFrame);
  m_aboutTrackers = new QCheckBox(tr("It is about the %n selected tracker(s)", "", static_cast<int>(m_trackers.size())), ask);
  m_aboutTrackers->setChecked(!m_trackers.empty());
  m_aboutTrackers->setEnabled(!m_trackers.empty());
  form->addRow(QString(), m_aboutTrackers);

  m_description = new QPlainTextEdit(ask);
  m_description->setPlaceholderText(tr("What you did and what you expected (optional)"));
  form->addRow(tr("Description"), m_description);
  auto* careful = new QLabel(tr("Please leave client, show and shot names out of the description: paths and e-mail "
                                "addresses are taken out, other words go in as you write them."),
                             ask);
  careful->setWordWrap(true);
  careful->setEnabled(false);
  form->addRow(QString(), careful);

  m_measure = new QCheckBox(tr("Measure the frames that look wrong (reads the plates on this machine; only match "
                               "scores and a few numbers per pattern go in)"),
                            ask);
  m_measure->setChecked(m_session.has_sequence());
  m_measure->setEnabled(m_session.has_sequence());
  form->addRow(QString(), m_measure);
  m_probe = new QCheckBox(tr("Also track those frames again with other settings, on this machine (slower; only "
                             "the results go in)"),
                          ask);
  m_probe->setEnabled(m_session.has_sequence());
  form->addRow(QString(), m_probe);
  m_randomise = new QCheckBox(tr("Move, turn and scale the solved scene at random (hides the layout of the set; "
                                 "leaves out ground, survey points and dummies)"),
                              ask);
  form->addRow(QString(), m_randomise);
  m_withCrash = new QCheckBox(tr("Include the crash trace of the last run (function names only)"), ask);
  m_withCrash->setChecked(!m_crash.empty());
  m_withCrash->setVisible(!m_crash.empty());
  form->addRow(QString(), m_withCrash);

  auto* askButtons = new QDialogButtonBox(ask);
  auto* makeButton = askButtons->addButton(tr("Make the report"), QDialogButtonBox::AcceptRole);
  askButtons->addButton(QDialogButtonBox::Cancel);
  connect(makeButton, &QPushButton::clicked, this, &ReportDialog::make);
  connect(askButtons, &QDialogButtonBox::rejected, this, &QDialog::reject);
  form->addRow(askButtons);
  m_pages->addWidget(ask);

  // ---- Page 2: what it holds ----
  auto* show = new QWidget(m_pages);
  auto* v = new QVBoxLayout(show);
  v->addWidget(new QLabel(tr("The report holds:"), show));
  m_summary = new QPlainTextEdit(show);
  m_summary->setReadOnly(true);
  v->addWidget(m_summary, 1);
  m_sizeNote = new QLabel(show);
  m_sizeNote->setWordWrap(true);
  v->addWidget(m_sizeNote);
  auto* showButtons = new QDialogButtonBox(show);
  auto* back = showButtons->addButton(tr("Back"), QDialogButtonBox::ResetRole);
  auto* everything = showButtons->addButton(tr("Show everything"), QDialogButtonBox::HelpRole);
  auto* saveButton = showButtons->addButton(tr("Save..."), QDialogButtonBox::AcceptRole);
  showButtons->addButton(QDialogButtonBox::Cancel);
  connect(back, &QPushButton::clicked, this, [this] { m_pages->setCurrentIndex(0); });
  connect(everything, &QPushButton::clicked, this, &ReportDialog::showEverything);
  connect(saveButton, &QPushButton::clicked, this, &ReportDialog::save);
  connect(showButtons, &QDialogButtonBox::rejected, this, &QDialog::reject);
  v->addWidget(showButtons);
  m_pages->addWidget(show);
}

void ReportDialog::make() {
  report::ReportInput in = report::session_report_input(m_session, m_measure->isChecked() || m_probe->isChecked());
  const report::FrameSource frames = in.frames;
  if (!m_measure->isChecked()) {
    in.frames = nullptr;
  }
  in.problem.category = m_category->currentData().toString().toStdString();
  in.problem.description = m_description->toPlainText().toStdString();
  if (m_aboutFrame->isChecked()) {
    in.problem.frame = m_frame;
  }
  if (m_aboutTrackers->isChecked()) {
    in.problem.trackers = m_trackers;
  }
  in.environment.qt = qVersion();
  in.events = &m_recorder;
  if (m_withCrash->isChecked()) {
    in.crash = m_crash;
  }
  report::ReportOptions options;
  options.randomise_world = m_randomise->isChecked();
  const bool probe = m_probe->isChecked();

  // The work runs beside the window so it keeps drawing; this dialog stays modal, so nothing changes the project.
  std::atomic<bool> cancel{false};
  auto work = std::async(std::launch::async, [&]() -> librecam::Result<json> {
    if (probe && frames) {
      report::ProbeOptions po;
      po.cancel = &cancel;
      in.probes = json::array({report::run_retrack_probe(*in.project, frames, in.errors, po)});
    }
    return report::build_report(in, options);
  });
  QProgressDialog busy(tr("Making the report on this machine..."), tr("Cancel"), 0, 0, this);
  busy.setWindowModality(Qt::WindowModal);
  busy.setMinimumDuration(300);
  connect(&busy, &QProgressDialog::canceled, this, [&cancel] { cancel = true; });
  while (work.wait_for(std::chrono::milliseconds(30)) != std::future_status::ready) {
    QApplication::processEvents(QEventLoop::AllEvents, 30);
  }
  busy.reset();
  auto made = work.get();
  if (!made.ok()) {
    QMessageBox::warning(this, tr("Report a problem"), tr("The report could not be made: %1")
                                                           .arg(QString::fromStdString(made.error().message)));
    return;
  }
  m_report = std::move(made.value());
  m_summary->setPlainText(QString::fromStdString(report::describe_report(m_report)));
  m_sizeNote->setText(tr("\"Show everything\" shows every byte of it. Saved, it is a gzip file: any unzip tool opens "
                         "it as plain text."));
  m_pages->setCurrentIndex(1);
}

void ReportDialog::showEverything() {
  QDialog all(this);
  all.setWindowTitle(tr("Everything in the report"));
  all.resize(820, 640);
  auto* v = new QVBoxLayout(&all);
  auto* text = new QPlainTextEdit(&all);
  text->setReadOnly(true);
  text->setLineWrapMode(QPlainTextEdit::NoWrap);
  text->setPlainText(QString::fromStdString(m_report.dump(1)));
  v->addWidget(text);
  auto* close = new QDialogButtonBox(QDialogButtonBox::Close, &all);
  connect(close, &QDialogButtonBox::rejected, &all, &QDialog::reject);
  v->addWidget(close);
  all.exec();
}

void ReportDialog::save() {
  const QString name = QStringLiteral("librecam-report-%1-%2%3")
                           .arg(QDate::currentDate().toString(QStringLiteral("yyyyMMdd")),
                                QString::fromStdString(m_report.value("report_id", std::string("x"))).left(8),
                                QString::fromUtf8(report::kReportExtension.data(),
                                                  static_cast<int>(report::kReportExtension.size())));
  const QString start = QDir(QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).filePath(name);
  const QString path = QFileDialog::getSaveFileName(this, tr("Save the problem report"), start,
                                                    tr("Problem reports (*.lcreport)"));
  if (path.isEmpty()) {
    return;
  }
  const auto written = report::write_report(std::filesystem::path(path.toStdWString()), m_report);
  if (!written.ok()) {
    QMessageBox::warning(this, tr("Report a problem"),
                         tr("Not saved: %1").arg(QString::fromStdString(written.error().message)));
    return;
  }
  const QString contact = QString::fromUtf8(report::report_contact().data(),
                                            static_cast<int>(report::report_contact().size()));
  QMessageBox done(QMessageBox::Information, tr("Report a problem"),
                   tr("Saved %1.\n\nPlease e-mail this file to %2, attached, with a line about what you were doing. "
                      "LibreCam has not sent it anywhere.")
                       .arg(QDir::toNativeSeparators(path), contact),
                   QMessageBox::Ok, this);
  QPushButton* copy = done.addButton(tr("Copy the address"), QMessageBox::ActionRole);
  done.setTextInteractionFlags(Qt::TextSelectableByMouse);
  done.exec();
  if (done.clickedButton() == copy) {
    QApplication::clipboard()->setText(contact);
  }
  accept();
}
