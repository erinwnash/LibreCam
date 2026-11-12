#include "main_window.hpp"

#include <QLabel>
#include <QVBoxLayout>
#include <QWidget>

namespace LibreCam {

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
  auto* central = new QWidget(this);
  auto* layout = new QVBoxLayout(central);

  m_statusLabel = new QLabel(QString::fromUtf8(librecam::version().data()), central);
  layout->addWidget(m_statusLabel);

  setCentralWidget(central);
}

QString MainWindow::title() const {
  return windowTitle();
}

}  // namespace LibreCam
