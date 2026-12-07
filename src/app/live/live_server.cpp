#include "live/live_server.hpp"

#include <QCoreApplication>
#include <QHostAddress>
#include <QStandardPaths>
#include <QTcpServer>
#include <QTcpSocket>
#include <nlohmann/json.hpp>

#include "librecam/output_guard.hpp"

#if !defined(_WIN32)
#include <sys/stat.h>
#endif

namespace LibreCam {

namespace {

/// A request line longer than this is not a request: the connection is closed rather than the memory filled.
constexpr qsizetype kMaxLine = 64 * 1024 * 1024;

}  // namespace

LiveServer::LiveServer(QObject* parent)
    : QObject(parent), m_dispatcher(std::make_unique<librecam::live::Dispatcher>(librecam::live::make_token())) {}

LiveServer::~LiveServer() {
  stop();
}

std::filesystem::path LiveServer::connectionFile() {
  const QString dir = QStandardPaths::writableLocation(QStandardPaths::AppConfigLocation);
  return std::filesystem::path(dir.toStdWString()) / "live-connection.json";
}

bool LiveServer::running() const {
  return m_server != nullptr && m_server->isListening();
}

quint16 LiveServer::port() const {
  return running() ? m_server->serverPort() : 0;
}

librecam::Status LiveServer::start() {
  if (running()) {
    return librecam::ok_status();
  }
  // A fresh token for every start: a file left from before opens nothing.
  m_dispatcher->reset_token(librecam::live::make_token());
  const std::string token = m_dispatcher->token();
  m_server = new QTcpServer(this);
  if (!m_server->listen(QHostAddress::LocalHost, 0)) {
    const QString why = m_server->errorString();
    delete m_server;
    m_server = nullptr;
    return librecam::Error{"could not listen on this computer: " + why.toStdString()};
  }
  connect(m_server, &QTcpServer::newConnection, this, &LiveServer::accept);

  const std::filesystem::path file = connectionFile();
  std::error_code ec;
  std::filesystem::create_directories(file.parent_path(), ec);
#if !defined(_WIN32)
  // The settings folder is the person's alone before the token is written into it, so the file is never readable by
  // others, not even between being written and the chmod below.
  ::chmod(file.parent_path().c_str(), S_IRWXU);
#endif
  const nlohmann::json info = {{"port", m_server->serverPort()},
                               {"token", token},
                               {"pid", QCoreApplication::applicationPid()},
                               {"protocol", 1}};
  if (const librecam::Status written = librecam::write_file_guarded(file, info.dump(2), librecam::OutputKind::kAppOwned);
      !written.ok()) {
    stop();
    return librecam::Error{"could not write the connection file " + file.string() + ": " + written.error().message};
  }
#if !defined(_WIN32)
  ::chmod(file.c_str(), S_IRUSR | S_IWUSR);  // the token is the person's alone (on Windows the profile folder is)
#endif
  return librecam::ok_status();
}

void LiveServer::stop() {
  for (auto& [socket, peer] : m_peers) {
    socket->disconnect(this);
    socket->abort();
    socket->deleteLater();
  }
  m_peers.clear();
  m_buffers.clear();
  if (m_server != nullptr) {
    m_server->close();
    m_server->deleteLater();
    m_server = nullptr;
    (void)librecam::remove_own_file(connectionFile(), librecam::OutputKind::kAppOwned);
    emit clientsChanged(0);
  }
}

void LiveServer::accept() {
  while (m_server != nullptr && m_server->hasPendingConnections()) {
    QTcpSocket* socket = m_server->nextPendingConnection();
    if (socket == nullptr) {
      break;
    }
    // Only this computer: listen() already binds the loopback address; refuse anything else all the same.
    if (!socket->peerAddress().isLoopback()) {
      socket->abort();
      socket->deleteLater();
      continue;
    }
    m_peers[socket] = {};
    m_buffers[socket] = {};
    connect(socket, &QTcpSocket::readyRead, this, [this, socket] { read(socket); });
    connect(socket, &QTcpSocket::disconnected, this, [this, socket] {
      m_peers.erase(socket);
      m_buffers.erase(socket);
      socket->deleteLater();
      emit clientsChanged(static_cast<int>(m_peers.size()));
    });
    emit clientsChanged(static_cast<int>(m_peers.size()));
  }
}

void LiveServer::read(QTcpSocket* socket) {
  const auto peer = m_peers.find(socket);
  if (peer == m_peers.end()) {
    return;
  }
  QByteArray& buffer = m_buffers[socket];
  buffer += socket->readAll();
  for (qsizetype end = buffer.indexOf('\n'); end >= 0; end = buffer.indexOf('\n')) {
    const QByteArray line = buffer.left(end).trimmed();
    buffer.remove(0, end + 1);
    if (line.isEmpty()) {
      continue;
    }
    const std::string answer = m_dispatcher->handle_line(line.toStdString(), peer->second);
    if (!answer.empty()) {
      socket->write(QByteArray::fromStdString(answer + "\n"));
    }
    if (m_peers.find(socket) == m_peers.end()) {
      return;  // a method closed the connection (the window quitting, say)
    }
  }
  if (buffer.size() > kMaxLine) {
    socket->abort();
  }
}

}  // namespace LibreCam
