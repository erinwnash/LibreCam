#pragma once

// The live connection's transport: a TCP server on 127.0.0.1 only, on a port the system picks, that hands each line
// it receives to the dispatcher (live_dispatch.hpp) on the window's thread. While it runs, a connection file in the
// application's settings folder says where it is and holds the token (readable by the person's own account only):
//
//   { "port": 51234, "token": "...", "pid": 4321, "protocol": 1 }
//
// The bridge in tools/live reads it. Stopping the server (or quitting) removes the file.

#include <QObject>
#include <QString>
#include <filesystem>
#include <map>
#include <memory>

#include "live/live_dispatch.hpp"

class QTcpServer;
class QTcpSocket;

namespace LibreCam {

class LiveServer : public QObject {
  Q_OBJECT

 public:
  explicit LiveServer(QObject* parent = nullptr);
  ~LiveServer() override;

  /// The methods; add them before or after starting.
  [[nodiscard]] librecam::live::Dispatcher& dispatcher() {
    return *m_dispatcher;
  }

  /// Listens and writes the connection file. Errors say why (no port, the file could not be written).
  [[nodiscard]] librecam::Status start();
  void stop();
  [[nodiscard]] bool running() const;
  [[nodiscard]] quint16 port() const;
  /// Where the connection file is (whether or not the server runs).
  [[nodiscard]] static std::filesystem::path connectionFile();

 signals:
  /// A client connected or left: how many are connected now.
  void clientsChanged(int count);

 private:
  void accept();
  void read(QTcpSocket* socket);

  std::unique_ptr<librecam::live::Dispatcher> m_dispatcher;
  QTcpServer* m_server = nullptr;
  std::map<QTcpSocket*, librecam::live::Dispatcher::Peer> m_peers;
  std::map<QTcpSocket*, QByteArray> m_buffers;
};

}  // namespace LibreCam
