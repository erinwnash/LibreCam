#pragma once

// Live connection protocol (Qt-free). A script or an AI assistant's MCP bridge (tools/live) drives the open window
// through it: JSON-RPC 2.0, one request per line, over a local connection the window opens only when the person turns
// it on (Scripts > Live Connection). The first request must be "hello" with the token from the connection file, which
// only the person's own account can read; anything else before that is refused.
//
// Methods are registered by the window: each takes the request's params (an object) and answers a JSON value or an
// error. They run on the window's thread, against the project that is open, so what they change is what the person
// sees, with undo where the window has it. Built in: "hello" and "methods" (every method with its description and
// parameters).

#include <functional>
#include <map>
#include <nlohmann/json.hpp>
#include <string>

#include "librecam/result.hpp"

namespace librecam::live {

/// JSON-RPC error codes: the standard ones, and the protocol's own.
inline constexpr int kParseError = -32700;
inline constexpr int kInvalidRequest = -32600;
inline constexpr int kMethodNotFound = -32601;
inline constexpr int kInvalidParams = -32602;
inline constexpr int kNotAuthenticated = -32001;
inline constexpr int kFailed = -32000;  ///< The method ran and said no (its message says why).

struct Method {
  std::string description;
  nlohmann::json params = nlohmann::json::object();  ///< JSON Schema of the params object.
  std::function<Result<nlohmann::json>(const nlohmann::json& params)> run;
};

class Dispatcher {
 public:
  explicit Dispatcher(std::string token);

  /// A new token (every start of the server makes one, so a connection file left from before opens nothing). Peers
  /// that said hello with the old one stay connected; the server drops them when it stops.
  void reset_token(std::string token) {
    token_ = std::move(token);
  }
  [[nodiscard]] const std::string& token() const {
    return token_;
  }

  /// Adds (or replaces) a method. Names are "area.verb": "project.get", "menu.trigger".
  void add(const std::string& name, Method method);
  [[nodiscard]] bool has(const std::string& name) const;
  /// Every method: name, description, params schema; "hello" and "methods" included.
  [[nodiscard]] nlohmann::json describe() const;

  /// One connection's state: whether it has said hello with the right token.
  struct Peer {
    bool authenticated = false;
  };

  /// Answers one line (a JSON-RPC request) for `peer`: the response line, without the newline. A notification (no
  /// id) is run and answered with an empty string.
  [[nodiscard]] std::string handle_line(const std::string& line, Peer& peer) const;

 private:
  [[nodiscard]] nlohmann::json handle(const nlohmann::json& request, Peer& peer) const;
  std::string token_;
  std::map<std::string, Method> methods_;
};

/// A fresh random token (hex, 32 characters) for a connection file.
[[nodiscard]] std::string make_token();

}  // namespace librecam::live
