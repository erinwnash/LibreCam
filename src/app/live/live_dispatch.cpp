#include "live/live_dispatch.hpp"

#include <random>

namespace librecam::live {

namespace {

nlohmann::json error_response(const nlohmann::json& id, int code, const std::string& message) {
  return {{"jsonrpc", "2.0"}, {"id", id}, {"error", {{"code", code}, {"message", message}}}};
}

/// Constant-time comparison, so the answer time says nothing about how much of a guessed token was right.
bool same_token(const std::string& a, const std::string& b) {
  if (a.size() != b.size()) {
    return false;
  }
  unsigned char diff = 0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    diff |= static_cast<unsigned char>(a[i] ^ b[i]);
  }
  return diff == 0;
}

}  // namespace

Dispatcher::Dispatcher(std::string token) : token_(std::move(token)) {}

void Dispatcher::add(const std::string& name, Method method) {
  methods_[name] = std::move(method);
}

bool Dispatcher::has(const std::string& name) const {
  return methods_.contains(name);
}

nlohmann::json Dispatcher::describe() const {
  nlohmann::json out = nlohmann::json::array();
  out.push_back({{"name", "hello"},
                 {"description", "Opens the connection: the token from the connection file."},
                 {"params", {{"type", "object"}, {"properties", {{"token", {{"type", "string"}}}}}, {"required", {"token"}}}}});
  out.push_back({{"name", "methods"},
                 {"description", "Every method with its description and parameters."},
                 {"params", {{"type", "object"}}}});
  for (const auto& [name, m] : methods_) {
    out.push_back({{"name", name}, {"description", m.description}, {"params", m.params}});
  }
  return out;
}

std::string Dispatcher::handle_line(const std::string& line, Peer& peer) const {
  nlohmann::json request;
  try {
    request = nlohmann::json::parse(line);
  } catch (const nlohmann::json::exception& e) {
    return error_response(nullptr, kParseError, std::string("not JSON: ") + e.what()).dump();
  }
  const bool notification = request.is_object() && !request.contains("id");
  nlohmann::json response = handle(request, peer);
  return notification ? std::string() : response.dump();
}

nlohmann::json Dispatcher::handle(const nlohmann::json& request, Peer& peer) const {
  if (!request.is_object() || request.value("jsonrpc", std::string()) != "2.0" || !request.contains("method") ||
      !request["method"].is_string()) {
    return error_response(request.is_object() && request.contains("id") ? request["id"] : nlohmann::json(nullptr),
                          kInvalidRequest, "a request is {\"jsonrpc\": \"2.0\", \"id\": ..., \"method\": ..., \"params\": {...}}");
  }
  const nlohmann::json id = request.contains("id") ? request["id"] : nlohmann::json(nullptr);
  const std::string method = request["method"].get<std::string>();
  const nlohmann::json params = request.contains("params") ? request["params"] : nlohmann::json::object();
  if (!params.is_object()) {
    return error_response(id, kInvalidParams, "params must be an object");
  }
  if (method == "hello") {
    const std::string token = params.value("token", std::string());
    if (!same_token(token, token_)) {
      peer.authenticated = false;
      return error_response(id, kNotAuthenticated, "the token is not this window's");
    }
    peer.authenticated = true;
    return {{"jsonrpc", "2.0"}, {"id", id}, {"result", {{"protocol", 1}, {"app", "LibreCam"}}}};
  }
  if (!peer.authenticated) {
    return error_response(id, kNotAuthenticated, "say hello with the token from the connection file first");
  }
  if (method == "methods") {
    return {{"jsonrpc", "2.0"}, {"id", id}, {"result", describe()}};
  }
  const auto it = methods_.find(method);
  if (it == methods_.end()) {
    return error_response(id, kMethodNotFound, "no method \"" + method + "\" (see \"methods\")");
  }
  Result<nlohmann::json> result = Error{"not run"};
  try {
    result = it->second.run(params);
  } catch (const std::exception& e) {
    return error_response(id, kFailed, std::string("the method failed: ") + e.what());
  }
  if (!result.ok()) {
    return error_response(id, kFailed, result.error().message);
  }
  return {{"jsonrpc", "2.0"}, {"id", id}, {"result", result.value()}};
}

std::string make_token() {
  std::random_device device;
  std::string out;
  constexpr const char* kHex = "0123456789abcdef";
  for (int i = 0; i < 32; ++i) {
    out += kHex[device() % 16U];
  }
  return out;
}

}  // namespace librecam::live
