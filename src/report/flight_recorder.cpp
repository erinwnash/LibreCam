#include "librecam/report/flight_recorder.hpp"

#include <algorithm>

namespace librecam::report {

FlightRecorder::FlightRecorder(std::size_t capacity)
    : start_(std::chrono::steady_clock::now()), capacity_(std::max<std::size_t>(1, capacity)) {}

bool FlightRecorder::is_code(std::string_view text) {
  if (text.size() > 48) {
    return false;
  }
  return std::all_of(text.begin(), text.end(), [](char c) {
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '.' ||
           c == ':' || c == '-';
  });
}

nlohmann::json FlightRecorder::clean(const nlohmann::json& value, int depth) {
  if (value.is_number() || value.is_boolean() || value.is_null()) {
    return value;
  }
  if (value.is_string()) {
    const auto& text = value.get_ref<const std::string&>();
    return is_code(text) ? value : nlohmann::json("<text>");
  }
  if (depth >= 2) {
    return "<nested>";
  }
  if (value.is_array()) {
    nlohmann::json out = nlohmann::json::array();
    for (std::size_t i = 0; i < std::min<std::size_t>(32, value.size()); ++i) {
      out.push_back(clean(value[i], depth + 1));
    }
    return out;
  }
  if (value.is_object()) {
    nlohmann::json out = nlohmann::json::object();
    std::size_t n = 0;
    for (const auto& [key, item] : value.items()) {
      if (n++ >= 32) {
        break;
      }
      out[is_code(key) ? key : std::string("<key>")] = clean(item, depth + 1);
    }
    return out;
  }
  return nullptr;
}

void FlightRecorder::record(std::string_view kind, const nlohmann::json& fields) {
  Event event;
  event.t_ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start_).count();
  event.kind = is_code(kind) ? std::string(kind) : std::string("<text>");
  event.fields = fields.is_object() ? clean(fields) : nlohmann::json::object();
  const std::lock_guard lock(mutex_);
  events_.push_back(std::move(event));
  while (events_.size() > capacity_) {
    events_.pop_front();
    ++dropped_;
  }
}

nlohmann::json FlightRecorder::to_json() const {
  const std::lock_guard lock(mutex_);
  nlohmann::json out = nlohmann::json::array();
  for (const Event& e : events_) {
    out.push_back({{"t_ms", e.t_ms}, {"kind", e.kind}, {"fields", e.fields}});
  }
  return out;
}

std::size_t FlightRecorder::dropped() const {
  const std::lock_guard lock(mutex_);
  return dropped_;
}

std::size_t FlightRecorder::size() const {
  const std::lock_guard lock(mutex_);
  return events_.size();
}

}  // namespace librecam::report
