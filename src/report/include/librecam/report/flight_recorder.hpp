#pragma once

// The last few thousand things the program did, kept in memory and nowhere else, so a problem report can say what led
// up to a problem. Nothing is written or sent: the recorder only goes into a report the user makes and reads first.
//
// An event is a kind and a handful of fields. Fields hold numbers, flags and short codes only, never free text: a
// string that is not a short code (letters, digits and _ . : - up to 48 characters) is stored as "<text>", so a file
// name, a tracker name or an error message naming a path cannot get in, whatever the caller passes.

#include <chrono>
#include <cstddef>
#include <deque>
#include <mutex>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>

namespace librecam::report {

class FlightRecorder {
 public:
  explicit FlightRecorder(std::size_t capacity = 4000);

  /// Notes one event. Thread safe. `fields` should be an object; anything else is stored as no fields.
  void record(std::string_view kind, const nlohmann::json& fields = nlohmann::json::object());

  /// The events, oldest first: {"t_ms": time since the recorder started, "kind": ..., "fields": {...}}.
  [[nodiscard]] nlohmann::json to_json() const;
  /// How many events were dropped to stay within the capacity.
  [[nodiscard]] std::size_t dropped() const;
  [[nodiscard]] std::size_t size() const;

  /// The value as it is kept: numbers, booleans and null as they are, short codes as they are, other text as
  /// "<text>", arrays and objects (up to 32 entries, two levels) cleaned the same way.
  [[nodiscard]] static nlohmann::json clean(const nlohmann::json& value, int depth = 0);
  /// True for a string kept as it is.
  [[nodiscard]] static bool is_code(std::string_view text);

 private:
  struct Event {
    long long t_ms = 0;
    std::string kind;
    nlohmann::json fields;
  };
  mutable std::mutex mutex_;
  std::chrono::steady_clock::time_point start_;
  std::size_t capacity_;
  std::size_t dropped_ = 0;
  std::deque<Event> events_;
};

}  // namespace librecam::report
