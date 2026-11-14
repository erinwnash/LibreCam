#pragma once

#include <string>
#include <utility>
#include <variant>

namespace librecam {

/// Error carried by a failed Result. Messages are written for end users.
struct Error {
  std::string message;
};

struct Unit {};

/// Minimal value-or-error type (stand-in for std::expected until C++23 is baseline).
/// The core library returns Result from fallible operations instead of throwing.
template <typename T>
class Result {
 public:
  Result(T value) : data_(std::move(value)) {}      // NOLINT(google-explicit-constructor)
  Result(Error error) : data_(std::move(error)) {}  // NOLINT(google-explicit-constructor)

  bool ok() const {
    return std::holds_alternative<T>(data_);
  }
  explicit operator bool() const {
    return ok();
  }

  const T& value() const {
    return std::get<T>(data_);
  }
  T& value() {
    return std::get<T>(data_);
  }
  const Error& error() const {
    return std::get<Error>(data_);
  }

 private:
  std::variant<T, Error> data_;
};

/// A step the user stopped. Carried as an error with a code, so callers up the stack can tell a
/// cancel from a failure even when they prefix the message.
inline Error cancelled_error() {
  return Error{"cancelled [code: cancelled]"};
}
inline bool is_cancelled(const Error& error) {
  return error.message.find("[code: cancelled]") != std::string::npos;
}

/// Result for operations that return nothing on success.
using Status = Result<Unit>;

inline Status ok_status() {
  return Status(Unit{});
}

}  // namespace librecam
