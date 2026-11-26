#pragma once

#include <string_view>

namespace librecam {

/// Semantic version of the core library, e.g. "0.0.2".
std::string_view version() noexcept;

}  // namespace librecam
