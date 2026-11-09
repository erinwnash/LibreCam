#include "librecam/version.hpp"

#ifndef LIBRECAM_VERSION
#error "LIBRECAM_VERSION must be defined by the build system"
#endif

namespace librecam {

std::string_view version() noexcept {
  return LIBRECAM_VERSION;
}

}  // namespace librecam
