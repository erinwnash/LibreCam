#pragma once

// Script writers for the three packages; private to the export library.

#include <string>

#include "librecam/export/dcc.hpp"

namespace librecam {

/// `header` is the export report as comment lines in the script's own comment style.
[[nodiscard]] std::string emit_blender(const DccCamera& cam, const std::string& header,
                                       const std::string& lens_note);
[[nodiscard]] std::string emit_maya(const DccCamera& cam, const std::string& header,
                                    const std::string& lens_note);
[[nodiscard]] std::string emit_houdini(const DccCamera& cam, const std::string& header,
                                       const std::string& lens_note);

}  // namespace librecam
