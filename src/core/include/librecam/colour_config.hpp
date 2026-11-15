#pragma once

// The one OpenColorIO configuration the tracker's proxies and the viewer both use, so a colour
// space picked in the window always exists when the tracker converts with it.
//
// It is OpenColorIO's built-in ACES Studio configuration (it ships inside the library, nothing is
// read from disk): it carries the common camera encodings (ARRI LogC, RED Log3G10, Sony S-Log3
// including Venice, Panasonic V-Log, Canon Log, Blackmagic Film and more). When that is not built
// into the library the built-in default is used instead. Cineon, which neither carries, is added.

#include <OpenColorIO/OpenColorIO.h>

#include <string_view>

namespace librecam {

/// Name of the added Cineon space (10-bit Kodak printing-density log, code 685 = diffuse white).
inline constexpr std::string_view kCineonSpace = "Cineon";

/// The shared configuration. Built once, immutable, safe to use from any thread; never null.
/// Throws OpenColorIO::Exception only when no built-in configuration can be created at all.
[[nodiscard]] OCIO_NAMESPACE::ConstConfigRcPtr colour_config();

}  // namespace librecam
