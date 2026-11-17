// "Save next version": the file name with its version number raised by one. A version is a v or V
// followed by digits (v1, v0001, V009); the digits keep their padding and the last one in the name
// is the one raised. A name without a version gets _v001. `taken` says which names are in use, and
// those are stepped over.

#pragma once

#include <functional>
#include <string>

namespace librecam {

/// `file_name` is a name without folders, with its extension (shot_v0003.json).
[[nodiscard]] std::string next_version_name(
    const std::string& file_name,
    const std::function<bool(const std::string&)>& taken = [](const std::string&) { return false; });

}  // namespace librecam
