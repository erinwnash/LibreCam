#include "librecam/provenance.hpp"

namespace librecam {

const char* to_string(Provenance provenance) {
  switch (provenance) {
    case Provenance::kMeasured:
      return "measured";
    case Provenance::kCommunity:
      return "community";
    case Provenance::kFamily:
      return "family";
    case Provenance::kGeneric:
      return "generic";
    case Provenance::kSolved:
      return "solved";
    case Provenance::kEstimated:
      return "estimated";
  }
  return "estimated";
}

Result<Provenance> parse_provenance(std::string_view text) {
  for (const Provenance s : {Provenance::kMeasured, Provenance::kCommunity, Provenance::kFamily,
                             Provenance::kGeneric, Provenance::kSolved, Provenance::kEstimated}) {
    if (text == to_string(s)) {
      return s;
    }
  }
  return Error{"provenance must be one of measured, community, family, generic, solved, estimated"};
}

}  // namespace librecam
