#include "librecam/filmback.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

namespace librecam {

namespace {

// Common sensor formats by their generic names, nominal active areas in millimetres. `weight` is
// our rough guess at how often each turns up in match-move work; it only orders the candidates
// and every candidate built from this table is flagged estimated.
struct Format {
  const char* name;
  double width_mm;
  double height_mm;
  double weight;
};

constexpr std::array<Format, 8> kFormats = {{
    {.name = "Super 35", .width_mm = 24.89, .height_mm = 18.66, .weight = 0.30},
    {.name = "full frame 35 mm", .width_mm = 36.0, .height_mm = 24.0, .weight = 0.28},
    {.name = "APS-C", .width_mm = 23.6, .height_mm = 15.7, .weight = 0.14},
    {.name = "Four Thirds", .width_mm = 17.3, .height_mm = 13.0, .weight = 0.10},
    {.name = "1-inch type", .width_mm = 13.2, .height_mm = 8.8, .weight = 0.07},
    {.name = "Super 16", .width_mm = 12.52, .height_mm = 7.41, .weight = 0.04},
    {.name = "2/3-inch type", .width_mm = 8.8, .height_mm = 6.6, .weight = 0.04},
    {.name = "1/2.3-inch type", .width_mm = 6.17, .height_mm = 4.55, .weight = 0.03},
}};

constexpr double kFullFrameDiagonalMm = 43.2666;  // sqrt(36^2 + 24^2)

// Relative 1-sigma of the width by state, used for the prior.
constexpr double kKnownSigma = 0.002;
constexpr double kUserSigma = 0.02;
constexpr double kEstimatedSigma = 0.25;

bool positive(double v) {
  return std::isfinite(v) && v > 0.0;
}

bool unset_or_positive(const std::optional<double>& v) {
  return !v.has_value() || positive(*v);
}

}  // namespace

const char* to_string(FilmbackState state) {
  switch (state) {
    case FilmbackState::kKnown:
      return "known";
    case FilmbackState::kEstimated:
      return "estimated";
    case FilmbackState::kUser:
      return "user";
  }
  return "estimated";
}

Result<FilmbackState> parse_filmback_state(std::string_view text) {
  for (const FilmbackState state :
       {FilmbackState::kKnown, FilmbackState::kEstimated, FilmbackState::kUser}) {
    if (text == to_string(state)) {
      return state;
    }
  }
  return Error{"filmback state \"" + std::string(text) + "\" must be known, estimated or user"};
}

Filmback Filmback::known(double width_mm, double height_mm, std::string source) {
  Filmback f;
  f.width_mm_ = width_mm;
  f.height_mm_ = height_mm;
  f.state_ = FilmbackState::kKnown;
  f.source_ = std::move(source);
  return f;
}

Filmback Filmback::estimated(double width_mm, double height_mm, std::string source) {
  Filmback f;
  f.width_mm_ = width_mm;
  f.height_mm_ = height_mm;
  f.state_ = FilmbackState::kEstimated;
  f.source_ = std::move(source);
  return f;
}

Filmback Filmback::user(double width_mm, double height_mm) {
  Filmback f;
  f.width_mm_ = width_mm;
  f.height_mm_ = height_mm;
  f.state_ = FilmbackState::kUser;
  f.source_ = "entered by the user";
  return f;
}

Filmback Filmback::resized(double width_mm, double height_mm) const {
  Filmback f = *this;
  f.width_mm_ = width_mm;
  f.height_mm_ = height_mm;
  return f;
}

Result<Filmback> Filmback::confirmed_known(std::string evidence) const {
  if (evidence.empty()) {
    return Error{"confirming a filmback as known needs the evidence it rests on"};
  }
  Filmback f = *this;
  f.state_ = FilmbackState::kKnown;
  f.source_ = std::move(evidence);
  return f;
}

nlohmann::json filmback_to_json(const Filmback& filmback) {
  return {{"width_mm", filmback.width_mm()},
          {"height_mm", filmback.height_mm()},
          {"state", to_string(filmback.state())},
          {"source", filmback.source()}};
}

Result<Filmback> filmback_from_json(const nlohmann::json& json) {
  if (!json.is_object() || !json.contains("width_mm") || !json["width_mm"].is_number() ||
      !json.contains("height_mm") || !json["height_mm"].is_number()) {
    return Error{"filmback must be an object with numeric width_mm and height_mm"};
  }
  const double width = json["width_mm"].get<double>();
  const double height = json["height_mm"].get<double>();
  std::string source;
  if (json.contains("source")) {
    if (!json["source"].is_string()) {
      return Error{"filmback source must be a string"};
    }
    source = json["source"].get<std::string>();
  }
  FilmbackState state = FilmbackState::kEstimated;
  if (json.contains("state")) {
    if (!json["state"].is_string()) {
      return Error{"filmback state must be a string"};
    }
    const Result<FilmbackState> parsed = parse_filmback_state(json["state"].get<std::string>());
    if (!parsed.ok()) {
      return parsed.error();
    }
    state = parsed.value();
  }
  switch (state) {
    case FilmbackState::kKnown:
      return Filmback::known(width, height, std::move(source));
    case FilmbackState::kUser: {
      const Filmback user = Filmback::user(width, height);
      return user;
    }
    case FilmbackState::kEstimated:
      break;
  }
  return Filmback::estimated(width, height, std::move(source));
}

Result<std::vector<FilmbackCandidate>> candidate_filmbacks(const FilmbackHints& hints) {
  if (hints.image_width <= 0 || hints.image_height <= 0) {
    return Error{"filmback estimation needs the image size"};
  }
  if (!unset_or_positive(hints.sensor_width_mm) || !unset_or_positive(hints.sensor_height_mm) ||
      !unset_or_positive(hints.focal_length_mm) ||
      !unset_or_positive(hints.focal_length_35mm_equivalent) ||
      !unset_or_positive(hints.focal_plane_pixels_per_mm)) {
    return Error{"filmback hints must be positive numbers"};
  }
  const double aspect =
      static_cast<double>(hints.image_width) / static_cast<double>(hints.image_height);
  std::vector<FilmbackCandidate> out;

  if (hints.sensor_width_mm || hints.sensor_height_mm) {
    const double width =
        hints.sensor_width_mm ? *hints.sensor_width_mm : *hints.sensor_height_mm * aspect;
    const double height =
        hints.sensor_height_mm ? *hints.sensor_height_mm : *hints.sensor_width_mm / aspect;
    out.push_back({.filmback = Filmback::known(width, height, "sensor size in the clip metadata"),
                   .score = 1.0,
                   .reason = "The clip metadata states the sensor size."});
  }
  if (hints.focal_plane_pixels_per_mm) {
    const double width = hints.image_width / *hints.focal_plane_pixels_per_mm;
    out.push_back({.filmback = Filmback::estimated(width, width / aspect,
                                                   "focal plane resolution in the clip metadata"),
                   .score = 0.8,
                   .reason = "Derived from the focal plane resolution in the metadata, which "
                             "cameras do not always write accurately."});
  }
  if (hints.focal_length_mm && hints.focal_length_35mm_equivalent) {
    const double crop = *hints.focal_length_35mm_equivalent / *hints.focal_length_mm;
    const double diagonal = kFullFrameDiagonalMm / crop;
    const double height = diagonal / std::sqrt(1.0 + (aspect * aspect));
    out.push_back(
        {.filmback = Filmback::estimated(height * aspect, height, "35 mm equivalent focal length"),
         .score = 0.7,
         .reason = "Derived from the ratio of the 35 mm equivalent focal length to the "
                   "real one; the equivalent is rounded, so this is approximate."});
  }

  // Common formats, cropped to the image aspect, ranked by how well the aspect fits.
  std::vector<FilmbackCandidate> generic;
  double total = 0.0;
  for (const Format& format : kFormats) {
    const double format_aspect = format.width_mm / format.height_mm;
    const bool wider = aspect >= format_aspect;
    const double width = wider ? format.width_mm : format.height_mm * aspect;
    const double height = wider ? format.width_mm / aspect : format.height_mm;
    const double fit = 1.0 / (1.0 + std::abs(std::log(aspect / format_aspect)));
    const std::string name = format.name;
    generic.push_back({.filmback = Filmback::estimated(width, height, name + " (assumed)"),
                       .score = format.weight * fit,
                       .reason = "Assumes a " + name + " sensor cropped to the image aspect."});
    total += format.weight * fit;
  }
  // Generic guesses share at most half a point, so any metadata-based candidate outranks them.
  for (FilmbackCandidate& candidate : generic) {
    candidate.score *= 0.5 / total;
    out.push_back(std::move(candidate));
  }
  std::stable_sort(
      out.begin(), out.end(),
      [](const FilmbackCandidate& a, const FilmbackCandidate& b) { return a.score > b.score; });
  return out;
}

Result<Prior> filmback_width_prior(const Filmback& filmback) {
  if (!positive(filmback.width_mm())) {
    return Error{"filmback width must be a positive number of millimetres"};
  }
  double relative_sigma = kEstimatedSigma;
  Provenance provenance = Provenance::kEstimated;
  if (filmback.state() == FilmbackState::kKnown) {
    relative_sigma = kKnownSigma;
    provenance = Provenance::kMeasured;
  } else if (filmback.state() == FilmbackState::kUser) {
    relative_sigma = kUserSigma;
    provenance = Provenance::kMeasured;
  }
  const double sigma = relative_sigma * filmback.width_mm();
  Prior prior;
  prior.value = Eigen::VectorXd::Constant(1, filmback.width_mm());
  prior.covariance = Eigen::MatrixXd::Constant(1, 1, sigma * sigma);
  prior.provenance = provenance;
  return prior;
}

}  // namespace librecam
