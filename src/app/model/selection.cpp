// Implementation of the shared selection model (chunk S08 08I).

#include "model/selection.hpp"

namespace librecam {

std::optional<int> SelectionModel::selected_frame() const {
  return frame_ >= 0 ? std::optional<int>(frame_) : std::nullopt;
}

std::optional<int> SelectionModel::selected_track() const {
  return track_ >= 0 ? std::optional<int>(track_) : std::nullopt;
}

std::optional<int> SelectionModel::selected_point() const {
  return point_ >= 0 ? std::optional<int>(point_) : std::nullopt;
}

bool SelectionModel::has_selection() const noexcept {
  return frame_ >= 0 || track_ >= 0 || point_ >= 0;
}

void SelectionModel::select_frame(int frame) {
  if (frame == frame_) {
    return;
  }
  frame_ = frame;
  track_ = -1;
  point_ = -1;
  notify();
}

void SelectionModel::select_track(int track) {
  if (track == track_) {
    return;
  }
  frame_ = -1;
  track_ = track;
  point_ = -1;
  notify();
}

void SelectionModel::select_point(int id) {
  if (id == point_) {
    return;
  }
  frame_ = -1;
  track_ = -1;
  point_ = id;
  notify();
}

void SelectionModel::clear() {
  if (frame_ == -1 && track_ == -1 && point_ == -1) {
    return;
  }
  frame_ = -1;
  track_ = -1;
  point_ = -1;
  notify();
}

void SelectionModel::observe(Observer listener) {
  observers_.push_back(std::move(listener));
}

void SelectionModel::notify() {
  for (const auto& listener : observers_) {
    listener();
  }
}

}  // namespace librecam
