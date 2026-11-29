#pragma once

#include <QObject>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "playback/frame_store.hpp"

namespace LibreCam {

// Fills a FrameStore in the background, nearest frames first, ahead of the playhead before behind it,
// so scrubbing and playback find their frames already decoded and colour managed. It starts the
// moment a renderer is set (on opening a sequence) and works until everything that fits in the
// store's budget is held. The renderer runs on the worker thread.
class FramePrefetcher : public QObject {
  Q_OBJECT

 public:
  using Renderer = std::function<std::shared_ptr<const DisplayFrame>(int frame)>;

  explicit FramePrefetcher(FrameStore& store, QObject* parent = nullptr);
  ~FramePrefetcher() override;

  /// A new range or a new look: renders frames in `look` with `renderer` from now on. The store keeps
  /// its primary frames (see FrameStore); only the user empties it. An empty renderer stops prefetching
  /// (used while the undistorted picture is shown).
  void configure(int first, int last, Renderer renderer, int current, const std::string& look);
  /// The playhead moved.
  void setCurrent(int frame);
  /// Stops work and waits for the frame in flight, so the session can be changed safely. Frames already
  /// held stay; one still in flight is refused.
  void stop();
  /// Whether it is still rendering frames (there are frames it wants and can make).
  [[nodiscard]] bool active();

 signals:
  /// A frame was stored.
  void frameReady(int frame);
  /// Nothing left to render for now (every wanted frame is held, or the budget is full).
  void idle();

 private:
  void run();

  FrameStore& store_;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::condition_variable idle_;
  Renderer renderer_;
  int first_ = 0;
  int last_ = -1;
  int current_ = 0;
  bool quit_ = false;
  bool working_ = false;  ///< A render is in flight.
  std::thread thread_;
};

}  // namespace LibreCam
