#pragma once

#include <QObject>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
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

  /// A new sequence or a new look: drops what the store holds and renders with `renderer` from now
  /// on. An empty renderer stops prefetching (used while the undistorted picture is shown).
  void configure(int first, int last, Renderer renderer, int current);
  /// The playhead moved.
  void setCurrent(int frame);
  /// Stops work and waits for the frame in flight, so the session can be changed safely.
  void stop();

 signals:
  /// A frame was stored.
  void frameReady(int frame);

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
