#include "romav2_bridge.hpp"

#include <QCoreApplication>
#include <QDir>
#include <QFileInfo>
#include <QProcess>
#include <QProcessEnvironment>
#include <QSettings>

#include <algorithm>
#include <optional>
#include <utility>
#include <vector>

#include "librecam/track/dense_tracks.hpp"

namespace LibreCam {

namespace {

constexpr const char* kScriptName = "librecam_romav2.py";
constexpr qsizetype kStderrKept = 4000;

/// Why the helper stopped, in words for the status bar: the last lines it wrote on stderr, with the
/// commonest cause (RoMaV2 or torch not installed in that Python) said plainly.
QString explain(const QString& python, const QByteArray& stderrTail, const QString& fallback) {
  const QString tail = QString::fromLocal8Bit(stderrTail).trimmed();
  if (tail.contains("No module named 'romav2'") || tail.contains("No module named 'torch'")) {
    return QCoreApplication::translate("RomaV2", "RoMaV2 is not installed in '%1'. Install it (see docs/user/romav2.md) "
                                                 "or choose the Python that has it in the Track dialog.")
        .arg(python);
  }
  const QStringList lines = tail.split('\n', Qt::SkipEmptyParts);
  const QString last = lines.isEmpty() ? QString() : lines.back().trimmed();
  return last.isEmpty() ? fallback : fallback + ": " + last;
}

}  // namespace

QString findRomaV2Script() {
  const QString saved = QSettings().value("romav2/script").toString();
  const QString app = QCoreApplication::applicationDirPath();
  QStringList candidates = {saved, app + "/romav2/" + kScriptName, app + "/../romav2/" + kScriptName};
#ifdef LIBRECAM_SOURCE_DIR
  candidates << QStringLiteral(LIBRECAM_SOURCE_DIR "/tools/romav2/") + kScriptName;
#endif
  for (const QString& c : candidates) {
    if (!c.isEmpty() && QFileInfo(c).isFile()) {
      return QDir::cleanPath(QFileInfo(c).absoluteFilePath());
    }
  }
  return {};
}

QString romaV2Python() {
  const QSettings settings;
  const QString own = settings.value("romav2/python").toString();
  if (!own.isEmpty()) {
    return own;
  }
  return settings.value("python/executable", "python").toString();
}

librecam::Session::DenseMatcher romaV2Matcher(RomaV2Options options) {
  return [options = std::move(options)](std::span<const librecam::track::GrayImage> frames, int first, int last,
                                        const librecam::Session::Progress& progress, const std::atomic<bool>* cancel)
             -> librecam::Result<std::vector<librecam::track::DenseTrack>> {
    using librecam::Error;
    namespace tr = librecam::track;
    if (options.script.isEmpty()) {
      return Error{"the RoMaV2 bridge script (librecam_romav2.py) was not found next to LibreCam"};
    }
    tr::DenseRequest request;
    const tr::GrayImage* reference = nullptr;
    for (int f = first; f <= last && f < static_cast<int>(frames.size()); ++f) {
      const tr::GrayImage& img = frames[static_cast<std::size_t>(f)];
      if (img.pixels.empty()) {
        continue;  // a frame that could not be read: the tracks bridge over it
      }
      if (reference == nullptr) {
        reference = &img;
        request.width = img.width;
        request.height = img.height;
      }
      if (img.width == request.width && img.height == request.height) {
        request.frames.push_back(f);
      }
    }
    if (request.frames.size() < 2) {
      return Error{"RoMaV2 needs at least two frames"};
    }
    request.target = options.target;
    request.min_distance_px = options.min_distance_px;
    request.min_track_length = options.min_track_length;
    request.setting = options.setting;
    request.fb_px = std::max(1.0, request.width / 1920.0);
    const auto [lo, hi] = tr::matcher_levels(*reference);

    QProcess process;
    QProcessEnvironment env = QProcessEnvironment::systemEnvironment();
    env.insert("PYTHONUNBUFFERED", "1");
    process.setProcessEnvironment(env);
    process.setProcessChannelMode(QProcess::SeparateChannels);
    process.start(options.python, {"-u", options.script});
    if (!process.waitForStarted(30000)) {
      return Error{QCoreApplication::translate("RomaV2", "could not start Python '%1' for RoMaV2: %2")
                       .arg(options.python, process.errorString())
                       .toStdString()};
    }
    if (progress) {
      progress("loading RoMaV2", -1.0);
    }

    QByteArray stdoutBuffer;
    QByteArray stderrTail;
    std::optional<std::vector<tr::DenseTrack>> tracks;
    std::optional<std::string> failure;
    const auto drain = [&] {
      stderrTail += process.readAllStandardError();
      if (stderrTail.size() > kStderrKept) {
        stderrTail = stderrTail.right(kStderrKept);
      }
      stdoutBuffer += process.readAllStandardOutput();
      qsizetype end = 0;
      while ((end = stdoutBuffer.indexOf('\n')) >= 0) {
        const QByteArray line = stdoutBuffer.left(end).trimmed();
        stdoutBuffer.remove(0, end + 1);
        if (line.isEmpty()) {
          continue;
        }
        auto event = tr::parse_dense_event(std::string_view(line.constData(), static_cast<std::size_t>(line.size())));
        if (!event.ok()) {
          failure = event.error().message;
          continue;
        }
        switch (event.value().kind) {
          case tr::DenseEvent::Kind::kReady:
            if (progress) {
              progress("RoMaV2 on " + event.value().message, 0.0);
            }
            break;
          case tr::DenseEvent::Kind::kProgress:
            if (progress && event.value().total > 0) {
              progress("RoMaV2 tracking", static_cast<double>(event.value().done) / event.value().total);
            }
            break;
          case tr::DenseEvent::Kind::kTracks:
            tracks = std::move(event.value().tracks);
            break;
          case tr::DenseEvent::Kind::kError:
            failure = event.value().message;
            break;
        }
      }
    };
    const auto cancelled = [&] { return cancel != nullptr && cancel->load(); };
    const auto stop = [&] {
      process.kill();
      process.waitForFinished(5000);
    };

    // The request, then the frames. Writing waits for the helper to take each frame (it reads one, matches
    // it, then asks for the next), so at most a frame or two sit in the pipe.
    process.write(QByteArray::fromStdString(tr::dense_request(request)));
    for (const int f : request.frames) {
      const std::vector<unsigned char> bytes = tr::matcher_bytes(frames[static_cast<std::size_t>(f)], lo, hi);
      process.write(reinterpret_cast<const char*>(bytes.data()), static_cast<qint64>(bytes.size()));
      while (process.bytesToWrite() > 0 && process.state() == QProcess::Running && !failure) {
        process.waitForBytesWritten(200);
        drain();
        if (cancelled()) {
          stop();
          return librecam::cancelled_error();
        }
      }
      if (process.state() != QProcess::Running || failure) {
        break;
      }
    }
    process.closeWriteChannel();
    while (process.state() == QProcess::Running && !tracks && !failure) {
      process.waitForReadyRead(200);
      drain();
      if (cancelled()) {
        stop();
        return librecam::cancelled_error();
      }
    }
    process.waitForFinished(10000);
    drain();
    if (process.state() == QProcess::Running) {
      stop();
    }
    if (failure) {
      return Error{explain(options.python, stderrTail, QString::fromStdString("RoMaV2: " + *failure)).toStdString()};
    }
    if (!tracks) {
      return Error{explain(options.python, stderrTail,
                           QCoreApplication::translate("RomaV2", "RoMaV2 stopped without handing back tracks"))
                       .toStdString()};
    }
    return std::move(*tracks);
  };
}

}  // namespace LibreCam
