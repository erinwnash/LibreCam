#include <algorithm>
#include <cmath>
#include <utility>

#include "viewer/overlay.hpp"

namespace LibreCam {

std::optional<Hit> Overlay::hitTest(const Point2&, double, const OverlayContext&) const {
  return std::nullopt;
}

std::vector<Handle> Overlay::handlesOf(const std::string&) const {
  return {};
}

bool Overlay::dragHandle(const std::string&, const std::string&, const Point2&) {
  return false;
}

// ---- Registry --------------------------------------------------------------------------------

bool OverlayRegistry::registerOverlay(std::unique_ptr<Overlay> overlay) {
  if (!overlay || find(overlay->id()) != nullptr) {
    return false;
  }
  overlays_.push_back(std::move(overlay));
  return true;
}

bool OverlayRegistry::unregisterOverlay(const std::string& id) {
  const auto it = std::find_if(overlays_.begin(), overlays_.end(),
                               [&](const auto& o) { return o->id() == id; });
  if (it == overlays_.end()) {
    return false;
  }
  overlays_.erase(it);
  return true;
}

Overlay* OverlayRegistry::find(const std::string& id) {
  for (auto& o : overlays_) {
    if (o->id() == id) return o.get();
  }
  return nullptr;
}

const Overlay* OverlayRegistry::find(const std::string& id) const {
  for (const auto& o : overlays_) {
    if (o->id() == id) return o.get();
  }
  return nullptr;
}

std::vector<std::string> OverlayRegistry::ids() const {
  std::vector<std::string> out;
  for (const auto& o : overlays_) out.push_back(o->id());
  return out;
}

bool OverlayRegistry::setVisible(const std::string& id, bool visible) {
  Overlay* o = find(id);
  if (o == nullptr) return false;
  o->setVisible(visible);
  return true;
}

std::vector<DrawCommand> OverlayRegistry::drawAll(const OverlayContext& context) const {
  std::vector<DrawCommand> out;
  for (const auto& o : overlays_) {
    if (o->visible()) o->draw(context, out);
  }
  return out;
}

std::optional<Hit> OverlayRegistry::hitTestAll(const Point2& point, double tolerancePx,
                                               const OverlayContext& context) const {
  std::optional<Hit> body;
  for (auto it = overlays_.rbegin(); it != overlays_.rend(); ++it) {  // Topmost first.
    if (!(*it)->visible()) continue;
    const std::optional<Hit> hit = (*it)->hitTest(point, tolerancePx, context);
    if (!hit) continue;
    if (!hit->handleId.empty()) return hit;  // A handle beats any item body.
    if (!body) body = hit;
  }
  return body;
}

namespace {

double distance(const Point2& a, const Point2& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

DrawCommand line(Point2 a, Point2 b, std::string colour) {
  DrawCommand c;
  c.kind = DrawKind::kLine;
  c.a = a;
  c.b = b;
  c.colour = std::move(colour);
  return c;
}

DrawCommand rect(Point2 a, Point2 b, std::string colour) {
  DrawCommand c = line(a, b, std::move(colour));
  c.kind = DrawKind::kRect;
  return c;
}

DrawCommand circle(Point2 centre, double radius, std::string colour) {
  DrawCommand c;
  c.kind = DrawKind::kCircle;
  c.a = centre;
  c.radius = radius;
  c.colour = std::move(colour);
  return c;
}

// ---- Trackers --------------------------------------------------------------------------------

class TrackerOverlay final : public Overlay {
 public:
  TrackerOverlay(std::vector<TrackerMark> marks, std::function<void(const TrackerMark&)> onChange)
      : marks_(std::move(marks)), onChange_(std::move(onChange)) {}

  std::string id() const override {
    return "trackers";
  }
  std::string title() const override {
    return "Trackers";
  }

  void draw(const OverlayContext&, std::vector<DrawCommand>& out) const override {
    for (const TrackerMark& m : marks_) {
      const std::string colour = m.state == "idle" ? "idle" : m.state;
      out.push_back(rect({m.position.x - m.patternHalf, m.position.y - m.patternHalf},
                         {m.position.x + m.patternHalf, m.position.y + m.patternHalf}, colour));
      out.push_back(rect({m.position.x - m.searchHalf, m.position.y - m.searchHalf},
                         {m.position.x + m.searchHalf, m.position.y + m.searchHalf}, "muted"));
      out.push_back(
          line({m.position.x - 3, m.position.y}, {m.position.x + 3, m.position.y}, colour));
      out.push_back(
          line({m.position.x, m.position.y - 3}, {m.position.x, m.position.y + 3}, colour));
    }
  }

  std::optional<Hit> hitTest(const Point2& p, double tolerancePx,
                             const OverlayContext& ctx) const override {
    const double tolerance =
        tolerancePx / std::max(ctx.zoom, 1e-9);  // Screen pixels to image pixels.
    std::optional<Hit> best;
    for (const TrackerMark& m : marks_) {
      for (const Handle& h : handlesOf(m.id)) {
        const double d = distance(p, h.position);
        if (d <= tolerance && (!best || d < best->distancePx)) {
          best = Hit{id(), m.id, h.id, d};
        }
      }
    }
    if (best) return best;
    for (const TrackerMark& m : marks_) {
      const double d = distance(p, m.position);
      if ((std::abs(p.x - m.position.x) <= m.searchHalf + tolerance &&
           std::abs(p.y - m.position.y) <= m.searchHalf + tolerance) &&
          (!best || d < best->distancePx)) {
        best = Hit{id(), m.id, "", d};
      }
    }
    return best;
  }

  std::vector<Handle> handlesOf(const std::string& itemId) const override {
    for (const TrackerMark& m : marks_) {
      if (m.id == itemId) {
        return {Handle{"centre", HandleKind::kMove, m.position},
                Handle{"pattern",
                       HandleKind::kResize,
                       {m.position.x + m.patternHalf, m.position.y + m.patternHalf}},
                Handle{"search",
                       HandleKind::kResize,
                       {m.position.x + m.searchHalf, m.position.y + m.searchHalf}}};
      }
    }
    return {};
  }

  bool dragHandle(const std::string& itemId, const std::string& handleId,
                  const Point2& to) override {
    for (TrackerMark& m : marks_) {
      if (m.id != itemId) continue;
      if (handleId == "centre") {
        m.position = to;
      } else if (handleId == "pattern") {
        m.patternHalf =
            std::clamp(std::max(to.x - m.position.x, to.y - m.position.y), 2.0, m.searchHalf);
      } else if (handleId == "search") {
        m.searchHalf = std::max(std::max(to.x - m.position.x, to.y - m.position.y), m.patternHalf);
      } else {
        return false;
      }
      if (onChange_) onChange_(m);
      return true;
    }
    return false;
  }

 private:
  std::vector<TrackerMark> marks_;
  std::function<void(const TrackerMark&)> onChange_;
};

// ---- Read-only overlays ----------------------------------------------------------------------

class ResidualOverlay final : public Overlay {
 public:
  ResidualOverlay(std::vector<ResidualVector> r, double magnify)
      : r_(std::move(r)), magnify_(magnify) {}
  std::string id() const override {
    return "residuals";
  }
  std::string title() const override {
    return "Residual vectors";
  }
  void draw(const OverlayContext&, std::vector<DrawCommand>& out) const override {
    for (const ResidualVector& v : r_) {
      DrawCommand c = line(v.observed,
                           {v.observed.x + magnify_ * (v.reprojected.x - v.observed.x),
                            v.observed.y + magnify_ * (v.reprojected.y - v.observed.y)},
                           distance(v.observed, v.reprojected) > 1.0 ? "warning" : "tracked");
      c.kind = DrawKind::kArrow;
      out.push_back(c);
    }
  }

 private:
  std::vector<ResidualVector> r_;
  double magnify_;
};

class LensGridOverlay final : public Overlay {
 public:
  LensGridOverlay(int divisions, std::function<Point2(const Point2&)> distort)
      : divisions_(std::max(divisions, 1)), distort_(std::move(distort)) {}
  std::string id() const override {
    return "lens-grid";
  }
  std::string title() const override {
    return "Lens grid";
  }
  void draw(const OverlayContext& ctx, std::vector<DrawCommand>& out) const override {
    const auto map = [&](Point2 p) { return distort_ ? distort_(p) : p; };
    constexpr int kSegments = 24;
    for (int i = 0; i <= divisions_; ++i) {
      const double fx = ctx.imageWidth * static_cast<double>(i) / divisions_;
      const double fy = ctx.imageHeight * static_cast<double>(i) / divisions_;
      for (int s = 0; s < kSegments; ++s) {
        const double t0 = static_cast<double>(s) / kSegments;
        const double t1 = static_cast<double>(s + 1) / kSegments;
        out.push_back(
            line(map({fx, ctx.imageHeight * t0}), map({fx, ctx.imageHeight * t1}), "muted"));
        out.push_back(
            line(map({ctx.imageWidth * t0, fy}), map({ctx.imageWidth * t1, fy}), "muted"));
      }
    }
  }

 private:
  int divisions_;
  std::function<Point2(const Point2&)> distort_;
};

class SurveyOverlay final : public Overlay {
 public:
  explicit SurveyOverlay(std::vector<SurveyMark> m) : m_(std::move(m)) {}
  std::string id() const override {
    return "survey";
  }
  std::string title() const override {
    return "Survey points";
  }
  void draw(const OverlayContext&, std::vector<DrawCommand>& out) const override {
    for (const SurveyMark& s : m_) {
      out.push_back(circle(s.position, 6.0, "accent"));
      DrawCommand label;
      label.kind = DrawKind::kLabel;
      label.a = {s.position.x + 8.0, s.position.y - 8.0};
      label.text = s.id;
      label.colour = "accent";
      out.push_back(label);
    }
  }
  std::optional<Hit> hitTest(const Point2& p, double tolerancePx,
                             const OverlayContext& ctx) const override {
    const double tolerance = tolerancePx / std::max(ctx.zoom, 1e-9);
    for (const SurveyMark& s : m_) {
      if (distance(p, s.position) <= 6.0 + tolerance)
        return Hit{id(), s.id, "", distance(p, s.position)};
    }
    return std::nullopt;
  }

 private:
  std::vector<SurveyMark> m_;
};

class HorizonOverlay final : public Overlay {
 public:
  HorizonOverlay(double y, double roll) : y_(y), roll_(roll) {}
  std::string id() const override {
    return "horizon";
  }
  std::string title() const override {
    return "Horizon and ground plane";
  }
  void draw(const OverlayContext& ctx, std::vector<DrawCommand>& out) const override {
    const double half = ctx.imageWidth / 2.0;
    const double dy = std::tan(roll_) * half;
    out.push_back(line({0.0, y_ + dy}, {static_cast<double>(ctx.imageWidth), y_ - dy}, "accent"));
    // Ground grid: lines converging on the horizon's centre point.
    const Point2 vanish{half, y_};
    for (int i = -4; i <= 4; ++i) {
      out.push_back(line(vanish,
                         {half + i * ctx.imageWidth / 6.0, static_cast<double>(ctx.imageHeight)},
                         "muted"));
    }
  }

 private:
  double y_;
  double roll_;
};

class SafeAreasOverlay final : public Overlay {
 public:
  SafeAreasOverlay(double action, double title) : action_(action), title_(title) {}
  std::string id() const override {
    return "safe-areas";
  }
  std::string title() const override {
    return "Safe areas";
  }
  void draw(const OverlayContext& ctx, std::vector<DrawCommand>& out) const override {
    for (const double f : {action_, title_}) {
      const double mx = ctx.imageWidth * (1.0 - f) / 2.0;
      const double my = ctx.imageHeight * (1.0 - f) / 2.0;
      out.push_back(rect({mx, my}, {ctx.imageWidth - mx, ctx.imageHeight - my},
                         f == action_ ? "warning" : "idle"));
    }
  }

 private:
  double action_;
  double title_;
};

}  // namespace

std::unique_ptr<Overlay> makeTrackerOverlay(std::vector<TrackerMark> marks,
                                            std::function<void(const TrackerMark&)> onChange) {
  return std::make_unique<TrackerOverlay>(std::move(marks), std::move(onChange));
}

std::unique_ptr<Overlay> makeResidualOverlay(std::vector<ResidualVector> residuals,
                                             double magnify) {
  return std::make_unique<ResidualOverlay>(std::move(residuals), magnify);
}

std::unique_ptr<Overlay> makeLensGridOverlay(int divisions,
                                             std::function<Point2(const Point2&)> distort) {
  return std::make_unique<LensGridOverlay>(divisions, std::move(distort));
}

std::unique_ptr<Overlay> makeSurveyOverlay(std::vector<SurveyMark> marks) {
  return std::make_unique<SurveyOverlay>(std::move(marks));
}

std::unique_ptr<Overlay> makeHorizonOverlay(double horizonY, double rollRadians) {
  return std::make_unique<HorizonOverlay>(horizonY, rollRadians);
}

std::unique_ptr<Overlay> makeSafeAreasOverlay(double action, double title) {
  return std::make_unique<SafeAreasOverlay>(action, title);
}

}  // namespace LibreCam
