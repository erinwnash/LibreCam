#include "librecam/roto.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <stdexcept>

namespace librecam {

namespace {

RotoVertex lerp(const RotoVertex& a, const RotoVertex& b, double s) {
  return RotoVertex{a.point + s * (b.point - a.point), a.in + s * (b.in - a.in), a.out + s * (b.out - a.out)};
}

RotoVertex scaled(const RotoVertex& a, double s) {
  return RotoVertex{a.point * s, a.in * s, a.out * s};
}

RotoVertex sum(const RotoVertex& a, const RotoVertex& b) {
  return RotoVertex{a.point + b.point, a.in + b.in, a.out + b.out};
}

RotoVertex diff(const RotoVertex& a, const RotoVertex& b) {
  return RotoVertex{a.point - b.point, a.in - b.in, a.out - b.out};
}

Vec2 mix(const Vec2& a, const Vec2& b, double t) {
  return a + t * (b - a);
}

Vec2 bezier(const Vec2& p0, const Vec2& c1, const Vec2& c2, const Vec2& p3, double t) {
  const double u = 1.0 - t;
  return u * u * u * p0 + 3.0 * u * u * t * c1 + 3.0 * u * t * t * c2 + t * t * t * p3;
}

double segment_distance(const Vec2& a, const Vec2& b, const Vec2& p) {
  const Vec2 ab = b - a;
  const double len2 = ab.squaredNorm();
  const double t = len2 > 0.0 ? std::clamp((p - a).dot(ab) / len2, 0.0, 1.0) : 0.0;
  return (a + t * ab - p).norm();
}

bool in_life(const RotoShape& shape, int frame) {
  return !shape.life || (frame >= shape.life->first && frame <= shape.life->last);
}

nlohmann::json vec(const Vec2& v) {
  return nlohmann::json::array({v.x(), v.y()});
}

Vec2 read_vec(const nlohmann::json& j) {
  if (!j.is_array() || j.size() != 2 || !j[0].is_number() || !j[1].is_number()) {
    throw std::runtime_error("a position is not a pair of numbers");
  }
  return Vec2(j[0].get<double>(), j[1].get<double>());
}

}  // namespace

RotoVertex point_at(const RotoPoint& point, int frame) {
  const auto& keys = point.keys;
  if (keys.empty()) {
    return {};
  }
  if (frame <= keys.begin()->first) {
    return keys.begin()->second;
  }
  if (frame >= keys.rbegin()->first) {
    return keys.rbegin()->second;
  }
  const auto b = keys.upper_bound(frame);
  const auto a = std::prev(b);
  if (a->first == frame) {
    return a->second;
  }
  const double ta = a->first;
  const double tb = b->first;
  const double h = tb - ta;
  const double s = (frame - ta) / h;
  if (keys.size() == 2) {
    return lerp(a->second, b->second, s);
  }
  // Cubic Hermite with Catmull-Rom slopes over the (uneven) key times; one-sided at the ends. Evenly moving keys
  // give exactly the straight line, and the curve passes through every key.
  const auto slope = [&](std::map<int, RotoVertex>::const_iterator k) {
    const auto before = k == keys.begin() ? k : std::prev(k);
    const auto after = std::next(k) == keys.end() ? k : std::next(k);
    const double dt = after->first - before->first;
    return scaled(diff(after->second, before->second), 1.0 / dt);
  };
  const RotoVertex ma = slope(a);
  const RotoVertex mb = slope(b);
  const double s2 = s * s;
  const double s3 = s2 * s;
  const double h00 = 2.0 * s3 - 3.0 * s2 + 1.0;
  const double h10 = s3 - 2.0 * s2 + s;
  const double h01 = -2.0 * s3 + 3.0 * s2;
  const double h11 = s3 - s2;
  return sum(sum(scaled(a->second, h00), scaled(ma, h10 * h)), sum(scaled(b->second, h01), scaled(mb, h11 * h)));
}

std::vector<RotoVertex> shape_at(const RotoShape& shape, int frame) {
  std::vector<RotoVertex> out;
  out.reserve(shape.points.size());
  for (const RotoPoint& p : shape.points) {
    out.push_back(point_at(p, frame));
  }
  return out;
}

bool key_shape(RotoShape& shape, int frame, std::span<const RotoVertex> vertices) {
  if (shape.points.empty()) {
    shape.points.resize(vertices.size());
  }
  if (shape.points.size() != vertices.size()) {
    return false;
  }
  for (std::size_t i = 0; i < vertices.size(); ++i) {
    shape.points[i].keys[frame] = vertices[i];
  }
  return true;
}

bool key_point(RotoShape& shape, std::size_t index, int frame, const RotoVertex& vertex) {
  if (index >= shape.points.size()) {
    return false;
  }
  shape.points[index].keys[frame] = vertex;
  return true;
}

void move_shape(RotoShape& shape, int frame, const Vec2& delta) {
  for (RotoPoint& p : shape.points) {
    RotoVertex v = point_at(p, frame);
    v.point += delta;
    p.keys[frame] = v;
  }
}

bool remove_point_key(RotoShape& shape, std::size_t index, int frame) {
  if (index >= shape.points.size()) {
    return false;
  }
  auto& keys = shape.points[index].keys;
  if (keys.size() < 2) {
    return false;
  }
  return keys.erase(frame) > 0;
}

int remove_shape_key(RotoShape& shape, int frame) {
  return remove_shape_keys(shape, frame, frame);
}

int remove_shape_keys(RotoShape& shape, int first, int last) {
  int removed = 0;
  for (RotoPoint& p : shape.points) {
    for (auto it = p.keys.lower_bound(first); it != p.keys.end() && it->first <= last && p.keys.size() > 1;) {
      it = p.keys.erase(it);
      ++removed;
    }
  }
  return removed;
}

std::set<int> point_key_frames(const RotoShape& shape, std::size_t index) {
  std::set<int> out;
  if (index < shape.points.size()) {
    for (const auto& [frame, _] : shape.points[index].keys) {
      out.insert(frame);
    }
  }
  return out;
}

std::set<int> shape_key_frames(const RotoShape& shape) {
  std::set<int> out;
  for (std::size_t i = 0; i < shape.points.size(); ++i) {
    const std::set<int> mine = point_key_frames(shape, i);
    out.insert(mine.begin(), mine.end());
  }
  return out;
}

bool insert_point(RotoShape& shape, std::size_t segment, double t) {
  const std::size_t n = shape.points.size();
  if (n < 2 || segment >= n || !(t > 0.0 && t < 1.0)) {
    return false;
  }
  const std::size_t next = (segment + 1) % n;
  struct Split {
    int frame;
    RotoVertex before;
    RotoVertex added;
    RotoVertex after;
  };
  std::vector<Split> splits;
  for (const int frame : shape_key_frames(shape)) {
    RotoVertex a = point_at(shape.points[segment], frame);
    RotoVertex b = point_at(shape.points[next], frame);
    // De Casteljau: the two halves of the bezier are exactly the old curve.
    const Vec2 p0 = a.point;
    const Vec2 c1 = a.point + a.out;
    const Vec2 c2 = b.point + b.in;
    const Vec2 p3 = b.point;
    const Vec2 q0 = mix(p0, c1, t);
    const Vec2 q1 = mix(c1, c2, t);
    const Vec2 q2 = mix(c2, p3, t);
    const Vec2 r0 = mix(q0, q1, t);
    const Vec2 r1 = mix(q1, q2, t);
    const Vec2 s = mix(r0, r1, t);
    a.out = q0 - p0;
    b.in = q2 - p3;
    splits.push_back(Split{frame, a, RotoVertex{s, r0 - s, r1 - s}, b});
  }
  RotoPoint added;
  for (const Split& s : splits) {
    shape.points[segment].keys[s.frame] = s.before;
    shape.points[next].keys[s.frame] = s.after;
    added.keys[s.frame] = s.added;
  }
  shape.points.insert(shape.points.begin() + static_cast<std::ptrdiff_t>(segment + 1), std::move(added));
  return true;
}

bool remove_point(RotoShape& shape, std::size_t index) {
  if (index >= shape.points.size()) {
    return false;
  }
  shape.points.erase(shape.points.begin() + static_cast<std::ptrdiff_t>(index));
  return true;
}

Vec2 roto_segment_point(std::span<const RotoVertex> v, std::size_t segment, double t) {
  const std::size_t n = v.size();
  if (n == 0) {
    return Vec2::Zero();
  }
  const RotoVertex& a = v[segment % n];
  const RotoVertex& b = v[(segment + 1) % n];
  return bezier(a.point, a.point + a.out, b.point + b.in, b.point, t);
}

std::vector<Vec2> roto_outline(std::span<const RotoVertex> v, int steps) {
  std::vector<Vec2> out;
  steps = std::max(1, steps);
  if (v.size() < 2) {
    for (const RotoVertex& x : v) {
      out.push_back(x.point);
    }
    return out;
  }
  out.reserve(v.size() * static_cast<std::size_t>(steps));
  for (std::size_t i = 0; i < v.size(); ++i) {
    for (int s = 0; s < steps; ++s) {
      out.push_back(roto_segment_point(v, i, static_cast<double>(s) / steps));
    }
  }
  return out;
}

bool outline_contains(std::span<const Vec2> poly, const Vec2& p) {
  bool inside = false;
  const std::size_t n = poly.size();
  if (n < 3) {
    return false;
  }
  for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
    const Vec2& a = poly[i];
    const Vec2& b = poly[j];
    if ((a.y() > p.y()) != (b.y() > p.y()) &&
        p.x() < (b.x() - a.x()) * (p.y() - a.y()) / (b.y() - a.y()) + a.x()) {
      inside = !inside;
    }
  }
  return inside;
}

double distance_to_outline(std::span<const Vec2> poly, const Vec2& p) {
  double best = std::numeric_limits<double>::infinity();
  const std::size_t n = poly.size();
  for (std::size_t i = 0; i < n; ++i) {
    best = std::min(best, segment_distance(poly[i], poly[(i + 1) % n], p));
  }
  return best;
}

std::optional<RotoSegmentHit> nearest_segment(std::span<const RotoVertex> v, const Vec2& p) {
  if (v.size() < 2) {
    return std::nullopt;
  }
  constexpr int kSteps = 48;
  RotoSegmentHit best{0, 0.0, std::numeric_limits<double>::infinity()};
  for (std::size_t i = 0; i < v.size(); ++i) {
    Vec2 prev = roto_segment_point(v, i, 0.0);
    for (int s = 1; s <= kSteps; ++s) {
      const double t1 = static_cast<double>(s) / kSteps;
      const Vec2 cur = roto_segment_point(v, i, t1);
      const Vec2 ab = cur - prev;
      const double len2 = ab.squaredNorm();
      const double u = len2 > 0.0 ? std::clamp((p - prev).dot(ab) / len2, 0.0, 1.0) : 0.0;
      const double d = (prev + u * ab - p).norm();
      if (d < best.distance) {
        best = RotoSegmentHit{i, (s - 1 + u) / kSteps, d};
      }
      prev = cur;
    }
  }
  return best;
}

bool roto_covers(const RotoShape& shape, int frame, const Vec2& p) {
  if (!shape.enabled || shape.points.size() < 3 || !in_life(shape, frame)) {
    return false;
  }
  const std::vector<Vec2> outline = roto_outline(shape_at(shape, frame));
  bool inside = outline_contains(outline, p);
  if (!inside && shape.grow_px > 0.0) {
    inside = distance_to_outline(outline, p) <= shape.grow_px;
  }
  return inside != shape.inverted;
}

bool any_roto_covers(std::span<const RotoShape> shapes, int frame, const Vec2& p) {
  return std::any_of(shapes.begin(), shapes.end(), [&](const RotoShape& s) { return roto_covers(s, frame, p); });
}

int next_roto_id(std::span<const RotoShape> shapes) {
  int id = 0;
  for (const RotoShape& s : shapes) {
    id = std::max(id, s.id);
  }
  return id + 1;
}

nlohmann::json roto_to_json(std::span<const RotoShape> shapes) {
  nlohmann::json out = nlohmann::json::array();
  for (const RotoShape& s : shapes) {
    nlohmann::json j = nlohmann::json::object();
    j["id"] = s.id;
    j["name"] = s.name;
    j["enabled"] = s.enabled;
    j["inverted"] = s.inverted;
    j["grow_px"] = s.grow_px;
    if (s.life) {
      j["life"] = nlohmann::json::array({s.life->first, s.life->last});
    }
    nlohmann::json points = nlohmann::json::array();
    for (const RotoPoint& p : s.points) {
      nlohmann::json keys = nlohmann::json::array();
      for (const auto& [frame, v] : p.keys) {
        keys.push_back(nlohmann::json::array({frame, vec(v.point), vec(v.in), vec(v.out)}));
      }
      points.push_back(nlohmann::json{{"keys", keys}});
    }
    j["points"] = std::move(points);
    out.push_back(std::move(j));
  }
  return out;
}

Result<std::vector<RotoShape>> roto_from_json(const nlohmann::json& j) {
  if (!j.is_array()) {
    return Error{"the roto masks are not a list"};
  }
  std::vector<RotoShape> out;
  try {
    for (const nlohmann::json& m : j) {
      if (!m.is_object() || !m.contains("id") || !m.at("id").is_number_integer()) {
        return Error{"a roto mask has no id"};
      }
      RotoShape s;
      s.id = m.at("id").get<int>();
      const std::string label = "roto mask " + std::to_string(s.id);
      s.name = m.value("name", std::string());
      s.enabled = m.value("enabled", true);
      s.inverted = m.value("inverted", false);
      s.grow_px = std::max(0.0, m.value("grow_px", 0.0));
      if (m.contains("life")) {
        const nlohmann::json& l = m.at("life");
        if (!l.is_array() || l.size() != 2 || !l[0].is_number_integer() || !l[1].is_number_integer()) {
          return Error{label + ": its life is not a pair of frames"};
        }
        s.life = FrameRange{l[0].get<int>(), l[1].get<int>()};
      }
      if (!m.contains("points") || !m.at("points").is_array()) {
        return Error{label + ": its points are not a list"};
      }
      for (const nlohmann::json& p : m.at("points")) {
        if (!p.is_object() || !p.contains("keys") || !p.at("keys").is_array() || p.at("keys").empty()) {
          return Error{label + ": a point has no keys"};
        }
        RotoPoint point;
        for (const nlohmann::json& k : p.at("keys")) {
          if (!k.is_array() || k.size() != 4 || !k[0].is_number_integer()) {
            return Error{label + ": a key is not [frame, point, in, out]"};
          }
          point.keys[k[0].get<int>()] = RotoVertex{read_vec(k[1]), read_vec(k[2]), read_vec(k[3])};
        }
        s.points.push_back(std::move(point));
      }
      out.push_back(std::move(s));
    }
  } catch (const std::exception& e) {
    return Error{std::string("the roto masks could not be read: ") + e.what()};
  }
  return out;
}

}  // namespace librecam
