#include "shift/core/terrain/road.h"

#include <algorithm>
#include <cmath>
#include <functional>

#include "shift/core/exception.h"

void shift::core::terrain::Road::DeclareParameters() {
  DeclareParameter("points", &points_,
                   "control points of the middle of the road, [x0, y0, x1, "
                   "y1, ...] (m, terrain frame): the centripetal Catmull-Rom "
                   "spline through them",
                   true)
    .set_row_dim(-1);
  DeclareParameter("width", &width_, "width of the road (m), edge to edge",
                   true);
  DeclareParameter("center_color", &center_color_,
                   "linear RGB color of the double line along the middle; "
                   "defaults to [0.78, 0.43, 0.02], yellow",
                   false);
  DeclareParameter("edge_color", &edge_color_,
                   "linear RGB color of the lines along the edges; defaults "
                   "to [0.8, 0.8, 0.76], white",
                   false);
  DeclareParameter("center_line", &center_line_,
                   "whether the double line along the middle is painted; "
                   "defaults to true",
                   false);
  DeclareParameter("marker_spacing", &marker_spacing_,
                   "from one retroreflective pavement marker (or pair) to "
                   "the next along the road (m); none if not given",
                   false);
  DeclareParameter("marker_shape", &marker_shape_,
                   "\"block\": retroreflective markers, blocks (the "
                   "default); \"dome\": non-reflective ceramic domes, "
                   "marker_length across",
                   false);
  DeclareParameter("marker_offset", &marker_offset_,
                   "from the middle of the road to each marker of a pair "
                   "(m); defaults to 0, one marker on the middle",
                   false);
  DeclareParameter("marker_stagger", &marker_stagger_,
                   "how much further along the road the left marker of a "
                   "pair is than the right (m); defaults to 0",
                   false);
  DeclareParameter("marker_length", &marker_length_,
                   "length of a marker along the road (m); defaults to 0.10",
                   false);
  DeclareParameter("marker_width", &marker_width_,
                   "width of a marker across the road (m); defaults to 0.10",
                   false);
  DeclareParameter("marker_height", &marker_height_,
                   "height of a marker (m); defaults to 0.018",
                   false);
  DeclareParameter("marker_color", &marker_color_,
                   "linear RGB color of the markers; defaults to [0.75, "
                   "0.5, 0.04], yellow",
                   false);
  DeclareParameter("recess_depth", &recess_depth_,
                   "depth of the recess ground into the pavement for each "
                   "marker (m); defaults to 0, markers on the surface",
                   false);
  DeclareParameter("recess_length", &recess_length_,
                   "length of a recess along the road, surface to surface "
                   "(m); defaults to 1.524",
                   false);
  DeclareParameter("recess_flat", &recess_flat_,
                   "length of its floor, at full depth, about the marker "
                   "(m); defaults to 0.305",
                   false);
  DeclareParameter("recess_width", &recess_width_,
                   "width of a recess across the road (m); defaults to "
                   "0.146",
                   false);
  DeclareParameter("berms", &berms_,
                   "asphalt berms along the edges, [side, start, end, ...]: "
                   "side 1 right of the middle, -1 left, start and end the "
                   "distance along the road (m); none if not given",
                   false)
    .set_row_dim(-1);
  DeclareParameter("berm_height", &berm_height_,
                   "height of a berm (m); defaults to 0.1524, Caltrans Type "
                   "D",
                   false);
  DeclareParameter("berm_crest", &berm_crest_,
                   "from the toe of a berm to its crest (m); defaults to "
                   "0.508",
                   false);
  DeclareParameter("berm_top", &berm_top_,
                   "width of the level top of a berm (m); defaults to 0",
                   false);
  DeclareParameter("berm_base", &berm_base_,
                   "from the toe of a berm to the back of its base (m); "
                   "defaults to 0.6604",
                   false);
  DeclareParameter("berm_offset", &berm_offset_,
                   "from the edge of the road to the toe of a berm (m); "
                   "defaults to 0",
                   false);
}

void shift::core::terrain::Road::Validate(const std::string& owner) const {
  const std::string prefix = owner + ": material_map: roads: ";
  if(points_.size() < 4 || points_.size() % 2 != 0) {
    throw shift::core::Exception(prefix + "points must be x, y pairs, at "
                                          "least two of them");
  }
  for(double v : points_) {
    if(!std::isfinite(v)) {
      throw shift::core::Exception(prefix + "points must be finite");
    }
  }
  const double lines = 2.0 * (kEdgeLineInset + kEdgeLineWidth) +
                       2.0 * kCenterLineWidth + kCenterLineGap;
  if(!(width_ > lines)) {
    throw shift::core::Exception(
      prefix + "width must be more than " + std::to_string(lines) +
      " m, the room its lines take");
  }
  if(!(marker_spacing_ >= 0.0) || !(marker_length_ > 2.0 * kMarkerRamp) ||
     !(marker_width_ > 2.0 * kMarkerRamp) || !(marker_height_ >= 0.0) ||
     !(marker_offset_ >= 0.0) || !std::isfinite(marker_stagger_) ||
     (marker_spacing_ > 0.0 && marker_spacing_ <= marker_length_)) {
    throw shift::core::Exception(
      prefix + "marker_spacing must not be negative and, if given, more than "
               "marker_length; marker_length and marker_width more than " +
      std::to_string(2.0 * kMarkerRamp) +
      " m, marker_height and marker_offset not negative");
  }
  if(marker_shape_ != "block" && marker_shape_ != "dome") {
    throw shift::core::Exception(prefix + "marker_shape must be \"block\" or "
                                          "\"dome\"");
  }
  if(!(recess_depth_ >= 0.0) ||
     (recess_depth_ > 0.0 &&
      (!(recess_flat_ >= marker_length_) ||
       !(recess_length_ > recess_flat_) ||
       !(recess_width_ >= marker_width_ + 2.0 * kRecessWall) ||
       !(recess_depth_ >= marker_height_) ||
       (marker_offset_ > 0.0 && !(marker_offset_ >= 0.5 * recess_width_)) ||
       (marker_spacing_ > 0.0 && !(marker_spacing_ > recess_length_ +
                                   std::fabs(marker_stagger_)))))) {
    throw shift::core::Exception(
      prefix + "recess_depth must not be negative and, if more than 0, at "
               "least marker_height; recess_flat at least marker_length, "
               "recess_length more than recess_flat, recess_width at least "
               "marker_width + " +
      std::to_string(2.0 * kRecessWall) +
      " m, the recesses of a pair apart and those along the road shorter "
      "than marker_spacing");
  }
  if(berms_.size() % 3 != 0) {
    throw shift::core::Exception(prefix + "berms must be side, start, end "
                                          "triples");
  }
  for(size_t k = 0; k < berms_.size(); k += 3) {
    if((berms_[k] != 1.0 && berms_[k] != -1.0) ||
       !std::isfinite(berms_[k + 1]) || !std::isfinite(berms_[k + 2]) ||
       !(berms_[k + 2] > berms_[k + 1])) {
      throw shift::core::Exception(
        prefix + "each berm's side must be 1 or -1, its start and end "
                 "finite and its end beyond its start");
    }
    for(size_t j = 0; j < k; j += 3) {
      if(berms_[j] == berms_[k] && berms_[j + 1] < berms_[k + 2] &&
         berms_[k + 1] < berms_[j + 2]) {
        throw shift::core::Exception(prefix + "two berms on the same side "
                                              "overlap");
      }
    }
  }
  if(!berms_.empty() &&
     (!(berm_height_ > 0.0) || !(berm_crest_ > 2.0 * kBermRound) ||
      !(berm_top_ >= 0.0) ||
      !(berm_base_ > berm_crest_ + berm_top_ + 2.0 * kBermRound) ||
      !(berm_offset_ >= 0.0))) {
    throw shift::core::Exception(
      prefix + "berm_height must be positive, berm_crest more than " +
      std::to_string(2.0 * kBermRound) +
      " m, berm_top and berm_offset not negative, and berm_base more than "
      "berm_crest + berm_top + " +
      std::to_string(2.0 * kBermRound) + " m");
  }
  for(const ksl_vec3_t* c : {&center_color_, &edge_color_, &marker_color_}) {
    if(!(c->x >= 0.0 && c->y >= 0.0 && c->z >= 0.0)) {
      throw shift::core::Exception(prefix + "colors must not be negative");
    }
  }
}

std::vector<double>
shift::core::terrain::Road::Polyline(double tolerance, double longest) const {
  /* the control points, without repeats (a span of no length has no
  parameter interval) */
  std::vector<double> x, y;
  for(size_t k = 0; k + 1 < points_.size(); k += 2) {
    if(!x.empty() &&
       std::hypot(points_[k] - x.back(), points_[k + 1] - y.back()) < 1e-9) {
      continue;
    }
    x.push_back(points_[k]);
    y.push_back(points_[k + 1]);
  }
  const size_t n = x.size();
  std::vector<double> out;
  if(n < 2) {
    return out;
  }
  out.push_back(x[0]);
  out.push_back(y[0]);
  for(size_t i = 0; i + 1 < n; i++) {
    /* the span from p1 to p2, with p0 and p3 beside it; past the ends, the
    reflection of the next point, so that the curve leaves along the chord */
    double px[4], py[4];
    px[1] = x[i];
    py[1] = y[i];
    px[2] = x[i + 1];
    py[2] = y[i + 1];
    px[0] = i > 0 ? x[i - 1] : 2.0 * px[1] - px[2];
    py[0] = i > 0 ? y[i - 1] : 2.0 * py[1] - py[2];
    px[3] = i + 2 < n ? x[i + 2] : 2.0 * px[2] - px[1];
    py[3] = i + 2 < n ? y[i + 2] : 2.0 * py[2] - py[1];
    /* the knots, spaced by the square root of the chords (centripetal) */
    double t[4] = {0.0, 0.0, 0.0, 0.0};
    for(int k = 1; k < 4; k++) {
      const double chord =
        std::hypot(px[k] - px[k - 1], py[k] - py[k - 1]);
      t[k] = t[k - 1] + std::max(std::sqrt(chord), 1e-6);
    }
    /* the point at parameter s of [t1, t2] (Barry and Goldman's pyramid) */
    auto at = [&](double s, double& qx, double& qy) {
      double ax[3], ay[3];
      for(int k = 0; k < 3; k++) {
        const double w = (s - t[k]) / (t[k + 1] - t[k]);
        ax[k] = px[k] + w * (px[k + 1] - px[k]);
        ay[k] = py[k] + w * (py[k + 1] - py[k]);
      }
      double bx[2], by[2];
      for(int k = 0; k < 2; k++) {
        const double w = (s - t[k]) / (t[k + 2] - t[k]);
        bx[k] = ax[k] + w * (ax[k + 1] - ax[k]);
        by[k] = ay[k] + w * (ay[k + 1] - ay[k]);
      }
      const double w = (s - t[1]) / (t[2] - t[1]);
      qx = bx[0] + w * (bx[1] - bx[0]);
      qy = by[0] + w * (by[1] - by[0]);
    };
    /* from (ax, ay) at a to (bx, by) at b: split while the curve between,
    at a quarter, half and three quarters of the way, strays more than
    tolerance from the chord, or the chord is longer than longest */
    std::function<void(double, double, double, double, double, double, int)>
      piece = [&](double a, double ax, double ay, double b, double bx,
                  double by, int depth) {
        const double cx = bx - ax, cy = by - ay;
        const double length = std::hypot(cx, cy);
        bool split = length > longest;
        for(double f : {0.25, 0.5, 0.75}) {
          if(split) {
            break;
          }
          double qx, qy;
          at(a + f * (b - a), qx, qy);
          const double off =
            length > 1e-12
              ? std::fabs(cx * (qy - ay) - cy * (qx - ax)) / length
              : std::hypot(qx - ax, qy - ay);
          split = off > tolerance;
        }
        if(split && depth < 24) {
          const double m = 0.5 * (a + b);
          double mx, my;
          at(m, mx, my);
          piece(a, ax, ay, m, mx, my, depth + 1);
          piece(m, mx, my, b, bx, by, depth + 1);
        } else {
          out.push_back(bx);
          out.push_back(by);
        }
      };
    piece(t[1], px[1], py[1], t[2], px[2], py[2], 0);
  }
  return out;
}

void shift::core::terrain::Road::PlaceMarkers() {
  marker_x_.clear();
  marker_y_.clear();
  marker_ux_.clear();
  marker_uy_.clear();
  marker_cells_.clear();
  piece_x_.clear();
  piece_y_.clear();
  piece_s_.clear();
  piece_cells_.clear();
  berm_right_.clear();
  berm_left_.clear();
  if(!(marker_spacing_ > 0.0) && berms_.empty()) {
    return;
  }
  const std::vector<double> line = Polyline(kPolylineTolerance,
                                            kPolylineLongest);
  if(!berms_.empty()) {
    /* the stretches of each side by start, and every piece of the polyline
    in the squares within reach of the backs of the berms beside it: the
    nearest piece to a point is among those of its square */
    std::vector<std::pair<double, double>> right, left;
    for(size_t k = 0; k < berms_.size(); k += 3) {
      (berms_[k] > 0.0 ? right : left)
        .push_back({berms_[k + 1], berms_[k + 2]});
    }
    for(auto* side : {&right, &left}) {
      std::sort(side->begin(), side->end());
      auto& out = side == &right ? berm_right_ : berm_left_;
      for(const auto& b : *side) {
        out.push_back(b.first);
        out.push_back(b.second);
      }
    }
    const double reach = 0.5 * width_ + berm_offset_ + berm_base_ +
                         kBermRound;
    double station = 0.0;
    for(size_t k = 0; k + 1 < line.size(); k += 2) {
      piece_x_.push_back(line[k]);
      piece_y_.push_back(line[k + 1]);
      piece_s_.push_back(station);
      if(k + 3 < line.size()) {
        station +=
          std::hypot(line[k + 2] - line[k], line[k + 3] - line[k + 1]);
      }
    }
    for(size_t p = 0; p + 1 < piece_x_.size(); p++) {
      const long i0 = long(std::floor(
        (std::min(piece_x_[p], piece_x_[p + 1]) - reach) / kMarkerCell));
      const long i1 = long(std::floor(
        (std::max(piece_x_[p], piece_x_[p + 1]) + reach) / kMarkerCell));
      const long j0 = long(std::floor(
        (std::min(piece_y_[p], piece_y_[p + 1]) - reach) / kMarkerCell));
      const long j1 = long(std::floor(
        (std::max(piece_y_[p], piece_y_[p + 1]) + reach) / kMarkerCell));
      for(long i = i0; i <= i1; i++) {
        for(long j = j0; j <= j1; j++) {
          piece_cells_[MarkerCell(i, j)].push_back(int(p));
        }
      }
    }
  }
  if(!(marker_spacing_ > 0.0)) {
    return;
  }
  const bool recessed = recess_depth_ > 0.0;
  const double reach =
    0.5 * std::hypot(recessed ? recess_length_ : marker_length_,
                     recessed            ? recess_width_
                     : get_marker_dome() ? marker_length_
                                         : marker_width_);
  /* the stations of the markers, in order: one on the middle at
  marker_spacing / 2, 3 marker_spacing / 2, ..., or a pair, the right (+b,
  as across = (-u_y, u_x) with z down) there and the left marker_stagger
  further along */
  struct Station {
    double s, b;
  };
  std::vector<Station> wanted;
  double total = 0.0;
  for(size_t k = 0; k + 3 < line.size(); k += 2) {
    total += std::hypot(line[k + 2] - line[k], line[k + 3] - line[k + 1]);
  }
  for(double s = 0.5 * marker_spacing_; s <= total; s += marker_spacing_) {
    if(marker_offset_ > 0.0) {
      wanted.push_back({s, marker_offset_});
      wanted.push_back({s + marker_stagger_, -marker_offset_});
    } else {
      wanted.push_back({s, 0.0});
    }
  }
  std::sort(wanted.begin(), wanted.end(),
            [](const Station& p, const Station& q) { return p.s < q.s; });
  /* along each piece of the polyline, the markers on it */
  size_t next = 0;
  while(next < wanted.size() && wanted[next].s < 0.0) {
    next++;
  }
  double station = 0.0;
  for(size_t k = 0; k + 3 < line.size() && next < wanted.size(); k += 2) {
    const double ax = line[k], ay = line[k + 1];
    const double dx = line[k + 2] - ax, dy = line[k + 3] - ay;
    const double length = std::hypot(dx, dy);
    if(length <= 0.0) {
      continue;
    }
    const double ux = dx / length, uy = dy / length;
    for(; next < wanted.size() && wanted[next].s <= station + length;
        next++) {
      const double t = (wanted[next].s - station) / length;
      const double b = wanted[next].b;
      const double x = ax + t * dx - b * uy, y = ay + t * dy + b * ux;
      const int index = int(marker_x_.size());
      marker_x_.push_back(x);
      marker_y_.push_back(y);
      marker_ux_.push_back(ux);
      marker_uy_.push_back(uy);
      const long i0 = long(std::floor((x - reach) / kMarkerCell));
      const long i1 = long(std::floor((x + reach) / kMarkerCell));
      const long j0 = long(std::floor((y - reach) / kMarkerCell));
      const long j1 = long(std::floor((y + reach) / kMarkerCell));
      for(long i = i0; i <= i1; i++) {
        for(long j = j0; j <= j1; j++) {
          marker_cells_[MarkerCell(i, j)].push_back(index);
        }
      }
    }
    station += length;
  }
}

double shift::core::terrain::Road::BermSection(double c, double& h_c) const {
  /* the faces as ramps, h = sum of m_k R(c - c_k) over the corners c_k, m_k
  the change of slope there; R the ramp max(x, 0) rounded over r either
  side: (x + r)^2 / (4 r) for |x| < r */
  const double r = kBermRound;
  const double rise = berm_height_ / berm_crest_;
  const double fall = berm_height_ / (berm_base_ - berm_crest_ - berm_top_);
  const double corner[4] = {0.0, berm_crest_, berm_crest_ + berm_top_,
                            berm_base_};
  const double change[4] = {rise, -rise, -fall, fall};
  double h = 0.0;
  h_c = 0.0;
  for(int k = 0; k < 4; k++) {
    const double x = c - corner[k];
    if(x <= -r) {
      continue;
    }
    if(x < r) {
      h += change[k] * (x + r) * (x + r) / (4.0 * r);
      h_c += change[k] * (x + r) / (2.0 * r);
    } else {
      h += change[k] * x;
      h_c += change[k];
    }
  }
  if(c >= berm_base_ + r) {
    h_c = 0.0;
    return 0.0; // the faces cancel beyond the back
  }
  return h;
}

double shift::core::terrain::Road::BermHeight(double x, double y,
                                              double& h_x,
                                              double& h_y) const {
  h_x = h_y = 0.0;
  const auto found = piece_cells_.find(
    MarkerCell(long(std::floor(x / kMarkerCell)),
               long(std::floor(y / kMarkerCell))));
  if(found == piece_cells_.end()) {
    return 0.0;
  }
  /* the nearest piece of the middle, the distance along the road and the
  side of the point (b, + right: across = (-u_y, u_x), z down) */
  double best = 1e300, a = 0.0, b = 0.0, ux = 1.0, uy = 0.0;
  for(int p : found->second) {
    const double dx = piece_x_[p + 1] - piece_x_[p];
    const double dy = piece_y_[p + 1] - piece_y_[p];
    const double length = std::hypot(dx, dy);
    if(!(length > 0.0)) {
      continue;
    }
    const double rx = x - piece_x_[p], ry = y - piece_y_[p];
    const double t =
      std::clamp((rx * dx + ry * dy) / (length * length), 0.0, 1.0);
    const double ox = rx - t * dx, oy = ry - t * dy;
    const double d2 = ox * ox + oy * oy;
    if(d2 < best) {
      best = d2;
      ux = dx / length;
      uy = dy / length;
      a = piece_s_[p] + t * length;
      b = -rx * uy + ry * ux;
    }
  }
  const double c = std::fabs(b) - 0.5 * width_ - berm_offset_;
  if(best > 1e299 || c <= -kBermRound || c >= berm_base_ + kBermRound) {
    return 0.0;
  }
  /* the stretch of that side about a: the last to start before it */
  const std::vector<double>& stretches = b > 0.0 ? berm_right_ : berm_left_;
  const size_t count = stretches.size() / 2;
  size_t lo = 0, hi = count;
  while(lo < hi) {
    const size_t mid = (lo + hi) / 2;
    if(stretches[2 * mid] <= a) {
      lo = mid + 1;
    } else {
      hi = mid;
    }
  }
  if(lo == 0) {
    return 0.0;
  }
  const double start = stretches[2 * (lo - 1)];
  const double end = stretches[2 * (lo - 1) + 1];
  if(a >= end) {
    return 0.0;
  }
  /* the ends rising over kBermTaper as smoothsteps, g(w) = 3 w^2 - 2 w^3 */
  double g = 1.0, g_a = 0.0;
  const double from_start = a - start, to_end = end - a;
  const double w = std::min(from_start, to_end) / kBermTaper;
  if(w < 1.0) {
    g = w * w * (3.0 - 2.0 * w);
    g_a = (from_start <= to_end ? 1.0 : -1.0) * 6.0 * w * (1.0 - w) /
          kBermTaper;
  }
  double h_c;
  const double section = BermSection(c, h_c);
  if(section == 0.0 && h_c == 0.0) {
    return 0.0;
  }
  const double h_a = section * g_a;
  const double h_b = (b > 0.0 ? 1.0 : -1.0) * h_c * g;
  /* back to x, y: a along u, b along (-u_y, u_x) */
  h_x = h_a * ux - h_b * uy;
  h_y = h_a * uy + h_b * ux;
  return section * g;
}

double shift::core::terrain::Road::MarkerHeight(double x, double y,
                                                double& h_x,
                                                double& h_y) const {
  h_x = h_y = 0.0;
  if(marker_cells_.empty()) {
    return piece_cells_.empty() ? 0.0 : BermHeight(x, y, h_x, h_y);
  }
  const auto found = marker_cells_.find(
    MarkerCell(long(std::floor(x / kMarkerCell)),
               long(std::floor(y / kMarkerCell))));
  if(found == marker_cells_.end()) {
    return piece_cells_.empty() ? 0.0 : BermHeight(x, y, h_x, h_y);
  }
  /* a step up from the side c = half (none) to c = half - ramp (all) as a
  smoothstep, s(w) = 3 w^2 - 2 w^3 of the share w of the ramp climbed, and
  its slope ds/dc */
  auto rise = [](double c, double half, double ramp, double& slope) {
    const double w = (half - std::fabs(c)) / ramp;
    if(w <= 0.0) {
      slope = 0.0;
      return 0.0;
    }
    if(w >= 1.0) {
      slope = 0.0;
      return 1.0;
    }
    /* ds/dc = s'(w) dw/dc, dw/dc = -sign(c) / ramp */
    slope = -(c >= 0.0 ? 1.0 : -1.0) * 6.0 * w * (1.0 - w) / ramp;
    return w * w * (3.0 - 2.0 * w);
  };
  /* in the marker's frame, a along the road and b across it: the marker,
  the product of the steps of its sides, marker_height high on the floor of
  its recess, which falls recess_depth by the product of the steps of its
  walls and of its ends */
  const bool recessed = recess_depth_ > 0.0;
  const bool dome = get_marker_dome();
  const double half_a = 0.5 * (recessed ? recess_length_ : marker_length_);
  const double half_b = 0.5 * (recessed   ? recess_width_
                               : dome     ? marker_length_
                                          : marker_width_);
  for(int k : found->second) {
    const double rx = x - marker_x_[k], ry = y - marker_y_[k];
    const double ux = marker_ux_[k], uy = marker_uy_[k];
    const double a = rx * ux + ry * uy;   // along the road
    const double b = -rx * uy + ry * ux;  // across it
    if(std::fabs(a) >= half_a || std::fabs(b) >= half_b) {
      continue;
    }
    double h = 0.0, h_a = 0.0, h_b = 0.0;
    if(dome) {
      /* h = H (1 - s^2)^(3/2), s = r / R; dh/dr = -3 H s (1 - s^2)^(1/2) / R,
      along a and b by a / r and b / r */
      const double radius = 0.5 * marker_length_;
      const double r = std::hypot(a, b);
      const double q = 1.0 - (r / radius) * (r / radius);
      if(q > 0.0) {
        h = marker_height_ * q * std::sqrt(q);
        const double dh_dr_over_r =
          -3.0 * marker_height_ * std::sqrt(q) / (radius * radius);
        h_a = dh_dr_over_r * a;
        h_b = dh_dr_over_r * b;
      }
    } else {
      double s_a, s_b;
      const double m_a = rise(a, 0.5 * marker_length_, kMarkerRamp, s_a);
      const double m_b = rise(b, 0.5 * marker_width_, kMarkerRamp, s_b);
      h = marker_height_ * m_a * m_b;
      h_a = marker_height_ * s_a * m_b;
      h_b = marker_height_ * m_a * s_b;
    }
    if(recessed) {
      double t_a, t_b;
      const double r_a = rise(a, half_a, half_a - 0.5 * recess_flat_, t_a);
      const double r_b = rise(b, half_b, kRecessWall, t_b);
      h -= recess_depth_ * r_a * r_b;
      h_a -= recess_depth_ * t_a * r_b;
      h_b -= recess_depth_ * r_a * t_b;
    }
    /* back to x, y: a = r . u, b = r . (-u_y, u_x) */
    h_x = h_a * ux - h_b * uy;
    h_y = h_a * uy + h_b * ux;
    return h;
  }
  return piece_cells_.empty() ? 0.0 : BermHeight(x, y, h_x, h_y);
}
