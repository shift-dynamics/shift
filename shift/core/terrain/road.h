#ifndef SHIFT_TERRAIN_ROAD_H_
#define SHIFT_TERRAIN_ROAD_H_

#include <string>
#include <unordered_map>
#include <vector>

#include "ksl/vec3.h"
#include "shift/core/parameter/list.h"

namespace shift {
namespace core {
namespace terrain {

/*!
@brief a paved road over a material map, whose lane markings the viewer and
the ray tracer paint on the terrain; the physics does not read it

The middle of the road is the centripetal Catmull-Rom spline (alpha = 1/2)
through its control points (x, y of the terrain frame, m): the curve passes
through each point, and at the ends it leaves along the line to the next
point. The viewer paints a double solid line along the middle, two lines
kCenterLineWidth wide kCenterLineGap apart, of center_color (unless
center_line is false, as on a street of a town), and a solid line
kEdgeLineWidth wide kEdgeLineInset inside each edge of the road, width wide,
of edge_color. It lays the road's asphalt (the material of the map most
found under the middle) along the road, out to its width, with cracks sealed
with tar across it.

Pavement markers, where marker_spacing is given, of marker_color: with
marker_shape "block" (the default), retroreflective markers, blocks
marker_length along the road, marker_width across it and marker_height
high; with "dome", non-reflective ceramic domes (Botts' dots, Caltrans Type
A and AY), marker_length across and marker_height high, h = marker_height
(1 - s^2)^(3/2) at the share s of the radius out from the middle. They lie
at marker_spacing / 2, 3 marker_spacing / 2, ...
along the polyline Polyline(kPolylineTolerance, kPolylineLongest), squared
with it. With marker_offset 0 each sits on the middle; otherwise they come
in pairs, one marker_offset to the right of the middle (z down) at those
stations and one marker_offset to the left marker_stagger further along. With
recess_depth more than 0 each sits in a recess ground into the pavement, as
the snowplowable markers of Caltrans Standard Plan A20D (Type 2 recess):
recess_width wide, recess_depth deep over recess_flat along its middle and
rising to the surface at recess_length, so that the marker's top lies
recess_depth - marker_height below the surface. Unlike the lines, markers
and recesses are part of the surface: the terrain adds them to the
elevation map where it is queried for contact (see MarkerHeight), the sides
of each marker rising over kMarkerRamp, the walls of each recess over
kRecessWall and its ends as smoothsteps, and the viewer paints them.

Asphalt berms (dikes) along the edges, where berms is given: stretches
[side, start, end, ...], side 1 on the right of the middle (z down, as the
markers' pairs) and -1 on the left, start and end the distance along the
polyline of the markers from its first point (m). Each is the section of a
hot mix asphalt dike of Caltrans Standard Plan A87B, its toe berm_offset
beyond the edge of the road: rising from the toe to berm_height at
berm_crest, level for berm_top, and falling back to the ground at
berm_base, each corner rounded over kBermRound either side (a parabola
meeting both faces, so that the slope is continuous), and its ends rising
over kBermTaper as smoothsteps. The defaults are those of Type D, the
mountable dike 6 in. high; Type E is 4 in. high, its crest at 1 ft and its
base 1 ft 4 in. Like the markers, berms are part of the surface (see
MarkerHeight), and the viewer lays the road's asphalt over them.

JSON (SI units, linear RGB colors):
\code
"roads": [{"points": [0.0, 0.0, 20.0, 1.5, 40.0, 6.0, 60.0, 14.0],
           "width": 6.8,
           "center_color": [0.78, 0.43, 0.02],
           "edge_color": [0.80, 0.80, 0.76],
           "marker_spacing": 7.3152, "marker_offset": 0.30,
           "marker_stagger": 0.55, "marker_length": 0.057,
           "marker_width": 0.119, "marker_height": 0.0103,
           "marker_color": [0.75, 0.50, 0.04],
           "recess_length": 1.524, "recess_flat": 0.305,
           "recess_width": 0.146, "recess_depth": 0.0127,
           "berms": [1, 120.0, 180.0, -1, 300.0, 342.5],
           "berm_height": 0.1524, "berm_crest": 0.508,
           "berm_base": 0.6604}]
\endcode
and the yellow domes of a town's centre line, in pairs every 3 ft:
\code
"marker_spacing": 0.9144, "marker_shape": "dome", "marker_offset": 0.065,
"marker_length": 0.102, "marker_height": 0.018
\endcode
*/
class Road : public parameter::List {
public:
  Road() {
    DeclareParameters();
  }
  virtual ~Road() override {}

  static const std::string get_array_key() {
    return "roads";
  }

  /*! \brief the width of each of the two lines along the middle (m) */
  static constexpr double kCenterLineWidth = 0.10;
  /*! \brief the gap between the two lines along the middle (m) */
  static constexpr double kCenterLineGap = 0.10;
  /*! \brief the width of the line along each edge (m) */
  static constexpr double kEdgeLineWidth = 0.12;
  /*! \brief from the edge of the road to its line (m) */
  static constexpr double kEdgeLineInset = 0.15;
  /*! \brief the polyline of the middle along which the markers are placed
   * and the viewer paints the lines: within this of the spline (m) */
  static constexpr double kPolylineTolerance = 0.002;
  /*! \brief and its pieces no longer than this (m) */
  static constexpr double kPolylineLongest = 4.0;
  /*! \brief over which the sides of a marker rise (m) */
  static constexpr double kMarkerRamp = 0.02;
  /*! \brief over which the walls of a recess rise (m) */
  static constexpr double kRecessWall = 0.01;
  /*! \brief over which the ends of a berm rise (m) */
  static constexpr double kBermTaper = 1.5;
  /*! \brief how far either side of a corner of a berm's section its
   * rounding reaches (m), about the 1 in. radius of Standard Plan A87B */
  static constexpr double kBermRound = 0.0254;

  const std::vector<double>& get_points() const {
    return points_;
  }
  double get_width() const {
    return width_;
  }
  const ksl_vec3_t& get_center_color() const {
    return center_color_;
  }
  const ksl_vec3_t& get_edge_color() const {
    return edge_color_;
  }
  bool get_center_line() const {
    return center_line_;
  }
  /*! \brief from one marker to the next (m), 0 for none */
  double get_marker_spacing() const {
    return marker_spacing_;
  }
  /*! \brief from the middle to each of a pair (m), 0 for one on the middle */
  double get_marker_offset() const {
    return marker_offset_;
  }
  /*! \brief how much further along the left one of a pair is (m) */
  double get_marker_stagger() const {
    return marker_stagger_;
  }
  double get_marker_length() const {
    return marker_length_;
  }
  double get_marker_width() const {
    return marker_width_;
  }
  /*! \brief whether the markers are non-reflective domes (marker_shape
   * "dome") rather than retroreflective blocks */
  bool get_marker_dome() const {
    return marker_shape_ == "dome";
  }
  double get_marker_height() const {
    return marker_height_;
  }
  const ksl_vec3_t& get_marker_color() const {
    return marker_color_;
  }
  /*! \brief the recess of each marker: its length along the road (m) */
  double get_recess_length() const {
    return recess_length_;
  }
  /*! \brief the length of its floor, at full depth (m) */
  double get_recess_flat() const {
    return recess_flat_;
  }
  double get_recess_width() const {
    return recess_width_;
  }
  /*! \brief its depth (m), 0 for markers on the surface */
  double get_recess_depth() const {
    return recess_depth_;
  }

  /*! \brief the berms, [side, start, end, ...] */
  const std::vector<double>& get_berms() const {
    return berms_;
  }
  double get_berm_height() const {
    return berm_height_;
  }
  /*! \brief from a berm's toe to its crest (m) */
  double get_berm_crest() const {
    return berm_crest_;
  }
  /*! \brief the width of its level top (m) */
  double get_berm_top() const {
    return berm_top_;
  }
  /*! \brief from its toe to the back of its base (m) */
  double get_berm_base() const {
    return berm_base_;
  }
  /*! \brief from the edge of the road to its toe (m) */
  double get_berm_offset() const {
    return berm_offset_;
  }

  /*!
  @brief places the markers and the berms along the road; called once its
  parameters are read (after Validate)
  */
  void PlaceMarkers();

  /*!
  @brief the height (m, up) of the markers and their recesses, and of the
  berms, at x, y (m, terrain frame) above the road, negative in a recess,
  and its slopes dh/dx and dh/dy: 0 off them
  */
  double MarkerHeight(double x, double y, double& h_x, double& h_y) const;

  /*!
  @brief the height (m, up) of a berm's section c (m) out from its toe, and
  its slope dh/dc
  */
  double BermSection(double c, double& h_c) const;

  /*! \brief the number of markers placed */
  size_t get_marker_count() const {
    return marker_x_.size();
  }
  /*! \brief whether the road has berms */
  bool has_berms() const {
    return !berms_.empty();
  }

  /*!
  @brief throws if the road is malformed: fewer than two control points, an
  odd number of coordinates, or a width that leaves no room for its lines
  @param [in] owner name of the terrain, for errors
  */
  void Validate(const std::string& owner) const;

  /*!
  @brief the middle of the road as a polyline, [x0, y0, x1, y1, ...]: the
  spline split into pieces until each is within tolerance (m) of the curve
  and no longer than longest (m)
  */
  std::vector<double> Polyline(double tolerance, double longest) const;

protected:
  void DeclareParameters() override;

private:
  std::vector<double> points_;
  double width_ = 0.0;
  ksl_vec3_t center_color_ = ksl_vec3(0.78, 0.43, 0.02);
  ksl_vec3_t edge_color_ = ksl_vec3(0.80, 0.80, 0.76);
  bool center_line_ = true;
  double marker_spacing_ = 0.0;
  std::string marker_shape_ = "block";
  double marker_offset_ = 0.0;
  double marker_stagger_ = 0.0;
  double marker_length_ = 0.10;
  double marker_width_ = 0.10;
  double marker_height_ = 0.018;
  ksl_vec3_t marker_color_ = ksl_vec3(0.75, 0.50, 0.04);
  double recess_length_ = 1.524;
  double recess_flat_ = 0.305;
  double recess_width_ = 0.146;
  double recess_depth_ = 0.0;
  std::vector<double> berms_;
  double berm_height_ = 0.1524;
  double berm_crest_ = 0.508;
  double berm_top_ = 0.0;
  double berm_base_ = 0.6604;
  double berm_offset_ = 0.0;
  /* the berms: the polyline's pieces (x0, y0 and the distance along the road
   * of each point), by square of kMarkerCell m those within reach of the
   * berms' backs, and the stretches of each side, (start, end) by start */
  std::vector<double> piece_x_, piece_y_, piece_s_;
  std::unordered_map<long long, std::vector<int>> piece_cells_;
  std::vector<double> berm_right_, berm_left_;
  double BermHeight(double x, double y, double& h_x, double& h_y) const;
  /* the markers: middles and directions along the road, and by square of
   * kMarkerCell m, those whose marker or recess reaches into it */
  static constexpr double kMarkerCell = 4.0;
  std::vector<double> marker_x_, marker_y_, marker_ux_, marker_uy_;
  std::unordered_map<long long, std::vector<int>> marker_cells_;
  static long long MarkerCell(long i, long j) {
    return (static_cast<long long>(i) << 32) ^ (j & 0xffffffffLL);
  }
};

} // namespace terrain
} // namespace core
} // namespace shift

#endif
