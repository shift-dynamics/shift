#include "shift/gui/simulation.h"

#include "shift/core/sensor/wetness.h"
#include "shift/core/force_module/vegetation.h"
#include "shift/gui/terrain_tree.h"

#include "shift/core/body/ancf.h"
#include "shift/core/body/flex.h"

#include "shift/core/checkpoint.h"
#include "shift/core/context.h"
#include "shift/core/factory.h"
#include "shift/core/logger/base.h"
#include "shift/core/exception.h"
#include "shift/core/body/base.h"
#include "shift/core/force_module/dem.h"
#include "shift/core/controller/schedule.h"
#include "shift/core/force_module/soil_contact.h"
#include "shift/core/force_module/sph_fluid.h"
#include "shift/core/force_module/tire/base.h"
#include "shift/core/geometry/cad.h"
#include "shift/core/geometry/mesh.h"
#include "shift/core/integrator/base.h"
#include "shift/core/sensor/sound.h"
#include "shift/core/log.h"
#include "shift/core/light/ies.h"
#include "shift/core/light/spot.h"
#include "shift/core/overlay/readout.h"
#include "shift/core/log.h"
#include "shift/core/environment/surface_material.h"
#include "shift/core/terrain/basic.h"
#include "shift/core/terrain/scm.h"
#include "shift/core/terrain/sph.h"
#include "shift/core/terrain/tiff.h"

#include "ksl/matrix.h"
#include "ksl/quaternion.h"
#include "ksl/SE3.h"
#include "ksl/vec3.h"

#include <H5Cpp.h>
#include <QImage>

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <random>
#include <sstream>
#include <limits>
#include <map>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <set>
#include <thread>

namespace shift {
namespace gui {

static double WallTime() {
  return std::chrono::duration<double>(
           std::chrono::steady_clock::now().time_since_epoch())
    .count();
}

/* a pose in single precision */
static ksl_SE3f_t ToPose(const ksl_SE3_t& d) {
  ksl_SE3f_t f;
  for(int k = 0; k < 12; k++) {
    f.as_array[k] = float(d.as_array[k]);
  }
  return f;
}

/* the box that holds no point yet, which points then grow */
static void EmptyBox(ksl_vec3f_t& box_min, ksl_vec3f_t& box_max) {
  box_min = ksl_vec3f(1e30f, 1e30f, 1e30f);
  box_max = ksl_vec3f(-1e30f, -1e30f, -1e30f);
}

static void ComputeMeshNormals(shift::gui::SceneMesh& mesh) {
  shift::gui::ComputeNormals(mesh.vertices, mesh.indices);
}

/* the closest point of triangle a, b, c to p, as barycentric coordinates
(Ericson, Real-Time Collision Detection, 5.1.5) */
static void ClosestOnTriangle(const ksl_vec3_t& p, const ksl_vec3_t& a,
                              const ksl_vec3_t& b, const ksl_vec3_t& c,
                              double l[3]) {
  ksl_vec3_t ab, ac, ap, bp, cp;
  ksl_subtract_vv(&b, &a, &ab);
  ksl_subtract_vv(&c, &a, &ac);
  ksl_subtract_vv(&p, &a, &ap);
  const double d1 = ksl_dot_vv(&ab, &ap), d2 = ksl_dot_vv(&ac, &ap);
  auto set = [&](double x, double y, double z) {
    l[0] = x;
    l[1] = y;
    l[2] = z;
  };
  if(d1 <= 0.0 && d2 <= 0.0) {
    return set(1.0, 0.0, 0.0);
  }
  ksl_subtract_vv(&p, &b, &bp);
  const double d3 = ksl_dot_vv(&ab, &bp), d4 = ksl_dot_vv(&ac, &bp);
  if(d3 >= 0.0 && d4 <= d3) {
    return set(0.0, 1.0, 0.0);
  }
  const double vc = d1 * d4 - d3 * d2;
  if(vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
    const double t = d1 / (d1 - d3);
    return set(1.0 - t, t, 0.0);
  }
  ksl_subtract_vv(&p, &c, &cp);
  const double d5 = ksl_dot_vv(&ab, &cp), d6 = ksl_dot_vv(&ac, &cp);
  if(d6 >= 0.0 && d5 <= d6) {
    return set(0.0, 0.0, 1.0);
  }
  const double vb = d5 * d2 - d1 * d6;
  if(vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
    const double t = d2 / (d2 - d6);
    return set(1.0 - t, 0.0, t);
  }
  const double va = d3 * d6 - d5 * d4;
  if(va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
    const double t = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    return set(0.0, 1.0 - t, t);
  }
  const double denominator = 1.0 / (va + vb + vc);
  const double y = vb * denominator, z = vc * denominator;
  set(1.0 - y - z, y, z);
}

/* half the mean length of the edges of the boundary triangles of a flexible
body's mesh: the spacing of its nodes on the surface */
static double FlexNodeSpacing(const shift::core::body::Flex& flex) {
  const auto& positions = flex.get_positions();
  double sum = 0.0;
  size_t count = 0;
  for(const auto& t : flex.get_mesh_boundary()) {
    for(int e = 0; e < 3; e++) {
      ksl_vec3_t d;
      ksl_subtract_vv(&positions[size_t(t[e])],
                      &positions[size_t(t[(e + 1) % 3])], &d);
      sum += ksl_vec3_l2norm(&d);
      count++;
    }
  }
  return count > 0 ? 0.5 * sum / double(count) : 0.0;
}

/* the shapes of a flexible body (the elastic coordinates', then the
fixed-interface modes computed, as SceneMesh::flex_basis) at the samples of
its CAD: those of the closest point of the mesh's surface, from the
quadratic shape functions of its boundary triangle, nearest the closest
node of the surface; and the vertices of the mesh drawn at that triangle's
nodes (vertex_point: the point of each vertex) with the same weights, for
the stress */
static void FlexSampleBasis(const shift::core::body::Flex& flex,
                            const std::vector<int>& vertex_point,
                            shift::gui::SceneCad& cad,
                            std::vector<float>* distances = nullptr) {
  const auto& positions = flex.get_positions();
  const auto& shapes = flex.get_shapes();
  const auto& computed_shapes = flex.get_computed_shapes();
  const size_t n = flex.get_elastic_count();
  const size_t computed = flex.get_frequencies().size();
  const size_t columns = n + computed;
  const auto& boundary = flex.get_mesh_boundary();
  const size_t samples = cad.sample_points.size() / 4;
  cad.sample_basis.assign(3 * columns * samples, 0.f);
  if(distances) {
    distances->assign(samples, std::numeric_limits<float>::max());
  }
  cad.sample_vertices.clear();
  cad.sample_weights.clear();
  if(boundary.empty() || samples == 0) {
    return;
  }
  /* a vertex drawn at each point (the faces' vertices at a node carry the
  same stress) */
  std::map<int, uint32_t> vertex_at;
  for(size_t v = 0; v < vertex_point.size(); v++) {
    vertex_at.emplace(vertex_point[v], uint32_t(v));
  }
  const bool stress = !vertex_at.empty();
  if(stress) {
    cad.sample_vertices.assign(6 * samples, 0u);
    cad.sample_weights.assign(6 * samples, 0.f);
  }
  /* the boundary triangles of each surface node, and the nodes in cells of
  a grid */
  std::map<int, std::vector<size_t>> triangles_of;
  for(size_t k = 0; k < boundary.size(); k++) {
    for(int node : boundary[k]) {
      triangles_of[node].push_back(k);
    }
  }
  const double cell = std::max(2.0 * FlexNodeSpacing(flex), 1e-9);
  auto key = [&](const ksl_vec3_t& x) {
    return std::array<int64_t, 3>{int64_t(std::floor(x.x / cell)),
                                  int64_t(std::floor(x.y / cell)),
                                  int64_t(std::floor(x.z / cell))};
  };
  std::map<std::array<int64_t, 3>, std::vector<int>> cells;
  for(const auto& [node, list] : triangles_of) {
    cells[key(positions[size_t(node)])].push_back(node);
  }
  for(size_t k = 0; k < samples; k++) {
    const float* x = cad.sample_points.data() + 4 * k;
    const ksl_vec3_t p = ksl_vec3(x[0], x[1], x[2]);
    /* the nearest surface node, the search growing ring by ring */
    const auto center = key(p);
    int nearest = -1;
    double best = 1e300;
    int last_ring = 64;
    for(int ring = 0; ring <= last_ring; ring++) {
      for(int64_t i = -ring; i <= ring; i++) {
        for(int64_t j = -ring; j <= ring; j++) {
          for(int64_t m = -ring; m <= ring; m++) {
            if(std::max({std::abs(i), std::abs(j), std::abs(m)}) != ring) {
              continue;
            }
            auto it = cells.find({center[0] + i, center[1] + j,
                                  center[2] + m});
            if(it == cells.end()) {
              continue;
            }
            for(int node : it->second) {
              ksl_vec3_t d;
              ksl_subtract_vv(&positions[size_t(node)], &p, &d);
              const double distance = ksl_dot_vv(&d, &d);
              if(distance < best) {
                best = distance;
                nearest = node;
              }
            }
          }
        }
      }
      /* a node found in this ring may be farther than one in the next */
      if(nearest >= 0 && last_ring == 64) {
        last_ring = ring + 1;
      }
    }
    if(nearest < 0) {
      continue;
    }
    /* the closest point of the triangles of that node */
    double best_distance = 1e300;
    size_t triangle = 0;
    double l[3] = {1.0, 0.0, 0.0};
    for(size_t t : triangles_of[nearest]) {
      const auto& tri = boundary[t];
      double b[3];
      ClosestOnTriangle(p, positions[size_t(tri[0])], positions[size_t(tri[1])],
                        positions[size_t(tri[2])], b);
      ksl_vec3_t q = ksl_vec3(0.0, 0.0, 0.0);
      for(int c = 0; c < 3; c++) {
        ksl_axpy_vv(b[c], &positions[size_t(tri[c])], &q);
      }
      ksl_vec3_t d;
      ksl_subtract_vv(&q, &p, &d);
      const double distance = ksl_dot_vv(&d, &d);
      if(distance < best_distance) {
        best_distance = distance;
        triangle = t;
        std::copy(b, b + 3, l);
      }
    }
    if(distances) {
      (*distances)[k] = float(std::sqrt(best_distance));
    }
    /* quadratic triangle: corners l_i (2 l_i - 1), mid-sides 4 l_i l_j
    (3 between 0 and 1, 4 between 1 and 2, 5 between 2 and 0) */
    const double N[6] = {l[0] * (2.0 * l[0] - 1.0), l[1] * (2.0 * l[1] - 1.0),
                         l[2] * (2.0 * l[2] - 1.0), 4.0 * l[0] * l[1],
                         4.0 * l[1] * l[2], 4.0 * l[2] * l[0]};
    float* basis = cad.sample_basis.data() + 3 * columns * k;
    for(int a = 0; a < 6; a++) {
      const size_t node = size_t(boundary[triangle][a]);
      if(stress) {
        auto it = vertex_at.find(int(node));
        if(it != vertex_at.end()) {
          cad.sample_vertices[6 * k + size_t(a)] = it->second;
          cad.sample_weights[6 * k + size_t(a)] = float(N[a]);
        }
      }
      for(size_t j = 0; j < n; j++) {
        for(int c = 0; c < 3; c++) {
          basis[3 * j + c] += float(N[a] * shapes[node * n + j].lin.at[c]);
        }
      }
      for(size_t m = 0; m < computed; m++) {
        for(int c = 0; c < 3; c++) {
          basis[3 * (n + m) + c] +=
            float(N[a] * computed_shapes[3 * (node * computed + m) + c]);
        }
      }
    }
  }
}

static shift::gui::SceneMesh
MakeSceneMesh(const shift::gui::MeshData& data,
              const std::vector<shift::gui::MaterialData>& materials,
              shift::gui::TextureLoader& textures) {
  shift::gui::SceneMesh mesh;

  const size_t vertex_count = data.vertices.size() / 3;
  const bool has_normals = data.normals.size() == data.vertices.size();
  const bool has_uvs = data.texture_coordinates.size() == data.vertices.size();
  mesh.vertices.resize(vertex_count);
  EmptyBox(mesh.bounds_min, mesh.bounds_max);
  for(size_t i = 0; i < vertex_count; i++) {
    for(int k = 0; k < 3; k++) {
      mesh.vertices[i].position[k] = data.vertices[3 * i + k];
      mesh.vertices[i].normal[k] = has_normals ? data.normals[3 * i + k] : 0.f;
      mesh.bounds_min.at[k] =
        std::min(mesh.bounds_min.at[k], data.vertices[3 * i + k]);
      mesh.bounds_max.at[k] =
        std::max(mesh.bounds_max.at[k], data.vertices[3 * i + k]);
    }
    /* assimp gives texture coordinates with v = 0 at the bottom of the image
    (OpenGL); the texture layers are uploaded with the top row of the image at
    v = 0 */
    if(has_uvs) {
      mesh.vertices[i].uv[0] = data.texture_coordinates[3 * i + 0];
      mesh.vertices[i].uv[1] = 1.f - data.texture_coordinates[3 * i + 1];
    } else {
      mesh.vertices[i].uv[0] = mesh.vertices[i].uv[1] = 0.f;
    }
  }
  mesh.indices.assign(data.faces.begin(), data.faces.end());
  if(!has_normals) {
    ComputeMeshNormals(mesh);
  }

  if(data.material_index >= 0 &&
     data.material_index < static_cast<int>(materials.size())) {
    const auto& material = materials[data.material_index];
    mesh.albedo = ksl_vec3f(material.Kd[0], material.Kd[1], material.Kd[2]);
    mesh.opacity = std::clamp(material.opacity, 0.f, 1.f);
    mesh.alpha_cutoff = material.alpha_cutoff;
    mesh.retroreflective = material.retroreflective;
    mesh.emissive = ksl_vec3f(material.emissive[0], material.emissive[1],
                              material.emissive[2]);
    // use the metallic-roughness value if given, otherwise map the
    // Blinn-Phong exponent to an approximately equivalent GGX roughness
    const float roughness = material.roughness >= 0.f
                              ? material.roughness
                              : std::sqrt(2.f / (material.Ns + 2.f));
    mesh.roughness = std::clamp(roughness, 0.05f, 1.f);
    mesh.metallic = std::clamp(material.metalness, 0.f, 1.f);

    mesh.base_color_layer = textures.Load(material.base_color_map);
    mesh.metallic_roughness_layer = textures.LoadMetallicRoughness(
      material.metallic_roughness_map, material.metallic_map,
      material.roughness_map);
    mesh.normal_layer = textures.Load(material.normal_map);
    mesh.normal_scale = material.normal_scale;
    mesh.triplanar = material.triplanar;
    mesh.texture_scale = material.texture_scale;
  }
  return mesh;
}

/* a KSL single precision vector of a double precision one */
static ksl_vec3f_t ToVec3f(const ksl_vec3_t& v) {
  return ksl_vec3f(float(v.x), float(v.y), float(v.z));
}

/* a sphere of center c and radius r in mesh, of segments around its z axis
and rings from pole to pole, its triangles wound counterclockwise seen from
outside */
static void AddSphere(const std::array<float, 3>& c, float r, int segments,
                      int rings, shift::gui::SceneMesh& mesh) {
  const uint32_t first = static_cast<uint32_t>(mesh.vertices.size());
  for(int j = 0; j <= rings; j++) {
    const double polar = M_PI * j / rings;
    for(int i = 0; i <= segments; i++) {
      const double azimuth = 2.0 * M_PI * i / segments;
      const float n[3] = {float(std::sin(polar) * std::cos(azimuth)),
                          float(std::sin(polar) * std::sin(azimuth)),
                          float(std::cos(polar))};
      shift::gui::Vertex v;
      for(int k = 0; k < 3; k++) {
        v.position[k] = c[k] + r * n[k];
        v.normal[k] = n[k];
      }
      v.uv[0] = float(i) / segments;
      v.uv[1] = float(j) / rings;
      mesh.vertices.push_back(v);
    }
  }
  const uint32_t row = uint32_t(segments + 1);
  for(uint32_t j = 0; j < uint32_t(rings); j++) {
    for(uint32_t i = 0; i < uint32_t(segments); i++) {
      const uint32_t a = first + j * row + i, b = a + 1, d = a + row,
                     e = d + 1;
      if(j > 0) {
        mesh.indices.insert(mesh.indices.end(), {a, d, b});
      }
      if(j + 1 < uint32_t(rings)) {
        mesh.indices.insert(mesh.indices.end(), {b, d, e});
      }
    }
  }
  for(int k = 0; k < 3; k++) {
    mesh.bounds_min.at[k] = std::min(mesh.bounds_min.at[k], c[k] - r);
    mesh.bounds_max.at[k] = std::max(mesh.bounds_max.at[k], c[k] + r);
  }
}

/* triangles of vertices in mesh, flat shaded: each triangle its own three
vertices, of its normal */
static void AddTriangles(
  const std::vector<std::array<float, 3>>& vertices,
  const std::vector<std::array<uint32_t, 3>>& triangles,
  shift::gui::SceneMesh& mesh) {
  for(const auto& t : triangles) {
    const auto& a = vertices[t[0]];
    const auto& b = vertices[t[1]];
    const auto& c = vertices[t[2]];
    /* the normal divided by its length, which for a particle a few millimeters
    across is twice an area of the order of 1e-5 m^2 (QVector3D::normalized()
    returned zero below 1e-5, and the face was drawn black); a triangle of no
    area is left out */
    const ksl_vec3f_t pa = ksl_vec3f(a[0], a[1], a[2]);
    const ksl_vec3f_t pb = ksl_vec3f(b[0], b[1], b[2]);
    const ksl_vec3f_t pc = ksl_vec3f(c[0], c[1], c[2]);
    ksl_vec3f_t ab, ac, n;
    ksl_subtract_vvf(&pb, &pa, &ab);
    ksl_subtract_vvf(&pc, &pa, &ac);
    ksl_cross_vvf(&ab, &ac, &n);
    const float length = ksl_vec3f_l2norm(&n);
    if(!(length > 0.0f)) {
      continue;
    }
    ksl_vec3f_scale(&n, 1.0f / length);
    for(int k = 0; k < 3; k++) {
      const auto& x = vertices[t[k]];
      shift::gui::Vertex v;
      for(int i = 0; i < 3; i++) {
        v.position[i] = x[i];
        v.normal[i] = n.at[i];
        mesh.bounds_min.at[i] = std::min(mesh.bounds_min.at[i], x[i]);
        mesh.bounds_max.at[i] = std::max(mesh.bounds_max.at[i], x[i]);
      }
      v.uv[0] = v.uv[1] = 0.0f;
      mesh.indices.push_back(static_cast<uint32_t>(mesh.vertices.size()));
      mesh.vertices.push_back(v);
    }
  }
}

/* the tints of the rock texture of the shapes of particles, in turn, so that
neighboring shapes differ as stones of one bed do: pale, buff, gray, tan,
dark gray, brown */
static const float kParticleTints[][3] = {
  {0.85f, 0.84f, 0.82f}, {0.80f, 0.74f, 0.64f}, {0.62f, 0.62f, 0.63f},
  {0.74f, 0.68f, 0.58f}, {0.48f, 0.47f, 0.46f}, {0.64f, 0.56f, 0.47f}};

/* the pose of a particle: its principal axes at its center of mass */
static ksl_SE3f_t ParticlePose(const double position[3],
                               const float orientation[4]) {
  /* scalar last, as KSL's; in double precision, as KSL's single precision
  ksl_quaternionf_toMat3x3f takes z y for z w in two entries */
  ksl_quaternion_t q;
  for(int k = 0; k < 4; k++) {
    q.at[k] = orientation[k];
  }
  ksl_mat3x3_t r;
  ksl_quaternion_toMat3x3(&q, &r);
  ksl_SE3f_t pose;
  for(int c = 0; c < 3; c++) {
    for(int k = 0; k < 3; k++) {
      pose.R.at[c][k] = float(r.at[c][k]);
    }
  }
  pose.t = ksl_vec3f(float(position[0]), float(position[1]),
                     float(position[2]));
  return pose;
}

/* a terrain: its control points for the tessellation shaders, and a
triangle mesh of the surface (terrain::Basic::LocalZ) in world coordinates,
for the ray tracer and devices without tessellation. A deformable terrain
(terrain::Scm) is drawn over its grid only, bilinear between the nodes as
the soil models see it, with a ring of the undisturbed surface one spacing
beyond the grid, where its surface returns to the undisturbed one; its
control points start on the undisturbed surface (Simulation::ScmView) and
its mesh stays there */
/* the most samples of the aerial images of a scene's material maps: beyond
it, the finest levels of an image are left out */
static constexpr long kMaximumImageSamples = 1L << 26;

/* the levels of the aerial image over a material map (core::terrain::
MapImage), read into map.image: of each, the box of its blocks with samples;
a warning, and none, if the file cannot be read or is not an 8 bit image of
3 or 4 channels */
/* the heights of the image of map (MapImage height_filename), over the
boxes of its levels; none if the file is not of 8 bit samples, or of fewer
levels */
static void LoadMapImageHeights(const shift::core::terrain::MapImage& image,
                                const std::string& owner,
                                shift::gui::SceneMaterialMap& map) {
  shift::core::terrain::TiffReader reader;
  std::string error;
  if(!reader.Open(image.get_height_path(), error)) {
    qWarning("Terrain %s: material_map: image: heights: %s", owner.c_str(),
             error.c_str());
    return;
  }
  const bool sae = image.is_sae();
  size_t l = 0;
  do {
    if(reader.get_bits() != 8 || reader.is_float() ||
       reader.get_channels() != 1) {
      qWarning("Terrain %s: material_map: image: heights: level %d is not "
               "an 8 bit single channel image; the heights are left out",
               owner.c_str(), int(l));
      break;
    }
    auto& level = map.image[l];
    if(level.pixels.empty()) {
      continue;
    }
    level.heights.assign(level.pixels.size(), 0);
    bool any = false;
    const bool read = reader.ForEachPixelBlock(
      [&](long column, long row, long w, long h,
          const std::vector<double>& samples) {
        for(long y = 0; y < h; y++) {
          for(long x = 0; x < w; x++) {
            const long i = (sae ? column + x : row + y) - level.i0;
            const long j = (sae ? row + y : column + x) - level.j0;
            const double v = samples[size_t(y) * size_t(w) + size_t(x)];
            if(i < 0 || j < 0 || i >= level.width || j >= level.height ||
               !(v > 0.0)) {
              continue;
            }
            level.heights[size_t(j) * size_t(level.width) + size_t(i)] =
              uint8_t(std::min(v, 255.0));
            any = true;
          }
        }
      },
      error);
    if(!read || !any) {
      level.heights.clear();
    }
    if(!read) {
      qWarning("Terrain %s: material_map: image: heights: level %d: %s",
               owner.c_str(), int(l), error.c_str());
      break;
    }
  } while(++l < map.image.size() && reader.NextReducedImage(error));
  map.image_height_scale = float(image.get_height_scale());
}

/* the lane markings of the roads of a material map: the middle of each road
as straight pieces within kRoadTolerance of its spline, and a grid of
squares kRoadCell a side listing the pieces within reach of each (the half
width of their road, the offset and base of its berms, and a margin) */
static void LoadRoads(const shift::core::terrain::MaterialMap& map,
                      shift::gui::SceneMaterialMap& m) {
  // the polyline along which the core places the markers
  constexpr double kRoadTolerance =
    shift::core::terrain::Road::kPolylineTolerance;
  constexpr double kRoadLongest = shift::core::terrain::Road::kPolylineLongest;
  constexpr float kRoadCell = 8.f;         // m, the side of a square
  // m beyond the half width: the asphalt of the map, which the viewer hides
  // beyond the road, blends out a sample and its blend width past it
  constexpr float kRoadMargin = 1.5f;
  float lo[2] = {1e30f, 1e30f}, hi[2] = {-1e30f, -1e30f};
  for(const shift::core::terrain::Road* road : map.get_roads()) {
    shift::gui::SceneMaterialMap::Road r;
    r.half_width = float(0.5 * road->get_width());
    // no double line: a line of no width, which covers nothing
    r.center_width =
      road->get_center_line()
        ? float(shift::core::terrain::Road::kCenterLineWidth)
        : 0.f;
    r.center_line = float(0.5 * shift::core::terrain::Road::kCenterLineGap +
                          0.5 * shift::core::terrain::Road::kCenterLineWidth);
    r.edge_width = float(shift::core::terrain::Road::kEdgeLineWidth);
    r.edge_line = float(0.5 * road->get_width() - shift::core::terrain::Road::kEdgeLineInset -
                        0.5 * shift::core::terrain::Road::kEdgeLineWidth);
    r.center_color = ToVec3f(road->get_center_color());
    r.edge_color = ToVec3f(road->get_edge_color());
    r.marker_spacing = float(road->get_marker_spacing());
    r.marker_offset = float(road->get_marker_offset());
    r.marker_stagger = float(road->get_marker_stagger());
    r.marker_length = float(road->get_marker_length());
    r.marker_width = float(road->get_marker_width());
    r.marker_color = ToVec3f(road->get_marker_color());
    r.marker_height = float(road->get_marker_height());
    r.marker_dome = road->get_marker_dome() ? 1.f : 0.f;
    if(road->get_recess_depth() > 0.0) {
      r.recess_depth = float(road->get_recess_depth());
      r.recess_length = float(road->get_recess_length());
      r.recess_flat = float(road->get_recess_flat());
      r.recess_width = float(road->get_recess_width());
    }
    if(road->has_berms()) {
      r.berm_height = float(road->get_berm_height());
      r.berm_crest = float(road->get_berm_crest());
      r.berm_top = float(road->get_berm_top());
      r.berm_base = float(road->get_berm_base());
      r.berm_offset = float(road->get_berm_offset());
      std::vector<std::pair<float, float>> right, left;
      const std::vector<double>& berms = road->get_berms();
      for(size_t k = 0; k + 2 < berms.size(); k += 3) {
        (berms[k] > 0.0 ? right : left)
          .push_back({float(berms[k + 1]), float(berms[k + 2])});
      }
      for(auto* side : {&right, &left}) {
        std::sort(side->begin(), side->end());
        auto& out = side == &right ? r.berm_right : r.berm_left;
        for(const auto& b : *side) {
          out.push_back(b.first);
          out.push_back(b.second);
        }
      }
    }
    /* the reach of the road's pieces: its asphalt, and its berms' backs */
    const float road_reach =
      r.half_width + r.berm_offset + r.berm_base + kRoadMargin;
    const int index = int(m.roads.size());
    const std::vector<double> line =
      road->Polyline(kRoadTolerance, kRoadLongest);
    /* the asphalt: the material under the middle of the most pieces */
    std::vector<int> found(map.get_materials().size(), 0);
    double station = 0.0;
    for(size_t k = 0; k + 3 < line.size(); k += 2) {
      const int material =
        map.MaterialIndex(0.5 * (line[k] + line[k + 2]),
                          0.5 * (line[k + 1] + line[k + 3]));
      if(material >= 0) {
        found[size_t(material)]++;
      }
      for(int c = 0; c < 4; c++) {
        m.road_pieces.push_back(float(line[k + size_t(c)]));
      }
      m.road_piece_road.push_back(index);
      m.road_piece_station.push_back(float(station));
      station += std::hypot(line[k + 2] - line[k], line[k + 3] - line[k + 1]);
      for(int c = 0; c < 2; c++) {
        const float reach = road_reach;
        lo[c] = std::min(lo[c], float(std::min(line[k + size_t(c)],
                                                line[k + 2 + size_t(c)])) -
                                  reach);
        hi[c] = std::max(hi[c], float(std::max(line[k + size_t(c)],
                                                line[k + 2 + size_t(c)])) +
                                  reach);
      }
    }
    const auto most = std::max_element(found.begin(), found.end());
    if(most != found.end() && *most > 0) {
      r.material = int(most - found.begin());
    }
    m.roads.push_back(r);
  }
  const size_t pieces = m.road_piece_road.size();
  if(pieces == 0) {
    return;
  }
  m.road_cell = kRoadCell;
  m.road_origin[0] = lo[0];
  m.road_origin[1] = lo[1];
  m.road_cells_x = std::max(int(std::ceil((hi[0] - lo[0]) / kRoadCell)), 1);
  m.road_cells_y = std::max(int(std::ceil((hi[1] - lo[1]) / kRoadCell)), 1);
  const size_t cells = size_t(m.road_cells_x) * size_t(m.road_cells_y);
  /* the squares of each piece's box widened by the reach, counted, then
  listed */
  auto squares = [&](size_t k, int& i0, int& j0, int& i1, int& j1) {
    const float* p = &m.road_pieces[4 * k];
    const auto& road = m.roads[size_t(m.road_piece_road[k])];
    const float reach =
      road.half_width + road.berm_offset + road.berm_base + kRoadMargin;
    auto cell = [&](float v, int c, int count) {
      return std::clamp(int(std::floor((v - m.road_origin[c]) / kRoadCell)),
                        0, count - 1);
    };
    i0 = cell(std::min(p[0], p[2]) - reach, 0, m.road_cells_x);
    i1 = cell(std::max(p[0], p[2]) + reach, 0, m.road_cells_x);
    j0 = cell(std::min(p[1], p[3]) - reach, 1, m.road_cells_y);
    j1 = cell(std::max(p[1], p[3]) + reach, 1, m.road_cells_y);
  };
  m.road_cell_start.assign(cells + 1, 0);
  for(size_t k = 0; k < pieces; k++) {
    int i0, j0, i1, j1;
    squares(k, i0, j0, i1, j1);
    for(int j = j0; j <= j1; j++) {
      for(int i = i0; i <= i1; i++) {
        m.road_cell_start[size_t(j) * size_t(m.road_cells_x) + size_t(i) +
                          1]++;
      }
    }
  }
  for(size_t c = 0; c < cells; c++) {
    m.road_cell_start[c + 1] += m.road_cell_start[c];
  }
  m.road_cell_pieces.assign(size_t(m.road_cell_start[cells]), 0);
  std::vector<int32_t> fill(m.road_cell_start.begin(),
                            m.road_cell_start.end() - 1);
  for(size_t k = 0; k < pieces; k++) {
    int i0, j0, i1, j1;
    squares(k, i0, j0, i1, j1);
    for(int j = j0; j <= j1; j++) {
      for(int i = i0; i <= i1; i++) {
        const size_t c = size_t(j) * size_t(m.road_cells_x) + size_t(i);
        m.road_cell_pieces[size_t(fill[c]++)] = int32_t(k);
      }
    }
  }
}

static void LoadMapImage(const shift::core::terrain::MapImage& image,
                         const std::string& owner,
                         shift::gui::SceneMaterialMap& map) {
  map.image.clear();
  map.image_x_scale = float(image.get_x_scale());
  map.image_y_scale = float(image.get_y_scale());
  shift::core::terrain::TiffReader reader;
  std::string error;
  if(!reader.Open(image.get_path(), error)) {
    qWarning("Terrain %s: material_map: image: %s", owner.c_str(),
             error.c_str());
    return;
  }
  const bool sae = image.is_sae();
  long total = 0;
  do {
    const int channels = reader.get_channels();
    if(reader.get_bits() != 8 || reader.is_float() || channels < 3) {
      qWarning("Terrain %s: material_map: image: level %d is not an 8 bit "
               "RGB or RGBA image; the image is left out",
               owner.c_str(), int(map.image.size()));
      map.image.clear();
      return;
    }
    /* the blocks, at their samples of the terrain frame */
    struct Block {
      long i, j, w, h;
      std::vector<uint32_t> pixels;
    };
    std::vector<Block> blocks;
    long i0 = LONG_MAX, j0 = LONG_MAX, i1 = -1, j1 = -1;
    const bool read = reader.ForEachPixelBlock(
      [&](long column, long row, long w, long h,
          const std::vector<double>& samples) {
        Block b;
        b.i = sae ? column : row;
        b.j = sae ? row : column;
        b.w = sae ? w : h;
        b.h = sae ? h : w;
        b.pixels.assign(size_t(w) * size_t(h), 0);
        bool any = false;
        for(long y = 0; y < h; y++) {
          for(long x = 0; x < w; x++) {
            const double* p =
              &samples[(size_t(y) * size_t(w) + size_t(x)) * size_t(channels)];
            uint32_t word = 0;
            bool missing = false;
            for(int c = 0; c < 4; c++) {
              const double v = c < 3 || channels > 3 ? p[c] : 255.0;
              missing = missing || std::isnan(v);
              word |= uint32_t(std::clamp(v, 0.0, 255.0)) << (8 * c);
            }
            if(missing || word == 0) {
              continue; // none: transparent black, as GDAL fills tiles
            }
            const long bx = sae ? x : y, by = sae ? y : x;
            b.pixels[size_t(by) * size_t(b.w) + size_t(bx)] = word;
            any = true;
          }
        }
        if(any) {
          i0 = std::min(i0, b.i);
          j0 = std::min(j0, b.j);
          i1 = std::max(i1, b.i + b.w);
          j1 = std::max(j1, b.j + b.h);
          blocks.push_back(std::move(b));
        }
      },
      error);
    if(!read) {
      qWarning("Terrain %s: material_map: image: level %d: %s",
               owner.c_str(), int(map.image.size()), error.c_str());
      map.image.clear();
      return;
    }
    shift::gui::SceneMaterialMap::ImageLevel level;
    if(!blocks.empty()) {
      level.i0 = int(i0);
      level.j0 = int(j0);
      level.width = int(i1 - i0);
      level.height = int(j1 - j0);
      level.pixels.assign(size_t(level.width) * size_t(level.height), 0);
      for(const Block& b : blocks) {
        for(long y = 0; y < b.h; y++) {
          std::copy_n(&b.pixels[size_t(y) * size_t(b.w)], b.w,
                      &level.pixels[size_t(b.j - j0 + y) *
                                      size_t(level.width) +
                                    size_t(b.i - i0)]);
        }
      }
    }
    total += long(level.pixels.size());
    map.image.push_back(std::move(level));
  } while(reader.NextReducedImage(error));
  if(!error.empty()) {
    qWarning("Terrain %s: material_map: image: %s", owner.c_str(),
             error.c_str());
  }
  /* within the budget: the finest levels left out */
  for(size_t l = 0; l + 1 < map.image.size() && total > kMaximumImageSamples;
      l++) {
    if(!map.image[l].pixels.empty()) {
      qWarning("Terrain %s: material_map: image: level %d left out, of more "
               "samples than the viewer holds",
               owner.c_str(), int(l));
    }
    total -= long(map.image[l].pixels.size());
    map.image[l] = shift::gui::SceneMaterialMap::ImageLevel();
  }
  while(!map.image.empty() && map.image.back().pixels.empty()) {
    map.image.pop_back();
  }
  if(image.has_heights() && !map.image.empty()) {
    LoadMapImageHeights(image, owner, map);
  }
}

/*! \brief the share of the surface of a ground that shows wet: the share of
 * its pores the water beyond what its clay holds fills. The water held
 * w' (Fecan, Marticorena and Bergametti 1999; DustGround::HeldWater) coats
 * the particles and leaves the surface looking dry; the rest, by volume
 * (m - w') rho_b / rho_w of the ground, fills the pores, a share
 * phi = 1 - rho_b / rho_s of it, rho_s = 2650 kg/m^3 of quartz */
static float WetShare(const shift::core::environment::SurfaceMaterial& m) {
  shift::gui::DustGround ground;
  ground.clay = float(100.0 * m.get_clay());
  const double held = 0.01 * double(ground.HeldWater());
  const double free = m.get_moisture() - held;
  const double porosity = 1.0 - m.get_bulk_density() / 2650.0;
  if(!(free > 0.0) || !(porosity > 0.0)) {
    return 0.f;
  }
  return float(std::min(free * m.get_bulk_density() / (1000.0 * porosity),
                        1.0));
}

static int AddTerrain(const shift::core::terrain::Basic& terrain,
                      shift::gui::TextureLoader& textures,
                      shift::gui::Scene& scene) {
  constexpr int kMaximumMeshSamples = 513; // per side
  constexpr int kMinimumMeshSamples = 257; // per side
  /* a terrain of more control points a side, or with some missing, is
  drawn from its tiles */
  constexpr int kMaximumDenseSamples = 4096;
  constexpr long kMaximumSparseMeshVertices = 1L << 22;
  const auto* scm = dynamic_cast<const shift::core::terrain::Scm*>(&terrain);
  double x_extent = terrain.get_x_extent();
  double y_extent = terrain.get_y_extent();
  double x0 = 0.0, y0 = 0.0; // of the control points in the terrain frame
  shift::gui::SceneTerrain t;
  if(scm) {
    const long nx = scm->get_node_count_x(), ny = scm->get_node_count_y();
    x0 = scm->NodeX(-1);
    y0 = scm->NodeY(-1);
    x_extent = scm->get_spacing() * double(nx + 1);
    y_extent = scm->get_spacing() * double(ny + 1);
    t.width = static_cast<int>(nx + 2);
    t.height = static_cast<int>(ny + 2);
    t.z.reserve(size_t(t.width) * size_t(t.height));
    for(long j = -1; j <= ny; j++) {
      for(long i = -1; i <= nx; i++) {
        /* under an SPH region, its floor: its particles are the surface */
        const auto* sph = dynamic_cast<const shift::core::terrain::Sph*>(
          scm->RegionAt(scm->NodeX(i), scm->NodeY(j)));
        t.z.push_back(float(sph ? sph->FloorZ(scm->NodeX(i), scm->NodeY(j))
                                : scm->UndisturbedZ(i, j)));
      }
    }
    t.x_scale = t.y_scale = float(scm->get_spacing());
    t.bicubic = false;
    t.deformable = true;
  } else {
    const auto& points = terrain.get_control_points();
    t.width = static_cast<int>(terrain.get_x_samples());
    t.height = static_cast<int>(terrain.get_y_samples());
    t.x_scale = float(terrain.get_x_scale());
    t.y_scale = float(terrain.get_y_scale());
    t.bicubic = terrain.is_bicubic();
    auto as_float = [](double z) {
      return std::isnan(z) ? shift::gui::SceneTerrain::kMissingZ : float(z);
    };
    if(terrain.get_level_count() == 1 && points.IsComplete() &&
       t.width <= kMaximumDenseSamples && t.height <= kMaximumDenseSamples) {
      /* every control point, in one texture */
      t.z.resize(size_t(t.width) * size_t(t.height));
      for(long j = 0; j < t.height; j++) {
        for(long i = 0; i < t.width; i++) {
          t.z[size_t(j) * size_t(t.width) + size_t(i)] =
            as_float(points.At(i, j));
        }
      }
    } else {
      /* the tiles with control points, of each level */
      t.tile_size = int(shift::core::terrain::TileGrid<double>::kSize);
      int32_t count = 0;
      for(int l = 0; l < terrain.get_level_count(); l++) {
        const auto& grid = terrain.get_level(l);
        shift::gui::SceneTerrain::Level level;
        level.width = int(grid.get_nx());
        level.height = int(grid.get_ny());
        level.tiles_x = int(grid.get_tiles_x());
        level.tiles_y = int(grid.get_tiles_y());
        level.table = int(t.tile_table.size());
        t.tile_table.resize(t.tile_table.size() + size_t(level.tiles_x) *
                                                    size_t(level.tiles_y),
                            -1);
        for(long ty = 0; ty < grid.get_tiles_y(); ty++) {
          for(long tx = 0; tx < grid.get_tiles_x(); tx++) {
            const std::vector<double>& tile = grid.Tile(tx, ty);
            if(tile.empty()) {
              continue;
            }
            t.tile_table[size_t(level.table) +
                         size_t(ty) * size_t(level.tiles_x) + size_t(tx)] =
              count++;
            for(double z : tile) {
              t.z.push_back(as_float(z));
            }
          }
        }
        t.levels.push_back(level);
      }
    }
  }
  if(!(x_extent > 0.0) || !(y_extent > 0.0)) {
    return -1;
  }
  /* the terrain's pose, its origin moved to (x0, y0) in its frame */
  ksl_SE3f_t pose = ToPose(terrain.get_pose());
  const ksl_SE3f_t terrain_frame = pose; // the material map's origin
  const ksl_vec3f_t corner = ksl_vec3f(float(x0), float(y0), 0.f);
  ksl_vec3f_t origin;
  ksl_product_dvf(&pose, &corner, &origin);
  pose.t = origin;
  t.pose = pose;

  /* the mesh, in world coordinates */
  shift::gui::SceneMesh mesh;
  mesh.albedo = ksl_vec3f(0.42f, 0.38f, 0.33f); // dry earth
  mesh.roughness = 0.95f;
  mesh.base_color_layer = textures.Load(terrain.get_texture_path());
  if(mesh.base_color_layer >= 0) {
    mesh.albedo = ksl_vec3f(1.f, 1.f, 1.f);
  }
  mesh.normal_layer = textures.Load(terrain.get_normal_map_path());
  mesh.normal_scale = float(terrain.get_normal_scale());
  mesh.triplanar = true; // along the world axes: the mesh is on the fixed body
  mesh.texture_scale = float(terrain.get_texture_scale());
  mesh.texture_variation = terrain.get_texture_variation();
  // no grid of repeated tiles over its extent: hex-tiled, unless its tiles
  // are varied instead
  mesh.hex_tiling = !mesh.texture_variation;
  for(const auto* surface : terrain.get_surfaces()) {
    shift::gui::SceneSurface s;
    s.base_color_layer = textures.Load(surface->get_texture_path());
    if(s.base_color_layer < 0) {
      continue; // not found: drawn without it
    }
    s.normal_layer = textures.Load(surface->get_normal_map_path());
    s.normal_scale = float(surface->get_normal_scale());
    s.texture_scale = float(surface->get_texture_scale());
    s.patch_size = float(surface->get_patch_size());
    s.level = shift::gui::SurfaceNoiseLevel(
      static_cast<int>(mesh.surfaces.size()), surface->get_coverage());
    mesh.surfaces.push_back(s);
  }
  /* the surface materials by area, in place of the terrain's texture */
  if(const auto* map = terrain.get_material_map()) {
    int materials = 0;
    for(const auto& m : scene.material_maps) {
      materials += int(m.materials.size());
    }
    if(int(scene.material_maps.size()) ==
         shift::gui::Scene::kMaxMaterialMaps ||
       materials + int(map->get_materials().size()) >
         shift::gui::Scene::kMaxGroundMaterials) {
      qWarning("Terrain %s: more than %d material maps or %d surface "
               "materials in the scene; drawn with its own texture",
               terrain.get_name().c_str(),
               shift::gui::Scene::kMaxMaterialMaps,
               shift::gui::Scene::kMaxGroundMaterials);
    } else {
      shift::gui::SceneMaterialMap m;
      ksl_SE3f_inverted(&terrain_frame, &m.world_to_map);
      m.width = int(map->get_x_samples());
      m.height = int(map->get_y_samples());
      m.x_scale = float(map->get_x_scale());
      m.y_scale = float(map->get_y_scale());
      m.blend_width = float(map->get_blend_width());
      const auto& indices = map->get_indices();
      if(indices.IsComplete() && m.width <= kMaximumDenseSamples &&
         m.height <= kMaximumDenseSamples) {
        m.indices.resize(size_t(m.width) * size_t(m.height));
        for(long j = 0; j < m.height; j++) {
          for(long i = 0; i < m.width; i++) {
            m.indices[size_t(j) * size_t(m.width) + size_t(i)] =
              indices.At(i, j);
          }
        }
      } else {
        m.tile_size = int(indices.kSize);
        m.tile_table.assign(
          size_t(indices.get_tiles_x()) * size_t(indices.get_tiles_y()), -1);
        int32_t count = 0;
        for(long ty = 0; ty < indices.get_tiles_y(); ty++) {
          for(long tx = 0; tx < indices.get_tiles_x(); tx++) {
            const std::vector<uint8_t>& tile = indices.Tile(tx, ty);
            if(tile.empty()) {
              continue;
            }
            m.tile_table[size_t(ty) * size_t(indices.get_tiles_x()) +
                         size_t(tx)] = count++;
            m.indices.insert(m.indices.end(), tile.begin(), tile.end());
          }
        }
      }
      for(const auto* material : map->get_materials()) {
        shift::gui::SceneGroundMaterial g;
        g.base_color_layer = textures.Load(material->get_texture_path());
        g.normal_layer = textures.Load(material->get_normal_map_path());
        g.roughness_layer = textures.LoadMetallicRoughness(
          "", "", material->get_roughness_map_path());
        g.height_layer = textures.Load(material->get_height_map_path());
        g.texture_scale = float(material->get_texture_scale());
        g.normal_scale = float(material->get_normal_scale());
        g.height_scale = float(material->get_height_scale());
        g.color = ToVec3f(material->get_color());
        g.roughness = float(material->get_roughness());
        g.label = material->get_label();
        g.hex_tiling = material->get_hex_tiling();
        const auto& variation = material->get_variation();
        g.variation_scale = float(variation.get_scale());
        g.variation_brightness = float(variation.get_brightness());
        g.variation_hue = float(variation.get_hue());
        g.variation_fines = float(variation.get_fines());
        g.variation_fines_scale = float(variation.get_fines_scale());
        const auto& stones = material->get_stones_layer();
        g.stones_coverage = float(stones.get_coverage());
        g.stones_size = float(stones.get_size());
        g.stones_relief = float(stones.get_relief());
        g.stones_shade = float(stones.get_shade());
        g.marks_darkening = float(material->get_marks().get_darkening());
        g.marks_smoothing = float(material->get_marks().get_smoothing());
        g.wet = WetShare(*material);
        m.materials.push_back(g);
      }
      if(map->get_image().is_given()) {
        LoadMapImage(map->get_image(), terrain.get_name(), m);
      }
      LoadRoads(*map, m);
      mesh.material_map = int(scene.material_maps.size());
      scene.material_maps.push_back(std::move(m));
    }
  }
  /* the regions drawn as surfaces of their own are holes in this one */
  for(const auto* region : terrain.get_regions()) {
    if(dynamic_cast<const shift::core::terrain::Basic*>(region) &&
       !dynamic_cast<const shift::core::terrain::Sph*>(region) &&
       region->has_extent()) {
      const auto& x = region->get_x_range();
      const auto& y = region->get_y_range();
      mesh.holes.push_back(
        {float(x[0]), float(y[0]), float(x[1]), float(y[1])});
    }
  }
  /* the box set_liquid_leaks draws the liquid's particles over, the
  markers under the soil and the grid of an SCM terrain in, open */
  if(shift::gui::Simulation::has_liquid_leaks()) {
    const std::array<float, 4>& box =
      shift::gui::Simulation::get_liquid_leak_box();
    mesh.holes.push_back({box[0], box[2], box[1], box[3]});
  }
  /* twice the resolution of the control points, and at least
  kMinimumMeshSamples a side so that the curvature of a small map is drawn
  smoothly, at most kMaximumMeshSamples a side */
  int mesh_x = std::clamp(
    std::max(2 * (t.width - 1) + 1, kMinimumMeshSamples), 2,
    kMaximumMeshSamples);
  int mesh_y = std::clamp(
    std::max(2 * (t.height - 1) + 1, kMinimumMeshSamples), 2,
    kMaximumMeshSamples);
  if(scm) {
    /* a vertex at each control point and between them, s per cell along
    each side, which the ray tracer moves with the levels of the nodes
    (Viewport::ShapeRtTerrain): two triangles per square of the mesh, those
    of square (u, v) at 2 (v s (width - 1) + u). At most 2^21 triangles. */
    constexpr double kMaximumTriangles = 2097152.0;
    const double cells = double(t.width - 1) * double(t.height - 1);
    int s = 4;
    while(s > 1 && 2.0 * cells * s * s > kMaximumTriangles) {
      s--;
    }
    t.mesh_subdivisions = s;
    mesh_x = s * (t.width - 1) + 1;
    mesh_y = s * (t.height - 1) + 1;
  }
  EmptyBox(mesh.bounds_min, mesh.bounds_max);
  /* a vertex of the mesh at x, y of the terrain frame (from x0, y0) */
  auto vertex = [&](double x, double y) {
    double z_x, z_y;
    const double z = terrain.LocalZ(x0 + x, y0 + y, z_x, z_y);
    /* outward, up: (z_x, z_y, -1) normalized */
    const double length = std::sqrt(z_x * z_x + z_y * z_y + 1.0);
    const ksl_vec3f_t n = ksl_vec3f(float(z_x / length), float(z_y / length),
                                    float(-1.0 / length));
    const ksl_vec3f_t local = ksl_vec3f(float(x), float(y), float(z));
    ksl_vec3f_t world, normal;
    ksl_product_dvf(&pose, &local, &world);
    ksl_product_drvf(&pose.R, &n, &normal);
    shift::gui::Vertex v;
    for(int a = 0; a < 3; a++) {
      v.position[a] = world.at[a];
      v.normal[a] = normal.at[a];
    }
    v.uv[0] = float(x0 + x);
    v.uv[1] = float(y0 + y);
    return v;
  };
  /* without the triangles inside a hole (the raster shader drops the
  pixels of the rest inside it) */
  auto in_hole = [&mesh](const shift::gui::Vertex& v) {
    for(const std::array<float, 4>& h : mesh.holes) {
      if(v.uv[0] >= h[0] && v.uv[0] <= h[2] && v.uv[1] >= h[1] &&
         v.uv[1] <= h[3]) {
        return true;
      }
    }
    return false;
  };
  if(t.tile_size > 0) {
    /* a sparse terrain: its tree's nodes (TerrainTree), each a grid of
    kQuads squares a side: all as fine as a quarter of the budget of
    kMaximumSparseMeshVertices allows, then those whose surface strays
    furthest from the mesh divided further, down to squares of a cell of
    the finest level in them, with the least tolerance the budget allows (a
    road cut into a slope, a few cells wide, would otherwise be lost
    between squares of several cells); beside a larger node the vertices
    between those it shares lie on its edge, so that they meet */
    constexpr int kQuads = 16;
    constexpr long kNodeVertices = long(kQuads + 1) * (kQuads + 1);
    shift::gui::TerrainTree tree;
    tree.Build(t);
    std::vector<shift::gui::TerrainTree::Leaf> leaves;
    /* nodes with squares 2^extra / 4 cells of their finest level a side */
    auto divide = [&](int extra) {
      tree.Leaves(
        2,
        [extra](int m, long, long, const shift::gui::TerrainTree::Node& node) {
          return m > node.finest + 2 + extra;
        },
        leaves);
    };
    int extra = 10;
    while(extra > 0) {
      divide(extra - 1);
      if(long(leaves.size()) * kNodeVertices >
         kMaximumSparseMeshVertices / 4) {
        break;
      }
      extra--;
    }
    const double x_end = x_extent, y_end = y_extent;
    /* the greatest distance (along z) of the surface from the mesh of node
    (m, a, b): at the middles of the sides and diagonals of its squares,
    memoized; beyond the roads a node is divided where it exceeds the
    tolerance times the spacing of the finest level in it over that of the
    finest level of all, so that the coarse levels far from the detail are
    not */
    std::unordered_map<uint64_t, float> errors;
    auto error = [&](int m, long a, long b) {
      const uint64_t key =
        (uint64_t(m) << 58) | (uint64_t(a) << 29) | uint64_t(b);
      const auto found = errors.find(key);
      if(found != errors.end()) {
        return found->second;
      }
      constexpr int kHalves = 2 * kQuads + 1;
      const double cells = std::ldexp(1.0, m);
      double z[kHalves][kHalves];
      for(int j = 0; j < kHalves; j++) {
        for(int i = 0; i < kHalves; i++) {
          const double x = std::min(terrain.get_x_scale() *
                                      (double(a) + 0.5 * i / kQuads) * cells,
                                    x_end);
          const double y = std::min(terrain.get_y_scale() *
                                      (double(b) + 0.5 * j / kQuads) * cells,
                                    y_end);
          double z_x, z_y;
          z[j][i] = terrain.LocalZ(x0 + x, y0 + y, z_x, z_y);
        }
      }
      double worst = 0.0;
      auto off = [&worst](double v, double p, double q) {
        const double e = std::fabs(v - 0.5 * (p + q));
        if(std::isfinite(e)) {
          worst = std::max(worst, e);
        }
      };
      for(int j = 0; j + 2 < kHalves; j += 2) {
        for(int i = 0; i + 2 < kHalves; i += 2) {
          off(z[j][i + 1], z[j][i], z[j][i + 2]);         // along x
          off(z[j + 1][i], z[j][i], z[j + 2][i]);         // along y
          off(z[j + 1][i + 1], z[j][i], z[j + 2][i + 2]); // the diagonal
        }
      }
      errors.emplace(key, float(worst));
      return float(worst);
    };
    /* the nodes of squares of two cells of the finest level (m = 5) about
    the roads of the terrain's material map, within their half width and
    kRoadReach, and every node holding one: these are divided down to
    squares of two cells of the finest level in them, as near the smooth
    surface of a road as the budget allows */
    constexpr double kRoadReach = 2.0; // m beyond a road's edge
    constexpr int kRoadNode = 5;
    std::unordered_set<uint64_t> on_road;
    auto node_key = [](int m, long a, long b) {
      return (uint64_t(m) << 58) | (uint64_t(a) << 29) | uint64_t(b);
    };
    if(const auto* map = terrain.get_material_map()) {
      const double node_x = terrain.get_x_scale() * (1 << kRoadNode);
      const double node_y = terrain.get_y_scale() * (1 << kRoadNode);
      for(const shift::core::terrain::Road* road : map->get_roads()) {
        const double reach = 0.5 * road->get_width() + kRoadReach;
        const std::vector<double> line = road->Polyline(0.05, 1.0);
        for(size_t k = 0; k + 1 < line.size(); k += 2) {
          const long a0 = long(std::floor((line[k] - x0 - reach) / node_x));
          const long a1 = long(std::floor((line[k] - x0 + reach) / node_x));
          const long b0 =
            long(std::floor((line[k + 1] - y0 - reach) / node_y));
          const long b1 =
            long(std::floor((line[k + 1] - y0 + reach) / node_y));
          for(long b = std::max(b0, 0L); b <= b1; b++) {
            for(long a = std::max(a0, 0L); a <= a1; a++) {
              for(int m = kRoadNode; m < 31; m++) {
                const int up = m - kRoadNode;
                if(!on_road.insert(node_key(m, a >> up, b >> up)).second) {
                  break; // and so its parents
                }
              }
            }
          }
        }
      }
    }
    auto refine = [&](double tolerance) {
      tree.Leaves(2,
                  [&](int m, long a, long b,
                      const shift::gui::TerrainTree::Node& node) {
                    if(m > node.finest + 2 + extra) {
                      return true;
                    }
                    if(m <= node.finest + 4) {
                      return false;
                    }
                    return (m > node.finest + 5 &&
                            on_road.count(node_key(m, a, b)) > 0) ||
                           error(m, a, b) >
                             std::ldexp(tolerance, node.finest);
                  },
                  leaves);
    };
    double tolerance = 1e30;
    for(double t : {2.0, 1.0, 0.5, 0.25, 0.12, 0.06, 0.03, 0.015}) {
      refine(t);
      if(long(leaves.size()) * kNodeVertices > kMaximumSparseMeshVertices) {
        break;
      }
      tolerance = t;
    }
    refine(tolerance);
    SHIFT_INFO("terrain mesh for ray tracing: " +
               std::to_string(long(leaves.size()) * kNodeVertices) +
               " vertices, within " +
               (tolerance < 1e29 ? std::to_string(tolerance) + " m"
                                 : std::string("no tolerance")) +
               " of the surface where finer squares fit");
    for(const shift::gui::TerrainTree::Leaf& leaf : leaves) {
      const double cells = std::ldexp(1.0, leaf.m);
      const double i0 = double(leaf.a) * cells, j0 = double(leaf.b) * cells;
      const uint32_t first = uint32_t(mesh.vertices.size());
      std::vector<bool> valid;
      std::vector<double> xs(kQuads + 1), ys(kQuads + 1);
      for(int k = 0; k <= kQuads; k++) {
        xs[size_t(k)] = std::min(
          terrain.get_x_scale() * (i0 + cells * k / kQuads), x_end);
        ys[size_t(k)] = std::min(
          terrain.get_y_scale() * (j0 + cells * k / kQuads), y_end);
      }
      for(int b = 0; b <= kQuads; b++) {
        for(int a = 0; a <= kQuads; a++) {
          shift::gui::Vertex v = vertex(xs[size_t(a)], ys[size_t(b)]);
          valid.push_back(std::isfinite(v.position[0]) &&
                          std::isfinite(v.position[1]) &&
                          std::isfinite(v.position[2]));
          mesh.vertices.push_back(v);
        }
      }
      const uint32_t n = uint32_t(kQuads + 1);
      /* beside a larger node, between its vertices: on its edge */
      auto at = [&](int a, int b) -> shift::gui::Vertex& {
        return mesh.vertices[first + uint32_t(b) * n + uint32_t(a)];
      };
      for(int side = 0; side < 4; side++) {
        if(!(leaf.larger & (1 << side))) {
          continue;
        }
        for(int k = 1; k < kQuads; k += 2) {
          const int a0 = side == 0 ? 0 : side == 2 ? kQuads : k - 1;
          const int b0 = side == 1 ? 0 : side == 3 ? kQuads : k - 1;
          const int da = side == 1 || side == 3 ? 1 : 0;
          const int db = 1 - da;
          const shift::gui::Vertex p = at(a0, b0);
          const shift::gui::Vertex q = at(a0 + 2 * da, b0 + 2 * db);
          shift::gui::Vertex& v = at(a0 + da, b0 + db);
          if(!valid[size_t(b0) * n + size_t(a0)] ||
             !valid[size_t(b0 + 2 * db) * n + size_t(a0 + 2 * da)]) {
            continue;
          }
          for(int c = 0; c < 3; c++) {
            v.position[c] = 0.5f * (p.position[c] + q.position[c]);
          }
        }
      }
      for(int b = 0; b <= kQuads; b++) {
        for(int a = 0; a <= kQuads; a++) {
          const size_t k = size_t(b) * n + size_t(a);
          shift::gui::Vertex& v = mesh.vertices[first + uint32_t(k)];
          if(valid[k]) {
            for(int c = 0; c < 3; c++) {
              mesh.bounds_min.at[c] =
                std::min(mesh.bounds_min.at[c], v.position[c]);
              mesh.bounds_max.at[c] =
                std::max(mesh.bounds_max.at[c], v.position[c]);
            }
          } else {
            for(int c = 0; c < 3; c++) {
              v.position[c] = 0.f; // unused: no triangle has it
              v.normal[c] = c == 2 ? -1.f : 0.f;
            }
          }
        }
      }
      for(uint32_t b = 0; b < uint32_t(kQuads); b++) {
        if(ys[b] >= ys[b + 1]) {
          continue; // beyond the extent
        }
        for(uint32_t a = 0; a < uint32_t(kQuads); a++) {
          if(xs[a] >= xs[a + 1]) {
            continue;
          }
          const uint32_t k = b * n + a;
          if(!(valid[k] && valid[k + 1] && valid[k + n] &&
               valid[k + n + 1])) {
            continue;
          }
          const uint32_t p = first + k, q = p + 1, r = p + n, e = r + 1;
          const auto& v = mesh.vertices;
          if(!(in_hole(v[p]) && in_hole(v[q]) && in_hole(v[e]))) {
            mesh.indices.insert(mesh.indices.end(), {p, q, e});
          }
          if(!(in_hole(v[p]) && in_hole(v[e]) && in_hole(v[r]))) {
            mesh.indices.insert(mesh.indices.end(), {p, e, r});
          }
        }
      }
    }
    if(mesh.indices.empty()) {
      return -1;
    }
    t.mesh_index = static_cast<int>(scene.meshes.size());
    mesh.terrain = static_cast<int>(scene.terrains.size());
    scene.meshes.push_back(std::move(mesh));
    scene.instances.push_back({t.mesh_index, 0});
    scene.terrains.push_back(std::move(t));
    return static_cast<int>(scene.terrains.size()) - 1;
  }
  for(int j = 0; j < mesh_y; j++) {
    const double y = y_extent * j / (mesh_y - 1);
    for(int i = 0; i < mesh_x; i++) {
      const double x = x_extent * i / (mesh_x - 1);
      const shift::gui::Vertex v = vertex(x, y);
      for(int a = 0; a < 3; a++) {
        mesh.bounds_min.at[a] = std::min(mesh.bounds_min.at[a], v.position[a]);
        mesh.bounds_max.at[a] = std::max(mesh.bounds_max.at[a], v.position[a]);
      }
      mesh.vertices.push_back(v);
    }
  }
  const uint32_t nx = uint32_t(mesh_x);
  for(uint32_t j = 0; j + 1 < uint32_t(mesh_y); j++) {
    for(uint32_t i = 0; i + 1 < nx; i++) {
      const uint32_t a = j * nx + i, b = a + 1, c = a + nx, e = c + 1;
      const auto& v = mesh.vertices;
      if(!(in_hole(v[a]) && in_hole(v[b]) && in_hole(v[e]))) {
        mesh.indices.insert(mesh.indices.end(), {a, b, e});
      }
      if(!(in_hole(v[a]) && in_hole(v[e]) && in_hole(v[c]))) {
        mesh.indices.insert(mesh.indices.end(), {a, e, c});
      }
    }
  }
  t.mesh_index = static_cast<int>(scene.meshes.size());
  mesh.terrain = static_cast<int>(scene.terrains.size());
  scene.meshes.push_back(std::move(mesh));
  scene.instances.push_back({t.mesh_index, 0});
  scene.terrains.push_back(std::move(t));
  return static_cast<int>(scene.terrains.size()) - 1;
}

/* the particles of an SPH soil or liquid of spacing s: a sphere of the
particles' volume, s^3; of a soil, of the color of earth, darker than the
terrain's so that the particles show; of a liquid, water's (SceneParticles'
defaults), pale blue where it is drawn opaque */
static int AddParticles(double spacing, bool liquid, shift::gui::Scene& scene) {
  shift::gui::SceneParticles particles;
  particles.radius = float(spacing * std::cbrt(3.0 / (4.0 * M_PI)));
  particles.liquid = liquid;
  shift::gui::SceneMesh mesh;
  mesh.albedo = liquid ? ksl_vec3f(0.55f, 0.7f, 0.85f)
                       : ksl_vec3f(0.36f, 0.31f, 0.25f);
  mesh.roughness = liquid ? 0.05f : 0.95f;
  /* an icosphere, subdivided twice: 320 triangles */
  const float g = (1.f + std::sqrt(5.f)) / 2.f;
  std::vector<ksl_vec3f_t> points = {
    ksl_vec3f(-1, g, 0),  ksl_vec3f(1, g, 0),   ksl_vec3f(-1, -g, 0),
    ksl_vec3f(1, -g, 0),  ksl_vec3f(0, -1, g),  ksl_vec3f(0, 1, g),
    ksl_vec3f(0, -1, -g), ksl_vec3f(0, 1, -g),  ksl_vec3f(g, 0, -1),
    ksl_vec3f(g, 0, 1),   ksl_vec3f(-g, 0, -1), ksl_vec3f(-g, 0, 1)};
  std::vector<uint32_t> faces = {
    0, 11, 5, 0, 5,  1,  0, 1, 7, 0, 7,  10, 0, 10, 11, 1, 5, 9, 5, 11,
    4, 11, 10, 2, 10, 7, 6, 7, 1, 8, 3,  9,  4, 3,  4,  2, 3, 2, 6, 3,
    6, 8,  3,  8, 9,  4, 9, 5, 2, 4, 11, 6,  2, 10, 8,  6, 7, 9, 8, 1};
  for(ksl_vec3f_t& p : points) {
    ksl_vec3f_normalize(&p);
  }
  for(int level = 0; level < 2; level++) {
    std::map<std::pair<uint32_t, uint32_t>, uint32_t> middles;
    auto middle = [&](uint32_t a, uint32_t b) {
      const auto key = std::minmax(a, b);
      auto [it, inserted] = middles.try_emplace(key, 0);
      if(inserted) {
        it->second = uint32_t(points.size());
        ksl_vec3f_t m;
        ksl_add_vvf(&points[a], &points[b], &m);
        ksl_vec3f_normalize(&m);
        points.push_back(m);
      }
      return it->second;
    };
    std::vector<uint32_t> finer;
    for(size_t f = 0; f < faces.size(); f += 3) {
      const uint32_t a = faces[f], b = faces[f + 1], c = faces[f + 2];
      const uint32_t ab = middle(a, b), bc = middle(b, c), ca = middle(c, a);
      finer.insert(finer.end(),
                   {a, ab, ca, b, bc, ab, c, ca, bc, ab, bc, ca});
    }
    faces.swap(finer);
  }
  for(const ksl_vec3f_t& p : points) {
    shift::gui::Vertex v;
    for(int k = 0; k < 3; k++) {
      v.position[k] = particles.radius * p.at[k];
      v.normal[k] = p.at[k];
    }
    v.uv[0] = v.uv[1] = 0.f;
    mesh.vertices.push_back(v);
  }
  mesh.indices = faces;
  const float r = particles.radius;
  mesh.bounds_min = ksl_vec3f(-r, -r, -r);
  mesh.bounds_max = ksl_vec3f(r, r, r);
  particles.mesh_index = static_cast<int>(scene.meshes.size());
  scene.meshes.push_back(std::move(mesh));
  scene.particles.push_back(particles);
  return static_cast<int>(scene.particles.size()) - 1;
}

/* a light of the model, if its frame is on one of the bodies drawn */

/* the sky, sun, fog and water of the model, or the viewer's own if it gives none */
static shift::gui::SceneEnvironment
MakeEnvironment(const shift::core::environment::Environment* model) {
  shift::gui::SceneEnvironment e;
  if(!model) {
    return e;
  }
  e.given = true;
  const auto& sky = model->get_sky();
  e.sky_type = sky.get_type() == "physical"
                 ? shift::gui::SceneEnvironment::kPhysical
                 : (sky.get_type() == "hdri" && !sky.get_path().empty()
                      ? shift::gui::SceneEnvironment::kImage
                      : shift::gui::SceneEnvironment::kGradient);
  e.zenith = ToVec3f(sky.get_zenith_color());
  e.horizon = ToVec3f(sky.get_horizon_color());
  e.ground = ToVec3f(sky.get_ground_color());
  e.turbidity = float(sky.get_turbidity());
  e.image_path = sky.get_path();
  e.image_rotation = float(sky.get_rotation() * M_PI / 180.0);
  e.white_lux = float(model->get_white_lux());
  // the sky and the sun in the units of white_lux: brighter by as much as
  // white_lux is below its default, the eyes or the camera adapted to the
  // dark
  const float adapted =
    float(shift::core::environment::Environment::kWhiteLux) / e.white_lux;
  e.sky_intensity = float(sky.get_intensity()) * adapted;
  const auto& sun = model->get_sun();
  e.sun_direction = ToVec3f(sun.Direction());
  ksl_vec3f_normalize(&e.sun_direction);
  e.sun_intensity = float(sun.get_intensity()) * adapted;
  e.sun_color_given = sun.has_color();
  if(e.sun_color_given) {
    e.sun_color = ToVec3f(sun.get_color());
  }
  const auto& fog = model->get_fog();
  e.fog_density = float(fog.get_density());
  e.fog_height_falloff = float(fog.get_height_falloff());
  e.fog_height = float(fog.get_height());
  e.fog_color_given = fog.has_color();
  if(e.fog_color_given) {
    e.fog_color = ToVec3f(fog.get_color());
  }
  if(const auto* water = model->get_water()) {
    e.water = true;
    e.water_height = float(water->get_height());
    e.water_color = ToVec3f(water->get_color());
    e.water_extinction = ToVec3f(water->get_extinction());
    e.wave_height = float(water->get_wave_height());
    e.wavelength = float(water->get_wavelength());
    e.wave_direction = float(water->get_wave_direction() * M_PI / 180.0);
    e.wind_speed = float(water->get_wind_speed());
  }
  const auto* stars = model->get_stars();
  if(stars && !stars->get_path().empty()) {
    try {
      const std::vector<shift::core::environment::ApparentStar> seen =
        shift::core::environment::SeeStars(
          *stars, shift::core::environment::ReadStarCatalog(stars->get_path()));
      // a star of magnitude 0 at brightness 1: a little brighter than the
      // display's white at the peak of its spot (see Stars)
      const double brightness = 4.0 * stars->get_brightness();
      e.stars.reserve(seen.size());
      for(const auto& star : seen) {
        const float light =
          float(brightness * std::pow(10.0, -0.4 * double(star.magnitude)));
        e.stars.push_back(
          {star.direction, ksl_vec3f(star.color.x * light, star.color.y * light,
                                     star.color.z * light)});
      }
      SHIFT_INFO("environment: stars: " + std::to_string(e.stars.size()) +
                 " stars up to magnitude " +
                 std::to_string(stars->get_magnitude_limit()));
    } catch(const shift::core::Exception& error) {
      SHIFT_WARNING(std::string(error.what()) +
                    "; the sky is drawn without stars");
    }
  }
  return e;
}

static void AddLight(const shift::core::light::Base& light,
                     const std::vector<shift::core::body::Base*>& bodies,
                     shift::gui::Scene& scene,
                     std::vector<const shift::core::light::Base*>& sources) {
  if(!light.get_frame()) {
    return; // Connect warned
  }
  const auto body = std::find(bodies.begin(), bodies.end(),
                              light.get_parent_body());
  if(body == bodies.end()) {
    return;
  }
  shift::gui::SceneLight l;
  const std::string& type = light.get_type();
  if(type == "point") {
    l.type = shift::gui::SceneLight::kPoint;
  } else if(type == "spot") {
    l.type = shift::gui::SceneLight::kSpot;
  } else if(type == "directional") {
    l.type = shift::gui::SceneLight::kDirectional;
  } else if(type == "ies") {
    l.type = shift::gui::SceneLight::kIes;
  } else {
    return;
  }
  l.body_index = static_cast<int>(body - bodies.begin());
  l.frame = ToPose(*light.get_frame()->get_d_wrt_origin());
  auto color = [](const ksl_vec3_t& c, double factor) {
    return ksl_vec3f(float(c.x * factor), float(c.y * factor),
                     float(c.z * factor));
  };
  l.ambient = color(light.get_Ka(), 1.0);
  l.diffuse = color(light.get_Kd(), 1.0);
  l.specular = color(light.get_Ks(), 1.0);
  l.intensity = float(light.get_intensity());
  l.attenuation = color(light.get_attenuation(), 1.0);
  l.luminous_intensity = float(light.get_luminous_intensity());
  l.glow_luminance = float(light.get_glow_luminance());
  if(auto spot = dynamic_cast<const shift::core::light::Spot*>(&light)) {
    l.cone_angle = float(spot->get_cone_angle());
    l.inner_cone_angle = float(spot->get_inner_cone_angle());
  }
  if(auto ies = dynamic_cast<const shift::core::light::IES*>(&light)) {
    std::vector<float> profile(size_t(shift::gui::Scene::kIesVertical) *
                               shift::gui::Scene::kIesHorizontal);
    for(int h = 0; h < shift::gui::Scene::kIesHorizontal; h++) {
      const double horizontal = 2.0 * M_PI * h / (shift::gui::Scene::kIesHorizontal - 1);
      for(int v = 0; v < shift::gui::Scene::kIesVertical; v++) {
        const double vertical = M_PI * v / (shift::gui::Scene::kIesVertical - 1);
        profile[size_t(h) * shift::gui::Scene::kIesVertical + v] =
          float(ies->Distribution(vertical, horizontal));
      }
    }
    l.ies_profile = static_cast<int>(scene.ies_profiles.size());
    scene.ies_profiles.push_back(std::move(profile));
  }
  scene.lights.push_back(l);
  sources.push_back(&light);
}

shift::gui::Simulation::~Simulation() {
  JoinWorker();
  EndResume();
  context_.reset();
  RemoveLogDirectory();
}

void shift::gui::Simulation::Unload() {
  JoinWorker();
  EndResume();
  log_path_.clear();
  log_model_file_.clear();
  log_logger_ = Json::Value();
  resume_time_ = std::nan("");
  resume_problem_.clear();
  log_results_ = false;
  scm_views_.clear();
  sph_views_.clear();
  wet_views_.clear();
  bend_modules_.clear();
  bend_items_.clear();
  bend_item_of_.clear();
  member_item_.clear();
  bend_entries_.clear();
  knot_bends_.clear();
  bend_shown_.clear();
  terrain_indices_.clear();
  particles_indices_.clear();
  dem_views_.clear();
  particle_records_ = 0;
  flex_views_.clear();
  tire_views_.clear();
  preview_view_ = -1;
  context_.reset();
  bodies_.clear();
  light_sources_.clear();
  readouts_.clear();
  readout_first_.clear();
  overlay_value_count_ = 0;
  shown_overlay_.clear();
  scene_ = shift::gui::Scene();
  mesh_bvhs_.clear();
  ClearResults();
}

void shift::gui::Simulation::Load(const std::string& filename) {
  Unload();
  RemoveLogDirectory();
  filename_ = filename;
  std::string extension = std::filesystem::path(filename).extension().string();
  for(char& c : extension) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  try {
    if(extension == ".h5" || extension == ".hdf5") {
      LoadLog(filename);
    } else {
      LoadModel(filename, {});
    }
  } catch(...) {
    // e.g. stopped by the load observer once the context was made
    Unload();
    throw;
  }
}

void shift::gui::Simulation::Reload(const Json::Value& model) {
  if(model_path_.empty()) {
    throw shift::core::Exception("no model has been loaded");
  }
  // copies: LoadModel sets them
  const std::string path = model_path_;
  // where the parts of the model that come from included files come from
  const shift::core::parameter::Origins origins =
    context_ ? context_->get_origins() : shift::core::parameter::Origins();
  Unload();
  // a log's files stay where they were taken out to
  try {
    LoadModel(path, file_map_, &model, &origins);
  } catch(...) {
    Unload();
    throw;
  }
}

void shift::gui::Simulation::LoadModel(
  const std::string& path, std::map<std::string, std::string> file_map,
  const Json::Value* model, const shift::core::parameter::Origins* origins) {
  model_path_ = path;
  file_map_ = file_map;
  auto context = std::make_unique<shift::core::Context>();
  context->set_file_map(std::move(file_map));
  context->set_load_observer(load_observer_);
  if(model) {
    context->LoadJSON(*model, path, origins);
  } else {
    context->LoadJSON(path, origins);
  }
  context->set_load_observer(nullptr);
  context_ = std::move(context);

  // the context is the fixed (inertial) body; list it first, followed by
  // the remaining active bodies
  bodies_.push_back(context_->get_fixed_body());
  std::set<shift::core::body::Base*> listed(bodies_.begin(), bodies_.end());
  for(auto list : {&context_->get_active_articulated_bodies(),
                   &context_->get_active_free_bodies()}) {
    for(auto body : *list) {
      if(listed.insert(body).second) {
        bodies_.push_back(body);
      }
    }
  }

  /* meshes that share imported data (the same files, see
  geometry::Mesh::get_asset) become one SceneMesh each, drawn once per body */
  TextureLoader textures(scene_);
  std::map<const shift::core::geometry::MeshAsset*, std::vector<int>>
    asset_meshes;
  std::vector<std::vector<int>> mesh_bodies;
  std::map<const shift::core::geometry::Base*, std::vector<int>>
    geometry_meshes; // for the lights that geometries glow with
  /* the body and the mesh of each mesh drawn on a flexible body */
  std::vector<std::pair<int, int>> flex_visuals;
  /* the tire, body and mesh of each mesh of a tire drawn conforming */
  std::vector<
    std::tuple<const shift::core::force_module::tire::Base*, int, int>>
    tire_meshes;
  for(size_t i = 0; i < bodies_.size(); i++) {
    ReportLoad("Preparing the meshes for drawing", int(i), int(bodies_.size()));
    for(auto& geometry : bodies_[i]->get_geometry()) {
      auto mesh = dynamic_cast<shift::core::geometry::Mesh*>(geometry.get());
      if(!mesh || !mesh->is_active()) {
        continue;
      }
      /* a flexible body's meshed solid is drawn by its mesh's surface,
      deformed (AddFlexViews) */
      auto flex = dynamic_cast<const shift::core::body::Flex*>(bodies_[i]);
      if(flex && flex->builds_model() &&
         flex->get_fe_geometry() == mesh->get_name()) {
        continue;
      }
      /* any other mesh of a flexible body built from a mesh is its own,
      deformed with the body (AddFlexVisuals), not shared */
      if(flex && flex->builds_model() && !flex->get_mesh_boundary().empty()) {
        textures.AddEmbedded(mesh->get_asset()->embedded_textures);
        std::vector<int> own;
        for(const auto& data : mesh->get_mesh_data()) {
          if(data.faces.empty()) {
            continue;
          }
          own.push_back(static_cast<int>(scene_.meshes.size()));
          flex_visuals.emplace_back(static_cast<int>(i), own.back());
          scene_.meshes.push_back(
            MakeSceneMesh(data, mesh->get_material_data(), textures));
          mesh_bodies.push_back({static_cast<int>(i)});
        }
        geometry_meshes[geometry.get()] = own;
        continue;
      }
      /* a tire drawn conforming to the ground: its own meshes, deformed as
      its contact says (AddTireViews), not shared */
      if(const auto* tire = ConformingTire(bodies_[i], mesh->get_name())) {
        textures.AddEmbedded(mesh->get_asset()->embedded_textures);
        std::vector<int> own;
        for(const auto& data : mesh->get_mesh_data()) {
          if(data.faces.empty()) {
            continue;
          }
          own.push_back(static_cast<int>(scene_.meshes.size()));
          tire_meshes.emplace_back(tire, static_cast<int>(i), own.back());
          scene_.meshes.push_back(
            MakeSceneMesh(data, mesh->get_material_data(), textures));
          scene_.meshes.back().deformable = true;
          mesh_bodies.push_back({static_cast<int>(i)});
        }
        geometry_meshes[geometry.get()] = own;
        continue;
      }
      auto [it, inserted] = asset_meshes.try_emplace(mesh->get_asset());
      if(inserted) {
        textures.AddEmbedded(mesh->get_asset()->embedded_textures);
        for(const auto& data : mesh->get_mesh_data()) {
          if(data.faces.empty()) {
            continue;
          }
          it->second.push_back(static_cast<int>(scene_.meshes.size()));
          scene_.meshes.push_back(
            MakeSceneMesh(data, mesh->get_material_data(), textures));
          mesh_bodies.emplace_back();
        }
      }
      for(int mesh_index : it->second) {
        mesh_bodies[mesh_index].push_back(static_cast<int>(i));
      }
      geometry_meshes[geometry.get()] = it->second;
    }
  }
  /* the scenery: its meshes placed on the fixed body (bodies_[0]), each
  item an instance of the meshes of its variant */
  std::vector<std::vector<SceneInstance>> mesh_placements(mesh_bodies.size());
  /* the items whose plants bend are drawn as copies of their meshes */
  FindBendItems();
  std::vector<std::vector<std::vector<int>>> scenery_variant_meshes;
  for(auto& scenery : context_->get_scenery()) {
    ReportLoad("Preparing the scenery for drawing");
    const int scenery_index = int(scenery_variant_meshes.size());
    scenery_variant_meshes.emplace_back();
    std::vector<std::vector<int>>& variant_meshes =
      scenery_variant_meshes.back();
    for(auto& geometry : scenery->get_geometry()) {
      variant_meshes.emplace_back();
      auto mesh = dynamic_cast<shift::core::geometry::Mesh*>(geometry.get());
      if(!mesh || !mesh->is_active()) {
        continue;
      }
      auto [it, inserted] = asset_meshes.try_emplace(mesh->get_asset());
      if(inserted) {
        textures.AddEmbedded(mesh->get_asset()->embedded_textures);
        for(const auto& data : mesh->get_mesh_data()) {
          if(data.faces.empty()) {
            continue;
          }
          it->second.push_back(static_cast<int>(scene_.meshes.size()));
          scene_.meshes.push_back(
            MakeSceneMesh(data, mesh->get_material_data(), textures));
          scene_.meshes.back().draw_distance =
            float(scenery->get_draw_distance());
          mesh_bodies.emplace_back();
          mesh_placements.emplace_back();
        }
      }
      variant_meshes.back() = it->second;
    }
    const auto& items = scenery->get_items();
    for(size_t it = 0; it < items.size(); it++) {
      const auto& item = items[it];
      if(bend_item_of_.count({scenery_index, int(it)})) {
        continue; // AddBendMeshes
      }
      SceneInstance placed;
      placed.body_index = 0;
      placed.placement = ToPose(item.pose);
      placed.scale = float(item.scale);
      for(int mesh_index : variant_meshes[size_t(item.variant)]) {
        placed.mesh_index = mesh_index;
        mesh_placements[size_t(mesh_index)].push_back(placed);
      }
    }
  }
  AddBendMeshes(scenery_variant_meshes, mesh_bodies, mesh_placements);
  for(size_t m = 0; m < mesh_bodies.size(); m++) {
    for(int body : mesh_bodies[m]) {
      SceneInstance instance;
      instance.mesh_index = static_cast<int>(m);
      instance.body_index = body;
      scene_.instances.push_back(instance);
    }
    for(const SceneInstance& placed : mesh_placements[m]) {
      scene_.instances.push_back(placed);
    }
  }
  /* the levels of detail of the meshes, made on all the cores */
  {
    ReportLoad("Simplifying the meshes for the distance");
    const auto start = std::chrono::steady_clock::now();
    std::atomic<size_t> next{0};
    // the foliage's impostors, baked beside its levels and added after
    const size_t mesh_count = scene_.meshes.size();
    std::vector<SceneMeshImpostor> impostors(mesh_count);
    std::vector<uint8_t> baked(mesh_count, 0);
    auto work = [&]() {
      for(size_t m = next++; m < mesh_count; m = next++) {
        if(scene_.meshes[m].bendable) {
          continue; // drawn as it bends, at every distance
        }
        BuildSceneMeshLods(scene_.meshes[m]);
        baked[m] = BakeSceneMeshImpostor(scene_, scene_.meshes[m],
                                         impostors[m]);
      }
    };
    std::vector<std::thread> threads;
    const unsigned count = std::max(1u, std::thread::hardware_concurrency());
    for(unsigned t = 1; t < count; t++) {
      threads.emplace_back(work);
    }
    work();
    for(auto& thread : threads) {
      thread.join();
    }
    size_t impostor_count = 0;
    for(size_t m = 0; m < mesh_count; m++) {
      if(baked[m]) {
        AddSceneMeshImpostor(scene_, int(m), std::move(impostors[m]));
        impostor_count++;
      }
    }
    size_t levels = 0;
    for(const auto& mesh : scene_.meshes) {
      levels += mesh.lods.size();
    }
    SHIFT_INFO("Made " + std::to_string(levels) + " levels of detail (" +
               std::to_string(impostor_count) + " impostors) in " +
               std::to_string(std::chrono::duration<double>(
                                std::chrono::steady_clock::now() - start)
                                .count()) +
               " s");
  }
  ReportLoad("Preparing the flexible bodies for drawing");
  AddFlexViews();
  AddFlexVisuals(flex_visuals);
  AddCableViews();
  AddTireViews(tire_meshes);
  /* CAD geometry: one SceneCad per file read (geometry::Cad::get_asset),
  scale, color and opacity, drawn once per body */
  std::map<std::tuple<const shift::core::geometry::CadAsset*, double,
                      std::vector<double>, double>,
           int>
    asset_cads;
  for(size_t i = 0; i < bodies_.size(); i++) {
    for(auto& geometry : bodies_[i]->get_geometry()) {
      auto cad = dynamic_cast<shift::core::geometry::Cad*>(geometry.get());
      if(!cad || !cad->is_active() || !cad->get_asset()) {
        continue;
      }
      /* a flexible body's meshed solid: a CAD of its own, deformed as its
      mesh (AddFlexViews), sampled at about the spacing of the mesh's
      nodes */
      auto flex = dynamic_cast<const shift::core::body::Flex*>(bodies_[i]);
      if(flex && flex->builds_model() &&
         flex->get_fe_geometry() == cad->get_name()) {
        const FlexView* view = nullptr;
        for(const auto& v : flex_views_) {
          if(v.body == static_cast<int>(i)) {
            view = &v;
          }
        }
        if(!view) {
          continue;
        }
        ReportLoad("Flexible body '" + flex->get_name() +
                   "': sampling its CAD for drawing deformed");
        SceneCad scene_cad = MakeSceneCad(cad->get_asset()->model,
                                          cad->get_asset()->bodies,
                                          cad->get_scale());
        const auto& color = cad->get_color();
        if(color.size() == 3) {
          scene_cad.albedo =
            ksl_vec3f(float(color[0]), float(color[1]), float(color[2]));
        }
        scene_cad.opacity = float(cad->get_opacity());
        SampleCadPatches(cad->get_asset()->model, cad->get_asset()->bodies,
                         FlexNodeSpacing(*flex), scene_cad);
        FlexSampleBasis(*flex, view->vertex_point, scene_cad);
        scene_cad.flex_mesh = view->mesh;
        scene_cad.bodies.push_back(static_cast<int>(i));
        scene_.cads.push_back(std::move(scene_cad));
        continue;
      }
      const auto key = std::make_tuple(cad->get_asset(), cad->get_scale(),
                                       cad->get_color(), cad->get_opacity());
      auto [it, inserted] = asset_cads.try_emplace(key, 0);
      if(inserted) {
        it->second = static_cast<int>(scene_.cads.size());
        scene_.cads.push_back(MakeSceneCad(cad->get_asset()->model,
                                           cad->get_asset()->bodies,
                                           cad->get_scale()));
        auto& scene_cad = scene_.cads.back();
        const auto& color = cad->get_color();
        if(color.size() == 3) {
          scene_cad.albedo =
            ksl_vec3f(float(color[0]), float(color[1]), float(color[2]));
        }
        scene_cad.opacity = float(cad->get_opacity());
      }
      scene_.cads[it->second].bodies.push_back(static_cast<int>(i));
    }
  }
  /* terrains, on the fixed body (body 0) */
  scm_views_.clear();
  ReportLoad("Preparing the terrain for drawing");
  sph_views_.clear();
  terrain_indices_.clear();
  particles_indices_.clear();
  /* the terrains and their regions: a region drawn as a surface of its
  own (e.g. SCM sand in rigid ground) is a hole in the terrain that holds
  it; an SPH soil is drawn by its particles alone */
  for(auto terrain : shift::core::terrain::Base::WithRegions(
        context_->get_active_terrain())) {
    if(auto sph = dynamic_cast<shift::core::terrain::Sph*>(terrain)) {
      SphView view;
      view.sph = sph;
      view.particles =
        AddParticles(sph->get_settings().spacing, false, scene_);
      particles_indices_[terrain] = view.particles;
      Snapshot(view, view.initial);
      sph_views_.push_back(std::move(view));
      continue;
    }
    auto basic = dynamic_cast<shift::core::terrain::Basic*>(terrain);
    if(!basic) {
      continue;
    }
    const int index = AddTerrain(*basic, textures, scene_);
    if(index >= 0) {
      terrain_indices_[terrain] = index;
    }
    auto scm = dynamic_cast<shift::core::terrain::Scm*>(basic);
    if(scm && index >= 0) {
      AddScmView(*scm, index);
    }
  }
  /* the SPH liquids */
  for(auto module : context_->get_active_force_modules()) {
    if(auto fluid = dynamic_cast<shift::core::force_module::SphFluid*>(module)) {
      SphView view;
      view.fluid = fluid;
      view.particles =
        AddParticles(fluid->get_settings().spacing, true, scene_);
      /* the first liquid's absorption, if it is not pure water's */
      const std::vector<double>& absorption = fluid->get_absorption().front();
      if(absorption.size() == 3 && view.particles >= 0) {
        scene_.particles[size_t(view.particles)].absorption =
          ksl_vec3f(float(absorption[0]), float(absorption[1]),
                    float(absorption[2]));
      }
      /* the domain, out of which particles are lost */
      std::array<float, 5> domain;
      if(view.particles >= 0 && fluid->get_domain(domain)) {
        SceneParticles& particles = scene_.particles[size_t(view.particles)];
        particles.bounded = true;
        for(int k = 0; k < 5; k++) {
          particles.domain[k] = domain[size_t(k)];
        }
      }
      /* the still water around it */
      const auto* still = fluid->get_still_water();
      std::array<double, 4> box;
      double blend = 0.0;
      if(still && view.particles >= 0 && fluid->get_terrain_box(box, blend)) {
        SceneParticles& particles = scene_.particles[size_t(view.particles)];
        particles.still = true;
        particles.still_level = float(still->level);
        const double extent[4] = {still->x[0], still->x[1], still->y[0],
                                  still->y[1]};
        for(int k = 0; k < 4; k++) {
          particles.still_extent[k] = float(extent[k]);
          particles.still_box[k] = float(box[size_t(k)]);
        }
        particles.still_blend = float(blend);
        const shift::core::sph::StillWaves* waves = fluid->get_still_waves();
        if(waves && waves->get_nx() > 0) {
          particles.waves = true;
          particles.wave_origin[0] = float(waves->get_origin()[0]);
          particles.wave_origin[1] = float(waves->get_origin()[1]);
          particles.wave_spacing = float(waves->get_resolution());
          particles.wave_dims[0] = int(waves->get_nx());
          particles.wave_dims[1] = int(waves->get_ny());
          particles.caustic_reach = float(waves->caustic_reach);
        }
      }
      Snapshot(view, view.initial, view.initial_boundary);
      SnapshotWaves(view, 0.0, view.initial_waves);
      sph_views_.push_back(std::move(view));
    }
  }
  /* the grids of the wetness sensors */
  AddWetViews();
  /* lights, on the bodies of their frames */
  for(auto light : context_->get_active_lights()) {
    AddLight(*light, bodies_, scene_, light_sources_);
  }
  AddFlames();
  scene_.environment = MakeEnvironment(context_->get_environment());
  AddReadouts();
  /* the meshes that glow with the lights */
  for(size_t k = 0; k < light_sources_.size(); k++) {
    for(const auto& name : light_sources_[k]->get_glow()) {
      shift::core::body::Base* body = bodies_[scene_.lights[k].body_index];
      for(auto& geometry : body->get_geometry()) {
        auto meshes = geometry_meshes.find(geometry.get());
        if(geometry->get_name() != name || meshes == geometry_meshes.end()) {
          continue;
        }
        for(int m : meshes->second) {
          scene_.meshes[m].glow_light = static_cast<int>(k);
        }
      }
    }
  }
  scene_.body_count = static_cast<int>(bodies_.size());
  /* the meshes' ray tracing hierarchies, the longest part of making the
  scene ready to draw, here rather than in the viewer as it draws */
  mesh_bvhs_.clear();
  mesh_bvhs_.resize(scene_.meshes.size());
  for(size_t m = 0; m < scene_.meshes.size(); m++) {
    ReportLoad("Preparing the meshes for ray tracing", int(m),
               int(scene_.meshes.size()));
    const SceneMesh& mesh = scene_.meshes[m];
    // a deformable terrain's triangles tagged, and a flexible body's mesh's,
    // for the viewer to follow
    const bool deformable =
      mesh.terrain >= 0 &&
      mesh.terrain < static_cast<int>(scene_.terrains.size()) &&
      scene_.terrains[mesh.terrain].deformable;
    mesh_bvhs_[m] =
      BuildSceneMeshBvh(mesh, deformable || mesh.deformable || mesh.bendable);
  }
  /* the particles, their poses after the bodies' */
  dem_views_.clear();
  particle_records_ = 0;
  for(auto module : context_->get_active_force_modules()) {
    if(auto dem = dynamic_cast<shift::core::force_module::Dem*>(module)) {
      AddDemView(*dem, textures);
    }
  }
  shown_lights_.assign(scene_.lights.size(), 0.f);
  for(size_t k = 0; k < light_sources_.size(); k++) {
    shown_lights_[k] = scene_.lights[k].intensity;
  }

  state_size_ = context_->get_state_count();
  StoreInitialState();
  playback_dhva_ = context_->get_dhva();
  interpolated_.assign(state_size_, 0.0);
  other_dhva_ = context_->get_dhva();
  other_state_.assign(state_size_, 0.0);
  StartDust();
  AddDebris(textures);

  sound_tracks_.Reset(context_.get());
  context_->set_state_observer(
    [this](const double time, const std::vector<double>& y) {
      Observe(time, y);
    });

  ShowContextState();
}

void shift::gui::Simulation::StoreInitialState() {
  // the integrators copy q, dq and the free body states as one contiguous
  // block starting at q
  const double* q = context_->get_q().data();
  initial_state_.assign(q, q + state_size_);
}

// ------------------------------------------------------------------ run

void shift::gui::Simulation::Run() {
  if(!context_ || is_computing()) {
    return;
  }
  JoinWorker();
  log_results_ = false;

  // start from the configuration currently shown
  if(has_results()) {
    std::memcpy(context_->get_q().data(), interpolated_.data(),
                state_size_ * sizeof(double));
    context_->UpdateDHVA();
    RestartTerrains(false);
  }
  /* the particles shown, or, without results, those the DEM holds */
  RestartParticles(false);
  ClearResults();

  std::lock_guard<std::mutex> lock(mutex_);
  computing_ = true;
  stop_requested_ = false;
  error_.clear();
  wall_start_ = WallTime();
  real_time_factor_ = 0.0;
  run_start_time_ = 0.0;
  replay_until_ = -HUGE_VAL;
  worker_ = std::thread(&Simulation::Work, this);
}

void shift::gui::Simulation::Work() {
  std::string error;
  try {
    context_->Simulate();
  } catch(StopRequested&) {
  } catch(std::exception& e) {
    error = e.what();
  }
  EndResume();
  std::lock_guard<std::mutex> lock(mutex_);
  computing_ = false;
  error_ = error;
}

void shift::gui::Simulation::Observe(double time,
                                     const std::vector<double>& y) {
  // runs on the worker thread from Context::WriteStates at each output step
  if(time <= replay_until_) {
    /* a resumed run computing again a knot point read from the log, which
    stays as it was read */
    std::lock_guard<std::mutex> lock(mutex_);
    if(stop_requested_) {
      throw StopRequested();
    }
    const auto at = std::lower_bound(times_.begin(), times_.end(), time);
    if(at != times_.end() && *at == time && !replay_differed_) {
      const double* logged =
        states_.data() + size_t(at - times_.begin()) * state_size_;
      if(std::memcmp(logged, y.data(), state_size_ * sizeof(double)) != 0) {
        replay_differed_ = true;
        SHIFT_WARNING("The continued run differs from the log at t = " +
                      std::to_string(time) +
                      " s; the log holds the continued run from its "
                      "checkpoint on");
      }
    }
    return;
  }
  sound_tracks_.Append(time);
  bool knot = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    knot = times_.empty() || time > times_.back();
    if(knot) {
      RecordFlames();
    }
  }
  /* the particles, read from the solver (from the GPU) without the lock; the
  worker alone adds knot points */
  std::vector<ParticleRecord> particles;
  if(knot && particle_records_ > 0) {
    particles.resize(particle_records_);
    for(const auto& view : dem_views_) {
      view.dem->GetParticles(worker_particles_);
      for(size_t g = 0; g < worker_particles_.size(); g++) {
        ParticleRecord& r = particles[view.record + g];
        for(int k = 0; k < 3; k++) {
          r.position[k] = worker_particles_.position[g][k];
          r.velocity[k] = worker_particles_.velocity[g][k];
          r.angular_velocity[k] = worker_particles_.angular_velocity[g][k];
        }
        for(int k = 0; k < 4; k++) {
          r.orientation[k] = worker_particles_.orientation[g][k];
        }
      }
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if(stop_requested_) {
    throw StopRequested();
  }
  if(knot) {
    times_.push_back(time);
    states_.insert(states_.end(), y.begin(), y.begin() + state_size_);
    knot_deltas_.push_back(deltas_.size());
    particles_.insert(particles_.end(), particles.begin(), particles.end());
    // the lights as the controllers set them for this state
    for(const auto* light : light_sources_) {
      light_values_.push_back(float(light->get_intensity()));
    }
    // the sources of the readouts
    for(const auto* readout : readouts_) {
      for(const auto& source : readout->get_sources()) {
        overlay_values_.push_back(source.time ? time : *source.value);
      }
    }
    /* the tires' outputs and a ring's nodes at this knot: the run's own
    are of its last step, which runs ahead of the knot shown, and a wheel
    turned since would carry the patch's shape around it */
    const size_t knots = times_.size();
    for(TireView& view : tire_views_) {
      for(int c = 0; c < 4; c++) {
        if(view.outputs[c]) {
          view.recorded[c].resize(knots - 1, *view.outputs[c]);
          view.recorded[c].push_back(*view.outputs[c]);
        }
      }
      if(view.ring) {
        const auto* ring = view.tire->get_ring();
        const size_t values = size_t(3 * ring->get_node_count());
        const auto& d = ring->get_displacements();
        view.recorded_nodes.resize((knots - 1) * values, 0.f);
        for(size_t c = 0; c < values; c++) {
          view.recorded_nodes.push_back(c < d.size() ? float(d[c]) : 0.f);
        }
      }
    }
  }
  // the particles, at the knot point just recorded (or the last one)
  for(SphView& view : sph_views_) {
    if(view.knots.size() < times_.size()) {
      view.knots.emplace_back();
    }
    if(view.knot_boundaries.size() < view.knots.size()) {
      view.knot_boundaries.emplace_back();
    }
    Snapshot(view, view.knots.back(), view.knot_boundaries.back());
    if(view.knot_waves.size() < view.knots.size()) {
      view.knot_waves.emplace_back();
    }
    SnapshotWaves(view, time, view.knot_waves.back());
  }
  // the levels changed, with the knot point just recorded (or the last one,
  // at a repeated time)
  for(size_t v = 0; v < scm_views_.size(); v++) {
    ScmView& view = scm_views_[v];
    for(const auto& change : view.scm->get_output_changes()) {
      float& level = view.worker[size_t(change.index)];
      if(level != change.level) {
        deltas_.push_back({int32_t(v), change.index, level, change.level});
        level = change.level;
      }
    }
  }
  RecordWetness(knot);
  RecordBends(knot);
  if(knot) {
    const size_t k = times_.size() - 1;
    RaiseDust(times_[k > 0 ? k - 1 : 0], time, y.data(), knot_deltas_[k]);
  }
  const double wall = WallTime() - wall_start_;
  real_time_factor_ = wall > 0.0 ? (time - run_start_time_) / wall : 0.0;
}

void shift::gui::Simulation::Stop() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_requested_ = true;
  }
  JoinWorker();
}

void shift::gui::Simulation::JoinWorker() {
  if(worker_.joinable()) {
    worker_.join();
  }
  stop_requested_ = false;
}

void shift::gui::Simulation::Reset() {
  if(!context_) {
    return;
  }
  Stop();
  log_results_ = false;
  RestartTerrains(true);
  RestartParticles(true);
  for(SphView& view : sph_views_) {
    if(view.sph) {
      view.sph->Restart();
    } else {
      view.fluid->Restart();
    }
    Snapshot(view, view.initial, view.initial_boundary);
    SnapshotWaves(view, 0.0, view.initial_waves);
  }
  ClearResults();
  std::memcpy(context_->get_q().data(), initial_state_.data(),
              state_size_ * sizeof(double));
  context_->UpdateDHVA();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    error_.clear();
  }
  ShowContextState();
}

void shift::gui::Simulation::ClearResults() {
  sound_tracks_.Clear();
  std::lock_guard<std::mutex> lock(mutex_);
  times_.clear();
  states_.clear();
  light_values_.clear();
  overlay_values_.clear();
  deltas_.clear();
  knot_deltas_.clear();
  particles_.clear();
  for(TireView& view : tire_views_) {
    for(auto& recorded : view.recorded) {
      recorded.clear();
    }
    view.recorded_nodes.clear();
  }
  flames_.Clear();
  if(context_) {
    dust_.Clear(float(ksl_vec3_l2norm(context_->get_model_parameters()
                                        .get_gravity())));
  }
  marks_.Clear();
  shown_i0_ = 1;
  shown_i1_ = 0;
  base_delta_ = partial_begin_ = partial_end_ = 0;
  for(auto& view : scm_views_) {
    view.base = view.worker = view.shown;
  }
  /* the plants at rest */
  bend_entries_.clear();
  knot_bends_.clear();
  std::fill(bend_shown_.begin(), bend_shown_.end(), 0.f);
  for(auto& item : bend_items_) {
    item.changed = true;
  }
  /* the wetness from dry */
  wet_deltas_.clear();
  knot_wet_deltas_.clear();
  wet_clocks_.clear();
  wet_base_ = 0;
  for(size_t c = 0; c < wet_shown_.size(); c += 2) {
    wet_shown_[c] = 0.f;
    wet_shown_[c + 1] = -shift::core::sensor::Wetness::kWetNow;
  }
  std::fill(wet_clocks_shown_.begin(), wet_clocks_shown_.end(), 0.f);
  for(auto& view : wet_views_) {
    for(size_t c = 0; c < view.worker.size(); c += 2) {
      view.worker[c] = 0.f;
      view.worker[c + 1] = -shift::core::sensor::Wetness::kWetNow;
    }
  }
  wet_changed_ = true;
  for(auto& view : sph_views_) {
    view.knots.clear();
    view.knot_boundaries.clear();
    view.fixed_boundary.clear();
    view.fixed_knots = 0;
    view.knot_waves.clear();
    view.shown = -1;
    view.changed = true;
  }
  real_time_factor_ = 0.0;
  shown_time_ = 0.0;
}

bool shift::gui::Simulation::is_computing() {
  std::lock_guard<std::mutex> lock(mutex_);
  return computing_;
}

bool shift::gui::Simulation::has_results() {
  std::lock_guard<std::mutex> lock(mutex_);
  return !times_.empty();
}

double shift::gui::Simulation::get_computed_time() {
  std::lock_guard<std::mutex> lock(mutex_);
  return times_.empty() ? 0.0 : times_.back();
}

double shift::gui::Simulation::get_end_time() const {
  if(!context_ || context_->get_active_integrators().empty()) {
    return 0.0;
  }
  return context_->get_active_integrators()[0]->get_time_span();
}

double shift::gui::Simulation::get_time_step() const {
  if(!context_ || context_->get_active_integrators().empty()) {
    return 0.0;
  }
  return context_->get_active_integrators()[0]->get_time_step();
}

void shift::gui::Simulation::set_end_time(double time_span) {
  if(context_ && !is_computing() &&
     !context_->get_active_integrators().empty()) {
    context_->get_active_integrators()[0]->set_time_span(time_span);
  }
}

void shift::gui::Simulation::set_time_step(double time_step) {
  if(context_ && !is_computing() &&
     !context_->get_active_integrators().empty()) {
    context_->get_active_integrators()[0]->set_time_step(time_step);
  }
}

std::string shift::gui::Simulation::get_integrator_type() const {
  if(!context_ || context_->get_active_integrators().empty()) {
    return "";
  }
  return context_->get_active_integrators()[0]->get_type();
}

std::string shift::gui::Simulation::get_error() {
  std::lock_guard<std::mutex> lock(mutex_);
  return error_;
}

double shift::gui::Simulation::get_real_time_factor() {
  std::lock_guard<std::mutex> lock(mutex_);
  return real_time_factor_;
}

// ------------------------------------------------------------- playback

void shift::gui::Simulation::ShowTime(double t) {
  if(!context_) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if(times_.empty()) {
      return;
    }
    // knot points t0 <= t <= t1, y = y0 + (y1 - y0) / (t1 - t0) * (t - t0)
    t = std::clamp(t, times_.front(), times_.back());
    const size_t i1 = std::min<size_t>(
      std::lower_bound(times_.begin(), times_.end(), t) - times_.begin(),
      times_.size() - 1);
    const size_t i0 = i1 > 0 ? i1 - 1 : 0;
    const double span = times_[i1] - times_[i0];
    const double p = span > 0.0 ? (t - times_[i0]) / span : 1.0;
    tire_i0_ = i0;
    tire_i1_ = i1;
    tire_p_ = p;
    const double* y0 = states_.data() + i0 * state_size_;
    const double* y1 = states_.data() + i1 * state_size_;
    for(size_t i = 0; i < state_size_; i++) {
      interpolated_[i] = y0[i] + p * (y1[i] - y0[i]);
    }
    const size_t n = light_sources_.size();
    if(light_values_.size() >= (i1 + 1) * n) {
      for(size_t k = 0; k < n; k++) {
        const float a = light_values_[i0 * n + k];
        const float b = light_values_[i1 * n + k];
        shown_lights_[k] = a + float(p) * (b - a);
      }
    }
    for(size_t k = 0; k < flame_engines_.size(); k++) {
      shown_lights_[size_t(flame_engines_[k].light)] =
        flames_.Light(int(k), t);
    }
    ShowOverlay(t);
    // the particles: those of the knot at or before t
    ShowParticles(long(p >= 1.0 ? i1 : i0));
    // the states the peak of the stress drawn is of: those up to t
    const size_t peak_count = (p >= 1.0 ? i1 : i0) + 1;
    for(auto& view : flex_views_) {
      if(view.peak_count != peak_count) {
        view.peak_count = peak_count;
        view.changed = view.changed || stress_peak_;
      }
    }
    // the levels: those of knot i0 and the fraction p of the deltas to i1
    if(!scm_views_.empty()) {
      const auto knot_end = [&](size_t k) {
        return k + 1 < knot_deltas_.size() ? knot_deltas_[k + 1]
                                           : deltas_.size();
      };
      if(i1 > i0) {
        ShowLevels(knot_end(i0), knot_deltas_[i1], knot_end(i1), p);
      } else {
        ShowLevels(knot_end(i1), 0, 0, 0.0);
      }
    }
    // the wetness: the cells of the knot at or before t
    if(!wet_views_.empty()) {
      ShowWetness(p >= 1.0 ? i1 : i0, i0, i1, p);
    }
    ShowBends(i0, i1, p);
    InterpolateParticles(i0, i1, p);
  }
  shown_time_ = t;
  // the worker owns the context DHVA while computing; evaluate the
  // displacements into a separate buffer
  context_->UpdateD(playback_dhva_, interpolated_.data());
  context_->UpdateFreeDV(playback_dhva_, interpolated_.data() +
                                           context_->get_free_state_offset());
  UpdatePoses(playback_dhva_);
  ShowElastic(interpolated_.data());
  if(!tire_views_.empty()) {
    ShowTires(interpolated_.data(), long(tire_i0_), long(tire_i1_), tire_p_);
  }
}

bool shift::gui::Simulation::BodyPosesAt(double t,
                                         std::vector<ksl_SE3f_t>& bodies,
                                         double& time) {
  if(!context_) {
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if(times_.empty() || other_state_.size() != state_size_) {
      return false;
    }
    // as ShowTime
    t = std::clamp(t, times_.front(), times_.back());
    const size_t i1 = std::min<size_t>(
      std::lower_bound(times_.begin(), times_.end(), t) - times_.begin(),
      times_.size() - 1);
    const size_t i0 = i1 > 0 ? i1 - 1 : 0;
    const double span = times_[i1] - times_[i0];
    const double p = span > 0.0 ? (t - times_[i0]) / span : 1.0;
    tire_i0_ = i0;
    tire_i1_ = i1;
    tire_p_ = p;
    const double* y0 = states_.data() + i0 * state_size_;
    const double* y1 = states_.data() + i1 * state_size_;
    for(size_t i = 0; i < state_size_; i++) {
      other_state_[i] = y0[i] + p * (y1[i] - y0[i]);
    }
  }
  time = t;
  context_->UpdateD(other_dhva_, other_state_.data());
  context_->UpdateFreeDV(other_dhva_, other_state_.data() +
                                        context_->get_free_state_offset());
  bodies.resize(bodies_.size());
  for(size_t i = 0; i < bodies_.size(); i++) {
    if(bodies_[i] == context_->get_fixed_body()) {
      ksl_SE3f_setIdentity(&bodies[i]);
    } else {
      bodies[i] = ToPose(context_->get_body_origin_pose(bodies_[i], other_dhva_));
    }
  }
  return true;
}

// ---------------------------------------------------------------- dust

const shift::core::force_module::tire::Base*
shift::gui::Simulation::ConformingTire(const shift::core::body::Base* body,
                                       const std::string& geometry) const {
  for(auto module : context_->get_active_force_modules()) {
    auto tire = dynamic_cast<const shift::core::force_module::tire::Base*>(
      module);
    if(!tire || tire->get_wheel_body() != body ||
       !(tire->get_ring() || (tire->get_conform() && tire->get_model()))) {
      continue;
    }
    const std::string& name =
      tire->get_conform() ? tire->get_conform()->geometry : std::string();
    if(name.empty() || name == geometry) {
      return tire;
    }
  }
  return nullptr;
}

void shift::gui::Simulation::AddTireViews(
  const std::vector<std::tuple<const shift::core::force_module::tire::Base*,
                               int, int>>& meshes) {
  tire_views_.clear();
  for(const auto& [tire, body, mesh_index] : meshes) {
    auto view = std::find_if(
      tire_views_.begin(), tire_views_.end(),
      [&, tire = tire](const TireView& v) { return v.tire == tire; });
    if(view == tire_views_.end()) {
      TireView added;
      added.tire = tire;
      added.body = body;
      added.load_index = context_->GetBodyLoadIndex(tire->get_wheel_body());
      const char* names[4] = {"deflection", "slip_angle", "normal_force",
                              "lateral_force"};
      for(int c = 0; c < 4; c++) {
        if(tire->has_output(names[c])) {
          added.outputs[c] = tire->GetOutputAddress(names[c]);
        }
      }
      tire_views_.push_back(std::move(added));
      view = tire_views_.end() - 1;
    }
    SceneMesh& mesh = scene_.meshes[size_t(mesh_index)];
    mesh.deformable = true;
    mesh.flex_direct = true;
    mesh.flex_columns = uint32_t(3 * mesh.vertices.size());
    /* no levels of detail: they would show the tire undeformed */
    mesh.lods.clear();
    std::vector<ksl_vec3_t> rest(mesh.vertices.size());
    for(size_t v = 0; v < rest.size(); v++) {
      rest[v] = ksl_vec3(mesh.vertices[v].position[0],
                         mesh.vertices[v].position[1],
                         mesh.vertices[v].position[2]);
    }
    view->meshes.push_back(mesh_index);
    const shift::core::force_module::tire::Conform defaults;
    const auto& conform =
      tire->get_conform() ? *tire->get_conform() : defaults;
    if(const auto* ring = tire->get_ring()) {
      /* the ring's own nodes, its rim unless conform names another */
      view->ring = true;
      view->shapes.push_back(MakeTireConformShape(
        rest, ring->unloaded_radius,
        conform.rim_radius > 0.0 ? conform.rim_radius : ring->rim_radius,
        conform.bulge, ring->nodes_around, ring->nodes_across,
        conform.bead_margin));
    } else {
      view->shapes.push_back(MakeTireConformShape(
        rest, tire->get_model()->get_unloaded_radius(), conform.rim_radius,
        conform.bulge, conform.nodes, 3, conform.bead_margin));
    }
  }
  if(!tire_views_.empty()) {
    tire_dhva_ = context_->get_dhva();
  }
}

void shift::gui::Simulation::ShowTires(const double* y, long i0, long i1,
                                       double p) {
  context_->UpdateDHVA(tire_dhva_, y, y + context_->get_q_count());
  context_->UpdateFreeDV(tire_dhva_, y + context_->get_free_state_offset());
  for(TireView& view : tire_views_) {
    const auto* tire = view.tire;
    const auto* model = tire->get_model();
    const double r0 = tire->get_unloaded_radius();
    /* the outputs: of the rows shown, or of the run */
    double out[4];
    bool known[4];
    for(int c = 0; c < 4; c++) {
      const auto& rows = view.recorded[c];
      if(i0 >= 0 && size_t(std::max(i0, i1)) < rows.size()) {
        out[c] = rows[size_t(i0)] + p * (rows[size_t(i1)] - rows[size_t(i0)]);
        known[c] = true;
      } else if(view.outputs[c] && (i0 < 0 || rows.empty())) {
        /* the run's last: a running simulation shows its last knot */
        out[c] = *view.outputs[c];
        known[c] = true;
      } else {
        out[c] = 0.0;
        known[c] = false;
      }
    }
    const ksl_SE3_t hub = tire_dhva_.d[tire->get_wheel_frame_index()];
    TireConformContact contact;
    ksl_vec3_t surface, down;
    bool found = false;
    for(auto terrain : context_->get_active_terrain()) {
      if((found = terrain->Query(hub.t, surface, down))) {
        break;
      }
    }
    if(!found) {
      /* flat ground at z = 0, the normal +z (z down) */
      surface = ksl_vec3(hub.t.x, hub.t.y, 0.0);
      down = ksl_vec3(0.0, 0.0, 1.0);
    }
    ksl_vec3_t to_ground;
    ksl_subtract_vv(&surface, &hub.t, &to_ground);
    const double height = ksl_dot_vv(&to_ground, &down);
    if(view.ring) {
      /* the ring's nodes, of the rows shown or of the run; the ground under
      the hub keeps the drawn tread above it */
      const auto* ring = tire->get_ring();
      const size_t values = size_t(3 * ring->get_node_count());
      view.nodes.assign(values, 0.0);
      const auto& rows = view.recorded_nodes;
      const size_t knots = rows.size() / std::max<size_t>(values, 1);
      if(i0 >= 0 && size_t(std::max(i0, i1)) < knots) {
        const float* a = rows.data() + size_t(i0) * values;
        const float* b = rows.data() + size_t(i1) * values;
        for(size_t c = 0; c < values; c++) {
          view.nodes[c] = a[c] + p * (b[c] - a[c]);
        }
      } else if(i0 < 0 || rows.empty()) {
        const auto& d = ring->get_displacements();
        std::copy(d.begin(), d.begin() + std::min(d.size(), values),
                  view.nodes.begin());
      }
      contact.in_contact = true; // the ground under the hub, or z = 0
      contact.ground = height;
      ksl_product_drinvv(&hub.R, &down, &contact.down);
      const TireConformShape& shape = view.shapes.front();
      const int m = shape.across_count;
      contact.node_ground.assign(size_t(m * shape.nodes), height);
      for(int i = 0; i < shape.nodes && found; i++) {
        for(int j = 0; j < m; j++) {
          const ksl_vec3_t q = TireConformNodePoint(shape, i, j);
          if(ksl_dot_vv(&q, &contact.down) < 0.05 * r0) {
            continue;
          }
          ksl_vec3_t world, at, normal;
          ksl_product_dv(&hub, &q, &world);
          for(auto terrain : context_->get_active_terrain()) {
            if(terrain->Query(world, at, normal)) {
              ksl_vec3_t offset;
              ksl_subtract_vv(&at, &surface, &offset);
              contact.node_ground[size_t(m * i + j)] +=
                ksl_dot_vv(&offset, &down);
              break;
            }
          }
        }
      }
      view.contact = contact;
      view.changed = true;
      continue;
    }
    /* the ground at the deflection the tire reports, where it does: on
    soft soil the drawn ruts are under the undisturbed surface */
    const double deflection = known[0] ? out[0] : r0 - height;
    contact.in_contact =
      deflection > 0.0 && (!known[2] || out[2] > 0.0) && height > 0.0;
    if(contact.in_contact) {
      contact.ground = r0 - deflection;
      /* the wheel's coordinates: R^T of the fixed frame's vectors */
      ksl_product_drinvv(&hub.R, &down, &contact.down);
      const ksl_vec3_t axle = hub.v1;
      ksl_vec3_t heading;
      ksl_cross_vv(&axle, &down, &heading);
      if(ksl_vec3_l2norm(&heading) < 0.01) {
        contact.in_contact = false;
      } else {
        ksl_vec3_normalize(&heading);
        ksl_vec3_t side;
        ksl_cross_vv(&down, &heading, &side);
        ksl_product_drinvv(&hub.R, &side, &contact.lateral);
        /* the direction of travel: the patch's leading edge */
        const ksl_screw_t twist =
          context_->GetBodyVelocity(view.load_index, tire_dhva_);
        ksl_vec3_t velocity;
        ksl_cross_vv(&twist.ang, &hub.t, &velocity);
        ksl_axpy_vv(1.0, &twist.lin, &velocity);
        if(ksl_dot_vv(&velocity, &heading) < 0.0) {
          ksl_vec3_scale(&heading, -1.0);
        }
        ksl_product_drinvv(&hub.R, &heading, &contact.heading);
      }
      contact.normal_force = known[2] ? out[2] : 0.0;
      contact.lateral_force = known[3] ? out[3] : 0.0;
      contact.slip_angle = known[1] ? out[1] : 0.0;
      double c = 0.0, mu = 0.0;
      if(model &&
         model->BrushParameters(std::max(contact.normal_force, 1.0), c, mu)) {
        contact.cornering_stiffness = c;
        contact.friction = mu;
      }
      /* the terrain's shape under the patch: its height at the nodes that
      face the ground, about that under the hub */
      const TireConformShape& shape = view.shapes.front();
      const int n = shape.nodes;
      contact.node_ground.assign(size_t(3 * n), contact.ground);
      if(found) {
        for(int i = 0; i < n; i++) {
          for(int j = 0; j < 3; j++) {
            const ksl_vec3_t q = TireConformNodePoint(shape, i, j);
            if(ksl_dot_vv(&q, &contact.down) < 0.05 * r0) {
              continue; // side on or away: never lifted onto the ground
            }
            ksl_vec3_t world;
            ksl_product_dv(&hub, &q, &world);
            ksl_vec3_t at, normal;
            bool hit = false;
            for(auto terrain : context_->get_active_terrain()) {
              if((hit = terrain->Query(world, at, normal))) {
                break;
              }
            }
            if(hit) {
              ksl_vec3_t offset;
              ksl_subtract_vv(&at, &surface, &offset);
              contact.node_ground[size_t(3 * i + j)] +=
                ksl_dot_vv(&offset, &down);
            }
          }
        }
      }
    }
    view.contact = contact;
    view.changed = true;
  }
}

void shift::gui::Simulation::StartDust() {
  dust_tires_.clear();
  dust_bodies_.clear();
  double mass = 0.0;
  for(auto* body : bodies_) {
    if(body != context_->get_fixed_body()) {
      mass += body->get_inertia().m;
    }
  }
  const double gravity =
    ksl_vec3_l2norm(context_->get_model_parameters().get_gravity());
  for(auto module : context_->get_active_force_modules()) {
    auto tire = dynamic_cast<shift::core::force_module::tire::Base*>(module);
    if(tire && tire->get_model() && tire->get_wheel_body()) {
      DustTire dust_tire;
      dust_tire.tire = tire;
      dust_tire.load_index = context_->GetBodyLoadIndex(tire->get_wheel_body());
      const char* names[3] = {"normal_force", "longitudinal_force",
                              "lateral_force"};
      if(tire->has_output(names[0]) && tire->has_output(names[1]) &&
         tire->has_output(names[2])) {
        for(int c = 0; c < 3; c++) {
          dust_tire.forces[c] = tire->GetOutputAddress(names[c]);
        }
      }
      /* the water on its tread, if a wetness sensor tracks its wheel */
      for(auto sensor : context_->get_active_sensors()) {
        auto wetness = dynamic_cast<shift::core::sensor::Wetness*>(sensor);
        if(!wetness) {
          continue;
        }
        for(const auto& grid : wetness->get_grids()) {
          const std::string output = grid.name + "_tread_wetness";
          if(grid.body == tire->get_wheel_body() && grid.wheel &&
             wetness->has_output(output)) {
            dust_tire.tread_water = wetness->GetOutputAddress(output);
            dust_tire.tread_water_path =
              "/sensors/" + wetness->FullyQualifiedName(wetness->get_name()) +
              "/" + output;
          }
        }
      }
      dust_tires_.push_back(dust_tire);
      dust_bodies_.push_back({tire->get_wheel_body(),
                              context_->GetBodyLoadIndex(
                                tire->get_wheel_body())});
    }
    if(auto soil =
         dynamic_cast<shift::core::force_module::SoilContact*>(module)) {
      for(auto* body : soil->get_contact_bodies()) {
        dust_bodies_.push_back({body, context_->GetBodyLoadIndex(body)});
      }
    }
  }
  for(auto& tire : dust_tires_) {
    tire.load = mass * gravity / double(dust_tires_.size());
  }
  dust_dhva_ = context_->get_dhva();
  dust_.Clear(float(gravity));
  marks_.Clear();
  FindDustShells();
}

void shift::gui::Simulation::FindDustShells() {
  dust_shells_.clear();
  if(dust_tires_.empty()) {
    return;
  }
  std::map<int, DustShell> shells;
  for(const auto& instance : scene_.instances) {
    const SceneMesh& mesh = scene_.meshes[size_t(instance.mesh_index)];
    if(instance.body_index >= int(bodies_.size()) || mesh.terrain >= 0 ||
       mesh.deformable ||
       bodies_[size_t(instance.body_index)] == context_->get_fixed_body()) {
      continue;
    }
    DustShell& shell = shells[instance.body_index];
    shell.body_index = instance.body_index;
    for(const auto& vertex : mesh.vertices) {
      ksl_vec3f_t scaled = {{vertex.position[0], vertex.position[1],
                             vertex.position[2]}};
      ksl_vec3f_scale(&scaled, instance.scale);
      ksl_vec3f_t point;
      ksl_product_dvf(&instance.placement, &scaled, &point);
      shell.Include(point);
    }
  }
  /* the body of a car: as high as a seated person, over two wheels or more.
  Not an axle or a wheel, nor a frame that the dust blows through */
  for(const auto& [index, shell] : shells) {
    if(shell.high[2] - shell.low[2] < 0.8f) {
      continue;
    }
    const ksl_SE3_t pose =
      context_->get_body_origin_pose(bodies_[size_t(index)], dust_dhva_);
    int wheels = 0;
    for(const auto& tire : dust_tires_) {
      if(tire.tire->get_wheel_body() == bodies_[size_t(index)]) {
        continue;
      }
      ksl_vec3_t hub;
      ksl_product_dinvv(
        &pose, &dust_dhva_.d[tire.tire->get_wheel_frame_index()].t, &hub);
      if(hub.x > shell.low[0] - 0.2 && hub.x < shell.high[0] + 0.2 &&
         hub.y > shell.low[1] - 0.2 && hub.y < shell.high[1] + 0.2) {
        wheels++;
      }
    }
    if(wheels >= 2) {
      dust_shells_.push_back(shell);
    }
  }
}

void shift::gui::Simulation::DustShellsAt(
  const std::vector<ksl_SE3f_t>& bodies,
  std::vector<std::pair<DustShell, ksl_SE3f_t>>& shells) {
  for(const auto& shell : dust_shells_) {
    if(shell.body_index < int(bodies.size())) {
      shells.push_back({shell, bodies[size_t(shell.body_index)]});
    }
  }
}

// -------------------------------------------------------------- flames

void shift::gui::Simulation::AddFlames() {
  flame_engines_.clear();
  for(auto sensor : context_->get_active_sensors()) {
    auto sound = dynamic_cast<shift::core::sensor::EngineSound*>(sensor);
    if(!sound || !sound->get_body() || !sound->get_frame()) {
      continue;
    }
    const auto body =
      std::find(bodies_.begin(), bodies_.end(), sound->get_body());
    if(body == bodies_.end()) {
      continue;
    }
    FlameEngine engine;
    engine.sound = sound;
    engine.body_index = int(body - bodies_.begin());
    /* the gas leaves backward, along -x of the frame */
    const ksl_SE3f_t frame = ToPose(*sound->get_frame()->get_d_wrt_origin());
    engine.pipe = frame.t;
    engine.axis = frame.R.v0;
    ksl_vec3f_scale(&engine.axis, -1.f);
    engine.light = int(scene_.lights.size());
    SceneLight light;
    light.flame = true;
    light.body_index = engine.body_index;
    light.frame = frame;
    ksl_axpy_vvf(0.3f, &engine.axis, &light.frame.t);
    light.diffuse = ksl_vec3f(1.f, 0.5f, 0.16f);
    light.specular = light.diffuse;
    light.intensity = 0.f;
    light.attenuation = ksl_vec3f(0.1f, 0.f, 1.f);
    scene_.lights.push_back(light);
    flame_engines_.push_back(engine);
  }
}

void shift::gui::Simulation::RecordFlames() {
  for(size_t k = 0; k < flame_engines_.size(); k++) {
    for(const auto& bang : flame_engines_[k].sound->get_bangs()) {
      flames_.Add(int(k), bang.time, bang.size);
    }
  }
}

void shift::gui::Simulation::FlamesAt(double t,
                                      const std::vector<ksl_SE3f_t>& bodies,
                                      std::vector<Flame>& flames) {
  std::lock_guard<std::mutex> lock(mutex_);
  for(size_t k = 0; k < flame_engines_.size(); k++) {
    const FlameEngine& engine = flame_engines_[k];
    if(engine.body_index >= int(bodies.size())) {
      continue;
    }
    const ksl_SE3f_t& pose = bodies[size_t(engine.body_index)];
    ksl_vec3f_t pipe, axis;
    ksl_product_dvf(&pose, &engine.pipe, &pipe);
    ksl_product_drvf(&pose.R, &engine.axis, &axis);
    flames_.At(int(k), t, pipe, axis, flames);
  }
}

void shift::gui::Simulation::DustAt(double t,
                                    std::vector<DustParcel>& parcels) {
  std::lock_guard<std::mutex> lock(mutex_);
  dust_.At(t, parcels);
}

bool shift::gui::Simulation::TakeMarks(uint64_t& version, uint32_t first,
                                       std::vector<uint32_t>& words,
                                       float grid[3], int32_t info[4]) {
  std::lock_guard<std::mutex> lock(mutex_);
  if(marks_.get_version() == version) {
    return false;
  }
  version = marks_.get_version();
  marks_.Pack(first, words, grid, info);
  return true;
}

void shift::gui::Simulation::SetReflectance(const std::string& texture,
                                            const ksl_vec3_t& color,
                                            DustGround& ground) const {
  if(texture.empty()) {
    for(int k = 0; k < 3; k++) {
      ground.reflectance.at[k] = float(color.at[k]);
    }
    ground.color = DustGround::Albedo(ground.reflectance);
    return;
  }
  std::optional<ksl_vec3f_t> mean;
  {
    std::lock_guard<std::mutex> lock(texture_means_mutex_);
    auto it = texture_means_.find(texture);
    if(it == texture_means_.end()) {
      /* qrc:/textures/... is built into the viewer, which Qt names
      :/textures/... */
      const bool resource = texture.rfind("qrc:/", 0) == 0;
      QImage image(QString::fromStdString(resource ? texture.substr(3)
                                                   : texture));
      if(!image.isNull()) {
        image = image
                  .scaled(64, 64, Qt::IgnoreAspectRatio,
                          Qt::SmoothTransformation)
                  .convertToFormat(QImage::Format_RGB888);
        double sum[3] = {0.0, 0.0, 0.0};
        for(int y = 0; y < image.height(); y++) {
          const uchar* row = image.constScanLine(y);
          for(int x = 0; x < image.width(); x++) {
            for(int k = 0; k < 3; k++) {
              const double c = row[3 * x + k] / 255.0;
              sum[k] += c <= 0.04045 ? c / 12.92
                                     : std::pow((c + 0.055) / 1.055, 2.4);
            }
          }
        }
        const double n = double(image.width()) * double(image.height());
        mean = ksl_vec3f(float(sum[0] / n), float(sum[1] / n),
                         float(sum[2] / n));
      }
      it = texture_means_.emplace(texture, mean).first;
    }
    mean = it->second;
  }
  if(!mean) {
    return;
  }
  for(int k = 0; k < 3; k++) {
    ground.reflectance.at[k] = mean->at[k] * float(color.at[k]);
  }
  ground.color = DustGround::Albedo(ground.reflectance);
}

bool shift::gui::Simulation::InLiquid(const ksl_vec3_t& point) const {
  for(const SphView& view : sph_views_) {
    if(!view.fluid || view.particles < 0 ||
       size_t(view.particles) >= scene_.particles.size()) {
      continue;
    }
    const SceneParticles& liquid = scene_.particles[size_t(view.particles)];
    const double spacing = view.fluid->get_settings().spacing;
    /* under the still water's level (the liquid moving over the box of the
    particles has about the same level) */
    if(liquid.still && point.x >= liquid.still_extent[0] &&
       point.x <= liquid.still_extent[1] &&
       point.y >= liquid.still_extent[2] &&
       point.y <= liquid.still_extent[3] &&
       point.z > double(liquid.still_level)) {
      return true;
    }
    /* near a particle: those under it lie a spacing or so above the ground,
    and half precision rounds them by up to 2 cm at 30 m */
    const std::vector<qfloat16>& positions =
      view.knots.empty() || view.knots.back().empty() ? view.initial
                                                      : view.knots.back();
    const double reach = 2.0 * spacing + 0.02;
    const float reach2 = float(reach * reach);
    const float px = float(point.x), py = float(point.y), pz = float(point.z);
    for(size_t k = 0; k + 2 < positions.size(); k += 3) {
      const float dx = float(positions[k]) - px;
      if(dx * dx > reach2) {
        continue;
      }
      const float dy = float(positions[k + 1]) - py;
      const float dz = float(positions[k + 2]) - pz;
      if(dx * dx + dy * dy + dz * dz < reach2) {
        return true;
      }
    }
  }
  return false;
}

shift::gui::DustGround
shift::gui::Simulation::GroundAt(const ksl_vec3_t& point) const {
  /* the surface material's keys, set explicitly; ground without a material
  raises no dust */
  for(auto* top : context_->get_active_terrain()) {
    auto terrain = dynamic_cast<const shift::core::terrain::Basic*>(top);
    if(!terrain) {
      continue;
    }
    const auto* material = terrain->SurfaceMaterialAt(point);
    if(!material) {
      continue;
    }
    DustGround ground;
    ground.silt = float(100.0 * material->get_silt());
    ground.clay = float(100.0 * material->get_clay());
    ground.moisture = float(100.0 * material->get_moisture());
    ground.density = float(material->get_bulk_density());
    ground.loose = float(material->get_loose_depth());
    ground.diameter = float(material->get_particle_diameter());
    ground.marks = float(material->get_marks().get_darkening());
    const auto& thrown = material->get_thrown_stones();
    ground.thrown_stones.median = float(thrown.get_median());
    ground.thrown_stones.spread = float(thrown.get_spread());
    ground.thrown_stones.smallest = float(thrown.get_smallest());
    ground.thrown_stones.largest = float(thrown.get_largest());
    ground.thrown_stones.restitution = float(thrown.get_restitution());
    /* the color of the dust: the material's texture, or without one the
    terrain's, times the material's color */
    SetReflectance(material->get_texture_path().empty()
                     ? terrain->get_texture_path()
                     : material->get_texture_path(),
                   material->get_color(), ground);
    return ground;
  }
  return DustGround();
}

void shift::gui::Simulation::RaiseDust(double t0, double t, const double* y,
                                       size_t first, long row) {
  const auto to_float = [](const ksl_vec3_t& v) {
    return ksl_vec3f(float(v.x), float(v.y), float(v.z));
  };
  if(!dust_bodies_.empty()) {
    context_->UpdateDHVA(dust_dhva_, y, y + context_->get_q_count());
    context_->UpdateFreeDV(dust_dhva_, y + context_->get_free_state_offset());
  }
  for(size_t i = 0; i < dust_tires_.size(); i++) {
    const DustTire& tire = dust_tires_[i];
    DustWheel wheel;
    const ksl_SE3_t hub = dust_dhva_.d[tire.tire->get_wheel_frame_index()];
    const double radius = tire.tire->get_model()->get_unloaded_radius();
    /* the ground under the wheel: that the context's terrains hold now, the
    ruts of a deformable one only while it is computed */
    ksl_vec3_t surface, down;
    bool found = false;
    for(auto terrain : context_->get_active_terrain()) {
      if((found = terrain->Query(hub.t, surface, down))) {
        break;
      }
    }
    if(found) {
      ksl_vec3_t to_hub;
      ksl_subtract_vv(&hub.t, &surface, &to_hub);
      const double height = -ksl_dot_vv(&to_hub, &down);
      wheel.contact = height < radius && height > 0.0;
      ksl_vec3_t contact = hub.t;
      ksl_axpy_vv(height, &down, &contact);
      const ksl_screw_t twist =
        context_->GetBodyVelocity(tire.load_index, dust_dhva_);
      ksl_vec3_t velocity, tread;
      ksl_cross_vv(&twist.ang, &hub.t, &velocity);
      ksl_axpy_vv(1.0, &twist.lin, &velocity);
      ksl_cross_vv(&twist.ang, &contact, &tread);
      ksl_axpy_vv(1.0, &twist.lin, &tread);
      /* along the ground */
      ksl_axpy_vv(-ksl_dot_vv(&tread, &down), &down, &tread);
      wheel.position = to_float(contact);
      wheel.normal = to_float(down);
      ksl_vec3f_scale(&wheel.normal, -1.f);
      wheel.axle = to_float(hub.R.v1);
      wheel.velocity = to_float(velocity);
      wheel.slip = to_float(tread);
      const double half = tire.tire->get_model()->get_half_width();
      wheel.width = half > 0.0 ? float(2.0 * half) : 0.2f;
      wheel.load = float(tire.load);
      /* the tire's own forces: those of the run, or the recorded ones in a
      recording; a recording without them keeps the share of the weight */
      double force[3];
      bool known = false;
      if(row >= 0) {
        known = !tire.recorded[0].empty();
        for(int c = 0; known && c < 3; c++) {
          force[c] = tire.recorded[c][size_t(row)];
        }
      } else if(tire.forces[0]) {
        known = true;
        for(int c = 0; c < 3; c++) {
          force[c] = *tire.forces[c];
        }
      }
      if(known && wheel.contact) {
        /* the w frame of the tire: x the heading, axle x down, y = down x x */
        ksl_vec3_t heading, side;
        ksl_cross_vv(&hub.R.v1, &down, &heading);
        if(ksl_vec3_l2norm(&heading) > 0.01) {
          ksl_vec3_normalize(&heading);
          ksl_cross_vv(&down, &heading, &side);
          ksl_vec3_t tangential = {{0.0, 0.0, 0.0}};
          ksl_axpy_vv(force[1], &heading, &tangential);
          ksl_axpy_vv(force[2], &side, &tangential);
          wheel.load = float(std::max(force[0], 0.0));
          wheel.friction_force = to_float(tangential);
          wheel.forced = true;
        }
      }
      if(wheel.contact) {
        wheel.ground = GroundAt(contact);
        wheel.wet = InLiquid(contact);
      }
      if(row >= 0) {
        if(size_t(row) < tire.recorded_tread_water.size()) {
          wheel.tread_water = float(tire.recorded_tread_water[size_t(row)]);
        }
      } else if(tire.tread_water) {
        wheel.tread_water = float(*tire.tread_water);
      }
    }
    dust_.AddWheel(int(i), t, wheel);
    marks_.AddWheel(int(i), t, wheel);
  }
  for(size_t i = 0; i < dust_shells_.size(); i++) {
    const DustShell& shell = dust_shells_[i];
    dust_.AddShell(int(i), t, shell,
                   ToPose(context_->get_body_origin_pose(
                     bodies_[size_t(shell.body_index)], dust_dhva_)));
  }

  /* the soil of deformable terrains pressed down, in patches of nodes next
  to each other */
  if(!(t > t0) || first >= deltas_.size()) {
    return;
  }
  for(size_t v = 0; v < scm_views_.size(); v++) {
    const ScmView& view = scm_views_[v];
    const auto& scm = *view.scm;
    std::map<int32_t, std::pair<float, float>> pressed;
    for(size_t k = first; k < deltas_.size(); k++) {
      const LevelDelta& d = deltas_[k];
      if(size_t(d.view) == v && d.after > std::max(d.before, 0.f)) {
        pressed[d.index] = {std::max(d.before, 0.f), d.after};
      }
    }
    const double cell = scm.get_spacing() * scm.get_spacing();
    /* a node's level is where its soil springs back to: the body pressed
    it deeper */
    const double spring =
      1.0 / std::max(1.0 - 1.0 / scm.get_unloading_ratio(), 1e-3);
    while(!pressed.empty()) {
      std::vector<int32_t> open = {pressed.begin()->first};
      std::vector<std::pair<int32_t, std::pair<float, float>>> patch = {
        *pressed.begin()};
      pressed.erase(pressed.begin());
      while(!open.empty()) {
        const long n = open.back();
        open.pop_back();
        const long i = n % view.nx, j = n / view.nx;
        for(long dj = -1; dj <= 1; dj++) {
          for(long di = -1; di <= 1; di++) {
            if(!scm.is_node(i + di, j + dj)) {
              continue;
            }
            const auto next =
              pressed.find(int32_t((j + dj) * view.nx + i + di));
            if(next != pressed.end()) {
              open.push_back(next->first);
              patch.push_back(*next);
              pressed.erase(next);
            }
          }
        }
      }
      DustImpact impact;
      const double area = cell * double(patch.size());
      const double radius = std::sqrt(area / M_PI);
      double volume = 0.0, work = 0.0;
      ksl_vec3_t middle = {{0.0, 0.0, 0.0}};
      for(const auto& [index, levels] : patch) {
        const long i = index % view.nx, j = index / view.nx;
        const double sink = spring * (levels.second - levels.first);
        volume += sink * cell;
        if(const auto* soil = scm.NodeSoil(i, j)) {
          work += soil->Pressure(2.0 * radius, spring * levels.second) *
                  sink * cell;
        }
        const ksl_vec3_t node = {
          {scm.NodeX(i), scm.NodeY(j), scm.UndisturbedZ(i, j)}};
        ksl_axpy_vv(1.0 / double(patch.size()), &node, &middle);
      }
      ksl_vec3_t point, up;
      ksl_product_dv(&scm.get_pose(), &middle, &point);
      const ksl_vec3_t axis = {{0.0, 0.0, -1.0}}; /* z down */
      ksl_product_drv(&scm.get_pose().R, &axis, &up);
      impact.position = to_float(point);
      impact.normal = to_float(up);
      impact.radius = float(radius);
      /* the mean over the patch: a node that the body slides onto goes to its
      depth at once, however slowly the body sinks */
      const double sinking = volume / (area * (t - t0));
      /* but no faster than the nearest body moves into the soil: soil that
      slides back under a body at rest (bulldozing) is pressed down again at
      each step, which throws nothing */
      double nearest = 1e30, pressing = 0.0;
      ksl_vec3_t striking = {{0.0, 0.0, 0.0}};
      for(const auto& [body, load_index] : dust_bodies_) {
        const ksl_SE3_t pose =
          context_->get_body_origin_pose(body, dust_dhva_);
        ksl_vec3_t apart = pose.t;
        ksl_axpy_vv(-1.0, &point, &apart);
        const double distance = ksl_vec3_l2norm(&apart);
        if(distance < nearest) {
          nearest = distance;
          const ksl_screw_t twist =
            context_->GetBodyVelocity(load_index, dust_dhva_);
          ksl_vec3_t velocity;
          ksl_cross_vv(&twist.ang, &point, &velocity);
          ksl_axpy_vv(1.0, &twist.lin, &velocity);
          pressing = std::max(-ksl_dot_vv(&velocity, &up), 0.0);
          striking = velocity;
        }
      }
      const double share = std::min(pressing / std::max(sinking, 1e-9), 1.0);
      impact.speed = float(share * sinking);
      impact.volume = float(share * volume);
      impact.work = float(share * work);
      impact.velocity = to_float(striking);
      impact.ground = GroundAt(point);
      /* soil pressed down under the water raises none; moist soil the
      less, the moister (Dust::Binding, Dust::ThresholdFriction) */
      if(InLiquid(point)) {
        continue;
      }
      dust_.AddImpact(t0, t, impact);
    }
  }
}

static shift::gui::OverlayText
ToOverlayText(const shift::core::overlay::Readout::Text& text) {
  shift::gui::OverlayText overlay;
  overlay.label = text.label;
  overlay.number = text.number;
  overlay.units = text.units;
  return overlay;
}

/* the readout as the viewport draws it */
static shift::gui::SceneReadout
ToSceneReadout(const shift::core::overlay::Readout& readout) {
  shift::gui::SceneReadout scene;
  for(int k = 0; k < 2; k++) {
    scene.position[k] = float(readout.get_position()[k]);
  }
  const std::string& anchor = readout.get_anchor();
  scene.anchor[0] = anchor.find("left") != std::string::npos    ? -1
                    : anchor.find("right") != std::string::npos ? 1
                                                                : 0;
  scene.anchor[1] = anchor.find("top") != std::string::npos      ? -1
                    : anchor.find("bottom") != std::string::npos ? 1
                                                                 : 0;
  scene.size = float(readout.get_size());
  scene.units_size = float(readout.get_units_size());
  scene.label_size = float(readout.get_label_size());
  scene.font = readout.get_font();
  scene.weight = readout.get_weight() == "regular" ? 400
                 : readout.get_weight() == "bold"  ? 700
                                                   : 600;
  for(int k = 0; k < 4; k++) {
    scene.color[k] = float(readout.get_color()[k]);
    scene.label_color[k] = float(readout.get_label_color()[k]);
    scene.background[k] = float(readout.get_background()[k]);
    scene.shadow[k] = float(readout.get_shadow()[k]);
  }
  return scene;
}

void shift::gui::Simulation::AddReadouts() {
  for(const auto& element : context_->get_overlay()) {
    const auto* readout =
      dynamic_cast<const shift::core::overlay::Readout*>(element.get());
    if(!readout || readout->get_sources().empty()) {
      continue;
    }
    readouts_.push_back(readout);
    readout_first_.push_back(overlay_value_count_);
    overlay_value_count_ += readout->get_sources().size();
    scene_.readouts.push_back(ToSceneReadout(*readout));
  }
  shown_overlay_.assign(readouts_.size(), shift::gui::OverlayText());
}

void shift::gui::Simulation::ShowOverlay(double t) {
  const size_t n = overlay_value_count_;
  if(readouts_.empty() || times_.empty() ||
     overlay_values_.size() < times_.size() * n) {
    return;
  }
  for(size_t r = 0; r < readouts_.size(); r++) {
    const shift::core::overlay::Readout& readout = *readouts_[r];
    /* the knot points about the time of the value shown */
    const double s =
      std::clamp(readout.SampleTime(t), times_.front(), times_.back());
    const size_t i1 = std::min<size_t>(
      std::lower_bound(times_.begin(), times_.end(), s) - times_.begin(),
      times_.size() - 1);
    const size_t i0 = i1 > 0 ? i1 - 1 : 0;
    const double span = times_[i1] - times_[i0];
    const double p = span > 0.0 ? (s - times_[i0]) / span : 1.0;
    const size_t k = readout_first_[r];
    const double a = overlay_values_[i0 * n + k];
    const double b = overlay_values_[i1 * n + k];
    const double value = readout.holds() ? (p >= 1.0 ? b : a)
                                         : a + p * (b - a);
    shown_overlay_[r] = ToOverlayText(readout.Format(value));
  }
}

void shift::gui::Simulation::ShowContextState() {
  for(size_t k = 0; k < light_sources_.size(); k++) {
    shown_lights_[k] = float(light_sources_[k]->get_intensity());
  }
  for(const auto& engine : flame_engines_) {
    shown_lights_[size_t(engine.light)] = 0.f;
  }
  /* the readouts of the outputs as the context last computed them */
  double time = 0.0, delta_t = 0.0;
  context_->get_current_time(time, delta_t);
  for(size_t r = 0; r < readouts_.size(); r++) {
    const auto& source = readouts_[r]->get_sources().front();
    shown_overlay_[r] =
      ToOverlayText(readouts_[r]->Format(source.time ? time : *source.value));
  }
  context_->ComputeMobility();
  UpdatePoses(context_->get_dhva());
  ShowElastic(context_->get_q().data());
  if(!tire_views_.empty()) {
    std::vector<double> y(context_->get_q());
    const double* dq = context_->get_dq();
    y.insert(y.end(), dq, dq + context_->get_dq_count());
    ShowTires(y.data(), -1, -1, 0.0);
  }
  /* the state edited is not one recorded: no peak but its own */
  for(auto& view : flex_views_) {
    if(view.peak_count != 0) {
      view.peak_count = 0;
      view.changed = view.changed || stress_peak_;
    }
  }
  /* the particles the DEM holds: the worker is not running */
  shift::core::dem::State state;
  for(const auto& view : dem_views_) {
    view.dem->GetParticles(state);
    ShowDemParticles(view, state);
  }
  shown_i0_ = 1;
  shown_i1_ = 0;
}

void shift::gui::Simulation::UpdatePoses(
  const shift::core::topology::DHVA& dhva) {
  poses_.time = shown_time_;
  poses_.lights = shown_lights_;
  poses_.overlay = shown_overlay_;
  // the particles' poses after the bodies' stay as they are
  poses_.bodies.resize(bodies_.size() + size_t(scene_.dem_particle_count) +
                       size_t(scene_.debris_count));
  for(size_t i = 0; i < bodies_.size(); i++) {
    if(bodies_[i] == context_->get_fixed_body()) {
      ksl_SE3f_setIdentity(&poses_.bodies[i]);
    } else {
      poses_.bodies[i] =
        ToPose(context_->get_body_origin_pose(bodies_[i], dhva));
    }
  }
  ShowDebris();
  poses_changed_ = true;
}

// ------------------------------------------------------ flexible bodies

void shift::gui::Simulation::AddFlexViews() {
  flex_views_.clear();
  preview_view_ = -1;
  for(size_t i = 0; i < bodies_.size(); i++) {
    auto flex = dynamic_cast<const shift::core::body::Flex*>(bodies_[i]);
    if(!flex || !flex->builds_model() || flex->get_mesh_boundary().empty()) {
      continue;
    }
    FlexView view;
    view.flex = flex;
    view.body = static_cast<int>(i);
    view.mesh = static_cast<int>(scene_.meshes.size());
    view.eta.assign(flex->get_elastic_count(), 0.0);
    SceneMesh mesh;
    mesh.deformable = true;
    for(auto& geometry : bodies_[i]->get_geometry()) {
      auto cad = dynamic_cast<shift::core::geometry::Cad*>(geometry.get());
      if(cad && cad->get_name() == flex->get_fe_geometry() &&
         cad->get_color().size() == 3) {
        const auto& c = cad->get_color();
        mesh.albedo = ksl_vec3f(float(c[0]), float(c[1]), float(c[2]));
      }
      /* a mesh's: the diffuse color of its first part's material */
      auto triangles =
        dynamic_cast<shift::core::geometry::Mesh*>(geometry.get());
      if(triangles && triangles->get_name() == flex->get_fe_geometry() &&
         !triangles->get_mesh_data().empty()) {
        const int m = triangles->get_mesh_data()[0].material_index;
        const auto& materials = triangles->get_material_data();
        if(m >= 0 && size_t(m) < materials.size()) {
          const float* kd = materials[size_t(m)].Kd;
          mesh.albedo = ksl_vec3f(kd[0], kd[1], kd[2]);
        }
      }
    }
    /* a vertex for each node on each face, so that edges between faces
    stay sharp; each 6-node triangle as four */
    std::map<std::pair<int, int>, uint32_t> vertex_of;
    const auto& boundary = flex->get_mesh_boundary();
    const auto& faces = flex->get_mesh_boundary_face();
    auto vertex = [&](int point, int face) {
      auto [it, inserted] = vertex_of.try_emplace(
        std::make_pair(point, face), uint32_t(view.vertex_point.size()));
      if(inserted) {
        view.vertex_point.push_back(point);
      }
      return it->second;
    };
    static const int kSubTriangles[4][3] = {
      {0, 3, 5}, {3, 1, 4}, {5, 4, 2}, {3, 4, 5}};
    for(size_t k = 0; k < boundary.size(); k++) {
      for(const auto& t : kSubTriangles) {
        for(int c : t) {
          mesh.indices.push_back(vertex(boundary[k][c], faces[k]));
        }
      }
    }
    /* the sides of the elements, corner to midside node to corner: each
    once, by its nodes, though the faces either side have vertices of their
    own */
    static const int kSides[6][2] = {{0, 3}, {3, 1}, {1, 4},
                                     {4, 2}, {2, 5}, {5, 0}};
    /* a vertex at each node the attachments tie to their frames, on the
    surface (one of the faces' vertices at it) */
    std::map<int, uint32_t> vertex_at_point;
    for(const auto& [key, v] : vertex_of) {
      vertex_at_point.emplace(key.first, v);
    }
    /* each attachment's color on its nodes' vertices and on a vertex of
    its own at its frame (the point after the mesh nodes, which moves with
    the shapes as the nodes do), and its spider from that vertex to them */
    std::map<uint32_t, float> vertex_color;
    std::set<uint32_t> constrained;
    const auto& attachment_nodes = flex->get_attachment_nodes();
    for(size_t k = 0; k < attachment_nodes.size(); k++) {
      const float color = float(1 + AttachmentColorIndex(k));
      const int frame_point = int(flex->get_mesh_node_count() + k);
      const uint32_t centre = vertex(frame_point, -1);
      vertex_color[centre] = color;
      mesh.constrained_vertices.push_back(centre);
      for(int node : attachment_nodes[k]) {
        auto it = vertex_at_point.find(node);
        if(it == vertex_at_point.end()) {
          continue; // inside the material
        }
        if(constrained.insert(it->second).second) {
          mesh.constrained_vertices.push_back(it->second);
          vertex_color[it->second] = color;
        }
        mesh.spider_indices.push_back(centre);
        mesh.spider_indices.push_back(it->second);
      }
    }
    std::set<std::pair<int, int>> sides;
    for(size_t k = 0; k < boundary.size(); k++) {
      for(const auto& side : kSides) {
        const int a = boundary[k][side[0]], b = boundary[k][side[1]];
        if(sides.insert(std::minmax(a, b)).second) {
          mesh.edge_indices.push_back(vertex(a, faces[k]));
          mesh.edge_indices.push_back(vertex(b, faces[k]));
        }
      }
    }
    /* the rigid part of each shape: t = mean of u, theta = S^-1 sum
    d x u, S = sum (|d|^2 I - d d^T), d the node from the centroid */
    const auto& positions = flex->get_positions();
    const auto& shapes = flex->get_shapes();
    const size_t nodes = flex->get_mesh_node_count();
    const size_t n = flex->get_elastic_count();
    for(size_t p = 0; p < nodes; p++) {
      ksl_axpy_vv(1.0, &positions[p], &view.centroid);
    }
    ksl_vec3_scale(&view.centroid, 1.0 / double(std::max<size_t>(nodes, 1)));
    ksl_mat3x3_t S = {};
    for(size_t p = 0; p < nodes; p++) {
      ksl_vec3_t d;
      ksl_subtract_vv(&positions[p], &view.centroid, &d);
      const double dd = ksl_dot_vv(&d, &d);
      for(int c = 0; c < 3; c++) {
        for(int r = 0; r < 3; r++) {
          S.at[c][r] += (r == c ? dd : 0.0) - d.at[r] * d.at[c];
        }
      }
    }
    ksl_mat3x3_t S_inverse;
    const bool fit = nodes >= 3 && ksl_mat3x3_inverted(&S, &S_inverse) == 0;
    view.rigid_translation.assign(n, ksl_vec3(0.0, 0.0, 0.0));
    view.rigid_rotation.assign(n, ksl_vec3(0.0, 0.0, 0.0));
    for(size_t j = 0; fit && j < n; j++) {
      ksl_vec3_t moment = ksl_vec3(0.0, 0.0, 0.0);
      for(size_t p = 0; p < nodes; p++) {
        const ksl_vec3_t& u = shapes[p * n + j].lin;
        ksl_vec3_t d, dxu;
        ksl_subtract_vv(&positions[p], &view.centroid, &d);
        ksl_cross_vv(&d, &u, &dxu);
        ksl_axpy_vv(1.0, &dxu, &moment);
        ksl_axpy_vv(1.0, &u, &view.rigid_translation[j]);
      }
      ksl_vec3_scale(&view.rigid_translation[j], 1.0 / double(nodes));
      ksl_product_drv(&S_inverse, &moment, &view.rigid_rotation[j]);
    }
    /* the undeformed surface, and the basis: the shapes of the elastic
    coordinates, then the fixed-interface modes computed */
    const size_t computed = flex->get_frequencies().size();
    const auto& computed_shapes = flex->get_computed_shapes();
    mesh.flex_columns = static_cast<uint32_t>(n + computed);
    mesh.flex_centroid = ksl_vec3f(float(view.centroid.x),
                                   float(view.centroid.y),
                                   float(view.centroid.z));
    mesh.vertices.resize(view.vertex_point.size());
    mesh.flex_basis.reserve(3 * mesh.flex_columns * mesh.vertices.size());
    for(size_t v = 0; v < mesh.vertices.size(); v++) {
      const size_t p = size_t(view.vertex_point[v]);
      Vertex& vertex = mesh.vertices[v];
      for(int c = 0; c < 3; c++) {
        vertex.position[c] = float(positions[p].at[c]);
      }
      vertex.uv[0] = 0.f;
      auto color = vertex_color.find(uint32_t(v));
      vertex.uv[1] = color != vertex_color.end() ? color->second : 0.f;
      for(size_t j = 0; j < n; j++) {
        for(int c = 0; c < 3; c++) {
          mesh.flex_basis.push_back(float(shapes[p * n + j].lin.at[c]));
        }
      }
      /* an attachment's frame (a point after the mesh nodes) is held in
      the fixed-interface modes */
      const bool node = p < flex->get_mesh_node_count();
      for(size_t k = 0; k < computed; k++) {
        for(int c = 0; c < 3; c++) {
          mesh.flex_basis.push_back(
            node ? float(computed_shapes[3 * (p * computed + k) + c]) : 0.f);
        }
      }
    }
    /* the stress of each vertex in each shape, from its node's */
    const auto& surface_nodes = flex->get_surface_nodes();
    const auto& surface_stresses = flex->get_surface_stresses();
    const size_t columns = mesh.flex_columns;
    if(!surface_nodes.empty() &&
       surface_stresses.size() == 6 * columns * surface_nodes.size()) {
      mesh.flex_stress_basis.reserve(6 * columns * mesh.vertices.size());
      for(size_t v = 0; v < mesh.vertices.size(); v++) {
        const int p = view.vertex_point[v];
        if(p >= int(flex->get_mesh_node_count())) {
          /* an attachment's frame: no stress, never drawn on a surface */
          mesh.flex_stress_basis.insert(mesh.flex_stress_basis.end(),
                                        6 * columns, 0.f);
          continue;
        }
        auto it =
          std::lower_bound(surface_nodes.begin(), surface_nodes.end(), p);
        if(it == surface_nodes.end() || *it != p) {
          mesh.flex_stress_basis.clear();
          break;
        }
        const double* s = surface_stresses.data() +
                          6 * columns * size_t(it - surface_nodes.begin());
        for(size_t k = 0; k < 6 * columns; k++) {
          mesh.flex_stress_basis.push_back(float(s[k]));
        }
      }
    }
    ComputeMeshNormals(mesh);
    EmptyBox(mesh.bounds_min, mesh.bounds_max);
    for(const Vertex& v : mesh.vertices) {
      for(int c = 0; c < 3; c++) {
        mesh.bounds_min.at[c] = std::min(mesh.bounds_min.at[c], v.position[c]);
        mesh.bounds_max.at[c] = std::max(mesh.bounds_max.at[c], v.position[c]);
      }
    }
    scene_.meshes.push_back(std::move(mesh));
    scene_.instances.push_back({view.mesh, view.body});
    flex_views_.push_back(std::move(view));
  }
}

/* x turned by the smallest rotation that takes the unit vector from to the
unit vector to: c x + v x x + v (v . x) / (1 + c), v = from x to, c = from
. to; half a turn (c = -1) about an axis across from */
static ksl_vec3_t TurnSmallest(const ksl_vec3_t& from, const ksl_vec3_t& to,
                               const ksl_vec3_t& x) {
  const double c = ksl_dot_vv(&from, &to);
  ksl_vec3_t v;
  ksl_cross_vv(&from, &to, &v);
  if(1.0 + c < 1e-12) {
    /* about an axis across from: x reflected through it, then along from */
    ksl_vec3_t across = std::fabs(from.x) < 0.9 ? ksl_vec3(1.0, 0.0, 0.0)
                                                : ksl_vec3(0.0, 1.0, 0.0);
    ksl_axpy_vv(-ksl_dot_vv(&across, &from), &from, &across);
    ksl_vec3_scale(&across, 1.0 / ksl_vec3_l2norm(&across));
    ksl_vec3_t out;
    ksl_product_av(2.0 * ksl_dot_vv(&across, &x), &across, &out);
    ksl_axpy_vv(-1.0, &x, &out);
    return out;
  }
  ksl_vec3_t out, temp;
  ksl_product_av(c, &x, &out);
  ksl_cross_vv(&v, &x, &temp);
  ksl_axpy_vv(1.0, &temp, &out);
  ksl_axpy_vv(ksl_dot_vv(&v, &x) / (1.0 + c), &v, &out);
  return out;
}

/* the tube of a cable: its rings' centres and section axes, carried from
the first ring along the cable by the smallest rotations between the
tangents of neighbouring rings; the first ring's axes turned by the smallest
rotation from its undeformed tangent */
static void CableRings(const shift::core::body::Ancf& cable,
                       const std::vector<unsigned int>& ring_element,
                       const std::vector<double>& ring_xi, const double* eta,
                       const ksl_vec3_t& root_tangent,
                       const ksl_vec3_t& root_n1, const ksl_vec3_t& root_n2,
                       std::vector<ksl_vec3_t>& centre,
                       std::vector<ksl_vec3_t>& n1,
                       std::vector<ksl_vec3_t>& n2) {
  const size_t rings = ring_element.size();
  centre.resize(rings);
  n1.resize(rings);
  n2.resize(rings);
  ksl_vec3_t previous = root_tangent;
  ksl_vec3_t a1 = root_n1, a2 = root_n2;
  for(size_t i = 0; i < rings; i++) {
    ksl_vec3_t slope;
    cable.CablePoint(ring_element[i], ring_xi[i], eta, &centre[i], &slope);
    /* the beam's rings are its sections, turned with them */
    if(cable.is_beam() || cable.is_shear_beam()) {
      ksl_mat3x3_t A;
      cable.BeamSectionAxes(ring_element[i], ring_xi[i], eta, &A);
      n1[i] = ksl_vec3(A.at[1][0], A.at[1][1], A.at[1][2]);
      n2[i] = ksl_vec3(A.at[2][0], A.at[2][1], A.at[2][2]);
      continue;
    }
    ksl_vec3_t tangent;
    ksl_product_av(1.0 / ksl_vec3_l2norm(&slope), &slope, &tangent);
    a1 = TurnSmallest(previous, tangent, a1);
    a2 = TurnSmallest(previous, tangent, a2);
    n1[i] = a1;
    n2[i] = a2;
    previous = tangent;
  }
}

/* a vertex of a ring of the tube about its centre: on the circle of the
cable's radius, or, for a beam's rectangular section, on the rectangle,
the point (c, s) of the circle taken out to the unit square */
static ksl_vec3_t RingOffset(const shift::core::body::Ancf& cable, double c,
                             double s, const ksl_vec3_t& n1,
                             const ksl_vec3_t& n2) {
  double u = c, v = s;
  double a = cable.get_draw_radius(), b = a;
  if(cable.get_draw_half_width() > 0.0) {
    const double largest = std::fmax(std::fabs(c), std::fabs(s));
    if(largest > 0.0) {
      u = c / largest;
      v = s / largest;
    }
    a = cable.get_draw_half_width();
    b = cable.get_draw_half_height();
  }
  ksl_vec3_t out;
  ksl_product_av(a * u, &n1, &out);
  ksl_axpy_vv(b * v, &n2, &out);
  return out;
}

void shift::gui::Simulation::AddFlexVisuals(
  const std::vector<std::pair<int, int>>& visuals) {
  for(const auto& [body, m] : visuals) {
    FlexView* view = nullptr;
    for(auto& v : flex_views_) {
      if(v.body == body) {
        view = &v;
      }
    }
    SceneMesh& mesh = scene_.meshes[size_t(m)];
    if(!view || mesh.vertices.empty()) {
      continue; // drawn rigid
    }
    ReportLoad("Flexible body '" + view->flex->get_name() +
               "': fitting its drawn meshes to its deformation");
    /* the shapes at each vertex: those of the closest point of the mesh's
    surface, as at a sample of its CAD */
    SceneCad points;
    points.sample_points.reserve(4 * mesh.vertices.size());
    for(const Vertex& vertex : mesh.vertices) {
      points.sample_points.insert(points.sample_points.end(),
                                  {vertex.position[0], vertex.position[1],
                                   vertex.position[2], 0.f});
    }
    std::vector<float> distances;
    FlexSampleBasis(*view->flex, {}, points, &distances);
    const SceneMesh& surface = scene_.meshes[size_t(view->mesh)];
    mesh.deformable = true;
    mesh.flex_columns = surface.flex_columns;
    mesh.flex_centroid = surface.flex_centroid;
    mesh.flex_basis = std::move(points.sample_basis);
    /* the levels of detail would be drawn undeformed */
    mesh.lods.clear();
    view->visual_meshes.push_back(m);
    /* the triangles on the body's surface (each vertex within half the
    spacing of its nodes, at least 2 cm) give way to its stress; the others
    (what hangs from it: brackets, linkages, lamps) are drawn always */
    const float near =
      std::max(0.02f, float(0.5 * FlexNodeSpacing(*view->flex)));
    std::vector<uint32_t> on, off;
    for(size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
      const bool covered = distances[mesh.indices[t]] <= near &&
                           distances[mesh.indices[t + 1]] <= near &&
                           distances[mesh.indices[t + 2]] <= near;
      auto& to = covered ? on : off;
      to.insert(to.end(), mesh.indices.begin() + long(t),
                mesh.indices.begin() + long(t) + 3);
    }
    if(on.empty()) {
      continue;
    }
    if(!off.empty()) {
      SceneMesh kept = mesh;
      kept.indices = std::move(off);
      const int k = static_cast<int>(scene_.meshes.size());
      scene_.meshes.push_back(std::move(kept));
      scene_.instances.push_back({k, body});
      view->visual_meshes.push_back(k);
    }
    SceneMesh& covered = scene_.meshes[size_t(m)];
    covered.indices = std::move(on);
    covered.flex_visual_body = body;
  }
}

void shift::gui::Simulation::AddCableViews() {
  /* rings per element and vertices around a ring */
  const unsigned int per_element = 8;
  const unsigned int sides = 16;
  for(size_t i = 0; i < bodies_.size(); i++) {
    auto cable = dynamic_cast<const shift::core::body::Ancf*>(bodies_[i]);
    if(cable && cable->is_shell()) {
      AddShellView(static_cast<int>(i), cable);
      continue;
    }
    if(!cable || cable->get_element_count() == 0) {
      continue;
    }
    FlexView view;
    view.flex = cable;
    view.cable = cable;
    view.body = static_cast<int>(i);
    view.mesh = static_cast<int>(scene_.meshes.size());
    view.eta.assign(cable->get_elastic_count(), 0.0);
    const unsigned int elements = cable->get_element_count();
    for(unsigned int k = 0; k < elements; k++) {
      for(unsigned int r = 0; r < per_element; r++) {
        view.ring_element.push_back(k);
        view.ring_xi.push_back(double(r) / per_element);
      }
    }
    view.ring_element.push_back(elements - 1);
    view.ring_xi.push_back(1.0);
    const size_t rings = view.ring_element.size();

    /* the undeformed rings, their axes carried along from an axis across
    the first tangent */
    const std::vector<double> zero(cable->get_elastic_count(), 0.0);
    ksl_vec3_t r0, slope;
    cable->CablePoint(0, 0.0, zero.data(), &r0, &slope);
    ksl_product_av(1.0 / ksl_vec3_l2norm(&slope), &slope, &view.root_tangent);
    const ksl_vec3_t& t = view.root_tangent;
    ksl_vec3_t across = std::fabs(t.z) < 0.9 ? ksl_vec3(0.0, 0.0, 1.0)
                                             : ksl_vec3(1.0, 0.0, 0.0);
    ksl_axpy_vv(-ksl_dot_vv(&across, &t), &t, &across);
    ksl_product_av(1.0 / ksl_vec3_l2norm(&across), &across, &view.root_n1);
    ksl_cross_vv(&t, &view.root_n1, &view.root_n2);
    std::vector<ksl_vec3_t> centre, n1, n2;
    CableRings(*cable, view.ring_element, view.ring_xi, zero.data(),
               view.root_tangent, view.root_n1, view.root_n2, centre, n1, n2);

    SceneMesh mesh;
    mesh.deformable = true;
    mesh.flex_direct = true;
    if(cable->get_color().size() == 3) {
      const auto& c = cable->get_color();
      mesh.albedo = ksl_vec3f(float(c[0]), float(c[1]), float(c[2]));
    }
    auto add = [&](unsigned int ring, double c, double s) {
      view.vertex_ring.push_back(ring);
      view.vertex_cos.push_back(c);
      view.vertex_sin.push_back(s);
      return uint32_t(view.vertex_ring.size() - 1);
    };
    /* the tube: sides + 1 vertices a ring, the last on the first, so that
    the surface's edges close */
    for(unsigned int r = 0; r < rings; r++) {
      for(unsigned int k = 0; k <= sides; k++) {
        const double phi = 2.0 * M_PI * double(k % sides) / sides;
        add(r, std::cos(phi), std::sin(phi));
      }
    }
    const uint32_t row = sides + 1;
    for(unsigned int r = 0; r + 1 < rings; r++) {
      for(unsigned int k = 0; k < sides; k++) {
        const uint32_t a = r * row + k, b = a + 1, c = a + row, d = c + 1;
        mesh.indices.insert(mesh.indices.end(), {a, b, c, b, d, c});
      }
    }
    /* the end caps, of vertices of their own so that the rims stay sharp */
    for(int end = 0; end < 2; end++) {
      const unsigned int r = end == 0 ? 0u : (unsigned int)(rings - 1);
      const uint32_t centre_vertex = add(r, 0.0, 0.0);
      const uint32_t first = uint32_t(view.vertex_ring.size());
      for(unsigned int k = 0; k < sides; k++) {
        const double phi = 2.0 * M_PI * double(k) / sides;
        add(r, std::cos(phi), std::sin(phi));
      }
      for(unsigned int k = 0; k < sides; k++) {
        const uint32_t p = first + k, q = first + (k + 1) % sides;
        if(end == 0) {
          mesh.indices.insert(mesh.indices.end(), {centre_vertex, q, p});
        } else {
          mesh.indices.insert(mesh.indices.end(), {centre_vertex, p, q});
        }
      }
    }
    /* the elements' ends: their rings as edges, and the rings of the nodes
    that carry frames as the attachments' points, in their colors */
    std::map<unsigned int, float> node_color;
    node_color[cable->get_root_node()] = float(1 + AttachmentColorIndex(0));
    for(unsigned int k = 0; k < cable->get_node_count(); k++) {
      node_color.emplace(cable->get_node_cable_node(k),
                         float(1 + AttachmentColorIndex(k + 1)));
    }
    std::map<uint32_t, float> vertex_color;
    for(unsigned int node = 0; node <= elements; node++) {
      const uint32_t base = node * per_element * row;
      for(unsigned int k = 0; k < sides; k++) {
        mesh.edge_indices.push_back(base + k);
        mesh.edge_indices.push_back(base + k + 1);
      }
      auto color = node_color.find(node);
      if(color != node_color.end()) {
        for(unsigned int k = 0; k < sides; k++) {
          mesh.constrained_vertices.push_back(base + k);
          vertex_color[base + k] = color->second;
        }
      }
    }
    mesh.vertices.resize(view.vertex_ring.size());
    view.rest.resize(mesh.vertices.size());
    for(size_t v = 0; v < mesh.vertices.size(); v++) {
      const unsigned int r = view.vertex_ring[v];
      ksl_vec3_t x = centre[r];
      const ksl_vec3_t offset =
        RingOffset(*cable, view.vertex_cos[v], view.vertex_sin[v], n1[r], n2[r]);
      ksl_axpy_vv(1.0, &offset, &x);
      view.rest[v] = x;
      Vertex& vertex = mesh.vertices[v];
      for(int c = 0; c < 3; c++) {
        vertex.position[c] = float(x.at[c]);
      }
      vertex.uv[0] = 0.f;
      auto color = vertex_color.find(uint32_t(v));
      vertex.uv[1] = color != vertex_color.end() ? color->second : 0.f;
    }
    mesh.flex_columns = uint32_t(3 * mesh.vertices.size());
    ComputeMeshNormals(mesh);
    EmptyBox(mesh.bounds_min, mesh.bounds_max);
    for(const Vertex& v : mesh.vertices) {
      for(int c = 0; c < 3; c++) {
        mesh.bounds_min.at[c] = std::min(mesh.bounds_min.at[c], v.position[c]);
        mesh.bounds_max.at[c] = std::max(mesh.bounds_max.at[c], v.position[c]);
      }
    }
    scene_.meshes.push_back(std::move(mesh));
    scene_.instances.push_back({view.mesh, view.body});
    flex_views_.push_back(std::move(view));
  }
}

/* the weights of the points before, at, after and two after the start of
a span, at s (0 to 1) along it, of the uniform Catmull-Rom spline: C1,
through the points */
static void CatmullRom(double s, double w[4]) {
  const double s2 = s * s, s3 = s2 * s;
  w[0] = 0.5 * (-s3 + 2.0 * s2 - s);
  w[1] = 0.5 * (3.0 * s3 - 5.0 * s2 + 2.0);
  w[2] = 0.5 * (-3.0 * s3 + 4.0 * s2 + s);
  w[3] = 0.5 * (s3 - s2);
}

std::vector<ksl_vec3_t>
shift::gui::Simulation::ShellVertices(const FlexView& view,
                                      const double* eta) const {
  const shift::core::body::Ancf& shell = *view.cable;
  const size_t count = view.vertex_element.size();
  std::vector<ksl_vec3_t> x(count);
  if(!shell.is_layered_shell() || shell.is_bicubic_shell() || shell_facets_) {
    for(size_t v = 0; v < count; v++) {
      const unsigned int k = view.vertex_element[v];
      ksl_vec3_t normal;
      shell.ShellPoint(k, view.vertex_xi[v], view.vertex_zeta[v], eta, &x[v],
                       &normal);
      ksl_axpy_vv(0.5 * view.vertex_side[v] * shell.ShellThickness(k),
                  &normal, &x[v]);
    }
    return x;
  }
  /* the nodes' r and r_z in the origin's coordinates, on a grid with a
  border of one past an open edge, where they are extended linearly (2 P_0
  - P_1); around a closed surface the grid wraps */
  const int nx = int(shell.get_shell_count_x());
  const int ny = int(shell.get_shell_count_y());
  const bool closed = shell.is_shell_closed();
  const int ring = closed ? ny : ny + 1;
  const int width = ring + 2;
  std::vector<ksl_vec3_t> r(size_t((nx + 3) * width)), d(r.size());
  auto at = [&](int i, int j) {
    if(closed) {
      j = ((j % ring) + ring) % ring;
    }
    return size_t((i + 1) * width + (j + 1));
  };
  for(int i = 0; i <= nx; i++) {
    for(int j = 0; j < ring; j++) {
      /* node (i, j) as a corner of the element holding it */
      const int ei = std::min(i, nx - 1), ej = closed ? j % ny : std::min(j, ny - 1);
      shell.ShellPoint((unsigned int)(ei * ny + ej), double(i - ei),
                       double(j - ej), eta, &r[at(i, j)], &d[at(i, j)]);
    }
  }
  /* past an open edge, the parabola through the last three nodes (3 P_0 -
  3 P_1 + P_2), or the line through the last two of a single element */
  auto extend = [&](size_t outer, size_t edge, size_t inner, size_t next,
                    bool parabola) {
    for(std::vector<ksl_vec3_t>* field : {&r, &d}) {
      ksl_vec3_t& p = (*field)[outer];
      p = (*field)[edge];
      ksl_vec3_scale(&p, parabola ? 3.0 : 2.0);
      ksl_axpy_vv(parabola ? -3.0 : -1.0, &(*field)[inner], &p);
      if(parabola) {
        ksl_axpy_vv(1.0, &(*field)[next], &p);
      }
    }
  };
  if(!closed) {
    for(int i = 0; i <= nx; i++) {
      const bool parabola = ny > 1;
      extend(at(i, -1), at(i, 0), at(i, 1), at(i, parabola ? 2 : 1),
             parabola);
      extend(at(i, ring), at(i, ring - 1), at(i, ring - 2),
             at(i, parabola ? ring - 3 : ring - 2), parabola);
    }
  }
  for(int j = closed ? 0 : -1; j <= (closed ? ring - 1 : ring); j++) {
    const bool parabola = nx > 1;
    extend(at(-1, j), at(0, j), at(1, j), at(parabola ? 2 : 1, j), parabola);
    extend(at(nx + 1, j), at(nx, j), at(nx - 1, j),
           at(parabola ? nx - 2 : nx - 1, j), parabola);
  }
  for(size_t v = 0; v < count; v++) {
    const unsigned int k = view.vertex_element[v];
    const int i = int(k) / ny, j = int(k) % ny;
    double wx[4], wy[4];
    CatmullRom(view.vertex_xi[v], wx);
    CatmullRom(view.vertex_zeta[v], wy);
    ksl_vec3_t position = ksl_vec3(0.0, 0.0, 0.0), director = position;
    for(int a = 0; a < 4; a++) {
      for(int b = 0; b < 4; b++) {
        const size_t n = at(i - 1 + a, j - 1 + b);
        ksl_axpy_vv(wx[a] * wy[b], &r[n], &position);
        ksl_axpy_vv(wx[a] * wy[b], &d[n], &director);
      }
    }
    ksl_axpy_vv(0.5 * view.vertex_side[v] * shell.ShellThickness(k),
                &director, &position);
    x[v] = position;
  }
  return x;
}

void shift::gui::Simulation::set_shell_facets(bool facets) {
  if(facets != shell_facets_) {
    shell_facets_ = facets;
    for(auto& view : flex_views_) {
      view.changed = true;
    }
  }
}

void shift::gui::Simulation::AddShellView(
  int body, const shift::core::body::Ancf* shell) {
  /* the subdivisions of an element along x and y */
  const unsigned int per_element = 4;
  FlexView view;
  view.flex = shell;
  view.cable = shell;
  view.body = body;
  view.mesh = static_cast<int>(scene_.meshes.size());
  view.eta.assign(shell->get_elastic_count(), 0.0);
  const unsigned int nx = shell->get_shell_count_x();
  const unsigned int ny = shell->get_shell_count_y();
  const bool closed = shell->is_shell_closed();
  const unsigned int columns = nx * per_element + 1;
  const unsigned int rows = closed ? ny * per_element : ny * per_element + 1;
  SceneMesh mesh;
  mesh.deformable = true;
  mesh.flex_direct = true;
  if(shell->get_color().size() == 3) {
    const auto& c = shell->get_color();
    mesh.albedo = ksl_vec3f(float(c[0]), float(c[1]), float(c[2]));
  }
  /* a vertex at grid point (u, w) of a face: in the element of the lowest
  index that holds it */
  auto add = [&](unsigned int u, unsigned int w, int side) {
    const unsigned int i = std::min(u / per_element, nx - 1);
    const unsigned int j = closed ? (w / per_element) % ny
                                  : std::min(w / per_element, ny - 1);
    view.vertex_element.push_back(i * ny + j);
    view.vertex_xi.push_back(double(u - i * per_element) / per_element);
    view.vertex_zeta.push_back(double(w - j * per_element) / per_element);
    view.vertex_side.push_back(side);
    return uint32_t(view.vertex_element.size() - 1);
  };
  /* the faces, of columns x rows vertices each, the one at -t/2 wound the
  other way */
  for(int side : {1, -1}) {
    const uint32_t base = uint32_t(view.vertex_element.size());
    for(unsigned int u = 0; u < columns; u++) {
      for(unsigned int w = 0; w < rows; w++) {
        add(u, w, side);
      }
    }
    const unsigned int cells_w = closed ? rows : rows - 1;
    for(unsigned int u = 0; u + 1 < columns; u++) {
      for(unsigned int w = 0; w < cells_w; w++) {
        const uint32_t a = base + u * rows + w;
        const uint32_t b = base + u * rows + (w + 1) % rows;
        const uint32_t c = base + (u + 1) * rows + w;
        const uint32_t d = base + (u + 1) * rows + (w + 1) % rows;
        if(side > 0) {
          mesh.indices.insert(mesh.indices.end(), {a, c, b, b, c, d});
        } else {
          mesh.indices.insert(mesh.indices.end(), {a, b, c, b, d, c});
        }
      }
    }
  }
  /* the walls of the open edges, of vertices of their own so that the
  faces' rims stay sharp: along x = 0 and x = a, and on an open surface
  along y = 0 and y = b */
  auto wall = [&](std::vector<std::array<unsigned int, 2>> line, bool flip) {
    const uint32_t base = uint32_t(view.vertex_element.size());
    for(const auto& point : line) {
      add(point[0], point[1], 1);
      add(point[0], point[1], -1);
    }
    for(uint32_t k = 0; k + 1 < line.size(); k++) {
      const uint32_t a = base + 2 * k, b = a + 1, c = a + 2, d = a + 3;
      if(flip) {
        mesh.indices.insert(mesh.indices.end(), {a, c, b, b, c, d});
      } else {
        mesh.indices.insert(mesh.indices.end(), {a, b, c, b, d, c});
      }
    }
  };
  for(unsigned int end = 0; end < 2; end++) {
    std::vector<std::array<unsigned int, 2>> line;
    const unsigned int u = end == 0 ? 0u : columns - 1;
    for(unsigned int w = 0; w < rows + (closed ? 1u : 0u); w++) {
      line.push_back({u, w % rows});
    }
    wall(line, end == 0);
  }
  if(!closed) {
    for(unsigned int end = 0; end < 2; end++) {
      std::vector<std::array<unsigned int, 2>> line;
      const unsigned int w = end == 0 ? 0u : rows - 1;
      for(unsigned int u = 0; u < columns; u++) {
        line.push_back({u, w});
      }
      wall(line, end == 1);
    }
  }
  /* the elements' edges on both faces, and the root's, the clamped edge's
  and the frames' nodes as constrained points in their colors */
  for(unsigned int face = 0; face < 2; face++) {
    const uint32_t base = face * columns * rows;
    for(unsigned int u = 0; u < columns; u++) {
      for(unsigned int w = 0; w < rows; w++) {
        const uint32_t a = base + u * rows + w;
        if(u % per_element == 0 && (closed || w + 1 < rows)) {
          mesh.edge_indices.push_back(a);
          mesh.edge_indices.push_back(base + u * rows + (w + 1) % rows);
        }
        if(w % per_element == 0 && u + 1 < columns) {
          mesh.edge_indices.push_back(a);
          mesh.edge_indices.push_back(a + rows);
        }
      }
    }
  }
  std::map<unsigned int, float> node_color;
  const std::vector<double> zero(shell->get_elastic_count(), 0.0);
  for(unsigned int node = 0; node < shell->get_shell_node_count(); node++) {
    /* a node with no elastic coordinates of its position is held */
    ksl_vec3_t v[4], w[4];
    shell->ShellNodeState(node, zero.data(), v);
    std::vector<double> unit(zero.size(), 0.0);
    bool moves = false;
    for(size_t j = 0; j < unit.size() && !moves; j++) {
      unit[j] = 1.0;
      shell->ShellNodeState(node, unit.data(), w);
      unit[j] = 0.0;
      moves = w[0].x != v[0].x || w[0].y != v[0].y || w[0].z != v[0].z;
    }
    if(!moves) {
      node_color[node] = float(1 + AttachmentColorIndex(0));
    }
  }
  for(unsigned int k = 0; k < shell->get_node_count(); k++) {
    node_color.emplace(shell->get_node_cable_node(k),
                       float(1 + AttachmentColorIndex(k + 1)));
  }
  std::map<uint32_t, float> vertex_color;
  for(unsigned int face = 0; face < 2; face++) {
    for(unsigned int i = 0; i <= nx; i++) {
      for(unsigned int j = 0; j < (closed ? ny : ny + 1); j++) {
        auto color = node_color.find(shell->ShellNode(i, j));
        if(color == node_color.end()) {
          continue;
        }
        const uint32_t vertex =
          face * columns * rows + i * per_element * rows + j * per_element;
        mesh.constrained_vertices.push_back(vertex);
        vertex_color[vertex] = color->second;
      }
    }
  }
  if(shell->is_bicubic_shell()) {
    mesh.flex_direct_stress = true;
    view.element_vertices.resize(size_t(nx) * ny);
    for(size_t v = 0; v < view.vertex_element.size(); v++) {
      view.element_vertices[view.vertex_element[v]].push_back(uint32_t(v));
    }
  }
  mesh.vertices.resize(view.vertex_element.size());
  view.rest = ShellVertices(view, zero.data());
  for(size_t v = 0; v < mesh.vertices.size(); v++) {
    const ksl_vec3_t& x = view.rest[v];
    Vertex& vertex = mesh.vertices[v];
    for(int c = 0; c < 3; c++) {
      vertex.position[c] = float(x.at[c]);
    }
    vertex.uv[0] = 0.f;
    auto color = vertex_color.find(uint32_t(v));
    vertex.uv[1] = color != vertex_color.end() ? color->second : 0.f;
  }
  mesh.flex_columns = uint32_t(3 * mesh.vertices.size());
  ComputeMeshNormals(mesh);
  EmptyBox(mesh.bounds_min, mesh.bounds_max);
  for(const Vertex& v : mesh.vertices) {
    for(int c = 0; c < 3; c++) {
      mesh.bounds_min.at[c] = std::min(mesh.bounds_min.at[c], v.position[c]);
      mesh.bounds_max.at[c] = std::max(mesh.bounds_max.at[c], v.position[c]);
    }
  }
  scene_.meshes.push_back(std::move(mesh));
  scene_.instances.push_back({view.mesh, view.body});
  flex_views_.push_back(std::move(view));
}

void shift::gui::Simulation::CableCoefficients(const FlexView& view,
                                               FlexUpdate& update) const {
  const shift::core::body::Ancf& cable = *view.cable;
  if(cable.is_shell()) {
    update.coefficients.resize(3 * view.rest.size());
    const std::vector<ksl_vec3_t> vertices =
      ShellVertices(view, view.eta.data());
    for(size_t v = 0; v < view.rest.size(); v++) {
      const ksl_vec3_t& x = vertices[v];
      for(int c = 0; c < 3; c++) {
        update.coefficients[3 * v + size_t(c)] =
          float(x.at[c] - view.rest[v].at[c]);
      }
    }
    SetFlexStress(view, update);
    if(update.stress != FlexUpdate::Stress::kNone) {
      update.stress_coefficients = ShellStresses(view, view.eta.data());
    }
    return;
  }
  std::vector<ksl_vec3_t> centre, n1, n2;
  CableRings(cable, view.ring_element, view.ring_xi, view.eta.data(),
             view.root_tangent, view.root_n1, view.root_n2, centre, n1, n2);
  update.coefficients.resize(3 * view.rest.size());
  for(size_t v = 0; v < view.rest.size(); v++) {
    const unsigned int r = view.vertex_ring[v];
    ksl_vec3_t x = centre[r];
    const ksl_vec3_t offset =
      RingOffset(cable, view.vertex_cos[v], view.vertex_sin[v], n1[r], n2[r]);
    ksl_axpy_vv(1.0, &offset, &x);
    for(int c = 0; c < 3; c++) {
      update.coefficients[3 * v + size_t(c)] =
        float(x.at[c] - view.rest[v].at[c]);
    }
  }
}

bool shift::gui::Simulation::is_cable_body(int body) const {
  for(const auto& view : flex_views_) {
    if(view.body == body) {
      return view.cable != nullptr;
    }
  }
  return false;
}

std::vector<int> shift::gui::Simulation::get_flex_bodies() const {
  std::vector<int> bodies;
  for(const auto& view : flex_views_) {
    bodies.push_back(view.body);
  }
  return bodies;
}

void shift::gui::Simulation::ShowElastic(const double* y) {
  for(auto& view : flex_views_) {
    const int q = view.flex->get_elastic_q_index();
    if(q < 0) {
      continue;
    }
    for(size_t j = 0; j < view.eta.size(); j++) {
      if(view.eta[j] != y[q + j]) {
        view.eta[j] = y[q + j];
        view.changed = true;
      }
    }
  }
}

void shift::gui::Simulation::set_flex_stresses(std::vector<bool> bodies,
                                               bool automatic, double low,
                                               double high) {
  stress_bodies_ = std::move(bodies);
  stress_automatic_ = automatic;
  stress_range_[0] = low;
  stress_range_[1] = high;
  for(auto& view : flex_views_) {
    view.changed = true;
    view.peak_sent = 0;
  }
}

void shift::gui::Simulation::set_flex_stress_quantity(
  FlexUpdate::Quantity quantity, double safety_low, double safety_high) {
  stress_quantity_ = quantity;
  safety_range_[0] = safety_low;
  safety_range_[1] = safety_high;
  for(auto& view : flex_views_) {
    view.changed = true;
    view.peak_sent = 0;
  }
}

void shift::gui::Simulation::set_flex_stress_peak(bool peak) {
  stress_peak_ = peak;
  for(auto& view : flex_views_) {
    view.changed = true;
    view.peak_sent = 0;
  }
}

bool shift::gui::Simulation::has_flex_stresses(int body) const {
  for(const auto& view : flex_views_) {
    if(view.body == body) {
      const SceneMesh& mesh = scene_.meshes[size_t(view.mesh)];
      return mesh.flex_direct_stress || !mesh.flex_stress_basis.empty();
    }
  }
  return false;
}

void shift::gui::Simulation::set_deformation_scale(double scale) {
  if(scale != deformation_scale_) {
    deformation_scale_ = scale;
    for(auto& view : flex_views_) {
      view.changed = true;
    }
  }
}

void shift::gui::Simulation::PreviewShape(int body, int kind, int coordinate,
                                          double amplitude) {
  for(size_t v = 0; v < flex_views_.size(); v++) {
    if(flex_views_[v].body == body) {
      if(preview_view_ >= 0) {
        flex_views_[preview_view_].changed = true;
      }
      preview_view_ = static_cast<int>(v);
      preview_kind_ = kind;
      preview_coordinate_ = coordinate;
      preview_amplitude_ = amplitude;
      flex_views_[v].changed = true;
    }
  }
}

void shift::gui::Simulation::ClearShapePreview() {
  if(preview_view_ >= 0) {
    flex_views_[preview_view_].changed = true;
  }
  preview_view_ = -1;
}

void shift::gui::Simulation::SetFlexStress(const FlexView& view,
                                           FlexUpdate& update) const {
  const bool stress = size_t(view.body) < stress_bodies_.size() &&
                      stress_bodies_[size_t(view.body)] &&
                      has_flex_stresses(view.body);
  update.stress = !stress              ? FlexUpdate::Stress::kNone
                  : stress_automatic_ ? FlexUpdate::Stress::kAutomatic
                                      : FlexUpdate::Stress::kRange;
  update.stress_range[0] = float(stress_range_[0]);
  update.stress_range[1] = float(stress_range_[1]);
  update.quantity = stress_quantity_;
  const double yield_strength = view.flex->get_yield_strength();
  update.yield_strength = float(yield_strength);
  if(stress_quantity_ == FlexUpdate::Quantity::kSafetyFactor) {
    /* none without a yield strength; always over its own range */
    if(!(yield_strength > 0.0)) {
      update.stress = FlexUpdate::Stress::kNone;
    } else if(update.stress != FlexUpdate::Stress::kNone) {
      update.stress = FlexUpdate::Stress::kRange;
      update.stress_range[0] = float(safety_range_[0]);
      update.stress_range[1] = float(safety_range_[1]);
    }
  }
}

std::vector<float>
shift::gui::Simulation::ShellStresses(const FlexView& view,
                                      const double* eta) const {
  std::vector<float> stress(6 * view.vertex_element.size());
  const int elements = int(view.element_vertices.size());
#pragma omp parallel for schedule(static)
  for(int k = 0; k < elements; k++) {
    const std::vector<uint32_t>& vertices = view.element_vertices[size_t(k)];
    const size_t count = vertices.size();
    std::vector<double> xi(count), zeta(count), s(6 * count);
    std::vector<int> side(count);
    for(size_t i = 0; i < count; i++) {
      xi[i] = view.vertex_xi[vertices[i]];
      zeta[i] = view.vertex_zeta[vertices[i]];
      side[i] = view.vertex_side[vertices[i]];
    }
    view.cable->LayeredFaceStresses((unsigned int)k, count, xi.data(),
                                    zeta.data(), side.data(), eta, s.data());
    for(size_t i = 0; i < count; i++) {
      for(size_t c = 0; c < 6; c++) {
        stress[6 * size_t(vertices[i]) + c] = float(s[6 * i + c]);
      }
    }
  }
  return stress;
}

void shift::gui::Simulation::FlexCoefficients(const FlexView& view,
                                              FlexUpdate& update) const {
  update.mesh = view.mesh;
  if(view.cable) {
    CableCoefficients(view, update);
    return;
  }
  const shift::core::body::Flex& flex = *view.flex;
  const size_t n = flex.get_elastic_count();
  const size_t computed = flex.get_frequencies().size();
  update.coefficients.assign(n + computed, 0.f);
  update.translation = ksl_vec3f(0.f, 0.f, 0.f);
  update.rotation = ksl_vec3f(0.f, 0.f, 0.f);
  const bool preview =
    preview_view_ >= 0 && &flex_views_[preview_view_] == &view;
  /* the stress: of the elastic coordinates, or of the shape previewed (its
  coefficients set below), not magnified */
  update.stress_coefficients.assign(n + computed, 0.f);
  SetFlexStress(view, update);
  /* the peak of the motion recorded, not of a shape previewed */
  update.peak = update.stress != FlexUpdate::Stress::kNone && stress_peak_ &&
                !preview;
  if(preview) {
    /* the shape previewed, its largest displacement the amplitude */
    const size_t column =
      preview_kind_ == 1 ? n + size_t(preview_coordinate_)
                         : size_t(preview_coordinate_);
    if(column >= n + computed) {
      return;
    }
    double largest = 0.0;
    for(unsigned int p = 0; p < flex.get_mesh_node_count(); p++) {
      ksl_vec3_t u;
      if(column >= n) {
        const double* s = flex.get_computed_shapes().data() +
                          3 * (size_t(p) * computed + (column - n));
        u = ksl_vec3(s[0], s[1], s[2]);
      } else {
        u = flex.get_shapes()[size_t(p) * n + column].lin;
      }
      largest = std::max(largest, ksl_vec3_l2norm(&u));
    }
    update.coefficients[column] =
      float(largest > 0.0 ? preview_amplitude_ / largest : 0.0);
    update.stress_coefficients[column] = update.coefficients[column];
    return;
  }
  /* u + (scale - 1) (u - rigid part of u), u = sum eta_j s_j */
  ksl_vec3_t translation = ksl_vec3(0.0, 0.0, 0.0);
  ksl_vec3_t rotation = ksl_vec3(0.0, 0.0, 0.0);
  const double rigid = 1.0 - deformation_scale_;
  for(size_t j = 0; j < n; j++) {
    const double eta = view.eta[j];
    update.coefficients[j] = float(deformation_scale_ * eta);
    update.stress_coefficients[j] = float(eta);
    ksl_vec3_t t, r;
    ksl_product_av(rigid * eta, &view.rigid_translation[j], &t);
    ksl_product_av(rigid * eta, &view.rigid_rotation[j], &r);
    ksl_axpy_vv(1.0, &t, &translation);
    ksl_axpy_vv(1.0, &r, &rotation);
  }
  update.translation = ksl_vec3f(float(translation.x), float(translation.y),
                                 float(translation.z));
  update.rotation =
    ksl_vec3f(float(rotation.x), float(rotation.y), float(rotation.z));
}

void shift::gui::Simulation::TakeFlexUpdates(std::vector<FlexUpdate>& updates,
                                             bool all) {
  updates.clear();
  for(auto& view : tire_views_) {
    if(!view.changed && !all) {
      continue;
    }
    view.changed = false;
    for(size_t m = 0; m < view.meshes.size(); m++) {
      FlexUpdate update;
      update.mesh = view.meshes[m];
      if(view.ring) {
        TireNodeVertices(view.shapes[m], view.contact, view.nodes,
                         update.coefficients);
      } else {
        TireConformVertices(view.shapes[m], view.contact,
                            update.coefficients);
      }
      updates.push_back(std::move(update));
    }
  }
  for(auto& view : flex_views_) {
    /* the yield strength is a key that may change as the model runs */
    if(view.flex->get_yield_strength() != view.yield_strength) {
      view.yield_strength = view.flex->get_yield_strength();
      view.changed = true;
    }
    if(!view.changed && !all) {
      continue;
    }
    view.changed = false;
    FlexUpdate update;
    FlexCoefficients(view, update);
    if(all) {
      view.peak_sent = 0;
    }
    FlexPeakSamples(view, update);
    /* the meshes drawn on the body: the same deformation, no stress */
    for(int m : view.visual_meshes) {
      FlexUpdate visual;
      visual.mesh = m;
      visual.coefficients = update.coefficients;
      visual.translation = update.translation;
      visual.rotation = update.rotation;
      updates.push_back(std::move(visual));
    }
    updates.push_back(std::move(update));
  }
}

void shift::gui::Simulation::FlexPeakSamples(FlexView& view,
                                             FlexUpdate& update) {
  const int q = view.flex->get_elastic_q_index();
  if(!update.peak || q < 0) {
    update.peak = false;
    view.peak_sent = 0;
    return;
  }
  /* from the first state, if the time shown went back */
  const size_t n = view.flex->get_elastic_count();
  const size_t first = view.peak_count < view.peak_sent ? 0 : view.peak_sent;
  update.peak_first = first;
  update.peak_columns = n;
  std::lock_guard<std::mutex> lock(mutex_);
  const size_t count = std::min(view.peak_count, times_.size());
  for(size_t k = first; k < count; k++) {
    const double* y = states_.data() + k * state_size_ + size_t(q);
    for(size_t j = 0; j < n; j++) {
      update.peak_samples.push_back(float(y[j]));
    }
  }
  view.peak_sent = std::max(first, count);
}

bool shift::gui::Simulation::TakePoses(Poses& poses) {
  if(!poses_changed_) {
    return false;
  }
  poses = poses_;
  poses_changed_ = false;
  return true;
}

// ------------------------------------------------- deformable terrains

void shift::gui::Simulation::Snapshot(const shift::core::terrain::Sph& sph,
                                      std::vector<qfloat16>& positions) {
  const shift::core::sph::State& state = sph.get_state();
  positions.clear();
  positions.reserve(3 * sph.get_particle_count());
  for(size_t k = 0; k < state.size(); k++) {
    if(state.kind[k] & shift::core::sph::State::kMarker) {
      continue;
    }
    for(int c = 0; c < 3; c++) {
      positions.push_back(qfloat16(state.position[k][c]));
    }
  }
}

void shift::gui::Simulation::Snapshot(SphView& view,
                                      std::vector<qfloat16>& positions) {
  std::vector<qfloat16> boundary;
  Snapshot(view, positions, boundary);
}

void shift::gui::Simulation::Snapshot(SphView& view,
                                      std::vector<qfloat16>& positions,
                                      std::vector<qfloat16>& boundary) {
  boundary.clear();
  if(view.sph) {
    Snapshot(*view.sph, positions);
    return;
  }
  shift::core::sph::State state;
  view.fluid->GetParticles(state);
  positions.clear();
  positions.reserve(3 * view.fluid->get_particle_count());
  for(size_t k = 0; k < state.size(); k++) {
    std::vector<qfloat16>& to =
      (state.kind[k] & shift::core::sph::State::kMarker) ? boundary
                                                          : positions;
    for(int c = 0; c < 3; c++) {
      to.push_back(qfloat16(state.position[k][c]));
    }
  }
}

void shift::gui::Simulation::SnapshotWaves(SphView& view, double t,
                                           std::vector<qfloat16>& elevation) {
  elevation.clear();
  const shift::core::sph::StillWaves* waves =
    view.fluid ? view.fluid->get_still_waves() : nullptr;
  if(!waves || waves->get_nx() == 0) {
    return;
  }
  std::vector<float> values;
  waves->Elevation(t, values);
  elevation = std::vector<qfloat16>(values.begin(), values.end());
}

void shift::gui::Simulation::ShowParticles(long knot) {
  // GUI thread, mutex_ held
  for(SphView& view : sph_views_) {
    const long shown = knot < long(view.knots.size()) ? knot : -1;
    if(shown != view.shown) {
      view.shown = shown;
      view.changed = true;
    }
  }
}

void shift::gui::Simulation::TakeParticleUpdates(
  std::vector<ParticleUpdate>& updates, bool all) {
  updates.clear();
  std::lock_guard<std::mutex> lock(mutex_);
  for(SphView& view : sph_views_) {
    if(!view.changed && !all) {
      continue;
    }
    view.changed = false;
    const std::vector<qfloat16>& positions =
      view.shown >= 0 ? view.knots[size_t(view.shown)] : view.initial;
    const bool knot =
      view.shown >= 0 && size_t(view.shown) < view.knot_boundaries.size();
    const std::vector<qfloat16>& moving =
      knot ? view.knot_boundaries[size_t(view.shown)] : view.initial_boundary;
    /* a log's fixed markers, then those that move with the bodies */
    const std::vector<qfloat16> none;
    const std::vector<qfloat16>& fixed =
      knot && size_t(view.shown) < view.fixed_knots ? view.fixed_boundary
                                                     : none;
    const ksl_SE3f_t frame =
      view.sph ? ToPose(view.sph->get_particle_frame()) : Identity();
    ParticleUpdate update;
    update.particles = view.particles;
    if(leaks_ && view.fluid && !view.marker_xy.empty() &&
       !view.marker_row_start.empty()) {
      LeakInstances(view, update.centers);
      updates.push_back(std::move(update));
      continue;
    }
    update.centers.resize(positions.size() / 3 * 4);
    for(size_t k = 0; 3 * k < positions.size(); k++) {
      const ksl_vec3f_t local =
        ksl_vec3f(float(positions[3 * k]), float(positions[3 * k + 1]),
                  float(positions[3 * k + 2]));
      ksl_vec3f_t world;
      ksl_product_dvf(&frame, &local, &world);
      for(int c = 0; c < 3; c++) {
        update.centers[4 * k + c] = world.at[c];
      }
      update.centers[4 * k + 3] = 0.f;
    }
    const std::vector<qfloat16>& waves =
      view.shown >= 0 && size_t(view.shown) < view.knot_waves.size()
        ? view.knot_waves[size_t(view.shown)]
        : view.initial_waves;
    update.waves.resize(waves.size());
    for(size_t k = 0; k < waves.size(); k++) {
      update.waves[k] = float(waves[k]);
    }
    update.boundary.resize((fixed.size() + moving.size()) / 3 * 4);
    size_t marker = 0;
    for(const std::vector<qfloat16>* boundary : {&fixed, &moving}) {
      for(size_t k = 0; 3 * k < boundary->size(); k++, marker++) {
        for(int c = 0; c < 3; c++) {
          update.boundary[4 * marker + size_t(c)] =
            float((*boundary)[3 * k + size_t(c)]);
        }
        update.boundary[4 * marker + 3] = 0.f;
      }
    }
    updates.push_back(std::move(update));
  }
}

bool shift::gui::Simulation::leaks_ = false;
std::array<float, 4> shift::gui::Simulation::leak_box_ = {0.f, 0.f, 0.f, 0.f};
float shift::gui::Simulation::leak_trail_ = 0.5f;

void shift::gui::Simulation::set_liquid_leaks(const std::array<float, 4>& box,
                                              float trail) {
  leaks_ = true;
  leak_box_ = box;
  leak_trail_ = trail;
}

float shift::gui::Simulation::PackTint(int red, int green, int blue,
                                       float scale) {
  /* 1 to 126 in the high byte: neither a subnormal nor a NaN */
  const uint32_t size = uint32_t(std::clamp(int(scale * 32.f + 0.5f), 1, 126));
  const uint32_t bits = uint32_t(std::clamp(red, 0, 255)) |
                        uint32_t(std::clamp(green, 0, 255)) << 8 |
                        uint32_t(std::clamp(blue, 0, 255)) << 16 | size << 24;
  float value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

void shift::gui::Simulation::MarkersAtRow(const SphView& view, long row,
                                          std::vector<float>& z, long& at) {
  const size_t markers = view.marker_xy.size() / 2;
  if(z.size() != markers || row < at) {
    z.assign(markers, NAN);
    at = -1;
  }
  const long rows = long(view.marker_row_start.size());
  for(long r = at + 1; r <= row && r < rows; r++) {
    const int64_t end = r + 1 < rows ? view.marker_row_start[size_t(r + 1)]
                                     : int64_t(view.marker_index.size());
    for(int64_t k = view.marker_row_start[size_t(r)]; k < end; k++) {
      const int32_t m = view.marker_index[size_t(k)];
      if(m >= 0 && size_t(m) < markers) {
        z[size_t(m)] = view.marker_z[size_t(k)];
      }
    }
  }
  at = std::max(at, std::min(row, rows - 1));
}

int32_t shift::gui::Simulation::ColumnAt(const SphView& view, float spacing,
                                         float x, float y) {
  const int64_t i = std::lround((x - view.origin[0]) / spacing);
  const int64_t j = std::lround((y - view.origin[1]) / spacing);
  const auto found = view.column_of_cell.find(i * 1000003 + j);
  return found == view.column_of_cell.end() ? -1 : found->second;
}

void shift::gui::Simulation::ColumnBounds(const SphView& view,
                                          const std::vector<float>& z,
                                          std::vector<float>& top,
                                          std::vector<float>& deep) {
  top.assign(view.columns, 1e30f);
  deep.assign(view.columns, -1e30f);
  for(size_t m = 0; m < view.marker_column.size(); m++) {
    const int32_t c = view.marker_column[m];
    if(c < 0 || !(z[m] == z[m])) {
      continue;
    }
    top[size_t(c)] = std::min(top[size_t(c)], z[m]);
    deep[size_t(c)] = std::max(deep[size_t(c)], z[m]);
  }
}

void shift::gui::Simulation::LeakInstances(SphView& view,
                                           std::vector<float>& centers) {
  // mutex_ held
  centers.clear();
  const float s = float(view.fluid->get_settings().spacing);
  const std::array<float, 4>& box = leak_box_;
  const auto inside = [&](float x, float y, float margin) {
    return x >= box[0] - margin && x <= box[1] + margin &&
           y >= box[2] - margin && y <= box[3] + margin;
  };
  const auto add = [&](float x, float y, float z, float tint) {
    centers.insert(centers.end(), {x, y, z, tint});
  };
  /* the columns of the markers in the box, once */
  const size_t markers = view.marker_xy.size() / 2;
  if(view.marker_column.size() != markers) {
    view.origin[0] = view.marker_xy[0];
    view.origin[1] = view.marker_xy[1];
    view.marker_column.assign(markers, -1);
    view.column_of_cell.clear();
    for(size_t m = 0; m < markers; m++) {
      const float x = view.marker_xy[2 * m], y = view.marker_xy[2 * m + 1];
      if(!inside(x, y, s)) {
        continue;
      }
      const int64_t i = std::lround((x - view.origin[0]) / s);
      const int64_t j = std::lround((y - view.origin[1]) / s);
      const auto [found, added] = view.column_of_cell.try_emplace(
        i * 1000003 + j, int32_t(view.column_of_cell.size()));
      view.marker_column[m] = found->second;
    }
    view.columns = view.column_of_cell.size();
    view.escapes.assign(view.fluid->get_particle_count(), 0);
    view.scanned = 0;
    view.scan_row = -1;
  }
  /* the particles that go under the deepest marker of their column, over
  the knots loaded since */
  std::vector<float> top, deep;
  for(; view.scanned < view.knots.size() &&
        view.scanned < view.knot_rows.size();
      view.scanned++) {
    MarkersAtRow(view, long(view.knot_rows[view.scanned]), view.scan_z,
                 view.scan_row);
    ColumnBounds(view, view.scan_z, top, deep);
    const std::vector<qfloat16>& p = view.knots[view.scanned];
    for(size_t k = 0; 3 * k < p.size() && k < view.escapes.size(); k++) {
      const float x = float(p[3 * k]), y = float(p[3 * k + 1]);
      if(view.escapes[k] || !inside(x, y, 0.f)) {
        continue;
      }
      const int32_t c = ColumnAt(view, s, x, y);
      if(c >= 0 && deep[size_t(c)] > -1e29f &&
         float(p[3 * k + 2]) > deep[size_t(c)] + 0.5f * s) {
        view.escapes[k] = 1;
      }
    }
  }
  if(view.shown < 0 || size_t(view.shown) >= view.knot_rows.size()) {
    return;
  }
  const size_t knot = size_t(view.shown);
  MarkersAtRow(view, long(view.knot_rows[knot]), view.shown_z,
               view.shown_row);
  ColumnBounds(view, view.shown_z, top, deep);
  /* the SCM terrain in the box: its surface, bilinear between its nodes */
  const ScmView* scm = nullptr;
  for(const ScmView& v : scm_views_) {
    const double x0 = v.scm->NodeX(0), y0 = v.scm->NodeY(0);
    const double x1 = v.scm->NodeX(v.nx - 1), y1 = v.scm->NodeY(v.ny - 1);
    if(x0 <= box[1] && x1 >= box[0] && y0 <= box[3] && y1 >= box[2]) {
      scm = &v;
      break;
    }
  }
  const ksl_SE3f_t pose = scm ? ToPose(scm->scm->get_pose()) : Identity();
  const auto node_z = [&](long i, long j) {
    return scm->undisturbed[size_t(j * scm->nx + i)] +
           scm->shown[size_t(j * scm->nx + i)];
  };
  const auto world = [&](float x, float y, float z) {
    const ksl_vec3f_t local = ksl_vec3f(x, y, z);
    ksl_vec3f_t w;
    ksl_product_dvf(&pose, &local, &w);
    return w;
  };
  const auto surface = [&](float x, float y, float& z) {
    if(!scm) {
      return false;
    }
    const float h = float(scm->scm->get_spacing());
    const float u = (x - float(scm->scm->NodeX(0))) / h;
    const float v = (y - float(scm->scm->NodeY(0))) / h;
    const long i = long(std::floor(u)), j = long(std::floor(v));
    if(i < 0 || j < 0 || i + 1 >= scm->nx || j + 1 >= scm->ny) {
      return false;
    }
    const float a = u - float(i), b = v - float(j);
    z = (1.f - a) * (1.f - b) * node_z(i, j) + a * (1.f - b) * node_z(i + 1, j) +
        (1.f - a) * b * node_z(i, j + 1) + a * b * node_z(i + 1, j + 1);
    return true;
  };
  /* the fixed markers in the box; the top one of a pressed column, at the
  surface, cyan */
  for(size_t m = 0; m < markers; m++) {
    const int32_t c = view.marker_column[m];
    const float z = view.shown_z[m];
    if(c < 0 || !(z == z)) {
      continue;
    }
    const float x = view.marker_xy[2 * m], y = view.marker_xy[2 * m + 1];
    float ground = 0.f;
    const bool pressed = z == top[size_t(c)] && surface(x, y, ground) &&
                         z - ground < 0.25f * s;
    add(x, y, z,
        pressed ? PackTint(0, 200, 220, 0.5f) : PackTint(125, 125, 125, 0.32f));
    /* the column's centre on the surface: one sample of it per column */
    if(z == top[size_t(c)] && surface(x, y, ground)) {
      const ksl_vec3f_t w = world(x, y, ground);
      add(w.x, w.y, w.z - 0.002f, PackTint(240, 215, 0, 0.22f));
    }
  }
  /* the grid of the SCM terrain in the box, dotted */
  if(scm) {
    const float h = float(scm->scm->get_spacing());
    const long i0 = std::max(0L, long(std::floor((box[0] - float(scm->scm->NodeX(0))) / h)));
    const long i1 = std::min(scm->nx - 1, long(std::ceil((box[1] - float(scm->scm->NodeX(0))) / h)));
    const long j0 = std::max(0L, long(std::floor((box[2] - float(scm->scm->NodeY(0))) / h)));
    const long j1 = std::min(scm->ny - 1, long(std::ceil((box[3] - float(scm->scm->NodeY(0))) / h)));
    const int dots = 6;
    const float wire = PackTint(30, 30, 30, 0.07f);
    for(long j = j0; j <= j1; j++) {
      for(long i = i0; i <= i1; i++) {
        const float x = float(scm->scm->NodeX(i)), y = float(scm->scm->NodeY(j));
        for(int d = 0; d < dots; d++) {
          const float f = float(d) / float(dots);
          if(i < i1) {
            const float z = (1.f - f) * node_z(i, j) + f * node_z(i + 1, j);
            const ksl_vec3f_t w = world(x + f * h, y, z);
            add(w.x, w.y, w.z - 0.001f, wire);
          }
          if(j < j1) {
            const float z = (1.f - f) * node_z(i, j) + f * node_z(i, j + 1);
            const ksl_vec3f_t w = world(x, y + f * h, z);
            add(w.x, w.y, w.z - 0.001f, wire);
          }
        }
      }
    }
  }
  /* the particles in the box by where they are; those that go under,
  large and red, with their trails */
  const std::vector<qfloat16>& p = view.knots[knot];
  const float free_tint = PackTint(165, 200, 240, 0.4f);
  const float layer_tint = PackTint(255, 145, 20, 0.75f);
  const float under_tint = PackTint(225, 20, 20, 1.15f);
  for(size_t k = 0; 3 * k < p.size(); k++) {
    const float x = float(p[3 * k]), y = float(p[3 * k + 1]);
    const float z = float(p[3 * k + 2]);
    if(!inside(x, y, 0.f)) {
      continue;
    }
    const bool escapes = k < view.escapes.size() && view.escapes[k];
    int32_t c = ColumnAt(view, s, x, y);
    if(c >= 0 && !(deep[size_t(c)] > -1e29f)) {
      c = -1; // no markers logged yet
    }
    float tint = free_tint;
    if(escapes) {
      tint = under_tint;
    } else if(c >= 0 && z > deep[size_t(c)] + 0.5f * s) {
      tint = under_tint;
    } else if(c >= 0 && z > top[size_t(c)]) {
      tint = layer_tint;
    }
    add(x, y, z, tint);
  }
  /* the trails, older fainter and smaller */
  const double now = times_[knot];
  for(size_t back = knot; back-- > 0;) {
    const double age = now - times_[back];
    if(!(age <= double(leak_trail_)) || leak_trail_ <= 0.f) {
      break;
    }
    const float f = float(age / double(leak_trail_));
    const float tint =
      PackTint(225, int(20 + 180 * f), int(20 + 180 * f), 0.6f - 0.4f * f);
    const std::vector<qfloat16>& q = view.knots[back];
    for(size_t k = 0; k < view.escapes.size() && 3 * k < q.size(); k++) {
      if(!view.escapes[k]) {
        continue;
      }
      const float x = float(q[3 * k]), y = float(q[3 * k + 1]);
      if(inside(x, y, 0.f)) {
        add(x, y, float(q[3 * k + 2]), tint);
      }
    }
  }
}

void shift::gui::Simulation::AddScmView(shift::core::terrain::Scm& scm,
                                        int index) {
  ScmView view;
  view.scm = &scm;
  view.terrain = index;
  view.nx = scm.get_node_count_x();
  view.ny = scm.get_node_count_y();
  view.undisturbed.resize(size_t(view.nx * view.ny));
  const auto& z = scene_.terrains[index].z;
  for(long j = 0; j < view.ny; j++) {
    for(long i = 0; i < view.nx; i++) {
      view.undisturbed[size_t(j * view.nx + i)] =
        z[size_t((j + 1) * (view.nx + 2) + i + 1)];
    }
  }
  // the levels the terrain starts from, zero after Load
  std::vector<float> levels;
  scm.GetLevels(levels);
  view.shown.assign(levels.size(), 0.0f);
  for(size_t k = 0; k < levels.size(); k++) {
    ShowLevel(view, int32_t(k), levels[k]);
  }
  view.base = view.worker = view.shown;
  scm_views_.push_back(std::move(view));
}

void shift::gui::Simulation::ShowLevel(ScmView& view, int32_t index,
                                       float level) {
  float& shown = view.shown[size_t(index)];
  if(shown == level) {
    return;
  }
  shown = level;
  const long i = index % view.nx, j = index / view.nx;
  scene_.terrains[view.terrain].z[size_t((j + 1) * (view.nx + 2) + i + 1)] =
    view.undisturbed[size_t(index)] + level;
  // control point (i + 1, j + 1)
  if(view.x_min > view.x_max) {
    view.x_min = view.x_max = i + 1;
    view.y_min = view.y_max = j + 1;
  } else {
    view.x_min = std::min(view.x_min, i + 1);
    view.x_max = std::max(view.x_max, i + 1);
    view.y_min = std::min(view.y_min, j + 1);
    view.y_max = std::max(view.y_max, j + 1);
  }
}

void shift::gui::Simulation::AddWetViews() {
  wet_views_.clear();
  scene_.wet_grids.clear();
  scene_.wet_slots.clear();
  scene_.wet_cell_count = 0;
  for(auto sensor : context_->get_active_sensors()) {
    auto wetness = dynamic_cast<shift::core::sensor::Wetness*>(sensor);
    if(!wetness) {
      continue;
    }
    WetView view;
    view.sensor = wetness;
    view.first = scene_.wet_cell_count;
    view.first_grid = int(scene_.wet_grids.size());
    const int64_t slot_offset = int64_t(scene_.wet_slots.size());
    for(const auto& slot : wetness->get_slots()) {
      scene_.wet_slots.push_back(slot < 0 ? -1 : slot + view.first);
    }
    for(const auto& grid : wetness->get_grids()) {
      SceneWetGrid scene_grid;
      const auto found = std::find(bodies_.begin(), bodies_.end(), grid.body);
      scene_grid.body =
        found == bodies_.end() ? -1 : int(found - bodies_.begin());
      for(int c = 0; c < 3; c++) {
        scene_grid.origin[c] = float(grid.origin.at[c]);
        scene_grid.dims[c] = grid.dims[size_t(c)];
      }
      scene_grid.first_slot = slot_offset + grid.first_slot;
      scene_grid.cell_size = float(wetness->get_cell_size());
      scene_grid.runoff_time = float(wetness->get_runoff_time());
      scene_grid.evaporation_time = float(wetness->get_evaporation_time());
      scene_.wet_grids.push_back(scene_grid);
    }
    scene_.wet_cell_count += wetness->get_cell_count();
    view.worker.resize(2 * size_t(wetness->get_cell_count()));
    for(size_t c = 0; c < view.worker.size(); c += 2) {
      view.worker[c] = 0.f;
      view.worker[c + 1] = -shift::core::sensor::Wetness::kWetNow;
    }
    wet_views_.push_back(std::move(view));
  }
  wet_shown_.assign(2 * size_t(scene_.wet_cell_count), 0.f);
  for(size_t c = 0; c < wet_shown_.size(); c += 2) {
    wet_shown_[c + 1] = -shift::core::sensor::Wetness::kWetNow;
  }
  wet_clocks_shown_.assign(scene_.wet_grids.size(), 0.f);
  wet_base_ = 0;
  wet_changed_ = true;
}

void shift::gui::Simulation::RecordWetness(bool knot) {
  // worker thread, under the lock
  if(wet_views_.empty()) {
    return;
  }
  if(knot) {
    knot_wet_deltas_.push_back(wet_deltas_.size());
    wet_clocks_.resize(wet_clocks_.size() + scene_.wet_grids.size(), 0.f);
  }
  if(wet_clocks_.empty()) {
    return;
  }
  float* clocks =
    wet_clocks_.data() + wet_clocks_.size() - scene_.wet_grids.size();
  for(auto& view : wet_views_) {
    const auto& sensor_clocks = view.sensor->get_clocks();
    for(size_t g = 0; g < sensor_clocks.size(); g++) {
      clocks[size_t(view.first_grid) + g] = float(sensor_clocks[g]);
    }
    for(const auto& change : view.sensor->get_output_changes()) {
      float* state = view.worker.data() + 2 * size_t(change.cell);
      if(state[0] == change.soak && state[1] == change.wet_time) {
        continue;
      }
      wet_deltas_.push_back({view.first + change.cell,
                             {state[0], state[1]},
                             {change.soak, change.wet_time}});
      state[0] = change.soak;
      state[1] = change.wet_time;
    }
  }
}

void shift::gui::Simulation::ShowWetness(size_t k, size_t i0, size_t i1,
                                         double p) {
  if(knot_wet_deltas_.empty()) {
    return;
  }
  k = std::min(k, knot_wet_deltas_.size() - 1);
  const size_t base = k + 1 < knot_wet_deltas_.size()
                        ? knot_wet_deltas_[k + 1]
                        : wet_deltas_.size();
  for(; wet_base_ < base; wet_base_++) {
    const WetDelta& d = wet_deltas_[wet_base_];
    wet_shown_[2 * size_t(d.cell)] = d.after[0];
    wet_shown_[2 * size_t(d.cell) + 1] = d.after[1];
    wet_changed_ = true;
  }
  for(; wet_base_ > base; wet_base_--) {
    const WetDelta& d = wet_deltas_[wet_base_ - 1];
    wet_shown_[2 * size_t(d.cell)] = d.before[0];
    wet_shown_[2 * size_t(d.cell) + 1] = d.before[1];
    wet_changed_ = true;
  }
  const size_t n = scene_.wet_grids.size();
  if(wet_clocks_.size() >= (std::max(i0, i1) + 1) * n) {
    for(size_t g = 0; g < n; g++) {
      const float a = wet_clocks_[i0 * n + g];
      const float b = wet_clocks_[i1 * n + g];
      wet_clocks_shown_[g] = a + float(p) * (b - a);
    }
  }
}

bool shift::gui::Simulation::TakeWetnessUpdate(std::vector<float>& cells,
                                               std::vector<float>& clocks,
                                               bool all) {
  clocks = wet_clocks_shown_;
  if(!wet_changed_ && !all) {
    return false;
  }
  cells = wet_shown_;
  wet_changed_ = false;
  return true;
}

void shift::gui::Simulation::ShowLevels(size_t base, size_t partial_begin,
                                        size_t partial_end, double p) {
  // the deltas shown in part before go back to their base levels
  for(size_t k = partial_begin_; k < partial_end_; k++) {
    const LevelDelta& d = deltas_[k];
    ScmView& view = scm_views_[size_t(d.view)];
    ShowLevel(view, d.index, view.base[size_t(d.index)]);
  }
  // the base levels, forward or back to position base
  for(; base_delta_ < base; base_delta_++) {
    const LevelDelta& d = deltas_[base_delta_];
    ScmView& view = scm_views_[size_t(d.view)];
    view.base[size_t(d.index)] = d.after;
    ShowLevel(view, d.index, d.after);
  }
  for(; base_delta_ > base; base_delta_--) {
    const LevelDelta& d = deltas_[base_delta_ - 1];
    ScmView& view = scm_views_[size_t(d.view)];
    view.base[size_t(d.index)] = d.before;
    ShowLevel(view, d.index, d.before);
  }
  for(size_t k = partial_begin; k < partial_end; k++) {
    const LevelDelta& d = deltas_[k];
    ShowLevel(scm_views_[size_t(d.view)], d.index,
              float(d.before + p * (d.after - d.before)));
  }
  partial_begin_ = partial_begin;
  partial_end_ = partial_end;
}

void shift::gui::Simulation::RestartTerrains(bool reset) {
  // the worker is not running: Run, Reset and AdoptShownState joined it
  for(auto& view : scm_views_) {
    if(reset) {
      for(size_t k = 0; k < view.shown.size(); k++) {
        ShowLevel(view, int32_t(k), 0.0f);
      }
    }
    view.scm->SetLevels(view.shown);
  }
}

void shift::gui::Simulation::TakeTerrainUpdates(
  std::vector<TerrainUpdate>& updates) {
  updates.clear();
  for(auto& view : scm_views_) {
    if(view.x_min > view.x_max) {
      continue;
    }
    const SceneTerrain& terrain = scene_.terrains[view.terrain];
    TerrainUpdate update;
    update.terrain = view.terrain;
    update.x = int(view.x_min);
    update.y = int(view.y_min);
    update.width = int(view.x_max - view.x_min + 1);
    update.height = int(view.y_max - view.y_min + 1);
    update.z.resize(size_t(update.width) * size_t(update.height));
    for(int j = 0; j < update.height; j++) {
      const float* row =
        terrain.z.data() + size_t(update.y + j) * size_t(terrain.width) +
        size_t(update.x);
      std::copy(row, row + update.width,
                update.z.begin() + size_t(j) * size_t(update.width));
    }
    updates.push_back(std::move(update));
    view.x_min = 0;
    view.x_max = -1;
  }
}

bool shift::gui::Simulation::HasShownUpdates() {
  for(const auto& item : bend_items_) {
    if(item.changed) {
      return true;
    }
  }
  for(const auto& view : scm_views_) {
    if(view.x_min <= view.x_max) {
      return true;
    }
  }
  for(const auto& view : flex_views_) {
    // as TakeFlexUpdates, which also sends a new yield strength
    if(view.changed ||
       view.flex->get_yield_strength() != view.yield_strength) {
      return true;
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  for(const auto& view : sph_views_) {
    if(view.changed) {
      return true;
    }
  }
  return false;
}

// ------------------------------------------------------------ particles

/*!
The shapes of the particles become one mesh each, their spheres together in
the particle's principal axes, or their mesh (Template::mesh_vertices, a
hull's own triangles or a file's), flat shaded; the particles are instances of
them, grouped by shape (Scene::instances are contiguous by mesh), and their poses follow the
bodies' and the particles of the views before
*/
void shift::gui::Simulation::AddDemView(shift::core::force_module::Dem& dem,
                                        TextureLoader& textures) {
  DemView view;
  view.dem = &dem;
  view.first = bodies_.size() + size_t(scene_.dem_particle_count);
  view.record = particle_records_;
  const auto& templates = dem.get_templates();
  const shift::core::dem::State& particles = dem.get_initial_particles();
  /* finer spheres for fewer: 24 by 12 to 20000 spheres, 12 by 6 beyond */
  size_t spheres = 0;
  for(size_t g = 0; g < particles.size(); g++) {
    spheres += templates[particles.template_index[g]].spheres.size();
  }
  const int segments = spheres <= 20000 ? 24 : 12;
  std::vector<int> meshes(templates.size());
  for(size_t t = 0; t < templates.size(); t++) {
    SceneMesh mesh;
    EmptyBox(mesh.bounds_min, mesh.bounds_max);
    if(!templates[t].mesh_triangles.empty()) {
      AddTriangles(templates[t].mesh_vertices, templates[t].mesh_triangles,
                   mesh);
    } else {
      for(const auto& sphere : templates[t].spheres) {
        AddSphere(sphere.center, sphere.radius, segments, segments / 2, mesh);
      }
    }
    /* a photograph of rock (Poly Haven's Rock Boulder Dry, CC0) projected
    along the particle's axes, about one tile across the particle */
    const float* tint = kParticleTints[t % std::size(kParticleTints)];
    mesh.albedo = ksl_vec3f(tint[0], tint[1], tint[2]);
    mesh.roughness = 0.9f;
    mesh.base_color_layer = textures.Load("qrc:/textures/rock.jpg");
    mesh.normal_layer = textures.Load("qrc:/textures/rock_normal.jpg");
    mesh.triplanar = true;
    float size = 0.f;
    for(int k = 0; k < 3; k++) {
      size = std::max(size, mesh.bounds_max.at[k] - mesh.bounds_min.at[k]);
    }
    mesh.texture_scale = size > 0.f ? size : 1.f;
    meshes[t] = static_cast<int>(scene_.meshes.size());
    scene_.meshes.push_back(std::move(mesh));
  }
  for(size_t t = 0; t < templates.size(); t++) {
    for(size_t g = 0; g < particles.size(); g++) {
      if(particles.template_index[g] == t) {
        scene_.instances.push_back({meshes[t], static_cast<int>(view.first + g)});
      }
    }
  }
  scene_.dem_particle_count += static_cast<int>(particles.size());
  particle_records_ += particles.size();
  dem_views_.push_back(view);
}

void shift::gui::Simulation::AddDebris(TextureLoader& textures) {
  scene_.debris_count = 0;
  debris_first_ = 0;
  /* only if a ground's tires throw stones */
  bool thrown = false;
  for(auto* top : context_->get_active_terrain()) {
    auto terrain = dynamic_cast<const shift::core::terrain::Basic*>(top);
    const auto* map = terrain ? terrain->get_material_map() : nullptr;
    if(!map) {
      continue;
    }
    for(const auto* material : map->get_materials()) {
      thrown = thrown || material->get_thrown_stones().get_median() > 0.0;
    }
  }
  if(!thrown || dust_tires_.empty()) {
    return;
  }
  debris_first_ = bodies_.size() + size_t(scene_.dem_particle_count);
  /* the stones' meshes, shaded with a photograph of rock as the particles
  of a DEM, in grays and browns */
  static constexpr float kTints[Debris::kShapes][3] = {
    {0.62f, 0.58f, 0.54f}, {0.5f, 0.47f, 0.43f}, {0.7f, 0.64f, 0.56f},
    {0.45f, 0.43f, 0.42f}};
  int first_mesh = static_cast<int>(scene_.meshes.size());
  for(int m = 0; m < Debris::kMeshes; m++) {
    std::vector<float> vertices;
    std::vector<int> triangles;
    Debris::Mesh(m % Debris::kShapes, vertices, triangles);
    const float d = Debris::kDiameters[Debris::MeshSize(m)];
    std::vector<std::array<float, 3>> corners;
    for(size_t v = 0; v + 2 < vertices.size(); v += 3) {
      corners.push_back(
        {d * vertices[v], d * vertices[v + 1], d * vertices[v + 2]});
    }
    std::vector<std::array<uint32_t, 3>> faces;
    for(size_t f = 0; f + 2 < triangles.size(); f += 3) {
      faces.push_back({uint32_t(triangles[f]), uint32_t(triangles[f + 1]),
                       uint32_t(triangles[f + 2])});
    }
    SceneMesh mesh;
    EmptyBox(mesh.bounds_min, mesh.bounds_max);
    AddTriangles(corners, faces, mesh);
    const float* tint = kTints[m % Debris::kShapes];
    mesh.albedo = ksl_vec3f(tint[0], tint[1], tint[2]);
    mesh.roughness = 0.85f;
    mesh.base_color_layer = textures.Load("qrc:/textures/rock.jpg");
    mesh.normal_layer = textures.Load("qrc:/textures/rock_normal.jpg");
    mesh.triplanar = true;
    mesh.texture_scale = d;
    scene_.meshes.push_back(std::move(mesh));
  }
  for(int k = 0; k < Debris::kSlots; k++) {
    scene_.instances.push_back(
      {first_mesh + Debris::SlotMesh(k), static_cast<int>(debris_first_) + k});
  }
  scene_.debris_count = Debris::kSlots;
  /* the stones land on the ground the terrains hold */
  dust_.get_stones().set_ground([this](const ksl_vec3f_t& point,
                                       ksl_vec3f_t& surface, ksl_vec3f_t& up) {
    const ksl_vec3_t p = {{point.x, point.y, point.z}};
    ksl_vec3_t s, down;
    for(auto terrain : context_->get_active_terrain()) {
      if(terrain->Query(p, s, down)) {
        surface = ksl_vec3f(float(s.x), float(s.y), float(s.z));
        up = ksl_vec3f(float(-down.x), float(-down.y), float(-down.z));
        return true;
      }
    }
    return false;
  });
}

void shift::gui::Simulation::ShowDebris() {
  if(scene_.debris_count == 0) {
    return;
  }
  poses_.bodies.resize(debris_first_ + size_t(scene_.debris_count));
  std::lock_guard<std::mutex> lock(mutex_);
  dust_.get_stones().At(shown_time_, &poses_.bodies[debris_first_]);
}

void shift::gui::Simulation::ShowDemParticles(
  const DemView& view, const shift::core::dem::State& state) {
  poses_.bodies.resize(bodies_.size() + size_t(scene_.dem_particle_count) +
                       size_t(scene_.debris_count));
  poses_.particle_speeds.resize(size_t(scene_.dem_particle_count), 0.f);
  const size_t first_particle = view.first - bodies_.size();
  for(size_t g = 0; g < state.size(); g++) {
    poses_.bodies[view.first + g] =
      ParticlePose(state.position[g].data(), state.orientation[g].data());
    const auto& v = state.velocity[g];
    poses_.particle_speeds[first_particle + g] =
      std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  }
  poses_changed_ = true;
}

/* the state of the particle at fraction p from a to b: the positions and
velocities linearly, the orientation normalized, along the shorter way */
static void Interpolate(const double a_position[3], const float a_q[4],
                        const double b_position[3], const float b_q[4],
                        double p, double position[3], float q[4]) {
  for(int k = 0; k < 3; k++) {
    position[k] = a_position[k] + p * (b_position[k] - a_position[k]);
  }
  const float dot = a_q[0] * b_q[0] + a_q[1] * b_q[1] + a_q[2] * b_q[2] +
                    a_q[3] * b_q[3];
  const float sign = dot < 0.f ? -1.f : 1.f;
  float length = 0.f;
  for(int k = 0; k < 4; k++) {
    q[k] = a_q[k] + float(p) * (sign * b_q[k] - a_q[k]);
    length += q[k] * q[k];
  }
  length = std::sqrt(length);
  for(int k = 0; k < 4; k++) {
    q[k] = length > 0.f ? q[k] / length : a_q[k];
  }
}

void shift::gui::Simulation::InterpolateParticles(size_t i0, size_t i1,
                                                  double p) {
  if(particle_records_ == 0 ||
     particles_.size() < (i1 + 1) * particle_records_) {
    return; // none recorded (a log): as the model placed them
  }
  const ParticleRecord* a = particles_.data() + i0 * particle_records_;
  const ParticleRecord* b = particles_.data() + i1 * particle_records_;
  poses_.particle_speeds.resize(size_t(scene_.dem_particle_count), 0.f);
  for(const auto& view : dem_views_) {
    const size_t count = view.dem->get_initial_particles().size();
    const size_t first_particle = view.first - bodies_.size();
    for(size_t g = 0; g < count; g++) {
      const ParticleRecord& r0 = a[view.record + g];
      const ParticleRecord& r1 = b[view.record + g];
      double position[3];
      float q[4];
      Interpolate(r0.position, r0.orientation, r1.position, r1.orientation, p,
                  position, q);
      poses_.bodies[view.first + g] = ParticlePose(position, q);
      // the velocity, linearly between the knot points
      float speed = 0.f;
      for(int k = 0; k < 3; k++) {
        const float v =
          r0.velocity[k] + float(p) * (r1.velocity[k] - r0.velocity[k]);
        speed += v * v;
      }
      poses_.particle_speeds[first_particle + g] = std::sqrt(speed);
    }
  }
  shown_i0_ = i0;
  shown_i1_ = i1;
  shown_p_ = p;
}

bool shift::gui::Simulation::ShownDemParticles(const DemView& view,
                                               shift::core::dem::State& state) {
  std::lock_guard<std::mutex> lock(mutex_);
  if(shown_i0_ > shown_i1_ ||
     particles_.size() < (shown_i1_ + 1) * particle_records_) {
    return false;
  }
  state = view.dem->get_initial_particles();
  const ParticleRecord* a = particles_.data() + shown_i0_ * particle_records_;
  const ParticleRecord* b = particles_.data() + shown_i1_ * particle_records_;
  const float p = float(shown_p_);
  for(size_t g = 0; g < state.size(); g++) {
    const ParticleRecord& r0 = a[view.record + g];
    const ParticleRecord& r1 = b[view.record + g];
    float q[4];
    Interpolate(r0.position, r0.orientation, r1.position, r1.orientation,
                shown_p_, state.position[g].data(), q);
    for(int k = 0; k < 4; k++) {
      state.orientation[g][k] = q[k];
    }
    for(int k = 0; k < 3; k++) {
      state.velocity[g][k] =
        r0.velocity[k] + p * (r1.velocity[k] - r0.velocity[k]);
      state.angular_velocity[g][k] =
        r0.angular_velocity[k] +
        p * (r1.angular_velocity[k] - r0.angular_velocity[k]);
    }
  }
  return true;
}

/*!
Without particles recorded at the time shown (no run made yet, the context's
own state after jogging, or a log), the particles the DEM holds start over:
those it was set to, or where its last run left them
*/
void shift::gui::Simulation::RestartParticles(bool reset) {
  // the worker is not running: Run, Reset and AdoptShownState joined it
  shift::core::dem::State state;
  for(const auto& view : dem_views_) {
    if(reset) {
      state = view.dem->get_initial_particles();
    } else if(!ShownDemParticles(view, state)) {
      view.dem->GetParticles(state);
    }
    view.dem->SetParticles(state);
    ShowDemParticles(view, state);
  }
}

// ------------------------------------------------------------ editing q

bool shift::gui::Simulation::AdoptShownState() {
  if(!context_ || is_computing()) {
    return false;
  }
  JoinWorker();
  if(has_results()) {
    // continue from the configuration shown; the recorded results no longer
    // correspond to the context once q is edited
    std::memcpy(context_->get_q().data(), interpolated_.data(),
                state_size_ * sizeof(double));
    RestartTerrains(false);
    RestartParticles(false);
    ClearResults();
    context_->UpdateDHVA();
    log_results_ = false;
  }
  return true;
}

double shift::gui::Simulation::get_shown_q(int q_index) {
  if(!context_ || q_index < 0 || q_index >= static_cast<int>(state_size_)) {
    return 0.0;
  }
  if(has_results()) {
    return interpolated_[q_index];
  }
  return context_->get_q()[q_index];
}

// ------------------------------------------------------------ HDF5 logs

void shift::gui::Simulation::RemoveLogDirectory() {
  if(!log_directory_.empty()) {
    std::error_code error;
    std::filesystem::remove_all(log_directory_, error);
    log_directory_.clear();
  }
}

/* a string attribute of an object of an HDF5 file */
static std::string ReadStringAttribute(const H5::H5Object& object,
                                       const std::string& name) {
  H5::Attribute attribute = object.openAttribute(name);
  H5::StrType type = attribute.getStrType();
  std::string text;
  attribute.read(type, text);
  return text;
}

/* the length of a one-dimensional dataset, or the rows of a 2-D one */
static hsize_t Rows(const H5::DataSet& dataset) {
  H5::DataSpace space = dataset.getSpace();
  if(space.getSimpleExtentNdims() < 1) {
    return 0;
  }
  hsize_t dims[2] = {0, 0};
  space.getSimpleExtentDims(dims);
  return dims[0];
}

void shift::gui::Simulation::RecordLogSounds(
  H5::H5File& file, const std::vector<double>& times,
  const std::vector<double>& states) {
  std::vector<shift::core::sensor::Sound*> sounds;
  for(auto sensor : context_->get_active_sensors()) {
    if(auto sound = dynamic_cast<shift::core::sensor::Sound*>(sensor)) {
      sounds.push_back(sound);
    }
  }
  const size_t rows = times.size();
  if(sounds.empty() || rows < 2) {
    return;
  }
  /* the outputs the sounds read, each the column the log has of it and its
  value at the row */
  struct Column {
    std::vector<double> values;
    double value = 0.0;
  };
  std::map<std::string, Column> columns;
  size_t row = 0;
  const auto find = [&](const std::string& kind, const std::string& component,
                        const std::string& output) -> const double* {
    const std::string group = "/" + kind + "/" + component;
    const std::string path = group + "/" + output;
    auto column = columns.find(path);
    if(column == columns.end()) {
      column = columns.emplace(path, Column()).first;
      if(file.nameExists("/" + kind) && file.nameExists(group) &&
         file.nameExists(path)) {
        H5::DataSet dataset = file.openDataSet(path);
        std::vector<double> values(Rows(dataset));
        if(values.size() >= rows) {
          dataset.read(values.data(), H5::PredType::NATIVE_DOUBLE);
          column->second.values = std::move(values);
          column->second.value = column->second.values[row];
        }
      }
    }
    return column->second.values.empty() ? nullptr : &column->second.value;
  };
  std::vector<shift::core::force_module::tire::Base*> tires;
  for(auto module : context_->get_active_force_modules()) {
    if(auto tire =
         dynamic_cast<shift::core::force_module::tire::Base*>(module)) {
      tires.push_back(tire);
    }
  }
  for(auto sound : sounds) {
    sound->set_output_finder(find);
  }
  try {
    for(size_t r = 0; r < rows; r++) {
      if(r > 0 && !(times[r] > times[r - 1])) {
        continue;
      }
      if(r % 64 == 0) {
        ReportLoad("Making the sound", int(r), int(rows));
      }
      row = r;
      for(auto& [path, column] : columns) {
        if(!column.values.empty()) {
          column.value = column.values[r];
        }
      }
      std::copy_n(states.begin() + long(r * state_size_), state_size_,
                  context_->get_q().data());
      context_->UpdateDHVA();
      for(auto tire : tires) {
        tire->FindContact();
      }
      for(auto sound : sounds) {
        sound->UpdateOutputs(times[r], states.data() + r * state_size_);
      }
      sound_tracks_.Append(times[r]);
      std::lock_guard<std::mutex> lock(mutex_);
      RecordFlames();
    }
  } catch(const shift::core::Exception& e) {
    /* a log without what a sound needs plays without sound */
    SHIFT_WARNING("Log " + filename_ + ": no sound: " + e.what());
    sound_tracks_.Clear();
  }
  for(auto sound : sounds) {
    sound->set_output_finder({});
  }
  std::copy(initial_state_.begin(), initial_state_.end(),
            context_->get_q().data());
  context_->UpdateDHVA();
}

void shift::gui::Simulation::LoadLog(const std::string& filename) {
  ReportLoad("Unpacking the log");
  std::string error_prefix = "Log " + filename + ": ";
  H5::Exception::dontPrint();
  try {
    H5::H5File file(filename, H5F_ACC_RDONLY);
    if(!file.nameExists("/model/json")) {
      throw shift::core::Exception(
        error_prefix + "it holds no model (/model/json); it was written by an "
                       "older shift");
    }
    /* the model's files, under a temporary directory deep enough that the
    paths that climb out of the model's directory (..) stay inside it */
    std::random_device random;
    const std::filesystem::path root =
      std::filesystem::temp_directory_path() /
      ("shift-log-" + std::to_string(random()));
    log_directory_ = root.string();
    struct File {
      std::string path, original, names;
      H5::DataSet dataset;
    };
    std::vector<File> files;
    size_t depth = 0;
    if(file.nameExists("/model/files")) {
      H5::Group group = file.openGroup("/model/files");
      for(hsize_t k = 0; k < group.getNumObjs(); k++) {
        File f;
        f.dataset = group.openDataSet(group.getObjnameByIdx(k));
        f.path = ReadStringAttribute(f.dataset, "path");
        f.original = ReadStringAttribute(f.dataset, "original");
        if(f.dataset.attrExists("names")) {
          f.names = ReadStringAttribute(f.dataset, "names");
        }
        size_t up = 0;
        for(const auto& part : std::filesystem::path(f.path)) {
          if(part != "..") {
            break;
          }
          up++;
        }
        depth = std::max(depth, up);
        files.push_back(std::move(f));
      }
    }
    std::filesystem::path model_directory = root / "model";
    for(size_t k = 0; k < depth; k++) {
      model_directory /= "d";
    }
    std::filesystem::create_directories(model_directory);
    std::map<std::string, std::string> file_map;
    for(auto& f : files) {
      const std::filesystem::path destination =
        (model_directory / f.path).lexically_normal();
      std::filesystem::create_directories(destination.parent_path());
      std::vector<char> bytes(Rows(f.dataset));
      if(!bytes.empty()) {
        f.dataset.read(bytes.data(), H5::PredType::NATIVE_UINT8);
      }
      std::ofstream out(destination, std::ios::binary);
      out.write(bytes.data(), std::streamsize(bytes.size()));
      if(!out) {
        throw shift::core::Exception(error_prefix + "could not write " +
                                     destination.string());
      }
      // the model finds the file here by the names it gave it, whatever
      // its include directories (they may not exist on this computer); the
      // files those name, such as an .mtl, are beside them as they were
      std::istringstream names(f.names);
      for(std::string name; std::getline(names, name);) {
        if(!name.empty()) {
          file_map[name] = destination.string();
        }
      }
      file_map[f.original] = destination.string();
    }
    /* the model, without its loggers */
    H5::DataSet json_dataset = file.openDataSet("/model/json");
    std::string text;
    json_dataset.read(text, json_dataset.getStrType());
    Json::Value model;
    {
      Json::CharReaderBuilder builder;
      std::string errors;
      std::istringstream in(text);
      if(!Json::parseFromStream(builder, in, &model, &errors)) {
        throw shift::core::Exception(error_prefix + "its model: " + errors);
      }
    }
    /* the logger that wrote the log, for Resume: an hdf5 logger with
    checkpoints, the one of the log's name if there are several */
    log_path_ = std::filesystem::absolute(filename).lexically_normal().string();
    if(model.isMember("model_parameters") &&
       model["model_parameters"]["loggers"].isArray()) {
      const std::string name = std::filesystem::path(filename).filename();
      for(const auto& entry : model["model_parameters"]["loggers"]) {
        if(!entry.isObject() || entry.get("type", "").asString() != "hdf5" ||
           !entry.get("checkpoint", false).asBool()) {
          continue;
        }
        const std::string logfile =
          std::filesystem::path(entry.get("logfile", "").asString())
            .filename();
        if(log_logger_.isNull() || logfile == name) {
          log_logger_ = entry;
        }
      }
      if(!log_logger_.isNull()) {
        log_logger_["logfile"] = log_path_;
        log_logger_["timestamp_logfile"] = false;
      }
    }
    if(file.nameExists("/checkpoints")) {
      try {
        int index = -1;
        shift::core::checkpoint::FindLatest(filename, std::nan(""),
                                            resume_time_, index);
      } catch(const shift::core::Exception& e) {
        resume_time_ = std::nan("");
        resume_problem_ = e.what();
      }
    }
    if(model.isMember("model_parameters")) {
      model["model_parameters"].removeMember("loggers");
    }
    /* the model file the log was written from, if it is still there: by
    its path, or by its name beside the log (a log older than the path) */
    {
      std::error_code ignored;
      std::filesystem::path source;
      if(json_dataset.attrExists("path")) {
        source = ReadStringAttribute(json_dataset, "path");
      }
      if(source.empty() || !std::filesystem::is_regular_file(source, ignored)) {
        source =
          std::filesystem::absolute(filename).parent_path() /
          std::filesystem::path(ReadStringAttribute(json_dataset, "filename"))
            .filename();
      }
      log_model_file_ = std::filesystem::is_regular_file(source, ignored)
                          ? source.lexically_normal().string()
                          : std::string();
    }
    std::filesystem::path model_file =
      model_directory /
      std::filesystem::path(ReadStringAttribute(json_dataset, "filename"))
        .filename();
    model_file.replace_extension(".json");
    {
      std::ofstream out(model_file);
      Json::StreamWriterBuilder builder;
      out << Json::writeString(builder, model);
    }
    /* where the parts of the model that came from included files came
    from, by the paths they had */
    shift::core::parameter::Origins origins;
    if(json_dataset.attrExists("origins")) {
      Json::Value value;
      Json::CharReaderBuilder builder;
      std::string errors;
      std::istringstream in(ReadStringAttribute(json_dataset, "origins"));
      if(Json::parseFromStream(builder, in, &value, &errors)) {
        origins = shift::core::parameter::Origins::FromJson(value);
      }
    }
    LoadModel(model_file.string(), std::move(file_map), nullptr, &origins);

    /* the rows: q, dq and the states of free bodies */
    ReportLoad("Reading the results");
    std::vector<double> times(Rows(file.openDataSet("/time")));
    file.openDataSet("/time").read(times.data(), H5::PredType::NATIVE_DOUBLE);
    const size_t rows = times.size();
    const size_t q_count = context_->get_q_count();
    const size_t dq_count = context_->get_dq_count();
    const size_t free_count = state_size_ - q_count - dq_count;
    std::vector<double> states(rows * state_size_, 0.0);
    const std::pair<const char*, size_t> blocks[] = {
      {"q", q_count}, {"dq", dq_count}, {"free", free_count}};
    size_t offset = 0;
    for(const auto& [name, count] : blocks) {
      if(count == 0) {
        continue;
      }
      const std::string path = std::string("/states/") + name;
      if(!file.nameExists("/states") || !file.nameExists(path)) {
        throw shift::core::Exception(
          error_prefix + "it has no " + path +
          " (log_all_channels was false, or the log is older than the "
          "logging of free bodies)");
      }
      H5::DataSet dataset = file.openDataSet(path);
      hsize_t dims[2] = {0, 0};
      dataset.getSpace().getSimpleExtentDims(dims);
      if(dims[0] < rows || dims[1] != count) {
        throw shift::core::Exception(error_prefix + path + " does not match "
                                                         "the model");
      }
      std::vector<double> block(rows * count);
      H5::DataSpace file_space = dataset.getSpace();
      const hsize_t start[2] = {0, 0}, size[2] = {rows, count};
      file_space.selectHyperslab(H5S_SELECT_SET, size, start);
      H5::DataSpace memory_space(2, size);
      dataset.read(block.data(), H5::PredType::NATIVE_DOUBLE, memory_space,
                   file_space);
      for(size_t r = 0; r < rows; r++) {
        std::copy(block.begin() + r * count, block.begin() + (r + 1) * count,
                  states.begin() + r * state_size_ + offset);
      }
      offset += count;
    }

    /* the changes of the deformable terrains, row by row */
    struct TerrainRows {
      std::vector<int64_t> starts;
      std::vector<int32_t> indices;
      std::vector<float> levels;
    };
    std::vector<TerrainRows> terrain_rows(scm_views_.size());
    for(size_t v = 0; v < scm_views_.size(); v++) {
      const ScmView& view = scm_views_[v];
      const std::string path = "/terrain/" + view.scm->get_name();
      if(!file.nameExists("/terrain") || !file.nameExists(path)) {
        throw shift::core::Exception(error_prefix + "it has no " + path);
      }
      H5::Group group = file.openGroup(path);
      int64_t counts[2] = {0, 0};
      group.openAttribute("node_count").read(H5::PredType::NATIVE_INT64,
                                             counts);
      if(counts[0] != view.nx || counts[1] != view.ny) {
        throw shift::core::Exception(error_prefix + path +
                                     " does not match the grid of the model");
      }
      TerrainRows& t = terrain_rows[v];
      H5::DataSet starts = group.openDataSet("row_start");
      H5::DataSet indices = group.openDataSet("index");
      H5::DataSet levels = group.openDataSet("level");
      t.starts.resize(Rows(starts));
      t.indices.resize(Rows(indices));
      t.levels.resize(Rows(levels));
      if(t.starts.size() < rows || t.levels.size() != t.indices.size()) {
        throw shift::core::Exception(error_prefix + path + " is incomplete");
      }
      if(!t.starts.empty()) {
        starts.read(t.starts.data(), H5::PredType::NATIVE_INT64);
      }
      if(!t.indices.empty()) {
        indices.read(t.indices.data(), H5::PredType::NATIVE_INT32);
        levels.read(t.levels.data(), H5::PredType::NATIVE_FLOAT);
      }
    }

    /* the changes of the wetness sensors' cells, row by row; a log without
    them shows the bodies dry */
    struct WetRows {
      std::vector<int64_t> starts;
      std::vector<int32_t> indices;
      std::vector<float> soaks;
      std::vector<float> wet_times;
      std::vector<double> clocks; /*!< rows x grids */
    };
    std::vector<WetRows> wet_rows(wet_views_.size());
    for(size_t v = 0; v < wet_views_.size(); v++) {
      const WetView& view = wet_views_[v];
      const std::string path =
        "/wetness/" + view.sensor->FullyQualifiedName(view.sensor->get_name());
      if(!file.nameExists("/wetness") || !file.nameExists(path)) {
        SHIFT_WARNING("Log " + filename + ": it has no " + path +
                      "; the bodies are shown dry");
        continue;
      }
      H5::Group group = file.openGroup(path);
      int64_t cells = 0;
      group.openAttribute("cell_count")
        .read(H5::PredType::NATIVE_INT64, &cells);
      if(cells != view.sensor->get_cell_count()) {
        throw shift::core::Exception(error_prefix + path +
                                     " does not match the cells of the "
                                     "model");
      }
      WetRows& w = wet_rows[v];
      H5::DataSet starts = group.openDataSet("row_start");
      H5::DataSet indices = group.openDataSet("index");
      H5::DataSet soaks = group.openDataSet("soak");
      H5::DataSet wet_times = group.openDataSet("wet_time");
      H5::DataSet clocks = group.openDataSet("clock");
      w.starts.resize(Rows(starts));
      w.indices.resize(Rows(indices));
      w.soaks.resize(Rows(soaks));
      w.wet_times.resize(Rows(wet_times));
      const size_t grids = view.sensor->get_grids().size();
      w.clocks.resize(Rows(clocks) * grids);
      if(w.starts.size() < rows || w.soaks.size() != w.indices.size() ||
         w.wet_times.size() != w.indices.size() ||
         w.clocks.size() < rows * grids) {
        throw shift::core::Exception(error_prefix + path + " is incomplete");
      }
      starts.read(w.starts.data(), H5::PredType::NATIVE_INT64);
      if(!w.indices.empty()) {
        indices.read(w.indices.data(), H5::PredType::NATIVE_INT32);
        soaks.read(w.soaks.data(), H5::PredType::NATIVE_FLOAT);
        wet_times.read(w.wet_times.data(), H5::PredType::NATIVE_FLOAT);
      }
      if(!w.clocks.empty()) {
        clocks.read(w.clocks.data(), H5::PredType::NATIVE_DOUBLE);
      }
    }

    /* the outputs of the readouts' sources, each a dataset
    /<kind>/<component>/<output> of a row each; empty for the time, NaN
    (an em dash) for one the log did not record */
    std::vector<std::vector<double>> overlay_columns;
    for(const auto* readout : readouts_) {
      for(const auto& source : readout->get_sources()) {
        overlay_columns.emplace_back();
        if(source.time) {
          continue;
        }
        std::vector<double>& column = overlay_columns.back();
        const std::string path = source.LogPath();
        bool found = false;
        try {
          found = file.nameExists("/" + source.kind) &&
                  file.nameExists("/" + source.kind + "/" + source.component) &&
                  file.nameExists(path);
        } catch(const H5::Exception&) {
          found = false;
        }
        if(found) {
          H5::DataSet dataset = file.openDataSet(path);
          column.resize(Rows(dataset));
          if(!column.empty()) {
            dataset.read(column.data(), H5::PredType::NATIVE_DOUBLE);
          }
        }
        if(column.size() < rows) {
          if(!found) {
            qWarning("Overlay '%s': the log has no %s; the readout shows a "
                     "dash",
                     readout->get_name().c_str(), path.c_str());
          }
          column.resize(rows, std::nan(""));
        }
      }
    }

    /* the intensity of each light that a schedule or a map sets, which is
    the controller's value; empty for one that stays as the model has it */
    std::vector<std::vector<double>> light_columns(light_sources_.size());
    for(auto controller : context_->get_active_controllers()) {
      auto schedule =
        dynamic_cast<const shift::core::controller::Schedule*>(controller);
      if(!schedule) {
        continue;
      }
      const std::string group =
        "/controllers/" + schedule->FullyQualifiedName(schedule->get_name());
      for(size_t k = 0; k < light_sources_.size(); k++) {
        if(!schedule->Sets(light_sources_[k]->get_intensity_input()) ||
           !file.nameExists("/controllers") || !file.nameExists(group) ||
           !file.nameExists(group + "/value")) {
          continue;
        }
        H5::DataSet dataset = file.openDataSet(group + "/value");
        std::vector<double> column(Rows(dataset));
        if(column.size() >= rows && rows > 0) {
          dataset.read(column.data(), H5::PredType::NATIVE_DOUBLE);
          light_columns[k] = std::move(column);
        }
      }
    }

    /* the particles of the DEMs, row by row; a log older than their logging
    holds none, and they are shown as the model placed them */
    struct DemRows {
      H5::DataSet position, orientation, velocity, angular_velocity;
      std::vector<double> positions;
      std::vector<float> orientations, velocities, angular_velocities;
    };
    std::vector<DemRows> dem_rows(dem_views_.size());
    bool logged_particles = !dem_views_.empty();
    for(size_t v = 0; v < dem_views_.size() && logged_particles; v++) {
      const DemView& view = dem_views_[v];
      const std::string path =
        "/dem/" + view.dem->FullyQualifiedName(view.dem->get_name());
      if(!file.nameExists("/dem") || !file.nameExists(path)) {
        logged_particles = false;
        break;
      }
      H5::Group group = file.openGroup(path);
      const size_t n = view.dem->get_initial_particles().size();
      int64_t count = 0;
      group.openAttribute("particle_count")
        .read(H5::PredType::NATIVE_INT64, &count);
      std::vector<uint32_t> shapes(n);
      if(count == int64_t(n) && n > 0) {
        group.openDataSet("template_index")
          .read(shapes.data(), H5::PredType::NATIVE_UINT32);
      }
      if(count != int64_t(n) ||
         shapes != view.dem->get_initial_particles().template_index) {
        throw shift::core::Exception(error_prefix + path +
                                     " does not match the particles of the "
                                     "model");
      }
      DemRows& d = dem_rows[v];
      d.position = group.openDataSet("position");
      d.orientation = group.openDataSet("orientation");
      d.velocity = group.openDataSet("velocity");
      d.angular_velocity = group.openDataSet("angular_velocity");
      if(Rows(d.position) < rows || Rows(d.orientation) < rows ||
         Rows(d.velocity) < rows || Rows(d.angular_velocity) < rows) {
        throw shift::core::Exception(error_prefix + path + " is incomplete");
      }
      d.positions.resize(3 * n);
      d.orientations.resize(4 * n);
      d.velocities.resize(3 * n);
      d.angular_velocities.resize(3 * n);
    }
    /* row r of a dataset of rows x n x columns into values */
    const auto read_row = [](H5::DataSet& dataset, size_t r, size_t n,
                             hsize_t columns, void* values,
                             const H5::DataType& type) {
      if(n == 0) {
        return;
      }
      H5::DataSpace file_space = dataset.getSpace();
      const hsize_t start[3] = {r, 0, 0}, size[3] = {1, n, columns};
      file_space.selectHyperslab(H5S_SELECT_SET, size, start);
      H5::DataSpace memory_space(3, size);
      dataset.read(values, type, memory_space, file_space);
    };

    /* the particles of the SPH liquids, row by row; a log without them
    leaves the liquid as the fill placed it */
    std::vector<H5::DataSet> sph_rows(sph_views_.size());
    std::vector<H5::DataSet> sph_marker_rows(sph_views_.size());
    std::vector<size_t> sph_markers(sph_views_.size(), 0);
    std::vector<bool> sph_logged(sph_views_.size(), false);
    /* the waves on their still water, where logged (wave_elevation) */
    std::vector<H5::DataSet> sph_wave_rows(sph_views_.size());
    std::vector<size_t> sph_wave_cells(sph_views_.size(), 0);
    /* the fixed markers of each liquid, of its walls and terrains, which
    with the markers on its bodies of a row bound it as the ray tracer draws
    it (SphView::knot_boundaries) */
    std::vector<std::vector<qfloat16>> sph_fixed(sph_views_.size());
    std::vector<float> sph_positions;
    for(size_t v = 0; v < sph_views_.size(); v++) {
      const SphView& view = sph_views_[v];
      if(!view.fluid) {
        continue;
      }
      const std::string path =
        "/sph_fluid/" + view.fluid->FullyQualifiedName(view.fluid->get_name());
      if(!file.nameExists("/sph_fluid") || !file.nameExists(path)) {
        SHIFT_WARNING("Log " + filename + ": it holds no particles of the "
                      "liquid " + view.fluid->get_name() + " (" + path +
                      "); it is shown as the fill placed it");
        continue;
      }
      H5::Group group = file.openGroup(path);
      int64_t count = 0;
      group.openAttribute("particle_count")
        .read(H5::PredType::NATIVE_INT64, &count);
      if(count != int64_t(view.fluid->get_particle_count())) {
        throw shift::core::Exception(error_prefix + path +
                                     " does not match the particles of the "
                                     "model");
      }
      sph_rows[v] = group.openDataSet("position");
      if(Rows(sph_rows[v]) < rows) {
        throw shift::core::Exception(error_prefix + path + " is incomplete");
      }
      if(group.attrExists("body_marker_count")) {
        int64_t markers = 0;
        group.openAttribute("body_marker_count")
          .read(H5::PredType::NATIVE_INT64, &markers);
        sph_markers[v] = size_t(markers);
        sph_marker_rows[v] = group.openDataSet("body_marker_position");
        if(Rows(sph_marker_rows[v]) < rows) {
          throw shift::core::Exception(error_prefix + path +
                                       " is incomplete");
        }
      }
      const shift::core::sph::State& initial =
        view.fluid->get_initial_particles();
      for(size_t k = 0; k < initial.size(); k++) {
        if(initial.kind[k] == shift::core::sph::State::kMarker) {
          for(int c = 0; c < 3; c++) {
            sph_fixed[v].push_back(qfloat16(initial.position[k][c]));
          }
        }
      }
      for(const auto& p : view.fluid->get_terrain_markers()) {
        for(int c = 0; c < 3; c++) {
          sph_fixed[v].push_back(qfloat16(p[c]));
        }
      }
      const shift::core::sph::StillWaves* waves =
        view.fluid->get_still_waves();
      if(waves && waves->get_nx() > 0 && group.nameExists("wave_elevation")) {
        sph_wave_rows[v] = group.openDataSet("wave_elevation");
        int64_t dims[2] = {0, 0};
        group.openAttribute("wave_dims")
          .read(H5::PredType::NATIVE_INT64, dims);
        if(dims[0] != waves->get_nx() || dims[1] != waves->get_ny() ||
           Rows(sph_wave_rows[v]) < rows) {
          throw shift::core::Exception(error_prefix + path +
                                       "/wave_elevation does not match the "
                                       "waves of the model's still water, "
                                       "or is incomplete");
        }
        sph_wave_cells[v] = size_t(dims[0] * dims[1]);
      }
      sph_logged[v] = true;
      /* the fixed markers' changes, for set_liquid_leaks */
      SphView& changes = sph_views_[v];
      changes.marker_xy.clear();
      changes.marker_index.clear();
      changes.marker_z.clear();
      changes.marker_row_start.clear();
      changes.knot_rows.clear();
      if(leaks_ && group.nameExists("marker_xy")) {
        const auto read_all = [&](const char* name, auto& values,
                                  const H5::PredType& type) {
          H5::DataSet dataset = group.openDataSet(name);
          values.resize(size_t(dataset.getSpace().getSimpleExtentNpoints()));
          if(!values.empty()) {
            dataset.read(values.data(), type);
          }
        };
        read_all("marker_xy", changes.marker_xy, H5::PredType::NATIVE_FLOAT);
        read_all("marker_index", changes.marker_index,
                 H5::PredType::NATIVE_INT32);
        read_all("marker_z", changes.marker_z, H5::PredType::NATIVE_FLOAT);
        read_all("marker_row_start", changes.marker_row_start,
                 H5::PredType::NATIVE_INT64);
      }
    }

    RecordLogSounds(file, times, states);
    if(logged_particles) {
      ReportLoad("Reading the particles");
    }
    /* the tires' forces the recording holds, for the dust */
    for(DustTire& tire : dust_tires_) {
      const char* names[3] = {"normal_force", "longitudinal_force",
                              "lateral_force"};
      const std::string group =
        "/force_modules/" + tire.tire->FullyQualifiedName(tire.tire->get_name());
      for(int c = 0; c < 3; c++) {
        tire.recorded[c].clear();
      }
      bool all = file.nameExists("/force_modules") && file.nameExists(group);
      for(int c = 0; all && c < 3; c++) {
        const std::string path = group + "/" + names[c];
        if(!(all = file.nameExists(path))) {
          break;
        }
        H5::DataSet dataset = file.openDataSet(path);
        tire.recorded[c].resize(Rows(dataset));
        dataset.read(tire.recorded[c].data(), H5::PredType::NATIVE_DOUBLE);
        all = tire.recorded[c].size() >= rows;
      }
      if(!all) {
        for(int c = 0; c < 3; c++) {
          tire.recorded[c].clear();
        }
      }
      tire.recorded_tread_water.clear();
      const std::string& wet_path = tire.tread_water_path;
      if(!wet_path.empty()) {
        const std::string wet_group = wet_path.substr(0, wet_path.rfind('/'));
        if(file.nameExists("/sensors") && file.nameExists(wet_group) &&
           file.nameExists(wet_path)) {
          H5::DataSet dataset = file.openDataSet(wet_path);
          tire.recorded_tread_water.resize(Rows(dataset));
          dataset.read(tire.recorded_tread_water.data(),
                       H5::PredType::NATIVE_DOUBLE);
        }
      }
    }
    /* the bends of the plants, row by row; a log without them shows the
    plants at rest */
    struct BendRows {
      std::vector<int64_t> starts;
      std::vector<int32_t> indices;
      std::vector<float> sides, others;
    };
    std::vector<BendRows> bend_rows(bend_modules_.size());
    for(size_t v = 0; v < bend_modules_.size(); v++) {
      auto* vegetation = bend_modules_[v].vegetation;
      const std::string path =
        "/vegetation/" + vegetation->FullyQualifiedName(vegetation->get_name());
      if(!file.nameExists("/vegetation") || !file.nameExists(path)) {
        SHIFT_WARNING("Log " + filename + ": it has no " + path +
                      "; the plants are shown at rest");
        continue;
      }
      BendRows& b = bend_rows[v];
      H5::DataSet starts = file.openDataSet(path + "/row_start");
      H5::DataSet indices = file.openDataSet(path + "/index");
      H5::DataSet sides = file.openDataSet(path + "/bend_side");
      H5::DataSet others = file.openDataSet(path + "/bend_other");
      b.starts.resize(Rows(starts));
      b.indices.resize(Rows(indices));
      b.sides.resize(Rows(sides));
      b.others.resize(Rows(others));
      if(b.starts.size() < rows || b.sides.size() != b.indices.size() ||
         b.others.size() != b.indices.size()) {
        throw shift::core::Exception(error_prefix + path + " is incomplete");
      }
      starts.read(b.starts.data(), H5::PredType::NATIVE_INT64);
      if(!b.indices.empty()) {
        indices.read(b.indices.data(), H5::PredType::NATIVE_INT32);
        sides.read(b.sides.data(), H5::PredType::NATIVE_FLOAT);
        others.read(b.others.data(), H5::PredType::NATIVE_FLOAT);
      }
    }
    /* the conforming tires' outputs the recording holds, by its rows */
    std::vector<std::array<std::vector<double>, 4>> tire_rows(
      tire_views_.size());
    for(size_t v = 0; v < tire_views_.size(); v++) {
      const auto* tire = tire_views_[v].tire;
      const char* names[4] = {"deflection", "slip_angle", "normal_force",
                              "lateral_force"};
      const std::string group =
        "/force_modules/" + tire->FullyQualifiedName(tire->get_name());
      const bool held =
        file.nameExists("/force_modules") && file.nameExists(group);
      for(int c = 0; held && c < 4; c++) {
        const std::string path = group + "/" + names[c];
        if(file.nameExists(path)) {
          H5::DataSet dataset = file.openDataSet(path);
          tire_rows[v][size_t(c)].resize(Rows(dataset));
          dataset.read(tire_rows[v][size_t(c)].data(),
                       H5::PredType::NATIVE_DOUBLE);
          if(tire_rows[v][size_t(c)].size() < rows) {
            tire_rows[v][size_t(c)].clear();
          }
        }
      }
    }
    /* the ring tires' nodes the recording holds, by its rows */
    std::vector<std::vector<float>> ring_rows(tire_views_.size());
    for(size_t v = 0; v < tire_views_.size(); v++) {
      const auto* tire = tire_views_[v].tire;
      if(!tire_views_[v].ring) {
        continue;
      }
      const std::string path = "/tire/" +
                               tire->FullyQualifiedName(tire->get_name()) +
                               "/displacement";
      if(file.nameExists("/tire") &&
         file.nameExists(path.substr(0, path.rfind('/'))) &&
         file.nameExists(path)) {
        H5::DataSet dataset = file.openDataSet(path);
        const size_t values = size_t(3 * tire->get_ring()->get_node_count());
        H5::DataSpace space = dataset.getSpace();
        if(space.getSimpleExtentNpoints() == hssize_t(Rows(dataset) * values) &&
           Rows(dataset) >= rows) {
          ring_rows[v].resize(Rows(dataset) * values);
          dataset.read(ring_rows[v].data(), H5::PredType::NATIVE_FLOAT);
        }
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    for(size_t v = 0; v < tire_views_.size(); v++) {
      tire_views_[v].recorded_nodes.clear();
      if(!ring_rows[v].empty()) {
        tire_views_[v].recorded_nodes.assign(
          times_.size() * size_t(3 * tire_views_[v].tire->get_ring()->get_node_count()),
          0.f);
      }
    }
    /* by the knot points: those before the recording's have none */
    for(size_t v = 0; v < tire_views_.size(); v++) {
      for(int c = 0; c < 4; c++) {
        auto& recorded = tire_views_[v].recorded[c];
        recorded.clear();
        if(!tire_rows[v][size_t(c)].empty()) {
          recorded.assign(times_.size(), 0.0);
        }
      }
    }
    for(size_t r = 0; r < rows; r++) {
      if(!times_.empty() && !(times[r] > times_.back())) {
        continue; // a repeated time: Observe keeps the first
      }
      if(!bend_modules_.empty()) {
        knot_bends_.push_back(bend_entries_.size());
        for(size_t v = 0; v < bend_modules_.size(); v++) {
          const BendRows& b = bend_rows[v];
          if(b.starts.empty()) {
            continue;
          }
          const int64_t count =
            int64_t(bend_modules_[v].vegetation->get_plants().size());
          const int64_t end = r + 1 < b.starts.size()
                                ? b.starts[r + 1]
                                : int64_t(b.indices.size());
          for(int64_t e = b.starts[r]; e < end; e++) {
            const int32_t member = b.indices[size_t(e)];
            if(member < 0 || member >= count) {
              throw shift::core::Exception(error_prefix +
                                           "a member of /vegetation is not "
                                           "the model's");
            }
            const float side = b.sides[size_t(e)];
            const float other = b.others[size_t(e)];
            if(side != 0.f || other != 0.f) {
              bend_entries_.push_back(
                {bend_modules_[v].first + member, {side, other}});
            }
          }
        }
      }
      for(size_t v = 0; v < tire_views_.size(); v++) {
        for(int c = 0; c < 4; c++) {
          if(!tire_rows[v][size_t(c)].empty()) {
            tire_views_[v].recorded[c].push_back(tire_rows[v][size_t(c)][r]);
          }
        }
        if(!ring_rows[v].empty()) {
          const size_t values =
            size_t(3 * tire_views_[v].tire->get_ring()->get_node_count());
          const float* row = ring_rows[v].data() + r * values;
          tire_views_[v].recorded_nodes.insert(
            tire_views_[v].recorded_nodes.end(), row, row + values);
        }
      }
      if(logged_particles) {
        const size_t first = particles_.size();
        particles_.resize(first + particle_records_);
        for(size_t v = 0; v < dem_views_.size(); v++) {
          DemRows& d = dem_rows[v];
          const size_t n = dem_views_[v].dem->get_initial_particles().size();
          read_row(d.position, r, n, 3, d.positions.data(),
                   H5::PredType::NATIVE_DOUBLE);
          read_row(d.orientation, r, n, 4, d.orientations.data(),
                   H5::PredType::NATIVE_FLOAT);
          read_row(d.velocity, r, n, 3, d.velocities.data(),
                   H5::PredType::NATIVE_FLOAT);
          read_row(d.angular_velocity, r, n, 3, d.angular_velocities.data(),
                   H5::PredType::NATIVE_FLOAT);
          ParticleRecord* records =
            particles_.data() + first + dem_views_[v].record;
          for(size_t g = 0; g < n; g++) {
            for(int k = 0; k < 3; k++) {
              records[g].position[k] = d.positions[3 * g + k];
              records[g].velocity[k] = d.velocities[3 * g + k];
              records[g].angular_velocity[k] = d.angular_velocities[3 * g + k];
            }
            for(int k = 0; k < 4; k++) {
              records[g].orientation[k] = d.orientations[4 * g + k];
            }
          }
        }
      }
      for(size_t v = 0; v < sph_views_.size(); v++) {
        if(!sph_logged[v]) {
          continue;
        }
        SphView& view = sph_views_[v];
        const size_t n = view.fluid->get_particle_count();
        sph_positions.resize(3 * n);
        read_row(sph_rows[v], r, n, 3, sph_positions.data(),
                 H5::PredType::NATIVE_FLOAT);
        view.knots.emplace_back(sph_positions.begin(), sph_positions.end());
        view.knot_rows.push_back(r);
        view.fixed_boundary = sph_fixed[v];
        std::vector<qfloat16> boundary;
        const size_t m = sph_markers[v];
        if(m > 0) {
          sph_positions.resize(3 * m);
          read_row(sph_marker_rows[v], r, m, 3, sph_positions.data(),
                   H5::PredType::NATIVE_FLOAT);
          for(float v : sph_positions) {
            boundary.push_back(qfloat16(v));
          }
        }
        view.knot_boundaries.resize(view.knots.size() - 1);
        view.knot_boundaries.push_back(std::move(boundary));
        view.fixed_knots = view.knots.size();
        view.knot_waves.resize(view.knots.size() - 1);
        view.knot_waves.emplace_back();
        if(sph_wave_cells[v] > 0) {
          sph_positions.resize(sph_wave_cells[v]);
          read_row(sph_wave_rows[v], r, sph_wave_cells[v], 1,
                   sph_positions.data(), H5::PredType::NATIVE_FLOAT);
          view.knot_waves.back() =
            std::vector<qfloat16>(sph_positions.begin(), sph_positions.end());
        }
      }
      times_.push_back(times[r]);
      states_.insert(states_.end(), states.begin() + r * state_size_,
                     states.begin() + (r + 1) * state_size_);
      knot_deltas_.push_back(deltas_.size());
      // the lights as their controllers set them, else as the model has them
      for(size_t k = 0; k < light_sources_.size(); k++) {
        light_values_.push_back(light_columns[k].empty()
                                  ? scene_.lights[k].intensity
                                  : float(light_columns[k][r]));
      }
      // the outputs of the readouts, as the log recorded them
      for(size_t k = 0; k < overlay_value_count_; k++) {
        overlay_values_.push_back(
          overlay_columns[k].empty() ? times[r] : overlay_columns[k][r]);
      }
      for(size_t v = 0; v < scm_views_.size(); v++) {
        ScmView& view = scm_views_[v];
        const TerrainRows& t = terrain_rows[v];
        const int64_t end =
          r + 1 < t.starts.size() ? t.starts[r + 1] : int64_t(t.indices.size());
        for(int64_t k = t.starts[r]; k < end; k++) {
          const int32_t index = t.indices[size_t(k)];
          if(index < 0 || index >= view.nx * view.ny) {
            throw shift::core::Exception(error_prefix + "a node of /terrain/" +
                                         view.scm->get_name() +
                                         " is beyond the grid");
          }
          float& level = view.worker[size_t(index)];
          const float after = t.levels[size_t(k)];
          if(level != after) {
            deltas_.push_back({int32_t(v), index, level, after});
            level = after;
          }
        }
      }
      if(!wet_views_.empty()) {
        knot_wet_deltas_.push_back(wet_deltas_.size());
        wet_clocks_.resize(wet_clocks_.size() + scene_.wet_grids.size(), 0.f);
        float* clocks =
          wet_clocks_.data() + wet_clocks_.size() - scene_.wet_grids.size();
        for(size_t v = 0; v < wet_views_.size(); v++) {
          WetView& view = wet_views_[v];
          const WetRows& w = wet_rows[v];
          if(w.starts.empty()) {
            continue;
          }
          const size_t grids = view.sensor->get_grids().size();
          for(size_t g = 0; g < grids; g++) {
            clocks[size_t(view.first_grid) + g] = float(w.clocks[r * grids + g]);
          }
          const int64_t end = r + 1 < w.starts.size()
                                ? w.starts[r + 1]
                                : int64_t(w.indices.size());
          for(int64_t c = w.starts[r]; c < end; c++) {
            const int32_t cell = w.indices[size_t(c)];
            if(cell < 0 || cell >= view.sensor->get_cell_count()) {
              throw shift::core::Exception(error_prefix +
                                           "a cell of /wetness is beyond "
                                           "the grids");
            }
            float* state = view.worker.data() + 2 * size_t(cell);
            const float soak = w.soaks[size_t(c)];
            const float wet_time = w.wet_times[size_t(c)];
            if(state[0] != soak || state[1] != wet_time) {
              wet_deltas_.push_back({view.first + cell,
                                     {state[0], state[1]},
                                     {soak, wet_time}});
              state[0] = soak;
              state[1] = wet_time;
            }
          }
        }
      }
      const size_t k = times_.size() - 1;
      RaiseDust(times_[k > 0 ? k - 1 : 0], times_[k],
                states_.data() + k * state_size_, knot_deltas_[k], long(r));
    }
  } catch(H5::Exception& e) {
    throw shift::core::Exception(error_prefix + e.getDetailMsg());
  }
  if(particle_records_ > 0 && particles_.empty()) {
    SHIFT_WARNING("Log " + filename + ": it holds no particles of the DEM "
                  "(/dem); they are shown as the model placed them");
  }
  if(has_results()) {
    std::lock_guard<std::mutex> lock(mutex_);
    shown_time_ = times_.front();
  }
  log_results_ = true;
  ShowTime(shown_time_);
}

// --------------------------------------------------------------- resume

bool shift::gui::Simulation::is_resumable() {
  if(!context_ || !log_results_ || log_logger_.isNull() || is_computing()) {
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  return !std::isnan(resume_time_) && !times_.empty() &&
         times_.back() < get_end_time();
}

double shift::gui::Simulation::get_resume_time() {
  std::lock_guard<std::mutex> lock(mutex_);
  return resume_time_;
}

std::string shift::gui::Simulation::ResumeRefusal() {
  if(!resume_problem_.empty()) {
    return resume_problem_;
  }
  if(log_path_.empty()) {
    return "";
  }
  if(::access(log_path_.c_str(), W_OK) != 0) {
    return "the log " + log_path_ + " is read-only";
  }
  /* HDF5 locks a file it writes for as long as it has it open */
  const int fd = ::open(log_path_.c_str(), O_RDONLY);
  if(fd < 0) {
    return "the log " + log_path_ + " cannot be opened";
  }
  const bool locked = ::flock(fd, LOCK_EX | LOCK_NB) != 0;
  if(!locked) {
    ::flock(fd, LOCK_UN);
  }
  ::close(fd);
  if(locked) {
    return "another program has the log " + log_path_ +
           " open (a shift-cli still writing it?)";
  }
  return "";
}

bool shift::gui::Simulation::Resume(std::string& error) {
  if(!is_resumable()) {
    error = "the results are not those of an unfinished log with a "
            "checkpoint";
    return false;
  }
  error = ResumeRefusal();
  if(!error.empty()) {
    return false;
  }
  JoinWorker();
  EndResume();
  /* the core path of shift-cli --restart: the restart set, then the log's
  logger started, which continues the log in place from the checkpoint */
  try {
    context_->set_restart(log_path_, std::nan(""));
    Json::Value json = log_logger_;
    auto logger = shift::core::Factory<shift::core::logger::Base>::get()->Create(
      json["type"].asString());
    if(!logger) {
      throw shift::core::Exception("no logger of type " +
                                   json["type"].asString());
    }
    logger->ReadJSON(json);
    context_->StartLogger(*logger);
    resume_logger_ = std::move(logger);
  } catch(const std::exception& e) {
    context_->set_restart("", std::nan(""));
    resume_logger_.reset();
    error = e.what();
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  computing_ = true;
  stop_requested_ = false;
  error_.clear();
  replay_until_ = times_.empty() ? -HUGE_VAL : times_.back();
  replay_differed_ = false;
  run_start_time_ = context_->get_restart_time();
  wall_start_ = WallTime();
  real_time_factor_ = 0.0;
  worker_ = std::thread(&Simulation::Work, this);
  return true;
}

void shift::gui::Simulation::EndResume() {
  if(!resume_logger_) {
    return;
  }
  context_->StopLogger(*resume_logger_);
  resume_logger_.reset();
  context_->set_restart("", std::nan(""));
  double time = std::nan("");
  try {
    int index = -1;
    shift::core::checkpoint::FindLatest(log_path_, std::nan(""), time, index);
  } catch(const shift::core::Exception&) {
    time = std::nan("");
  }
  std::lock_guard<std::mutex> lock(mutex_);
  resume_time_ = time;
}

} // namespace gui
} // namespace shift

void shift::gui::Simulation::FindBendItems() {
  bend_modules_.clear();
  bend_items_.clear();
  bend_item_of_.clear();
  member_item_.clear();
  int total = 0;
  for(auto module : context_->get_active_force_modules()) {
    auto vegetation =
      dynamic_cast<shift::core::force_module::Vegetation*>(module);
    if(!vegetation) {
      continue;
    }
    bend_modules_.push_back({vegetation, total});
    total += int(vegetation->get_plants().size());
  }
  member_item_.assign(size_t(total), -1);
  bend_shown_.assign(2 * size_t(total), 0.f);
  if(bend_modules_.empty()) {
    return;
  }
  /* from a log, the members it lists; a module it has no log of bends
  none */
  std::vector<uint8_t> listed(size_t(total), log_path_.empty() ? 1 : 0);
  if(!log_path_.empty()) {
    try {
      H5::H5File file(log_path_, H5F_ACC_RDONLY);
      for(const auto& module : bend_modules_) {
        const std::string path =
          "/vegetation/" +
          module.vegetation->FullyQualifiedName(module.vegetation->get_name());
        if(!file.nameExists("/vegetation") || !file.nameExists(path)) {
          continue;
        }
        H5::DataSet index = file.openDataSet(path + "/index");
        std::vector<int32_t> ids(Rows(index));
        if(!ids.empty()) {
          index.read(ids.data(), H5::PredType::NATIVE_INT32);
        }
        const size_t count = module.vegetation->get_plants().size();
        for(int32_t id : ids) {
          if(id >= 0 && size_t(id) < count) {
            listed[size_t(module.first + id)] = 1;
          }
        }
      }
    } catch(H5::Exception&) {
      SHIFT_WARNING("Log " + log_path_ + ": its bends of the plants cannot "
                    "be read; the plants are drawn at rest");
    }
  }
  /* the items of the members listed, and all of their members */
  for(const auto& module : bend_modules_) {
    const auto& plants = module.vegetation->get_plants();
    for(size_t i = 0; i < plants.size(); i++) {
      if(listed[size_t(module.first) + i]) {
        bend_item_of_.try_emplace({plants[i].scenery, plants[i].item},
                                  int(bend_item_of_.size()));
      }
    }
  }
  bend_items_.resize(bend_item_of_.size());
  for(const auto& module : bend_modules_) {
    const auto& plants = module.vegetation->get_plants();
    for(size_t i = 0; i < plants.size(); i++) {
      auto found = bend_item_of_.find({plants[i].scenery, plants[i].item});
      if(found == bend_item_of_.end()) {
        continue;
      }
      BendItem& item = bend_items_[size_t(found->second)];
      item.members.push_back(module.first + int(i));
      item.local.push_back(plants[i].local);
      member_item_[size_t(module.first) + i] = found->second;
    }
  }
}

void shift::gui::Simulation::AddBendMeshes(
  const std::vector<std::vector<std::vector<int>>>& variant_meshes,
  std::vector<std::vector<int>>& mesh_bodies,
  std::vector<std::vector<SceneInstance>>& mesh_placements) {
  if(bend_items_.empty()) {
    return;
  }
  auto& sceneries = context_->get_scenery();
  size_t copied = 0;
  for(const auto& [key, index] : bend_item_of_) {
    BendItem& bend = bend_items_[size_t(index)];
    const auto& scenery = sceneries[size_t(key.first)];
    const auto& item = scenery->get_items()[size_t(key.second)];
    if(item.variant < 0 ||
       size_t(item.variant) >= variant_meshes[size_t(key.first)].size()) {
      continue;
    }
    /* how far a member may carry the mesh: its length and blend */
    double reach = 0.0;
    for(const auto& member : bend.local) {
      reach = std::max(reach, member.length + member.blend_radius);
      /* and its lobes, and the falloff beyond them */
      const double width =
        member.blend_radius - (member.radius < member.blend_radius
                                 ? member.radius
                                 : 0.5 * member.blend_radius);
      for(const auto& lobe : member.lobes) {
        ksl_vec3_t from;
        ksl_subtract_vv(&lobe.center, &member.base, &from);
        reach = std::max(reach, ksl_vec3_l2norm(&from) + lobe.radius + width);
      }
    }
    for(int source : variant_meshes[size_t(key.first)][size_t(item.variant)]) {
      SceneMesh mesh = scene_.meshes[size_t(source)];
      mesh.bendable = true;
      mesh.lods.clear();
      for(int c = 0; c < 3; c++) {
        mesh.bounds_min.at[c] -= float(reach);
        mesh.bounds_max.at[c] += float(reach);
      }
      /* the vertices a member moves: within its blend, past its base */
      std::vector<uint32_t> moving;
      for(size_t v = 0; v < mesh.vertices.size(); v++) {
        const float* p = mesh.vertices[v].position;
        const ksl_vec3_t x = ksl_vec3(p[0], p[1], p[2]);
        for(const auto& member : bend.local) {
          ksl_vec3_t r;
          ksl_subtract_vv(&x, &member.base, &r);
          if(ksl_dot_vv(&r, &member.axis) > 0.0 &&
             shift::core::vegetation::Weight(member, x) > 0.0) {
            moving.push_back(uint32_t(v));
            break;
          }
        }
      }
      const int m = int(scene_.meshes.size());
      scene_.meshes.push_back(std::move(mesh));
      mesh_bodies.emplace_back();
      mesh_placements.emplace_back();
      SceneInstance placed;
      placed.body_index = 0;
      placed.placement = ToPose(item.pose);
      placed.scale = float(item.scale);
      placed.mesh_index = m;
      mesh_placements.back().push_back(placed);
      bend.meshes.push_back(m);
      bend.moving.push_back(std::move(moving));
      copied++;
    }
  }
  SHIFT_INFO("Drawing " + std::to_string(bend_items_.size()) +
             " items of scenery as they bend, as " + std::to_string(copied) +
             " meshes of their own");
}

void shift::gui::Simulation::RecordBends(bool knot) {
  // worker thread, under the lock
  if(bend_modules_.empty()) {
    return;
  }
  if(knot) {
    knot_bends_.push_back(bend_entries_.size());
  } else if(!knot_bends_.empty()) {
    // the same knot again: its bends as they are now
    bend_entries_.resize(knot_bends_.back());
  } else {
    return;
  }
  for(const auto& module : bend_modules_) {
    const size_t count = module.vegetation->get_plants().size();
    for(size_t i = 0; i < count; i++) {
      if(!module.vegetation->is_active(i)) {
        continue;
      }
      const double* bend = module.vegetation->get_bend(i);
      if(bend[0] == 0.0 && bend[1] == 0.0) {
        continue;
      }
      bend_entries_.push_back(
        {module.first + int32_t(i), {float(bend[0]), float(bend[1])}});
    }
  }
}

void shift::gui::Simulation::ShowBends(size_t i0, size_t i1, double p) {
  if(bend_items_.empty() || knot_bends_.empty()) {
    return;
  }
  std::vector<float> shown(bend_shown_.size(), 0.f);
  const auto add = [&](size_t k, float weight) {
    if(k >= knot_bends_.size() || weight == 0.f) {
      return;
    }
    const size_t end = k + 1 < knot_bends_.size() ? knot_bends_[k + 1]
                                                  : bend_entries_.size();
    for(size_t e = knot_bends_[k]; e < end; e++) {
      const BendEntry& entry = bend_entries_[e];
      const size_t m = size_t(entry.member);
      if(2 * m + 1 < shown.size()) {
        shown[2 * m] += weight * entry.bend[0];
        shown[2 * m + 1] += weight * entry.bend[1];
      }
    }
  };
  if(i1 > i0) {
    add(i0, float(1.0 - p));
    add(i1, float(p));
  } else {
    add(i1, 1.f);
  }
  for(size_t m = 0; m < member_item_.size(); m++) {
    if(shown[2 * m] != bend_shown_[2 * m] ||
       shown[2 * m + 1] != bend_shown_[2 * m + 1]) {
      if(member_item_[m] >= 0) {
        bend_items_[size_t(member_item_[m])].changed = true;
      }
    }
  }
  bend_shown_ = std::move(shown);
}

void shift::gui::Simulation::TakeBendUpdates(std::vector<BendUpdate>& updates,
                                             bool all) {
  updates.clear();
  for(auto& item : bend_items_) {
    if(!item.changed && !all) {
      continue;
    }
    item.changed = false;
    /* the members' center lines as shown, in the meshes' coordinates */
    std::vector<shift::core::vegetation::Curve> curves(item.local.size());
    bool bent = false;
    for(size_t k = 0; k < item.local.size(); k++) {
      const size_t m = size_t(item.members[k]);
      shift::core::vegetation::MakeCurve(item.local[k], bend_shown_[2 * m],
                                         bend_shown_[2 * m + 1], curves[k]);
      bent = bent || curves[k].angle > 0.0;
    }
    for(size_t j = 0; j < item.meshes.size(); j++) {
      const SceneMesh& mesh = scene_.meshes[size_t(item.meshes[j])];
      BendUpdate update;
      update.mesh = item.meshes[j];
      update.vertices = mesh.vertices;
      const std::vector<uint32_t>& moving = item.moving[j];
      if(bent) {
        /* each vertex moved by the smooth field of the bends, and its
        normal by the field's Jacobian J: J^-T n, as the cofactors of J
        times n */
#pragma omp parallel for schedule(static)
        for(size_t k = 0; k < moving.size(); k++) {
          Vertex& vertex = update.vertices[moving[k]];
          const ksl_vec3_t x = ksl_vec3(vertex.position[0], vertex.position[1],
                                        vertex.position[2]);
          ksl_vec3_t moved, jacobian[3];
          shift::core::vegetation::DeformJacobian(item.local, curves, x, 1e-4,
                                                  moved, jacobian);
          ksl_vec3_t cofactor[3];
          ksl_cross_vv(&jacobian[1], &jacobian[2], &cofactor[0]);
          ksl_cross_vv(&jacobian[2], &jacobian[0], &cofactor[1]);
          ksl_cross_vv(&jacobian[0], &jacobian[1], &cofactor[2]);
          ksl_vec3_t normal = ksl_vec3(0.0, 0.0, 0.0);
          for(int c = 0; c < 3; c++) {
            ksl_axpy_vv(double(vertex.normal[c]), &cofactor[c], &normal);
          }
          const double length = ksl_vec3_l2norm(&normal);
          for(int c = 0; c < 3; c++) {
            vertex.position[c] = float(moved.at[c]);
            if(length > 0.0) {
              vertex.normal[c] = float(normal.at[c] / length);
            }
          }
        }
      }
      updates.push_back(std::move(update));
    }
  }
}
