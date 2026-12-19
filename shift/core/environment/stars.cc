#include "shift/core/environment/stars.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>

#include "ksl/matrix.h"
#include "shift/core/exception.h"

static const double kDegree = M_PI / 180.0;
static const double kAstronomicalUnit = 1.495978707e11;            // m
static const double kParsec = kAstronomicalUnit * 648000.0 / M_PI; // m
static const double kLightYear = 9.4607304725808e15;               // m
// stars closer to the observer than this (pc) are left out (Stars)
static const double kNearest = 0.01;

void shift::core::environment::Observer::DeclareParameters() {
  DeclareParameter("center", &center_,
                   "\"Sun\" (default), \"SSB\" or \"Earth\", or a star of "
                   "the catalog by its proper name (\"Sirius\") or Hipparcos "
                   "number (\"HIP 32349\")",
                   false);
  DeclareParameter("frame", &frame_,
                   "frame of position: \"ICRS\" (default), \"ECLIPJ2000\" or "
                   "\"GALACTIC\"",
                   false);
  DeclareParameter("position", &position_,
                   "position of the observer relative to center, in frame "
                   "and units; defaults to [0, 0, 0]",
                   false);
  DeclareParameter("units", &units_,
                   "units of position: \"m\" (default), \"km\", \"au\", "
                   "\"ly\" or \"pc\"",
                   false);
}

static double UnitLength(const std::string& units) {
  if(units == "m") {
    return 1.0;
  }
  if(units == "km") {
    return 1e3;
  }
  if(units == "au") {
    return kAstronomicalUnit;
  }
  if(units == "ly") {
    return kLightYear;
  }
  if(units == "pc") {
    return kParsec;
  }
  return 0.0;
}

void shift::core::environment::Observer::Check() const {
  const std::string prefix = "environment: stars: observer: ";
  if(UnitLength(units_) == 0.0) {
    throw shift::core::Exception(prefix + "units must be \"m\", \"km\", "
                                 "\"au\", \"ly\" or \"pc\", not \"" +
                                 units_ + "\"");
  }
  FrameToIcrs(frame_);
}

void shift::core::environment::Stars::DeclareParameters() {
  DeclareParameter("catalog", &catalog_,
                   "the stars: a table of the HYG database or of AT-HYG, "
                   "next to the model or in an include directory; defaults "
                   "to the HYG database the build downloads",
                   false);
  DeclareParameter("epoch", &epoch_,
                   "date and time of the sky, \"2026-12-18\", "
                   "\"2026-12-18T06:30:00\" or \"J2000.0\" (the default)",
                   false);
  DeclareParameter("observer", &observer_,
                   "where the stars are seen from (see environment::Observer); "
                   "defaults to the Sun",
                   false);
  DeclareParameter("orientation", &orientation_,
                   "quaternion [x, y, z, w] of the turn from the inertial "
                   "frame to the observer's frame; defaults to the identity",
                   false);
  DeclareParameter("magnitude_limit", &magnitude_limit_,
                   "faintest apparent magnitude drawn, defaults to 8", false);
  DeclareParameter("brightness", &brightness_,
                   "factor of the light of the stars, defaults to 1", false);
}

void shift::core::environment::Stars::Check() const {
  const std::string prefix = "environment: stars: ";
  JulianEpoch(epoch_);
  observer_.Check();
  if(!(brightness_ >= 0.0)) {
    throw shift::core::Exception(prefix + "brightness must not be negative");
  }
  const ksl_quaternion_t& q = orientation_;
  if(!(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w > 0.0)) {
    throw shift::core::Exception(prefix + "orientation must not be zero");
  }
}

/* the fields of one line of comma separated values, quotes taken off */
static void SplitCsv(const std::string& line, std::vector<std::string>& out) {
  out.clear();
  std::string field;
  bool quoted = false;
  for(char c : line) {
    if(c == '"') {
      quoted = !quoted;
    } else if(c == ',' && !quoted) {
      out.push_back(field);
      field.clear();
    } else if(c != '\r') {
      field.push_back(c);
    }
  }
  out.push_back(field);
}

std::vector<shift::core::environment::CatalogStar>
shift::core::environment::ReadStarCatalog(const std::string& path) {
  const std::string prefix = "star catalog " + path + ": ";
  std::ifstream file(path);
  if(!file) {
    throw shift::core::Exception(prefix + "can't be read");
  }
  std::string line;
  std::vector<std::string> fields;
  if(!std::getline(file, line)) {
    throw shift::core::Exception(prefix + "is empty");
  }
  SplitCsv(line, fields);
  auto column = [&](const char* name, const char* other) {
    for(size_t i = 0; i < fields.size(); i++) {
      if(fields[i] == name || (other && fields[i] == other)) {
        return int(i);
      }
    }
    return -1;
  };
  const int x = column("x", "x0");
  const int y = column("y", "y0");
  const int z = column("z", "z0");
  const int vx = column("vx", nullptr);
  const int vy = column("vy", nullptr);
  const int vz = column("vz", nullptr);
  const int mag = column("mag", nullptr);
  const int ci = column("ci", nullptr);
  const int hip = column("hip", nullptr);
  const int proper = column("proper", nullptr);
  if(x < 0 || y < 0 || z < 0 || mag < 0) {
    throw shift::core::Exception(
      prefix + "needs the columns x, y, z (or x0, y0, z0) and mag of the HYG "
               "database");
  }
  auto number = [&](int i, double otherwise) {
    if(i < 0 || size_t(i) >= fields.size() || fields[size_t(i)].empty()) {
      return otherwise;
    }
    char* end = nullptr;
    const double value = std::strtod(fields[size_t(i)].c_str(), &end);
    return end == fields[size_t(i)].c_str() ? otherwise : value;
  };
  std::vector<CatalogStar> stars;
  while(std::getline(file, line)) {
    if(line.empty()) {
      continue;
    }
    SplitCsv(line, fields);
    const double m = number(mag, NAN);
    const double px = number(x, NAN), py = number(y, NAN),
                 pz = number(z, NAN);
    if(!std::isfinite(m) || !std::isfinite(px) || !std::isfinite(py) ||
       !std::isfinite(pz)) {
      continue;
    }
    CatalogStar s;
    s.position[0] = float(px);
    s.position[1] = float(py);
    s.position[2] = float(pz);
    s.velocity[0] = float(number(vx, 0.0));
    s.velocity[1] = float(number(vy, 0.0));
    s.velocity[2] = float(number(vz, 0.0));
    s.magnitude = float(m);
    // a star without a color index: about the Sun's
    s.color_index = float(number(ci, 0.65));
    s.hip = uint32_t(std::max(number(hip, 0.0), 0.0));
    if(proper >= 0 && size_t(proper) < fields.size()) {
      s.name = fields[size_t(proper)];
    }
    stars.push_back(s);
  }
  return stars;
}

/* days from the start of the Julian period to the noon starting the
 * Gregorian date (Meeus, "Astronomical algorithms", chapter 7) */
static double JulianDay(int year, int month, int day) {
  if(month <= 2) {
    year -= 1;
    month += 12;
  }
  const int a = year / 100;
  const int b = 2 - a + a / 4;
  return std::floor(365.25 * (year + 4716)) +
         std::floor(30.6001 * (month + 1)) + day + b - 1524.5;
}

double shift::core::environment::JulianEpoch(const std::string& text) {
  const std::string error =
    "environment: stars: epoch \"" + text +
    "\" is not a date \"2026-12-18\", a date and time \"2026-12-18T06:30:00\" "
    "or a Julian epoch \"J2000.0\"";
  if(!text.empty() && text[0] == 'J') {
    char* end = nullptr;
    const double epoch = std::strtod(text.c_str() + 1, &end);
    if(end == text.c_str() + 1 || *end != '\0') {
      throw shift::core::Exception(error);
    }
    return epoch;
  }
  int year = 0, month = 0, day = 0, hour = 0, minute = 0;
  double second = 0.0;
  int read = 0;
  const int n = std::sscanf(text.c_str(), "%d-%d-%d%n", &year, &month, &day,
                            &read);
  if(n != 3 || month < 1 || month > 12 || day < 1 || day > 31) {
    throw shift::core::Exception(error);
  }
  const char* rest = text.c_str() + read;
  if(*rest != '\0') {
    int more = 0;
    if(std::sscanf(rest, "T%d:%d:%lf%n", &hour, &minute, &second, &more) !=
         3 ||
       rest[more] != '\0' || hour < 0 || hour > 24 || minute < 0 ||
       minute > 59 || second < 0.0 || second >= 61.0) {
      throw shift::core::Exception(error);
    }
  }
  const double jd = JulianDay(year, month, day) +
                    (hour + (minute + second / 60.0) / 60.0) / 24.0;
  return 2000.0 + (jd - 2451545.0) / 365.25;
}

ksl_mat3x3_t shift::core::environment::FrameToIcrs(const std::string& frame) {
  if(frame == "ICRS") {
    return ksl_mat3x3(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
  }
  if(frame == "ECLIPJ2000") {
    // the ICRS is the ecliptic frame turned about x by the obliquity
    const double e = 84381.448 / 3600.0 * kDegree;
    const double c = std::cos(e), s = std::sin(e);
    return ksl_mat3x3(1.0, 0.0, 0.0, 0.0, c, -s, 0.0, s, c);
  }
  if(frame == "GALACTIC") {
    // the transpose of the ICRS to galactic matrix of the Hipparcos
    // catalogue (ESA 1997, volume 1, section 1.5.3)
    return ksl_mat3x3(-0.0548755604162154, 0.4941094278755837,
                      -0.8676661490190047, -0.8734370902348850,
                      -0.4448296299600112, -0.1980763734312015,
                      -0.4838350155487132, 0.7469822444972189,
                      0.4559837761750669);
  }
  throw shift::core::Exception("environment: stars: observer: frame must be "
                               "\"ICRS\", \"ECLIPJ2000\" or \"GALACTIC\", "
                               "not \"" +
                               frame + "\"");
}

ksl_vec3f_t shift::core::environment::StarColor(double color_index) {
  const double bv = std::clamp(color_index, -0.4, 2.0);
  double t = 4600.0 * (1.0 / (0.92 * bv + 1.7) + 1.0 / (0.92 * bv + 0.62));
  t = std::clamp(t, 1667.0, 25000.0);
  const double t1 = 1e3 / t, t2 = t1 * t1, t3 = t2 * t1;
  const double x =
    t <= 4000.0 ? -0.2661239 * t3 - 0.2343589 * t2 + 0.8776956 * t1 + 0.179910
                : -3.0258469 * t3 + 2.1070379 * t2 + 0.2226347 * t1 + 0.240390;
  const double x2 = x * x, x3 = x2 * x;
  const double y =
    t <= 2222.0
      ? -1.1063814 * x3 - 1.34811020 * x2 + 2.18555832 * x - 0.20219683
      : (t <= 4000.0
           ? -0.9549476 * x3 - 1.37418593 * x2 + 2.09137015 * x - 0.16748867
           : 3.0817580 * x3 - 5.87338670 * x2 + 3.75112997 * x - 0.37001483);
  // XYZ of luminance Y = 1, then linear sRGB (IEC 61966-2-1)
  const double cx = x / y, cy = 1.0, cz = (1.0 - x - y) / y;
  const double r = 3.2404542 * cx - 1.5371385 * cy - 0.4985314 * cz;
  const double g = -0.9692660 * cx + 1.8760108 * cy + 0.0415560 * cz;
  const double b = 0.0556434 * cx - 0.2040259 * cy + 1.0572252 * cz;
  // colors outside the gamut of sRGB: their negative primaries left out,
  // the luminance kept
  const double cr = std::max(r, 0.0), cg = std::max(g, 0.0),
               cb = std::max(b, 0.0);
  const double luminance = 0.2126729 * cr + 0.7151522 * cg + 0.0721750 * cb;
  return ksl_vec3f(float(cr / luminance), float(cg / luminance),
                   float(cb / luminance));
}

/* the number of the Hipparcos catalog in a center "HIP 32349", 0 if none */
static uint32_t HipparcosNumber(const std::string& center) {
  if(center.size() < 5 || center.compare(0, 4, "HIP ") != 0) {
    return 0;
  }
  char* end = nullptr;
  const unsigned long n = std::strtoul(center.c_str() + 4, &end, 10);
  return *end == '\0' ? uint32_t(n) : 0;
}

std::vector<shift::core::environment::ApparentStar>
shift::core::environment::SeeStars(const Stars& stars,
                                   const std::vector<CatalogStar>& catalog) {
  const Observer& observer = stars.get_observer();
  const double years = JulianEpoch(stars.get_epoch()) - 2000.0;
  // the observer's frame to the ICRS, and the inertial frame to the
  // observer's frame
  const ksl_mat3x3_t frame = FrameToIcrs(observer.get_frame());
  ksl_quaternion_t q = stars.get_orientation();
  ksl_mat3x3_t inertial;
  ksl_quaternion_toMat3x3(&q, &inertial);

  // the observer, in pc in the ICRS from the Sun
  ksl_vec3_t center = ksl_vec3(0.0, 0.0, 0.0);
  const std::string& name = observer.get_center();
  if(name != "Sun" && name != "SSB" && name != "Earth") {
    const uint32_t hip = HipparcosNumber(name);
    const CatalogStar* found = nullptr;
    for(const CatalogStar& s : catalog) {
      if((hip != 0 && s.hip == hip) || (hip == 0 && s.name == name)) {
        found = &s;
        break;
      }
    }
    if(!found) {
      throw shift::core::Exception("environment: stars: observer: center \"" +
                                   name + "\" is not a star of the catalog");
    }
    for(int k = 0; k < 3; k++) {
      center.at[k] =
        double(found->position[k]) + double(found->velocity[k]) * years;
    }
  }
  ksl_vec3_t offset = observer.get_position();
  ksl_product_av(UnitLength(observer.get_units()) / kParsec, &offset, &offset);
  ksl_vec3_t from;
  ksl_product_drv(&frame, &offset, &from);
  ksl_vec3_t eye = ksl_vec3(center.x + from.x, center.y + from.y,
                            center.z + from.z);

  const double limit = stars.get_magnitude_limit();
  std::vector<ApparentStar> seen;
  for(const CatalogStar& s : catalog) {
    ksl_vec3_t r;
    for(int k = 0; k < 3; k++) {
      r.at[k] = double(s.position[k]) + double(s.velocity[k]) * years -
                eye.at[k];
    }
    const double distance = ksl_vec3_l2norm(&r);
    if(!(distance >= kNearest)) {
      continue;
    }
    // its distance from the Sun at J2000, to which its magnitude belongs
    const double from_sun =
      std::sqrt(double(s.position[0]) * s.position[0] +
                double(s.position[1]) * s.position[1] +
                double(s.position[2]) * s.position[2]);
    const double m =
      double(s.magnitude) +
      (from_sun > 0.0 ? 5.0 * std::log10(distance / from_sun) : 0.0);
    if(!(m <= limit)) {
      continue;
    }
    ksl_product_av(1.0 / distance, &r, &r);
    // ICRS to the observer's frame, then to the inertial frame
    ksl_vec3_t in_frame, in_inertial;
    ksl_product_drinvv(&frame, &r, &in_frame);
    ksl_product_drinvv(&inertial, &in_frame, &in_inertial);
    ApparentStar a;
    a.direction = ksl_vec3f(float(in_inertial.x), float(in_inertial.y),
                            float(in_inertial.z));
    a.magnitude = float(m);
    a.color = StarColor(s.color_index);
    seen.push_back(a);
  }
  std::stable_sort(seen.begin(), seen.end(),
                   [](const ApparentStar& a, const ApparentStar& b) {
                     return a.magnitude < b.magnitude;
                   });
  return seen;
}
