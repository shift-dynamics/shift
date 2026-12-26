#include "shift/core/sensor/tire_sound.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>

#include "shift/core/assembly.h"
#include "shift/core/checkpoint.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/factory.h"
#include "shift/core/force_module/tire/base.h"
#include "shift/core/terrain/base.h"
#include "shift/core/terrain/basic.h"

bool shift::core::sensor::TireSound::registered_ =
  shift::core::Factory<shift::core::sensor::Base>::get()->RegisterModule(
    "tire_sound", shift::core::sensor::TireSound::Create);

std::unique_ptr<shift::core::sensor::TireSound>
shift::core::sensor::TireSound::Create() {
  return std::make_unique<shift::core::sensor::TireSound>();
}

void shift::core::sensor::TireSound::DeclareParameters() {
  shift::core::sensor::Sound::DeclareParameters();
  shift::core::sound::TireVoice& v = voice_;
  DeclareParameter("tire", &tire_name_,
                   "the tire force module of the sensor's assembly", true);
  DeclareParameter("reference_load", &reference_load_,
                   "the tire's static load (N), at which the rolling noise "
                   "and the squeal have their levels; defaults to 3500",
                   false);
  DeclareParameter("profile_spacing", &profile_spacing_,
                   "spacing (m) of the heights of the surface along the "
                   "contact's path; defaults to 0.004",
                   false);
  DeclareParameter("patch_length", &patch_length_,
                   "length of the contact patch (m), over which the tread "
                   "averages the profile; defaults to 0.12",
                   false);
  DeclareParameter("rolling_level", &v.rolling_level,
                   "rolling noise at 100 km/h and the reference load (Pa at "
                   "1 m); defaults to 0.35",
                   false);
  DeclareParameter("rolling_power", &v.rolling_power,
                   "power of the speed of the rolling noise; defaults to 3.5",
                   false);
  DeclareParameter("rolling_frequency", &v.rolling_frequency,
                   "centre of the rolling noise's band (Hz); defaults to 900",
                   false);
  DeclareParameter("squeal_level", &v.squeal_level,
                   "full squeal (Pa at 1 m); defaults to 1.2", false);
  DeclareParameter("squeal_slip", &v.squeal_slip,
                   "sliding speed of the tread (m/s) from which the tire "
                   "squeals, fully at four times it; defaults to 1",
                   false);
  DeclareParameter("squeal_frequency", &v.squeal_frequency,
                   "pitch of the squeal (Hz); defaults to 1100", false);
  DeclareParameter("impact_gain", &v.impact_gain,
                   "sound pressure at 1 m per unit vertical acceleration of "
                   "the tread (Pa s^2/m), rho A / (4 pi) of the patch's area "
                   "A; defaults to 0.002",
                   false);
  DeclareParameter("cavity_frequency", &v.cavity_frequency,
                   "ring of the tire's air cavity (Hz); defaults to 230",
                   false);
  DeclareParameter("cavity_q", &v.cavity_q,
                   "quality of the cavity's ring; defaults to 8", false);
  DeclareParameter("cavity_share", &v.cavity_share,
                   "share of the impacts heard through the cavity's ring; "
                   "defaults to 0.5",
                   false);
}

void shift::core::sensor::TireSound::Connect() {
  shift::core::sensor::Sound::Connect();
  tire_ = nullptr;
  if(parent_assembly_ptr_) {
    for(const auto& module : parent_assembly_ptr_->get_force_modules()) {
      if(module->get_name() == tire_name_) {
        tire_ = dynamic_cast<const shift::core::force_module::tire::Base*>(
          module.get());
      }
    }
  }
  if(tire_ == nullptr) {
    throw shift::core::Exception(Prefix() + "tire '" + tire_name_ +
                                 "' is not a tire of its assembly");
  }
  if(!(reference_load_ > 0.0) || !(profile_spacing_ > 0.0) ||
     !(patch_length_ >= profile_spacing_)) {
    throw shift::core::Exception(
      Prefix() + "reference_load and profile_spacing positive, and "
                 "patch_length at least profile_spacing");
  }
  try {
    synthesizer_.Configure(voice_, sample_rate_);
  } catch(const std::exception& e) {
    throw shift::core::Exception(Prefix() + e.what());
  }
}

shift::core::sensor::TireSound::State
shift::core::sensor::TireSound::Measure() const {
  State state;
  const auto& c = tire_->get_contact();
  const ksl_SE3_t& w = c.w_frame;
  state.contact = c.in_contact;
  state.position = w.t;
  /* the contact centre's velocity, from the w frame to the fixed frame */
  const ksl_vec3_t& u = c.center_velocity_w;
  for(int k = 0; k < 3; k++) {
    state.velocity.at[k] =
      w.R.v0.at[k] * u.x + w.R.v1.at[k] * u.y + w.R.v2.at[k] * u.z;
  }
  /* within what a tire meets, and nothing before the tire has found its
  contact (the first output) */
  auto within = [](double x, double most) {
    return std::isfinite(x) ? std::clamp(x, 0.0, most) : 0.0;
  };
  state.speed = within(std::hypot(u.x, u.y), 200.0);
  state.slip =
    within(std::hypot(c.contact_velocity_w.x, c.contact_velocity_w.y), 200.0);
  if(c.in_contact) {
    /* a recording without the load: the static one */
    const double load =
      !has_output_finder() ? std::fabs(tire_->get_force_w().lin.z)
      : recorded_load_     ? std::fabs(*recorded_load_)
                           : reference_load_;
    state.load = within(load / reference_load_, 20.0);
    state.stones = StonesAt(state.position);
  }
  return state;
}

void shift::core::sensor::TireSound::Locate(ksl_vec3_t* position,
                                            ksl_vec3_t* velocity) {
  const State state = Measure();
  *position = state.position;
  *velocity = state.velocity;
}

/* the share of loose stones in a ground by the words of its name; -1 for a
name that tells nothing */
static double StonesOf(std::string name) {
  std::transform(name.begin(), name.end(), name.begin(),
                 [](unsigned char c) { return char(std::tolower(c)); });
  static const std::pair<const char*, double> known[] = {
    {"asphalt", 0.0}, {"concrete", 0.0}, {"pave", 0.0},  {"gravel", 1.0},
    {"loam", 0.35},   {"sand", 0.2},     {"dirt", 0.5},  {"soil", 0.35},
    {"clay", 0.25},   {"ground", 0.35},  {"forest", 0.35}, {"grass", 0.2},
    {"mud", 0.1},     {"snow", 0.1}};
  for(const auto& [word, stones] : known) {
    if(name.find(word) != std::string::npos) {
      return stones;
    }
  }
  return -1.0;
}

double
shift::core::sensor::TireSound::StonesAt(const ksl_vec3_t& point) const {
  for(auto* top : context_->get_active_terrain()) {
    auto terrain = dynamic_cast<const shift::core::terrain::Basic*>(top);
    if(!terrain) {
      continue;
    }
    if(const auto* material = terrain->SurfaceMaterialAt(point)) {
      const double stones = StonesOf(material->get_name());
      return std::max(stones >= 0.0 ? stones : StonesOf(material->get_label()),
                      0.0);
    }
    for(const std::string& name :
        {terrain->SoilNameAt(point),
         std::filesystem::path(terrain->get_texture_path())
           .filename()
           .string()}) {
      const double stones = StonesOf(name);
      if(stones >= 0.0) {
        return stones;
      }
    }
  }
  return 0.0;
}

bool shift::core::sensor::TireSound::Height(const ksl_vec3_t& point,
                                            double* height) const {
  for(auto terrain : context_->get_active_terrain()) {
    ksl_vec3_t surface, normal;
    if(terrain->Query(point, surface, normal)) {
      *height = -surface.z;
      return true;
    }
  }
  return false;
}

void shift::core::sensor::TireSound::Restart(double) {
  synthesizer_.Configure(voice_, sample_rate_);
  recorded_load_ = nullptr;
  if(has_output_finder()) {
    try {
      recorded_load_ = FindOutput({tire_name_, "normal_force"}, "tire");
    } catch(const shift::core::Exception&) {
      // a tire type without that output
    }
  }
  last_ = Measure();
  const size_t m = std::max<size_t>(
    1, static_cast<size_t>(std::lround(patch_length_ / profile_spacing_)));
  patch_.assign(m, 0.0);
  patch_at_ = patch_count_ = 0;
  patch_sum_ = 0.0;
  distance_ = next_station_ = 0.0;
  profile_s_.clear();
  profile_h_.clear();
}

void shift::core::sensor::TireSound::AddStation(double s, double h) {
  if(patch_count_ == patch_.size()) {
    patch_sum_ -= patch_[patch_at_];
  } else {
    patch_count_++;
  }
  patch_[patch_at_] = h;
  patch_sum_ += h;
  patch_at_ = (patch_at_ + 1) % patch_.size();
  profile_s_.push_back(s);
  profile_h_.push_back(patch_sum_ / patch_count_);
}

void shift::core::sensor::TireSound::Synthesize(double t0, double t1,
                                                int64_t first_sample,
                                                size_t n) {
  const State now = Measure();
  const double span = t1 - t0;
  /* rolling on the ground at both ends, and not across a jump of the
  contact (the first contact of a run, a tire that left the ground) */
  const double chord = std::hypot(now.position.x - last_.position.x,
                                  now.position.y - last_.position.y,
                                  now.position.z - last_.position.z);
  const double reach =
    2.0 * span * std::max(ksl_vec3_l2norm(&now.velocity),
                          ksl_vec3_l2norm(&last_.velocity)) +
    0.5;
  const bool rolling = last_.contact && now.contact && chord <= reach;
  if(!rolling) {
    /* off the ground or landing: the profile starts again where the tire
    next touches, without an impact from the jump of the heights */
    patch_count_ = 0;
    patch_sum_ = 0.0;
    profile_s_.clear();
    profile_h_.clear();
  }
  /* the profile of this interval after the stations of the one before that
  the curvature reaches back to */
  const double step = 0.25 * patch_length_;
  if(!profile_s_.empty()) {
    const double keep = distance_ - 2.0 * step - 2.0 * profile_spacing_;
    const size_t first = std::lower_bound(profile_s_.begin(), profile_s_.end(),
                                          keep) -
                         profile_s_.begin();
    const size_t drop = std::min(first, profile_s_.size() - 1);
    profile_s_.erase(profile_s_.begin(), profile_s_.begin() + drop);
    profile_h_.erase(profile_h_.begin(), profile_h_.begin() + drop);
  }

  /* the path: the cubic (Hermite) of the positions and velocities at both
  ends, and its arc length at even shares of the interval */
  auto at = [&](double u, ksl_vec3_t* p) {
    const double u2 = u * u, u3 = u2 * u;
    const double h00 = 2.0 * u3 - 3.0 * u2 + 1.0, h10 = u3 - 2.0 * u2 + u;
    const double h01 = -2.0 * u3 + 3.0 * u2, h11 = u3 - u2;
    for(int k = 0; k < 3; k++) {
      p->at[k] = h00 * last_.position.at[k] +
                 h10 * span * last_.velocity.at[k] +
                 h01 * now.position.at[k] + h11 * span * now.velocity.at[k];
    }
  };
  const size_t pieces = 32;
  table_s_.assign(pieces + 1, 0.0);
  ksl_vec3_t previous = last_.position;
  for(size_t j = 1; j <= pieces; j++) {
    ksl_vec3_t p;
    at(static_cast<double>(j) / pieces, &p);
    table_s_[j] = table_s_[j - 1] + std::hypot(p.x - previous.x,
                                               p.y - previous.y,
                                               p.z - previous.z);
    previous = p;
  }
  const double length = table_s_.back();
  /* the share of the interval at an arc length along it */
  auto share_at = [&](double s) {
    const size_t j = std::min<size_t>(
      std::upper_bound(table_s_.begin(), table_s_.end(), s) -
        table_s_.begin(),
      pieces);
    if(j == 0) {
      return 0.0;
    }
    const double a = table_s_[j - 1], b = table_s_[j];
    const double f = b > a ? (s - a) / (b - a) : 0.0;
    return (j - 1 + std::clamp(f, 0.0, 1.0)) / pieces;
  };

  /* the heights at the stations of this interval's path */
  const double start = distance_;
  if(rolling) {
    if(profile_s_.empty()) {
      next_station_ = start;
    }
    while(next_station_ <= start + length) {
      ksl_vec3_t p;
      at(share_at(next_station_ - start), &p);
      double h;
      if(Height(p, &h)) {
        AddStation(next_station_, h);
      }
      next_station_ += profile_spacing_;
    }
  }
  distance_ = start + length;

  /* the averaged profile at an arc length, between its stations */
  auto envelope = [&](double at) {
    const size_t j = std::clamp<size_t>(
      std::upper_bound(profile_s_.begin(), profile_s_.end(), at) -
        profile_s_.begin(),
      1, profile_s_.size() - 1);
    const double a = profile_s_[j - 1], b = profile_s_[j];
    const double f = b > a ? std::clamp((at - a) / (b - a), 0.0, 1.0) : 1.0;
    return profile_h_[j - 1] + f * (profile_h_[j] - profile_h_[j - 1]);
  };

  /* at each sample, the inputs, and the tread's vertical acceleration,
  v^2 times the curvature of the averaged profile over a quarter of the
  patch: a tread does not follow what is shorter than its patch, and the
  curvature over the stations' spacing would hear the rounding of the
  terrain's heights */
  speeds_.resize(n);
  loads_.resize(n);
  slips_.resize(n);
  stones_.resize(n);
  accelerations_.assign(n, 0.0);
  const double rate = sample_rate_;
  const bool profiled =
    rolling && profile_s_.size() >= 2 &&
    profile_s_.back() - profile_s_.front() >= 2.0 * step;
  for(size_t i = 0; i < n; i++) {
    const double t = static_cast<double>(first_sample + i) / rate;
    const double u = std::clamp((t - t0) / span, 0.0, 1.0);
    speeds_[i] = last_.speed + u * (now.speed - last_.speed);
    loads_[i] = last_.load + u * (now.load - last_.load);
    slips_[i] = last_.slip + u * (now.slip - last_.slip);
    stones_[i] = last_.stones + u * (now.stones - last_.stones);
    if(!profiled) {
      continue;
    }
    /* the arc length at the sample: the table's, between its shares */
    const double x = u * pieces;
    const size_t j = std::min<size_t>(static_cast<size_t>(x), pieces - 1);
    const double s = std::min(
      start + table_s_[j] + (x - j) * (table_s_[j + 1] - table_s_[j]),
      profile_s_.back());
    if(s - 2.0 * step < profile_s_.front()) {
      continue;
    }
    const double curvature =
      (envelope(s) - 2.0 * envelope(s - step) + envelope(s - 2.0 * step)) /
      (step * step);
    accelerations_[i] = speeds_[i] * speeds_[i] * curvature;
  }
  synthesizer_.Render(n, speeds_.data(), loads_.data(), slips_.data(),
                      accelerations_.data(), samples_.data(),
                      stones_.data());
  last_ = now;
}

void shift::core::sensor::TireSound::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  shift::core::sensor::Sound::Checkpoint(archive);
  archive.Version("sensor::TireSound", 1);
  {
    shift::core::checkpoint::Archive last = archive.Group("last");
    last.Value("contact", last_.contact);
    last.Value("position", last_.position);
    last.Value("velocity", last_.velocity);
    last.Value("speed", last_.speed);
    last.Value("load", last_.load);
    last.Value("slip", last_.slip);
    last.Value("stones", last_.stones);
  }
  archive.Values("patch", patch_);
  archive.Value("patch_at", patch_at_);
  archive.Value("patch_count", patch_count_);
  archive.Value("patch_sum", patch_sum_);
  archive.Value("distance", distance_);
  archive.Value("next_station", next_station_);
  archive.Values("profile_s", profile_s_);
  archive.Values("profile_h", profile_h_);
  shift::core::checkpoint::Archive synthesizer = archive.Group("synthesizer");
  synthesizer_.Checkpoint(synthesizer);
}
