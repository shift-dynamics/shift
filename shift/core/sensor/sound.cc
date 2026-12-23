#include "shift/core/sensor/sound.h"

#include <algorithm>
#include <cmath>

#include "ksl/screw.h"
#include "ksl/vec3.h"
#include "shift/core/body/base.h"
#include "shift/core/checkpoint.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/factory.h"
#include "shift/core/frame.h"

// ------------------------------------------------------------------- sound

void shift::core::sensor::Sound::DeclareParameters() {
  shift::core::sensor::Base::DeclareParameters();
  DeclareParameter("frame", &body_frame_pair_,
                   "the body and its frame where the sound comes from; "
                   "optional for a sensor that places its source itself",
                   false);
  DeclareParameter("sample_rate", &sample_rate_,
                   "samples of the sound a second (Hz); defaults to 32000",
                   false);
  DeclareParameter("file", &file_,
                   "a WAV file (32-bit floats, Pa at 1 m) for the sound, "
                   "written where the loggers write; optional",
                   false);
  DeclareOutput("x", &x_, "the source's position in the fixed frame (m)");
  DeclareOutput("y", &y_, "the source's position in the fixed frame (m)");
  DeclareOutput("z", &z_, "the source's position in the fixed frame (m)");
  DeclareOutput("rms", &level_,
                "rms sound pressure at 1 m over the last output (Pa)");
}

void shift::core::sensor::Sound::Connect() {
  if(!(sample_rate_ >= 1000.0) || !(sample_rate_ <= 192000.0)) {
    throw shift::core::Exception(Prefix() +
                                 "sample_rate must be from 1000 to 192000 Hz");
  }
  body_ = nullptr;
  frame_ = nullptr;
  if(body_frame_pair_.empty()) {
    return;
  }
  if(body_frame_pair_.size() != 2) {
    throw shift::core::Exception(Prefix() +
                                 "frame must name a body and its frame");
  }
  body_ = context_->FindActiveBody(body_frame_pair_[0], get_parent_assembly());
  if(body_ == nullptr) {
    throw shift::core::Exception(Prefix() + "body '" + body_frame_pair_[0] +
                                 "' not found among the active bodies");
  }
  for(auto& frame : body_->get_frames()) {
    if(frame->get_name() == body_frame_pair_[1]) {
      frame_ = frame.get();
    }
  }
  if(frame_ == nullptr) {
    throw shift::core::Exception(Prefix() + "frame '" + body_frame_pair_[1] +
                                 "' not found on body '" +
                                 body_frame_pair_[0] + "'");
  }
}

const double* shift::core::sensor::Sound::FindOutput(
  const std::vector<std::string>& pair, const std::string& what) const {
  if(pair.size() != 2) {
    throw shift::core::Exception(Prefix() + what +
                                 " must name a component and its output");
  }
  for(const char* kind : {"force_modules", "controllers", "sensors"}) {
    try {
      std::string name;
      const shift::core::parameter::List* component =
        context_->FindActiveComponent(kind, pair[0], &name);
      if(component && component->has_output(pair[1])) {
        return find_ ? find_(kind, name, pair[1])
                     : component->GetOutputAddress(pair[1]);
      }
    } catch(const shift::core::Exception&) {
    }
  }
  throw shift::core::Exception(Prefix() + what + ": no active component '" +
                               pair[0] + "' with the output '" + pair[1] +
                               "'");
}

void shift::core::sensor::Sound::Locate(ksl_vec3_t* position,
                                        ksl_vec3_t* velocity) {
  if(frame_ == nullptr) {
    throw shift::core::Exception(Prefix() + "frame is needed: the body and "
                                            "frame the sound comes from");
  }
  /* as sensor::Frame: the frames of joints and constraints have their own
  displacement, any other is placed from the origin of its body */
  ksl_SE3_t d;
  if(frame_->is_in_tree() && frame_->get_index() >= 0) {
    d = context_->get_dhva().d[frame_->get_index()];
  } else if(body_ == context_->get_fixed_body()) {
    d = *frame_->get_d_wrt_origin();
  } else {
    const ksl_SE3_t origin =
      context_->get_body_origin_pose(body_, context_->get_dhva());
    ksl_product_dd(&origin, frame_->get_d_wrt_origin(), &d);
  }
  const ksl_screw_t v =
    context_->GetBodyVelocity(context_->GetBodyLoadIndex(body_));
  ksl_vec3_t w_x_t;
  ksl_cross_vv(&v.ang, &d.t, &w_x_t);
  *position = d.t;
  *velocity = ksl_vec3(v.lin.x + w_x_t.x, v.lin.y + w_x_t.y, v.lin.z + w_x_t.z);
}

void shift::core::sensor::Sound::UpdateOutputs(double t, const double*) {
  Locate(&position_, &velocity_);
  x_ = position_.x;
  y_ = position_.y;
  z_ = position_.z;
  /* sample k is at k / sample_rate: those of (t_prev, t] */
  const int64_t end = static_cast<int64_t>(std::floor(t * sample_rate_)) + 1;
  if(!started_ || !(t > last_time_)) {
    if(!started_ && !file_.empty() && !find_) {
      wav_.Open(file_, static_cast<int>(std::lround(sample_rate_)));
    }
    started_ = true;
    Restart(t);
    samples_.clear();
    first_sample_ = next_sample_ = end;
    last_time_ = t;
    level_ = 0.0;
    return;
  }
  first_sample_ = next_sample_;
  const size_t n = static_cast<size_t>(std::max<int64_t>(end - next_sample_, 0));
  samples_.assign(n, 0.0f);
  if(n > 0) {
    Synthesize(last_time_, t, first_sample_, n);
  }
  next_sample_ = end;
  last_time_ = t;
  double sum = 0.0;
  for(const float s : samples_) {
    sum += static_cast<double>(s) * s;
  }
  level_ = n ? std::sqrt(sum / n) : 0.0;
  if(!find_) {
    wav_.Write(samples_.data(), samples_.size());
  }
}

// ------------------------------------------------------------------ engine

bool shift::core::sensor::EngineSound::registered_ =
  shift::core::Factory<shift::core::sensor::Base>::get()->RegisterModule(
    "engine_sound", shift::core::sensor::EngineSound::Create);

std::unique_ptr<shift::core::sensor::EngineSound>
shift::core::sensor::EngineSound::Create() {
  return std::make_unique<shift::core::sensor::EngineSound>();
}

void shift::core::sensor::EngineSound::DeclareParameters() {
  shift::core::sensor::Sound::DeclareParameters();
  shift::core::sound::EngineVoice& v = voice_;
  DeclareParameter("speed", &speed_pair_,
                   "the component and its output of the engine's speed "
                   "(rad/s), e.g. [\"drive\", \"engine_speed\"]",
                   true);
  DeclareParameter("load", &load_pair_,
                   "the component and its output of the engine's load, 0 "
                   "to 1 (the fuel's share of full), e.g. [\"drive\", "
                   "\"fuel\"]; optional, full load without it",
                   false);
  DeclareParameter("ignition", &ignition_pair_,
                   "the component and its output of the share of the fuel "
                   "fired, 0 to 1, e.g. [\"drive\", \"ignition\"]: an "
                   "ignition cut misfires, and the fuel burns in the "
                   "exhaust; optional, always fired without it",
                   false);
  DeclareParameter("ignition_cut_time", &cut_time_pair_,
                   "the component and its output of the time the ignition "
                   "has been cut since the start (s), e.g. [\"drive\", "
                   "\"ignition_cut_time\"]: a cut as long as its rise over "
                   "an output interval, in the middle of it, however short "
                   "the cut is against the interval; optional",
                   false);
  DeclareParameter("cylinders", &v.cylinders,
                   "cylinders, evenly fired; defaults to 4", false);
  DeclareParameter("strokes", &v.strokes,
                   "strokes of the cycle, 2 or 4; defaults to 4", false);
  DeclareParameter("level", &v.level,
                   "sound pressure of the exhaust's pulses at full load "
                   "(Pa at 1 m); defaults to 6 (about 110 dB)",
                   false);
  DeclareParameter("idle_level", &v.idle_level,
                   "the pulses with no load, a share of level; defaults to "
                   "0.15",
                   false);
  DeclareParameter("pulse_width", &v.pulse_width,
                   "duration of a cylinder's blowdown pulse (s); defaults "
                   "to 0.0012",
                   false);
  DeclareParameter("roughness", &v.roughness,
                   "spread of the pulses from cycle to cycle; defaults to "
                   "0.12",
                   false);
  DeclareParameter("exhaust_length", &v.exhaust_length,
                   "of the exhaust from the ports to the tailpipe (m), which "
                   "sets its echo; defaults to 2.4",
                   false);
  DeclareParameter("exhaust_reflection", &v.exhaust_reflection,
                   "of the pulses at the tailpipe, 0 to 1; defaults to 0.55",
                   false);
  DeclareParameter("muffler_cutoff", &v.muffler_cutoff,
                   "low pass of the silencer (Hz); defaults to 2200", false);
  DeclareParameter("intake_level", &v.intake_level,
                   "the intake's roar, a share of level; defaults to 0.25",
                   false);
  DeclareParameter("mechanical_level", &v.mechanical_level,
                   "the valve train, a share of level; defaults to 0.04",
                   false);
  DeclareParameter("turbo_frequency", &v.turbo_frequency,
                   "the whine of the turbocharger's compressor at full "
                   "boost (Hz); 0 for no turbocharger, the default",
                   false);
  DeclareParameter("turbo_speed", &v.turbo_speed,
                   "engine speed (rad/s) from which the boost is full; "
                   "defaults to 400",
                   false);
  DeclareParameter("turbo_level", &v.turbo_level,
                   "the whine, a share of level; defaults to 0.03", false);
  DeclareParameter("spool_time", &v.spool_time,
                   "time of the boost to follow the load (s); defaults to 0.6",
                   false);
  DeclareParameter("blow_off_level", &v.blow_off_level,
                   "the blow-off valve's hiss as the throttle shuts on boost, "
                   "a share of level; defaults to 0.3",
                   false);
  DeclareParameter("anti_lag", &v.anti_lag,
                   "bangs of fuel burnt in the exhaust off the throttle, as "
                   "a rally car's anti-lag; defaults to false",
                   false);
  DeclareParameter("anti_lag_speed", &v.anti_lag_speed,
                   "engine speed (rad/s) above which a lift sets off the "
                   "bangs; defaults to 420",
                   false);
  DeclareParameter("pop_rate", &v.pop_rate,
                   "bangs a second; defaults to 18", false);
  DeclareParameter("pop_level", &v.pop_level,
                   "a bang, a share of level; defaults to 1.8, which puts "
                   "the loudest bangs about 10 dB over the engine, as in "
                   "recordings of rally cars",
                   false);
  DeclareParameter("anti_lag_time", &v.anti_lag_time,
                   "longest run of bangs after a lift (s); defaults to 1.5",
                   false);
  DeclareParameter("anti_lag_load", &v.anti_lag_load,
                   "with anti_lag, the load of the late, rough firing it "
                   "keeps up off the throttle, 0 to 1; defaults to 0.4",
                   false);
  DeclareParameter("misfire_pop", &v.misfire_pop,
                   "the chance that the charge of a cylinder whose ignition "
                   "is cut burns in the exhaust as a bang (twice it with "
                   "anti_lag); defaults to 0.3",
                   false);
}

void shift::core::sensor::EngineSound::Connect() {
  shift::core::sensor::Sound::Connect();
  /* the outputs are found at the first output: the force modules declare
  theirs as they load, after the sensors connect */
  speed_ = load_ = ignition_ = cut_time_ = nullptr;
  try {
    synthesizer_.Configure(voice_, sample_rate_);
  } catch(const std::exception& e) {
    throw shift::core::Exception(Prefix() + e.what());
  }
}

void shift::core::sensor::EngineSound::Restart(double) {
  FindOutputs();
  bangs_.clear();
  synthesizer_.Configure(voice_, sample_rate_);
  last_speed_ = *speed_;
  last_load_ = load_ ? *load_ : 1.0;
  last_ignition_ = ignition_ ? *ignition_ : 1.0;
  last_cut_time_ = cut_time_ ? *cut_time_ : 0.0;
}

void shift::core::sensor::EngineSound::FindOutputs() {
  speed_ = FindOutput(speed_pair_, "speed");
  load_ = load_pair_.empty() ? nullptr : FindOutput(load_pair_, "load");
  ignition_ = ignition_pair_.empty()
                ? nullptr
                : FindOutput(ignition_pair_, "ignition");
  cut_time_ = cut_time_pair_.empty()
                ? nullptr
                : FindOutput(cut_time_pair_, "ignition_cut_time");
  if(!speed_) {
    throw shift::core::Exception(Prefix() + "the recording has no " +
                                 speed_pair_[0] + " " + speed_pair_[1]);
  }
}

void shift::core::sensor::EngineSound::Synthesize(double t0, double t1,
                                                  int64_t first_sample,
                                                  size_t n) {
  const double speed = *speed_;
  const double load = load_ ? *load_ : 1.0;
  const double ignition = ignition_ ? *ignition_ : 1.0;
  speeds_.resize(n);
  loads_.resize(n);
  ignitions_.resize(n);
  for(size_t i = 0; i < n; i++) {
    const double u = (i + 1.0) / n;
    speeds_[i] = last_speed_ + u * (speed - last_speed_);
    loads_[i] = last_load_ + u * (load - last_load_);
    ignitions_[i] = last_ignition_ + u * (ignition - last_ignition_);
  }
  /* the cuts of the interval, however short: one of their length in its
  middle */
  if(cut_time_) {
    const double cut = std::clamp(*cut_time_ - last_cut_time_, 0.0,
                                  std::max(t1 - t0, 0.0));
    last_cut_time_ = *cut_time_;
    const size_t m = std::min(
      n, static_cast<size_t>(std::lround(cut * get_sample_rate())));
    for(size_t i = (n - m) / 2; i < (n - m) / 2 + m; i++) {
      ignitions_[i] = 0.0;
    }
  }
  synthesizer_.Render(n, speeds_.data(), loads_.data(), samples_.data(),
                      ignitions_.data());
  bangs_.clear();
  for(const auto& bang : synthesizer_.get_bangs()) {
    bangs_.push_back(
      {double(first_sample + int64_t(bang.sample)) / get_sample_rate(),
       bang.size});
  }
  last_speed_ = speed;
  last_load_ = load;
  last_ignition_ = ignition;
}

template <>
struct shift::core::checkpoint::Layout<shift::core::sensor::EngineSound::Bang> {
  using T = shift::core::sensor::EngineSound::Bang;
  static void Describe(shift::core::checkpoint::Fields<T>& f) {
    f.Add("time", &T::time);
    f.Add("size", &T::size);
  }
};

void shift::core::sensor::Sound::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  shift::core::sensor::Base::Checkpoint(archive);
  archive.Version("sensor::Sound", 1);
  archive.Value("started", started_);
  archive.Value("first_sample", first_sample_);
  archive.Value("next_sample", next_sample_);
  archive.Value("last_time", last_time_);
  archive.Value("position", position_);
  archive.Value("velocity", velocity_);
  archive.Value("x", x_);
  archive.Value("y", y_);
  archive.Value("z", z_);
  archive.Value("level", level_);
  archive.Values("samples", samples_);
  /* the WAV file as it was at the checkpoint: its samples on disk, and,
  on load, those after them that an interrupted run wrote cut off */
  uint32_t wav_samples = wav_.get_sample_count();
  archive.Value("wav_samples", wav_samples);
  if(archive.is_saving()) {
    wav_.Flush();
  } else if(started_ && !file_.empty() && !find_) {
    try {
      wav_.Resume(file_, static_cast<int>(std::lround(sample_rate_)),
                  wav_samples);
    } catch(const std::exception& e) {
      throw shift::core::Exception(Prefix() + e.what());
    }
  }
}

void shift::core::sensor::EngineSound::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  shift::core::sensor::Sound::Checkpoint(archive);
  archive.Version("sensor::EngineSound", 1);
  archive.Values("bangs", bangs_);
  archive.Value("last_speed", last_speed_);
  archive.Value("last_load", last_load_);
  archive.Value("last_ignition", last_ignition_);
  archive.Value("last_cut_time", last_cut_time_);
  shift::core::checkpoint::Archive synthesizer = archive.Group("synthesizer");
  synthesizer_.Checkpoint(synthesizer);
  if(archive.is_loading() && is_started()) {
    FindOutputs();
  }
}
