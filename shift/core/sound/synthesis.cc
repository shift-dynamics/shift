#include "shift/core/sound/synthesis.h"

#include "shift/core/checkpoint.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>

template <>
struct shift::core::checkpoint::Layout<shift::core::sound::Bang> {
  using T = shift::core::sound::Bang;
  static void Describe(shift::core::checkpoint::Fields<T>& f) {
    f.Add("sample", &T::sample);
    f.Add("size", &T::size);
  }
};

namespace shift {
namespace core {
namespace sound {

double shift::core::sound::Random::Uniform() {
  state_ ^= state_ >> 12;
  state_ ^= state_ << 25;
  state_ ^= state_ >> 27;
  return static_cast<double>((state_ * 0x2545F4914F6CDD1Dull) >> 11) *
         (1.0 / 9007199254740992.0);
}

// ------------------------------------------------------------------ biquad

void shift::core::sound::Biquad::Set(double b0, double b1, double b2,
                                     double a0, double a1, double a2) {
  b0_ = b0 / a0;
  b1_ = b1 / a0;
  b2_ = b2 / a0;
  a1_ = a1 / a0;
  a2_ = a2 / a0;
}

void shift::core::sound::Biquad::BandPass(double sample_rate, double f,
                                          double q) {
  f = std::clamp(f, 1.0, 0.45 * sample_rate);
  const double w = 2.0 * M_PI * f / sample_rate;
  const double alpha = std::sin(w) / (2.0 * q);
  Set(alpha, 0.0, -alpha, 1.0 + alpha, -2.0 * std::cos(w), 1.0 - alpha);
}

void shift::core::sound::Biquad::LowPass(double sample_rate, double f,
                                         double q) {
  f = std::clamp(f, 1.0, 0.45 * sample_rate);
  const double w = 2.0 * M_PI * f / sample_rate;
  const double alpha = std::sin(w) / (2.0 * q);
  const double c = std::cos(w);
  Set(0.5 * (1.0 - c), 1.0 - c, 0.5 * (1.0 - c), 1.0 + alpha, -2.0 * c,
      1.0 - alpha);
}

void shift::core::sound::Biquad::HighPass(double sample_rate, double f,
                                          double q) {
  f = std::clamp(f, 1.0, 0.45 * sample_rate);
  const double w = 2.0 * M_PI * f / sample_rate;
  const double alpha = std::sin(w) / (2.0 * q);
  const double c = std::cos(w);
  Set(0.5 * (1.0 + c), -(1.0 + c), 0.5 * (1.0 + c), 1.0 + alpha, -2.0 * c,
      1.0 - alpha);
}

double shift::core::sound::Biquad::Process(double x) {
  const double y = b0_ * x + b1_ * x1_ + b2_ * x2_ - a1_ * y1_ - a2_ * y2_;
  x2_ = x1_;
  x1_ = x;
  y2_ = y1_;
  y1_ = y;
  return y;
}

/* white noise of unit variance through a band pass of unit gain at its
centre, f / q wide, has the variance of that band's share of the spectrum,
2 f / (q sample_rate): the scale that gives the band unit rms */
static double BandScale(double sample_rate, double f, double q) {
  return 1.0 / std::sqrt(std::max(2.0 * f / (q * sample_rate), 1e-6));
}

// ------------------------------------------------------------------ engine

void shift::core::sound::EngineSynthesizer::Configure(const EngineVoice& voice,
                                                      double sample_rate,
                                                      uint64_t seed) {
  if(voice.cylinders < 1 || (voice.strokes != 2 && voice.strokes != 4) ||
     !(sample_rate > 0.0) || !(voice.pulse_width > 0.0) ||
     !(voice.exhaust_length >= 0.0) || !(voice.muffler_cutoff > 0.0) ||
     !(voice.spool_time > 0.0)) {
    throw std::invalid_argument(
      "engine sound: cylinders at least 1, strokes 2 or 4, and the sample "
      "rate, pulse_width, muffler_cutoff and spool_time positive");
  }
  voice_ = voice;
  sample_rate_ = sample_rate;
  random_ = Random(seed);
  /* the pipe there and back at the speed of sound in the hot gas, about
  500 m/s at 600 C */
  const size_t delay = std::max<size_t>(
    1, static_cast<size_t>(std::lround(2.0 * voice.exhaust_length / 500.0 *
                                       sample_rate)));
  pipe_.assign(delay, 0.0);
  pipe_at_ = 0;
  muffler_.LowPass(sample_rate, voice.muffler_cutoff);
  muffler2_.LowPass(sample_rate, voice.muffler_cutoff);
  radiation_.HighPass(sample_rate, 120.0, 0.5);
  intake_.BandPass(sample_rate, 450.0, 1.2);
  valves_.BandPass(sample_rate, 3500.0, 2.0);
  pop_filter_.BandPass(sample_rate, 700.0, 0.7);
  blow_off_filter_.HighPass(sample_rate, 2500.0);
  cycle_phase_ = 0.0;
  pulse_age_ = 1e9;
  pulse_size_ = 0.0;
  last_flow_ = boost_ = turbo_phase_ = last_load_ = blow_off_ = 0.0;
  anti_lag_left_ = 0.0;
  pop_age_ = 1e9;
  pop_size_ = 0.0;
  bangs_.clear();
  cut_ = cut_banged_ = false;
  cut_load_ = 0.0;
}

void shift::core::sound::EngineSynthesizer::StartBang(size_t i, double size) {
  pop_age_ = 0.0;
  pop_size_ = voice_.pop_level * voice_.level * size;
  bangs_.push_back({i, size});
}

double shift::core::sound::EngineSynthesizer::FiringFrequency(
  double speed) const {
  /* each cylinder fires once a cycle, of strokes / 2 revolutions */
  return std::fabs(speed) / (2.0 * M_PI) * voice_.cylinders * 2.0 /
         voice_.strokes;
}

void shift::core::sound::EngineSynthesizer::Render(size_t n,
                                                   const double* speed,
                                                   const double* load,
                                                   float* out,
                                                   const double* ignition) {
  const double dt = 1.0 / sample_rate_;
  const double level = voice_.level;
  /* the blowdown pulse, t / tau exp(1 - t / tau), its peak at tau */
  const double tau = voice_.pulse_width / 3.0;
  const double unit = std::sqrt(3.0);
  const double intake_scale = BandScale(sample_rate_, 450.0, 1.2);
  const double valve_scale = BandScale(sample_rate_, 3500.0, 2.0);
  const double pop_scale = BandScale(sample_rate_, 700.0, 0.7);
  bangs_.clear();
  for(size_t i = 0; i < n; i++) {
    const double w = std::fabs(speed[i]);
    const double l = std::clamp(load[i], 0.0, 1.0);

    /* an ignition cut: the fuel of a cut without a bang burns as the
    ignition comes back */
    const bool cut = ignition && ignition[i] < 0.5;
    if(cut) {
      cut_load_ = cut_ ? std::max(cut_load_, l) : l;
    } else if(cut_) {
      if(!cut_banged_ && cut_load_ > 0.05) {
        StartBang(i, cut_load_ * (0.7 + 0.3 * random_.Uniform()));
      }
      cut_banged_ = false;
    }
    cut_ = cut;

    /* the firings, each a little early or late and larger or smaller than
    the last */
    cycle_phase_ += FiringFrequency(w) * dt;
    if(cycle_phase_ >= 1.0) {
      cycle_phase_ -= 1.0;
      cycle_phase_ += 0.02 * voice_.roughness * random_.Signed();
      pulse_age_ = 0.0;
      const double fire =
        ignition ? std::clamp(ignition[i], 0.0, 1.0) : 1.0;
      if(random_.Uniform() < fire) {
        /* anti-lag keeps the throttle cracked open off it and fires late:
        the engine stays loud and rough on the overrun */
        const bool lagging = anti_lag_left_ > 0.0;
        const double fired =
          lagging ? std::max(l, voice_.anti_lag_load) : l;
        const double rough =
          voice_.roughness * (lagging ? 3.0 : 1.0);
        pulse_size_ = level *
                      (voice_.idle_level + (1.0 - voice_.idle_level) * fired) *
                      (1.0 + rough * random_.Signed());
      } else {
        /* a misfire: only the charge pushed out, unburnt, which may burn
        in the exhaust */
        pulse_size_ = 0.1 * voice_.idle_level * level;
        const double chance =
          std::min(voice_.misfire_pop * (voice_.anti_lag ? 2.0 : 1.0), 1.0);
        if(l > 0.05 && random_.Uniform() < chance) {
          StartBang(i, l * (0.4 + 0.6 * random_.Uniform()));
          cut_banged_ = cut;
        }
      }
    }
    double x = 0.0;
    if(pulse_age_ < 10.0 * tau) {
      const double u = pulse_age_ / tau;
      x = pulse_size_ * u * std::exp(1.0 - u);
    }
    pulse_age_ += dt;

    /* anti-lag: a lift of the throttle at speed starts a run of bangs,
    which go on while the throttle stays shut */
    if(voice_.anti_lag && l < 0.05 && last_load_ >= 0.05 &&
       w > voice_.anti_lag_speed) {
      anti_lag_left_ = voice_.anti_lag_time;
    }
    if(l >= 0.05) {
      anti_lag_left_ = 0.0;
    }
    if(anti_lag_left_ > 0.0) {
      anti_lag_left_ -= dt;
      const double rate =
        voice_.pop_rate * std::min(w / std::max(voice_.anti_lag_speed, 1.0),
                                   1.5);
      if(random_.Uniform() < rate * dt) {
        /* half the size of a misfire's bang: the runs of anti-lag's
        bangs stand about 10 dB over its late firing, as in a recording of
        a car with a crackle map (klankbeeld, Freesound 873008) */
        StartBang(i, 0.5 * (0.4 + 0.6 * random_.Uniform()));
      }
    }
    double pop = 0.0;
    if(pop_age_ < 0.04) {
      pop = pop_size_ * std::exp(-pop_age_ / 0.005) * unit * random_.Signed();
      pop_age_ += dt;
    }

    /* the pipe: the pulse and the bangs, and the wave back from the open
    end, its sign changed */
    const double back = pipe_[pipe_at_];
    const double s = x + 0.3 * pop - voice_.exhaust_reflection * back;
    pipe_[pipe_at_] = s;
    pipe_at_ = (pipe_at_ + 1) % pipe_.size();
    const double flow =
      muffler2_.Process(muffler_.Process((1.0 - voice_.exhaust_reflection) *
                                         s));
    double p = radiation_.Process(flow);

    /* the crackle of the bangs out of the tailpipe */
    p += pop_scale * pop_filter_.Process(0.7 * pop);

    /* the intake's roar, louder with the load, pulsing with the firings,
    and the valve train's ticking with the speed */
    const double pulse = 1.0 + 0.6 * std::cos(2.0 * M_PI * cycle_phase_);
    p += voice_.intake_level * level * (0.1 + l) * pulse * intake_scale *
         intake_.Process(unit * random_.Signed());
    p += voice_.mechanical_level * level * std::min(w / 600.0, 1.5) *
         valve_scale * valves_.Process(unit * random_.Signed());

    /* the turbocharger: boost spools to the load, from turbo_speed of the
    engine; anti-lag holds it off the throttle */
    if(voice_.turbo_frequency > 0.0) {
      const double wanted =
        anti_lag_left_ > 0.0
          ? std::max(boost_, 0.8)
          : l * std::min(w / std::max(voice_.turbo_speed, 1.0), 1.0);
      const double before = boost_;
      boost_ += (wanted - boost_) * std::min(dt / voice_.spool_time, 1.0);
      const double f =
        std::min(voice_.turbo_frequency * (0.35 + 0.65 * boost_),
                 0.45 * sample_rate_);
      turbo_phase_ = std::fmod(turbo_phase_ + f * dt, 1.0);
      p += voice_.turbo_level * level * boost_ *
           std::sin(2.0 * M_PI * turbo_phase_);
      /* the blow-off valve opens as the throttle shuts on boost */
      if(!voice_.anti_lag && l < 0.05 && last_load_ >= 0.05 && before > 0.4) {
        blow_off_ = voice_.blow_off_level * level * before;
      }
      blow_off_ *= std::exp(-dt / 0.15);
      p += blow_off_ * blow_off_filter_.Process(unit * random_.Signed());
    }
    last_load_ = l;
    last_flow_ = flow;
    out[i] = static_cast<float>(p);
  }
}

// -------------------------------------------------------------------- tire

/* the bands of the stones (Hz): the crunch of large and small stones, the
rumble and the scrub */
static constexpr double kCrunch[3] = {700.0, 1900.0, 4300.0};
static constexpr double kRumble = 110.0;
static constexpr double kScrub = 1400.0;

void shift::core::sound::TireSynthesizer::Configure(const TireVoice& voice,
                                                    double sample_rate,
                                                    uint64_t seed) {
  if(!(sample_rate > 0.0) || !(voice.rolling_frequency > 0.0) ||
     !(voice.squeal_frequency > 0.0) || !(voice.squeal_slip > 0.0) ||
     !(voice.cavity_frequency > 0.0) || !(voice.cavity_q > 0.0)) {
    throw std::invalid_argument(
      "tire sound: the sample rate, frequencies, squeal_slip and cavity_q "
      "positive");
  }
  voice_ = voice;
  sample_rate_ = sample_rate;
  random_ = Random(seed);
  rolling_.BandPass(sample_rate, voice.rolling_frequency, 0.9);
  rolling2_.BandPass(sample_rate, 1.7 * voice.rolling_frequency, 1.4);
  squeal_.BandPass(sample_rate, voice.squeal_frequency, 6.0);
  cavity_.BandPass(sample_rate, voice.cavity_frequency, voice.cavity_q);
  impact_high_.HighPass(sample_rate, 60.0);
  squeal_phase_ = 0.0;
  stone_random_ = Random(seed + 0x5bd1e995u);
  for(int k = 0; k < 3; k++) {
    crunch_[k].BandPass(sample_rate, kCrunch[k], 1.0);
  }
  rumble_.BandPass(sample_rate, kRumble, 0.8);
  scrub_.BandPass(sample_rate, kScrub, 0.6);
  burst_ = unevenness_ = 0.0;
  for(auto& hit : hits_) {
    hit = Hit();
  }
  next_hit_ = 0;
}

double shift::core::sound::TireSynthesizer::Stones(double v, double contact,
                                                   double slip) {
  const double dt = 1.0 / sample_rate_;
  const double unit = std::sqrt(3.0);
  auto& random = stone_random_;
  /* the collisions: 40 a metre the tread rolls or slides, each a burst of
  noise of 1.5 ms; a few large, most small */
  const double path = v + 2.0 * slip;
  const double rate = 40.0 * path;
  const double decay = 1.5e-3;
  if(random.Uniform() < rate * dt) {
    const double size = random.Uniform();
    burst_ += 0.3 + 2.2 * size * size * size;
  }
  const double collisions = burst_ * unit * random.Signed();
  burst_ *= std::exp(-dt / decay);
  /* of unit rms whatever the rate: the mean square of the bursts is rate
  decay / 2 times that of their sizes, 1.03, and the square of their mean */
  const double mean = 0.85 * rate * decay;
  const double even =
    1.0 / std::sqrt(std::max(0.515 * rate * decay + mean * mean, 0.02));
  static const double weights[3] = {0.65, 0.6, 0.35};
  double p = 0.0;
  for(int k = 0; k < 3; k++) {
    p += weights[k] * BandScale(sample_rate_, kCrunch[k], 1.0) *
         crunch_[k].Process(even * collisions);
  }
  const double share = v / (50.0 / 3.6);
  p *= voice_.stone_level * contact * share * share /
       (1.0 + 0.15 * share * share);
  /* the rumble, its level wandering with the ground under the tire */
  unevenness_ += (random.Signed() - unevenness_) *
                 (1.0 - std::exp(-2.0 * M_PI * std::min(0.5 * v, 15.0) * dt));
  p += 0.8 * voice_.stone_level * contact * std::pow(share, 1.5) *
       (1.0 + std::clamp(40.0 * unevenness_, -0.6, 0.6)) *
       BandScale(sample_rate_, kRumble, 0.8) *
       rumble_.Process(unit * random.Signed());
  /* stones that slide under the tread, as large as their bursts */
  const double scrub = std::min(slip / 5.0, 2.0);
  p += voice_.scrub_level * contact * scrub *
       BandScale(sample_rate_, kScrub, 0.6) *
       scrub_.Process(0.5 * even * collisions + 0.85 * unit * random.Signed());
  /* a stone against the wheel arch or the floor: a short ring of the panel,
  harder the faster the tread throws it */
  if(contact > 0.0 &&
     random.Uniform() < voice_.hits_per_metre * (v + 3.0 * slip) * dt) {
    Hit& hit = hits_[next_hit_];
    next_hit_ = (next_hit_ + 1) % 4;
    const double u = random.Uniform();
    hit.phase = 0.0;
    hit.frequency = 350.0 * std::pow(6.0, random.Uniform());
    hit.decay = 0.004 + 0.012 * random.Uniform();
    hit.level = voice_.hit_level * (0.1 + 0.9 * u * u * u) *
                std::min((v + slip) / 20.0, 1.5);
  }
  for(auto& hit : hits_) {
    if(hit.level > 1e-4) {
      p += hit.level * (0.7 * std::sin(2.0 * M_PI * hit.phase) +
                        0.3 * std::sin(2.0 * M_PI * 2.76 * hit.phase));
      hit.phase += hit.frequency * dt;
      hit.level *= std::exp(-dt / hit.decay);
    }
  }
  return p;
}

void shift::core::sound::TireSynthesizer::Render(size_t n,
                                                 const double* speed,
                                                 const double* load,
                                                 const double* slip,
                                                 const double* acceleration,
                                                 float* out,
                                                 const double* stones) {
  const double dt = 1.0 / sample_rate_;
  const double unit = std::sqrt(3.0);
  const double rolling_scale =
    BandScale(sample_rate_, voice_.rolling_frequency, 0.9);
  const double rolling2_scale =
    BandScale(sample_rate_, 1.7 * voice_.rolling_frequency, 1.4);
  const double squeal_scale =
    BandScale(sample_rate_, voice_.squeal_frequency, 6.0);
  for(size_t i = 0; i < n; i++) {
    const double v = std::fabs(speed[i]);
    const double l = std::max(load[i], 0.0);
    const double contact = std::sqrt(l);
    const double loose = stones ? std::clamp(stones[i], 0.0, 1.0) : 0.0;
    const double hard = 1.0 - loose;
    /* rolling noise, the power of the speed over that at 100 km/h */
    const double rolling = hard * voice_.rolling_level * contact *
                           std::pow(v / (100.0 / 3.6), voice_.rolling_power);
    const double noise = unit * random_.Signed();
    /* the two bands share the noise: weights whose sum has unit rms */
    double p = rolling * (0.52 * rolling_scale * rolling_.Process(noise) +
                          0.39 * rolling2_scale * rolling2_.Process(noise));
    /* squeal, from squeal_slip to full at four times it */
    const double share =
      std::clamp((std::fabs(slip[i]) - voice_.squeal_slip) /
                   (3.0 * voice_.squeal_slip),
                 0.0, 1.0);
    const double band = squeal_scale * squeal_.Process(unit * random_.Signed());
    if(share > 0.0 && contact > 0.0) {
      const double f = voice_.squeal_frequency * (1.0 + 0.12 * share) *
                       (1.0 + 0.01 * random_.Signed());
      squeal_phase_ = std::fmod(squeal_phase_ + f * dt, 1.0);
      p += hard * voice_.squeal_level * share * contact *
           (0.6 * band + 0.5 * std::sin(2.0 * M_PI * squeal_phase_));
    }
    if(loose > 0.0) {
      p += loose * Stones(v, contact, std::fabs(slip[i]));
    }
    /* the impacts of the tread on the profile, which loose stones soften,
    and the ring of the cavity */
    const double a =
      (1.0 - 0.6 * loose) * voice_.impact_gain * acceleration[i];
    p += (1.0 - voice_.cavity_share) * impact_high_.Process(a) +
         voice_.cavity_share * voice_.cavity_q * cavity_.Process(a);
    out[i] = static_cast<float>(p);
  }
}

// --------------------------------------------------------------------- wav

static void PutU32(std::FILE* f, uint32_t v) {
  const unsigned char b[4] = {static_cast<unsigned char>(v),
                              static_cast<unsigned char>(v >> 8),
                              static_cast<unsigned char>(v >> 16),
                              static_cast<unsigned char>(v >> 24)};
  std::fwrite(b, 1, 4, f);
}

static void PutU16(std::FILE* f, uint16_t v) {
  const unsigned char b[2] = {static_cast<unsigned char>(v),
                              static_cast<unsigned char>(v >> 8)};
  std::fwrite(b, 1, 2, f);
}

void shift::core::sound::WavWriter::Open(const std::string& filename,
                                         int sample_rate) {
  Close();
  file_ = std::fopen(filename.c_str(), "wb");
  if(!file_) {
    throw std::runtime_error("could not write " + filename);
  }
  samples_ = 0;
  /* RIFF header of IEEE float samples, the sizes filled in by Close */
  std::fwrite("RIFF", 1, 4, file_);
  PutU32(file_, 0);
  std::fwrite("WAVEfmt ", 1, 8, file_);
  PutU32(file_, 16);
  PutU16(file_, 3);
  PutU16(file_, 1);
  PutU32(file_, static_cast<uint32_t>(sample_rate));
  PutU32(file_, static_cast<uint32_t>(sample_rate) * 4);
  PutU16(file_, 4);
  PutU16(file_, 32);
  std::fwrite("data", 1, 4, file_);
  PutU32(file_, 0);
}

void shift::core::sound::WavWriter::Write(const float* samples, size_t n) {
  if(!file_) {
    return;
  }
  std::fwrite(samples, sizeof(float), n, file_);
  samples_ += static_cast<uint32_t>(n);
}

void shift::core::sound::WavWriter::Close() {
  if(!file_) {
    return;
  }
  const uint32_t bytes = 4 * samples_;
  std::fseek(file_, 4, SEEK_SET);
  PutU32(file_, 36 + bytes);
  std::fseek(file_, 40, SEEK_SET);
  PutU32(file_, bytes);
  std::fclose(file_);
  file_ = nullptr;
}

void shift::core::sound::WavWriter::Flush() {
  if(file_) {
    std::fflush(file_);
  }
}

void shift::core::sound::WavWriter::Resume(const std::string& filename,
                                           int sample_rate, uint32_t samples) {
  Close();
  std::error_code error;
  if(!std::filesystem::exists(filename, error)) {
    Open(filename, sample_rate);
    Close();
  }
  /* the header and the samples, the last filled with zeros if missing */
  std::filesystem::resize_file(filename, 44 + 4 * uintmax_t(samples), error);
  if(error) {
    throw std::runtime_error("could not resume " + filename + ": " +
                             error.message());
  }
  file_ = std::fopen(filename.c_str(), "r+b");
  if(!file_) {
    throw std::runtime_error("could not write " + filename);
  }
  std::fseek(file_, 0, SEEK_END);
  samples_ = samples;
}

void shift::core::sound::Random::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  archive.Value("state", state_);
}

void shift::core::sound::Biquad::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  archive.Value("b0", b0_);
  archive.Value("b1", b1_);
  archive.Value("b2", b2_);
  archive.Value("a1", a1_);
  archive.Value("a2", a2_);
  archive.Value("x1", x1_);
  archive.Value("x2", x2_);
  archive.Value("y1", y1_);
  archive.Value("y2", y2_);
}

/* each of the parts, in a group of its name */
template <typename T>
static void CheckpointPart(shift::core::checkpoint::Archive& archive,
                           const std::string& name, T& part) {
  shift::core::checkpoint::Archive group = archive.Group(name);
  part.Checkpoint(group);
}

void shift::core::sound::EngineSynthesizer::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  archive.Version("sound::EngineSynthesizer", 1);
  CheckpointPart(archive, "random", random_);
  archive.Value("cycle_phase", cycle_phase_);
  archive.Value("pulse_age", pulse_age_);
  archive.Value("pulse_size", pulse_size_);
  archive.Values("pipe", pipe_);
  uint64_t pipe_at = pipe_at_;
  archive.Value("pipe_at", pipe_at);
  pipe_at_ = pipe_at;
  CheckpointPart(archive, "muffler", muffler_);
  CheckpointPart(archive, "muffler2", muffler2_);
  CheckpointPart(archive, "radiation", radiation_);
  CheckpointPart(archive, "intake", intake_);
  CheckpointPart(archive, "valves", valves_);
  CheckpointPart(archive, "pop_filter", pop_filter_);
  CheckpointPart(archive, "blow_off_filter", blow_off_filter_);
  archive.Value("last_flow", last_flow_);
  archive.Value("boost", boost_);
  archive.Value("turbo_phase", turbo_phase_);
  archive.Value("blow_off", blow_off_);
  archive.Value("last_load", last_load_);
  archive.Value("anti_lag_left", anti_lag_left_);
  archive.Value("pop_age", pop_age_);
  archive.Value("pop_size", pop_size_);
  archive.Values("bangs", bangs_);
  archive.Value("cut", cut_);
  archive.Value("cut_banged", cut_banged_);
  archive.Value("cut_load", cut_load_);
}

void shift::core::sound::TireSynthesizer::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  archive.Version("sound::TireSynthesizer", 1);
  CheckpointPart(archive, "random", random_);
  CheckpointPart(archive, "stone_random", stone_random_);
  CheckpointPart(archive, "rolling", rolling_);
  CheckpointPart(archive, "rolling2", rolling2_);
  CheckpointPart(archive, "squeal", squeal_);
  CheckpointPart(archive, "cavity", cavity_);
  CheckpointPart(archive, "impact_high", impact_high_);
  for(int k = 0; k < 3; k++) {
    CheckpointPart(archive, "crunch" + std::to_string(k), crunch_[k]);
  }
  CheckpointPart(archive, "rumble", rumble_);
  CheckpointPart(archive, "scrub", scrub_);
  archive.Value("squeal_phase", squeal_phase_);
  archive.Value("burst", burst_);
  archive.Value("unevenness", unevenness_);
  for(size_t k = 0; k < sizeof(hits_) / sizeof(hits_[0]); k++) {
    shift::core::checkpoint::Archive hit =
      archive.Group("hit" + std::to_string(k));
    hit.Value("phase", hits_[k].phase);
    hit.Value("frequency", hits_[k].frequency);
    hit.Value("level", hits_[k].level);
    hit.Value("decay", hits_[k].decay);
  }
  uint64_t next_hit = next_hit_;
  archive.Value("next_hit", next_hit);
  next_hit_ = next_hit;
}

} // namespace sound
} // namespace core
} // namespace shift

