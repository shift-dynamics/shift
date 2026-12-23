#ifndef SHIFT_SOUND_SYNTHESIS_H_
#define SHIFT_SOUND_SYNTHESIS_H_

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace shift {
namespace core {
namespace checkpoint {
class Archive;
}
/*!
@brief Building blocks of the sound sensors (sensor::Sound): filters, noise
and the synthesizers of an engine and of a tire, free of the model so that
they can be tested alone

Every signal is a sound pressure (Pa) at 1 m from its source. The listener
(the viewer, from its camera) takes the 1 / r of the distance, the delay of
the sound's travel and the air's absorption.
*/
namespace sound {

/*! \brief a reproducible stream of random numbers (xorshift64*), so that a
 * run sounds the same each time */
class Random {
public:
  explicit Random(uint64_t seed = 0x9E3779B97F4A7C15ull)
    : state_(seed ? seed : 1) {}
  /*! \brief uniform on [0, 1) */
  double Uniform();
  /*! \brief uniform on [-1, 1) */
  double Signed() {
    return 2.0 * Uniform() - 1.0;
  }
  /*! \brief save or load the state at a checkpoint */
  void Checkpoint(shift::core::checkpoint::Archive& archive);

private:
  uint64_t state_;
};

/*! \brief a second-order section (the biquads of R. Bristow-Johnson, Audio
 * EQ Cookbook), direct form I */
class Biquad {
public:
  /*! \brief band pass of unit gain at the centre f (Hz), quality q */
  void BandPass(double sample_rate, double f, double q);
  /*! \brief low pass at f (Hz), quality q (0.7071 for Butterworth) */
  void LowPass(double sample_rate, double f, double q = 0.7071067811865476);
  /*! \brief high pass at f (Hz), quality q */
  void HighPass(double sample_rate, double f, double q = 0.7071067811865476);
  double Process(double x);
  void Reset() {
    x1_ = x2_ = y1_ = y2_ = 0.0;
  }
  /*! \brief save or load the coefficients and the state at a checkpoint */
  void Checkpoint(shift::core::checkpoint::Archive& archive);

private:
  void Set(double b0, double b1, double b2, double a0, double a1, double a2);
  double b0_ = 1.0, b1_ = 0.0, b2_ = 0.0, a1_ = 0.0, a2_ = 0.0;
  double x1_ = 0.0, x2_ = 0.0, y1_ = 0.0, y2_ = 0.0;
};

/*! \brief the parameters of an engine's sound (EngineSynthesizer) */
struct EngineVoice {
  int cylinders = 4;           //!< cylinders, evenly fired
  int strokes = 4;             //!< strokes of a cycle, 2 or 4
  double level = 6.0;          //!< exhaust pulses at full load (Pa at 1 m)
  double idle_level = 0.15;    //!< share of level with no load
  double pulse_width = 1.2e-3; //!< duration of the blowdown pulse (s)
  double roughness = 0.12;     //!< cycle to cycle spread of the pulses
  double exhaust_length = 2.4; //!< from the ports to the tailpipe (m)
  double exhaust_reflection = 0.55; //!< of the open end, 0 to 1
  double muffler_cutoff = 2200.0;   //!< low pass of the silencer (Hz)
  double intake_level = 0.25;       //!< share of level of the intake's roar
  double mechanical_level = 0.04;   //!< share of level of the valve train
  /*! turbocharger: the whine of its compressor, at turbo_frequency (Hz)
   * at full boost, 0 for none; the boost follows the load, up to full from
   * turbo_speed (rad/s) of the engine, in spool_time; blow_off_level, a
   * share of level, is the hiss of the blow-off valve as the throttle shuts
   * on boost (without anti-lag, which keeps the boost) */
  double turbo_frequency = 0.0;
  double turbo_speed = 400.0;
  double turbo_level = 0.03;
  double spool_time = 0.6;
  double blow_off_level = 0.3;
  /*! anti-lag (misfiring system): bangs in the exhaust off the throttle
   * above anti_lag_speed (rad/s), pops a second at full speed */
  bool anti_lag = false;
  double anti_lag_speed = 420.0;
  double pop_rate = 18.0;
  double pop_level = 1.8; //!< share of level of a bang
  double anti_lag_time = 1.5; //!< longest run of bangs after a lift (s)
  /*! the load of the late firing that anti-lag keeps up off the throttle */
  double anti_lag_load = 0.4;
  /*! a cylinder whose ignition is cut (an ignition cut, as in the flat
   * shift of a dog box) does not fire: its charge, fuel still injected, goes
   * into the hot exhaust, where it burns as a bang with this probability
   * (with anti-lag, which keeps the exhaust hot, twice it); a cut in which
   * none did bangs as the ignition comes back and lights what is left */
  double misfire_pop = 0.3;
};

/*! \brief a bang of fuel burnt in the exhaust */
struct Bang {
  size_t sample = 0; //!< of the samples rendered
  double size = 0.0; //!< a share of pop_level, up to 1
};

/*! \brief the sound of an engine from its speed and load, a physically
 * informed model after Baldan, Lachambre, Delle Monache and Boussard,
 * Physically informed car engine sound synthesis for virtual and augmented
 * environments (IEEE SIVE 2015): each cylinder's blowdown is a pulse, of
 * the size of the load and a little different from cycle to cycle, into an
 * exhaust pipe that echoes it from its open end (a delay line of the pipe's
 * length there and back, at the speed of sound, its end reflecting with
 * the sign changed) through a silencer, radiated from the tailpipe (the
 * time derivative of the flow); with the roar of the intake and the valve
 * train (noise in bands that follow the firing), the whine of a
 * turbocharger's compressor and, with anti-lag, the bangs of fuel burnt in
 * the exhaust off the throttle */
class EngineSynthesizer {
public:
  EngineSynthesizer() {}
  EngineSynthesizer(const EngineVoice& voice, double sample_rate,
                    uint64_t seed = 1) {
    Configure(voice, sample_rate, seed);
  }
  void Configure(const EngineVoice& voice, double sample_rate,
                 uint64_t seed = 1);

  /*! \brief n samples (Pa at 1 m) for the engine speeds (rad/s) and loads
   * (0 to 1, the fuel's share of full) at each sample, and the ignition (0
   * to 1, the share of the cylinders that fire; all of them if null) */
  void Render(size_t n, const double* speed, const double* load, float* out,
              const double* ignition = nullptr);

  /*! \brief the state carried from one Render to the next: the random
   * numbers, the phases, the delay line, the filters, the boost and the
   * bangs */
  void Checkpoint(shift::core::checkpoint::Archive& archive);

  /*! \brief the bangs that began in the samples of the last Render */
  const std::vector<Bang>& get_bangs() const {
    return bangs_;
  }

  /*! \brief the rate of the cylinders' firings (Hz) at the speed (rad/s) */
  double FiringFrequency(double speed) const;

private:
  /*! \brief a bang of the size (a share of pop_level) from sample i on */
  void StartBang(size_t i, double size);

  EngineVoice voice_;
  double sample_rate_ = 48000.0;
  Random random_;
  double cycle_phase_ = 0.0; //!< of the firings, 0 to 1 between two
  double pulse_age_ = 1e9;   //!< since the last firing (s)
  double pulse_size_ = 0.0;
  std::vector<double> pipe_; //!< the delay line of the exhaust
  size_t pipe_at_ = 0;
  Biquad muffler_, muffler2_, radiation_, intake_, valves_, pop_filter_;
  double last_flow_ = 0.0;
  double boost_ = 0.0;
  double turbo_phase_ = 0.0;
  double blow_off_ = 0.0; //!< level of the blow-off's hiss, decaying
  Biquad blow_off_filter_;
  double last_load_ = 0.0;
  double anti_lag_left_ = 0.0; //!< time of bangs left (s)
  double pop_age_ = 1e9, pop_size_ = 0.0;
  std::vector<Bang> bangs_;
  bool cut_ = false;        //!< the ignition is cut
  bool cut_banged_ = false; //!< with a bang since it was
  double cut_load_ = 0.0;   //!< the largest load since it was
};

/*! \brief the parameters of a tire's sound (TireSynthesizer) */
struct TireVoice {
  /*! rolling noise at 100 km/h (Pa at 1 m), rising as speed^rolling_power
   * (close proximity measurements, ISO 11819-2, give 30 to 40 log10 of the
   * speed, a power of 3 to 4) */
  double rolling_level = 0.35;
  double rolling_power = 3.5;
  double rolling_frequency = 900.0; //!< centre of the noise's band (Hz)
  /*! squeal: a band of noise and a tone, from squeal_slip (m/s of the
   * tread's sliding speed) up to full at four times it */
  double squeal_level = 1.2;
  double squeal_slip = 1.0;
  double squeal_frequency = 1100.0;
  /*! the tread's impact on the profile of the surface: pressure per unit
   * vertical acceleration of the tread (Pa s^2 / m at 1 m), as a pulsating
   * sphere of the contact patch's area A, rho A / (4 pi), and the cavity's
   * ring */
  double impact_gain = 0.002;
  double cavity_frequency = 230.0;
  double cavity_q = 8.0;
  double cavity_share = 0.5;
  /*! on loose stones (stones of Render), in place of the rolling noise and
   * the squeal of a hard surface: the crunch of stones pressed and pushed
   * aside, at 50 km/h (Pa at 1 m), rising as the speed squared, the scrub of
   * stones under a sliding tread at 5 m/s, and the stones thrown against the
   * wheel arch and the floor, the size of their hits and how many a metre of
   * rolling throws up. Estimates, not from measurements */
  double stone_level = 0.45;
  double scrub_level = 0.9;
  double hit_level = 2.5;
  double hits_per_metre = 0.5;
};

/*! \brief the sound of a tire rolling: the noise of its tread on the
 * texture of the surface (rolling noise), its squeal as it slides, and its
 * impacts on the surface's profile (bumps, joints, pavement markers and their
 * recesses), from the vertical acceleration of the tread as it follows the
 * profile, with the ring of the tire's air cavity.
 *
 * On loose stones the sound is that of many small collisions, after Cook's
 * physically informed stochastic event modeling (PhISEM, Computer Music
 * Journal 21:3, 1997): stones meet at random times, as often as the tread
 * rolls over and slides on them, each a short burst that rings in bands of
 * its own size; below them the rumble of the uneven ground, and above, now
 * and then, a stone against the wheel arch */
class TireSynthesizer {
public:
  TireSynthesizer() {}
  TireSynthesizer(const TireVoice& voice, double sample_rate,
                  uint64_t seed = 2) {
    Configure(voice, sample_rate, seed);
  }
  void Configure(const TireVoice& voice, double sample_rate,
                 uint64_t seed = 2);

  /*! \brief n samples (Pa at 1 m) for, at each sample, the rolling speed
   * (m/s), the load's share of the tire's static load (0 off the ground),
   * the sliding speed of the tread (m/s), the vertical acceleration of
   * the tread (m/s^2) and the share of loose stones in the surface (0, paved,
   * to 1, gravel; 0 if null) */
  void Render(size_t n, const double* speed, const double* load,
              const double* slip, const double* acceleration, float* out,
              const double* stones = nullptr);

  /*! \brief the state carried from one Render to the next: the random
   * numbers, the phases, the filters and the hits */
  void Checkpoint(shift::core::checkpoint::Archive& archive);

private:
  TireVoice voice_;
  double sample_rate_ = 48000.0;
  Random random_;
  Biquad rolling_, rolling2_, squeal_, cavity_, impact_high_;
  double squeal_phase_ = 0.0;

  /*! \brief the sound of the stones at a sample */
  double Stones(double speed, double contact, double slip);
  Random stone_random_; //!< apart, so that a paved surface sounds as without
  Biquad crunch_[3], rumble_, scrub_;
  double burst_ = 0.0; //!< of the stones' collisions, decaying
  double unevenness_ = 0.0;
  struct Hit {
    double phase = 0.0, frequency = 0.0, level = 0.0, decay = 1.0;
  };
  Hit hits_[4];
  size_t next_hit_ = 0;
};

/*! \brief writes a mono WAV file of 32-bit floats as samples come, the
 * header completed on Close */
class WavWriter {
public:
  ~WavWriter() {
    Close();
  }
  void Open(const std::string& filename, int sample_rate);
  void Write(const float* samples, size_t n);
  void Close();
  bool is_open() const {
    return file_ != nullptr;
  }
  /*! \brief the number of samples written since Open */
  uint32_t get_sample_count() const {
    return samples_;
  }
  /*! \brief write the samples so far to the file */
  void Flush();
  /*! \brief go on writing filename, as written by Open and the first
   * samples Write calls, after its first samples: the file is cut to them,
   * or filled to them with silence where it holds fewer (or is missing) */
  void Resume(const std::string& filename, int sample_rate, uint32_t samples);

private:
  std::FILE* file_ = nullptr;
  uint32_t samples_ = 0;
};

} // namespace sound
} // namespace core
} // namespace shift

#endif
