#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "shift/core/sound/synthesis.h"

/* the strongest frequency (Hz) between lo and hi of x, by a discrete Fourier
transform at 1 Hz steps */
static double Peak(const std::vector<float>& x, double sample_rate, double lo,
                   double hi) {
  double best = 0.0, at = lo;
  for(double f = lo; f <= hi; f += 1.0) {
    double re = 0.0, im = 0.0;
    for(size_t i = 0; i < x.size(); i++) {
      const double w = 2.0 * M_PI * f * i / sample_rate;
      re += x[i] * std::cos(w);
      im += x[i] * std::sin(w);
    }
    if(re * re + im * im > best) {
      best = re * re + im * im;
      at = f;
    }
  }
  return at;
}

static double Rms(const std::vector<float>& x, size_t from = 0) {
  double sum = 0.0;
  for(size_t i = from; i < x.size(); i++) {
    sum += static_cast<double>(x[i]) * x[i];
  }
  return std::sqrt(sum / (x.size() - from));
}

TEST(Sound, EngineFiresAtItsFrequency) {
  /* a four-cylinder four-stroke at 6000 rpm fires 200 times a second */
  shift::core::sound::EngineVoice voice;
  voice.roughness = 0.0;
  voice.intake_level = voice.mechanical_level = 0.0;
  const double sample_rate = 16000.0, speed = 6000.0 * M_PI / 30.0;
  shift::core::sound::EngineSynthesizer engine(voice, sample_rate);
  EXPECT_NEAR(engine.FiringFrequency(speed), 200.0, 1e-9);
  const size_t n = 8000;
  std::vector<double> w(n, speed), load(n, 1.0);
  std::vector<float> out(n);
  engine.Render(n, w.data(), load.data(), out.data());
  const std::vector<float> tail(out.begin() + 4000, out.end());
  EXPECT_NEAR(Peak(tail, sample_rate, 150.0, 250.0), 200.0, 2.0);
  EXPECT_GT(Rms(tail), 0.1);
  EXPECT_LT(Rms(tail), 100.0);
}

TEST(Sound, EngineIsQuieterOffLoad) {
  shift::core::sound::EngineVoice voice;
  const double sample_rate = 16000.0, speed = 400.0;
  const size_t n = 8000;
  std::vector<double> w(n, speed), full(n, 1.0), none(n, 0.0);
  std::vector<float> a(n), b(n);
  shift::core::sound::EngineSynthesizer loaded(voice, sample_rate);
  loaded.Render(n, w.data(), full.data(), a.data());
  shift::core::sound::EngineSynthesizer idle(voice, sample_rate);
  idle.Render(n, w.data(), none.data(), b.data());
  EXPECT_GT(Rms(a, 2000), 3.0 * Rms(b, 2000));
}

/* an ignition cut at full load: the cylinders misfire, and their fuel bangs
in the exhaust, louder than the firing */
TEST(Sound, AnIgnitionCutBangsInTheExhaust) {
  shift::core::sound::EngineVoice voice;
  const double sample_rate = 16000.0, speed = 400.0;
  const size_t n = 8000;
  std::vector<double> w(n, speed), full(n, 1.0), ignition(n, 1.0);
  for(size_t i = 3200; i < 4800; i++) {
    ignition[i] = 0.0;
  }
  std::vector<float> a(n);
  shift::core::sound::EngineSynthesizer engine(voice, sample_rate);
  engine.Render(n, w.data(), full.data(), a.data(), ignition.data());
  auto peak = [&](size_t from, size_t to) {
    float most = 0.0f;
    for(size_t i = from; i < to; i++) {
      most = std::max(most, std::fabs(a[i]));
    }
    return most;
  };
  EXPECT_GT(peak(3200, 4800), 1.5 * peak(1600, 3200));
}

TEST(Sound, TireRollingNoiseRisesWithSpeed) {
  shift::core::sound::TireVoice voice;
  const double sample_rate = 32000.0;
  const size_t n = 8000;
  std::vector<double> load(n, 1.0), slip(n, 0.0), acceleration(n, 0.0);
  std::vector<double> slow(n, 100.0 / 3.6), fast(n, 200.0 / 3.6);
  std::vector<float> a(n), b(n);
  shift::core::sound::TireSynthesizer one(voice, sample_rate);
  one.Render(n, slow.data(), load.data(), slip.data(), acceleration.data(),
             a.data());
  shift::core::sound::TireSynthesizer two(voice, sample_rate);
  two.Render(n, fast.data(), load.data(), slip.data(), acceleration.data(),
             b.data());
  /* the bands' rms is near rolling_level at 100 km/h, and twice the speed
  is 2^rolling_power louder */
  EXPECT_GT(Rms(a, 1000), 0.5 * voice.rolling_level);
  EXPECT_LT(Rms(a, 1000), 2.0 * voice.rolling_level);
  EXPECT_NEAR(Rms(b, 1000) / Rms(a, 1000), std::pow(2.0, voice.rolling_power),
              0.2 * std::pow(2.0, voice.rolling_power));
}

TEST(Sound, TireImpactRings) {
  /* a pulse of the tread's acceleration rings in the cavity, then dies */
  shift::core::sound::TireVoice voice;
  voice.rolling_level = voice.squeal_level = 0.0;
  const double sample_rate = 16000.0;
  const size_t n = 4000;
  std::vector<double> speed(n, 20.0), load(n, 1.0), slip(n, 0.0),
    acceleration(n, 0.0);
  acceleration[100] = 1000.0;
  std::vector<float> out(n);
  shift::core::sound::TireSynthesizer tire(voice, sample_rate);
  tire.Render(n, speed.data(), load.data(), slip.data(), acceleration.data(),
              out.data());
  EXPECT_EQ(out[50], 0.0f);
  double early = 0.0, late = 0.0;
  for(size_t i = 100; i < 400; i++) {
    early = std::max(early, std::fabs(static_cast<double>(out[i])));
  }
  for(size_t i = 3000; i < n; i++) {
    late = std::max(late, std::fabs(static_cast<double>(out[i])));
  }
  EXPECT_GT(early, 0.1);
  EXPECT_LT(late, 1e-3 * early);
}

/* a cut too short for a misfire to burn bangs as the ignition comes back, so
that every shift up of a dog box is heard, and the bangs are told */
TEST(Sound, EveryIgnitionCutBangs) {
  shift::core::sound::EngineVoice voice;
  voice.misfire_pop = 0.0;
  const size_t n = 4000;
  std::vector<double> w(n, 400.0), full(n, 1.0), ignition(n, 1.0);
  for(size_t i = 1600; i < 2100; i++) {
    ignition[i] = 0.0;
  }
  std::vector<float> a(n);
  shift::core::sound::EngineSynthesizer engine(voice, 16000.0);
  engine.Render(n, w.data(), full.data(), a.data(), ignition.data());
  ASSERT_EQ(engine.get_bangs().size(), 1u);
  EXPECT_EQ(engine.get_bangs()[0].sample, 2100u);
  EXPECT_GT(engine.get_bangs()[0].size, 0.5);
  /* and none without fuel */
  std::vector<double> none(n, 0.0);
  engine.Configure(voice, 16000.0);
  engine.Render(n, w.data(), none.data(), a.data(), ignition.data());
  EXPECT_TRUE(engine.get_bangs().empty());
}

/* gravel is louder than a paved road, louder still as the tire slides, and
silent under a tire that is in the air or at rest */
TEST(Sound, TireOnGravel) {
  shift::core::sound::TireVoice voice;
  const size_t n = 16000;
  const auto level = [&](double v, double contact, double sliding,
                         double stones) {
    std::vector<double> speed(n, v), load(n, contact), slip(n, sliding),
      none(n, 0.0), share(n, stones);
    std::vector<float> out(n);
    shift::core::sound::TireSynthesizer tire(voice, 32000.0);
    tire.Render(n, speed.data(), load.data(), slip.data(), none.data(),
                out.data(), share.data());
    return Rms(out, 1000);
  };
  const double gravel = level(20.0, 1.0, 0.0, 1.0);
  EXPECT_GT(gravel, 2.0 * level(20.0, 1.0, 0.0, 0.0));
  EXPECT_GT(level(20.0, 1.0, 5.0, 1.0), 1.15 * gravel);
  EXPECT_LT(gravel, 5.0);
  EXPECT_LT(level(20.0, 0.0, 0.0, 1.0), 1e-6);
  EXPECT_LT(level(0.0, 1.0, 0.0, 1.0), 1e-6);
}
