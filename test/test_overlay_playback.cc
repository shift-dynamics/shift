/* The overlay in the viewer: the sources of the readouts recorded at each
knot point of a run (shift::gui::Simulation) and shown as text at the time
shown, interpolated linearly, held, or at the update rate; and the image the
viewport blends over the frame (shift::gui::OverlayLayer), which draws each
readout inside its panel, placed by its anchor */

#include <gtest/gtest.h>

#include <QGuiApplication>
#include <QImage>

#include <chrono>
#include <string>
#include <cstdio>
#include <fstream>
#include <string>
#include <thread>

#include "shift/core/context.h"
#include "shift/gui/overlay_layer.h"
#include "shift/gui/scene.h"
#include "shift/gui/simulation.h"

/* fonts need an application; the offscreen platform needs no display */
static void EnsureOverlayApplication() {
  static int argc = 1;
  static char name[] = "shift-test";
  static char* argv[] = {name, nullptr};
  if(!QGuiApplication::instance()) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    new QGuiApplication(argc, argv);
  }
}

/* a rotor at rest, its knot points every 0.1 s, with readouts of the time:
linear, held, and at 4 Hz, and one of a sensor */
static const char* const kModel = R"({
  "model_parameters": {"version": "0.2",
    "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
              "time": "seconds"},
    "gravity": [0.0, 0.0, 9.81], "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_span": 0.5, "time_step": 0.1,
                     "relative_error": 1e-9, "absolute_error": 1e-11}]},
  "assemblies": [{"name": "spinner",
    "bodies": [{"name": "rotor", "center_of_mass": [0, 0, 0],
      "inertia": {"mass": 1, "Ixx": 0.01, "Iyy": 0.01, "Izz": 0.01,
                  "Ixy": 0, "Iyz": 0, "Izx": 0}}],
    "joints": [{"name": "bearing", "type": "revolute", "axis": [0, 0, 1],
                "parent": [["fixed"], "origin"],
                "child": [["rotor"], "origin"]}],
    "sensors": [{"type": "joint", "name": "speed", "joint": "bearing",
                 "quantity": "velocity"}]}],
  "overlay": [
    {"name": "linear", "source": ["time"], "scale": 1000, "format": "%.0f",
     "units": " ms"},
    {"name": "held", "source": ["time"], "format": "%.17g",
     "interpolation": "hold"},
    {"name": "slow", "source": ["time"], "scale": 1000, "format": "%.0f",
     "update_rate": 4},
    {"name": "speed", "source": ["sensors", "speed", "value"],
     "format": "%.1f", "label": "RPM ", "position": [0.5, 0.5],
     "anchor": "center"}]})";

static std::vector<shift::gui::OverlayText>
OverlayAt(shift::gui::Simulation& simulation, double t) {
  simulation.ShowTime(t);
  shift::gui::Poses poses;
  simulation.TakePoses(poses);
  return poses.overlay;
}

TEST(OverlayPlayback, RecordsTheSourcesAndShowsThemAtTheTimeShown) {
  const std::string path = testing::TempDir() + "/overlay_playback.json";
  {
    std::ofstream file(path);
    file << kModel;
  }
  shift::gui::Simulation simulation;
  simulation.Load(path);
  std::remove(path.c_str());
  ASSERT_EQ(simulation.get_scene().readouts.size(), 4u);
  const shift::gui::SceneReadout& speed = simulation.get_scene().readouts[3];
  EXPECT_EQ(speed.anchor[0], 0);
  EXPECT_EQ(speed.anchor[1], 0);
  EXPECT_EQ(simulation.get_scene().readouts[0].anchor[0], -1);
  EXPECT_EQ(speed.weight, 600);
  simulation.Run();
  while(simulation.is_computing()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_TRUE(simulation.get_error().empty()) << simulation.get_error();
  ASSERT_GE(simulation.get_computed_time(), 0.5 - 1e-9);

  /* the integrator records a knot point at its first step at or past each
  0.1 s: the time held is that of the knot point at or before the time
  shown, which shows itself and holds until the next */
  auto texts = OverlayAt(simulation, 0.15);
  ASSERT_EQ(texts.size(), 4u);
  EXPECT_EQ(texts[0].number, "150");
  EXPECT_EQ(texts[0].units, " ms");
  const double knot = std::stod(texts[1].number);
  EXPECT_GE(knot, 0.1);
  EXPECT_LE(knot, 0.15);
  EXPECT_EQ(OverlayAt(simulation, knot)[1].number, texts[1].number);
  EXPECT_LT(std::stod(OverlayAt(simulation, knot - 1e-6)[1].number), knot);
  EXPECT_EQ(OverlayAt(simulation, 0.5 * (knot + 0.15))[1].number,
            texts[1].number);
  /* at 4 Hz, the value at 0.25 s for any time from 0.25 to 0.5 s,
  interpolated there */
  texts = OverlayAt(simulation, 0.37);
  EXPECT_EQ(texts[0].number, "370");
  EXPECT_EQ(texts[2].number, "250");
  EXPECT_EQ(OverlayAt(simulation, 0.2)[2].number, "0");
  /* the output of the sensor, a rotor at rest */
  EXPECT_EQ(texts[3].label, "RPM ");
  EXPECT_EQ(texts[3].number, "0.0");
}

TEST(OverlayPlayback, DrawsEachReadoutInsideItsPanel) {
  EnsureOverlayApplication();
  const QSize size(640, 360);
  shift::gui::SceneReadout corner;
  corner.position[0] = 0.95f;
  corner.position[1] = 0.9f;
  corner.anchor[0] = 1;
  corner.anchor[1] = 1;
  corner.size = 0.08f;
  shift::gui::SceneReadout shadowed;
  shadowed.position[0] = 0.05f;
  shadowed.position[1] = 0.05f;
  shadowed.background[3] = 0.f; // no panel: the text over its shadow
  shift::gui::OverlayText speed{"", "87", " mph"};
  shift::gui::OverlayText gear{"GEAR ", "4", ""};
  const QRectF panel = shift::gui::OverlayLayer::Bounds(corner, speed, size);
  /* the anchor's corner at the position */
  EXPECT_NEAR(panel.right(), 0.95 * 640, 1e-6);
  EXPECT_NEAR(panel.bottom(), 0.9 * 360, 1e-6);
  EXPECT_GT(panel.width(), panel.height());
  /* tabular figures: the same width whatever the digits */
  const QRectF ones = shift::gui::OverlayLayer::Bounds(
    corner, shift::gui::OverlayText{"", "11", " mph"}, size);
  EXPECT_NEAR(ones.width(), panel.width(), 1e-6);

  const QImage image =
    shift::gui::OverlayLayer::Draw({corner, shadowed}, {speed, gear}, size);
  ASSERT_EQ(image.size(), size);
  ASSERT_EQ(image.format(), QImage::Format_RGBA8888_Premultiplied);
  const QRectF text =
    shift::gui::OverlayLayer::Bounds(shadowed, gear, size).adjusted(-8, -8,
                                                                    8, 8);
  int inside = 0, outside = 0, white = 0;
  for(int y = 0; y < size.height(); y++) {
    for(int x = 0; x < size.width(); x++) {
      const QRgb pixel = image.pixel(x, y);
      const bool drawn = qAlpha(pixel) > 0;
      const QPointF at(x + 0.5, y + 0.5);
      /* the panel, and the pixels its antialiased edges touch */
      if(panel.adjusted(-1, -1, 1, 1).contains(at) || text.contains(at)) {
        inside += drawn;
        white += drawn && qRed(pixel) > 240 && qGreen(pixel) > 240;
      } else {
        outside += drawn;
      }
    }
  }
  /* the panel filled, the text in white on it and over the shadow, nothing
  outside */
  EXPECT_GT(inside, int(panel.width() * panel.height() * 0.9));
  EXPECT_GT(white, 20);
  EXPECT_EQ(outside, 0);
  /* the panel's translucent black, premultiplied, between the glyphs */
  const QRgb fill = image.pixel(int(panel.left() + 3), int(panel.center().y()));
  EXPECT_NEAR(qAlpha(fill), 0.45 * 255, 2);
  EXPECT_LE(qRed(fill), 2);
}
