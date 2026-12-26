#include "shift/core/gpu/device.h"
#include "shift/core/context.h"
#include "shift/gui/dlss.h"
#include "shift/gui/hardware_ray_tracing.h"
#include "shift/gui/simulation.h"
#include "shift/gui/workspace.h"
#include "shift/core/gpu/device.h"

#include <QApplication>
#include <QCommandLineParser>
#include <QPalette>
#include <QStyleFactory>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

namespace shift::main {

/*! \brief parse the command line options of the viewer into request;
 * returns false, with a message in error, if one is invalid */
static bool ParseImageRequest(const QCommandLineParser& parser,
                              shift::gui::Workspace::ImageRequest& request,
                              QString& error) {
  request.video = parser.isSet("video");
  request.filename = parser.value(request.video ? "video" : "image");
  bool ok = true;
  if(request.video) {
    if(!parser.isSet("time")) {
      error = "--video needs --time, the time of its end";
      return false;
    }
    if(parser.isSet("start")) {
      request.start = parser.value("start").toDouble(&ok);
      if(!ok || request.start < 0.0) {
        error = "--start takes a time of at least 0 s";
        return false;
      }
    }
    if(parser.isSet("settle")) {
      request.settle = parser.value("settle").toInt(&ok);
      if(!ok || request.settle < 0) {
        error = "--settle takes a number of frames of at least 0";
        return false;
      }
    }
    if(parser.isSet("speed")) {
      request.speed = parser.value("speed").toDouble(&ok);
      if(!ok || !(request.speed > 0.0)) {
        error = "--speed takes a factor greater than 0";
        return false;
      }
    }
  } else if(parser.isSet("start") || parser.isSet("settle") ||
            parser.isSet("speed")) {
    error = "--start, --settle and --speed need --video";
    return false;
  }
  // an image's too: the exposure of the motion blur is a share of a frame
  if(parser.isSet("fps")) {
    request.frame_rate = parser.value("fps").toInt(&ok);
    if(!ok || request.frame_rate < 1) {
      error = "--fps takes a number of frames per second of at least 1";
      return false;
    }
  }
  if(parser.isSet("time")) {
    request.time = parser.value("time").toDouble(&ok);
    if(!ok || request.time < 0.0) {
      error = "--time takes a time of at least 0 s";
      return false;
    }
  }
  if(request.video && request.time <= request.start) {
    error = "--video needs --time after --start";
    return false;
  }
  if(parser.isSet("size")) {
    const QStringList size = parser.value("size").split('x');
    int width = 0, height = 0;
    bool ok_height = false;
    if(size.size() == 2) {
      width = size[0].toInt(&ok);
      height = size[1].toInt(&ok_height);
    }
    if(size.size() != 2 || !ok || !ok_height || width < 16 || height < 16) {
      error = "--size takes WIDTHxHEIGHT in pixels, e.g. 1200x800";
      return false;
    }
    request.size = QSize(width, height);
  }
  if(parser.isSet("frame")) {
    const QStringList frame = parser.value("frame").split(',');
    double values[4] = {0.0, 0.0, 0.0, 0.0};
    bool all = frame.size() == 4;
    for(int i = 0; all && i < 4; i++) {
      values[i] = frame[i].toDouble(&all);
    }
    if(!all || !(values[3] > 0.0)) {
      error = "--frame takes X,Y,Z,RADIUS, with a radius above 0";
      return false;
    }
    request.set_frame = true;
    request.frame_center =
      ksl_vec3f(float(values[0]), float(values[1]), float(values[2]));
    request.frame_radius = float(values[3]);
  }
  if(parser.isSet("view")) {
    const QStringList view = parser.value("view").split(',');
    bool ok_elevation = false;
    if(view.size() == 2) {
      request.azimuth = float(view[0].toDouble(&ok) * M_PI / 180.0);
      request.elevation = float(view[1].toDouble(&ok_elevation) * M_PI / 180.0);
    }
    if(view.size() != 2 || !ok || !ok_elevation) {
      error = "--view takes AZIMUTH,ELEVATION in degrees, e.g. 35,20";
      return false;
    }
    request.set_view = true;
  }
  if(parser.isSet("samples")) {
    request.samples = parser.value("samples").toInt(&ok);
    if(!ok || request.samples < 1) {
      error = "--samples takes a number of ray traced frames of at least 1";
      return false;
    }
  }
  if(parser.isSet("deformation-scale")) {
    request.deformation_scale = parser.value("deformation-scale").toDouble(&ok);
    if(!ok || request.deformation_scale < 0.0) {
      error = "--deformation-scale takes a factor of at least 0";
      return false;
    }
  }
  if(parser.isSet("lod-tolerance")) {
    request.lod_tolerance = parser.value("lod-tolerance").toDouble(&ok);
    if(!ok || request.lod_tolerance < 0.0) {
      error = "--lod-tolerance takes a number of pixels of at least 0";
      return false;
    }
  }
  if(parser.isSet("draw-distance-scale")) {
    request.draw_distance_scale =
      parser.value("draw-distance-scale").toDouble(&ok);
    if(!ok || request.draw_distance_scale < 1.0) {
      error = "--draw-distance-scale takes a factor of at least 1";
      return false;
    }
  }
  if(parser.isSet("frame-times")) {
    if(request.video) {
      error = "--frame-times needs --image, not --video";
      return false;
    }
    request.frame_times = parser.value("frame-times").toInt(&ok);
    if(!ok || request.frame_times < 1) {
      error = "--frame-times takes a number of frames of at least 1";
      return false;
    }
  }
  request.flex_mesh_surface = parser.isSet("mesh-surface");
  request.flex_mesh_edges = parser.isSet("mesh-edges");
  request.shell_facets = parser.isSet("shell-facets");
  request.flex_constrained_nodes = parser.isSet("constrained-nodes");
  request.flex_stresses = parser.isSet("stresses");
  request.hide_floor = parser.isSet("no-floor");
  request.hide_overlay = parser.isSet("no-overlay");
  request.no_audio = parser.isSet("no-audio");
  request.bilinear_terrain = parser.isSet("no-smooth-terrain");
  request.particle_spheres = parser.isSet("particle-spheres");
  request.follow_body = parser.value("follow");
  request.follow_ground = parser.isSet("follow-ground");
  request.follow_drone = parser.isSet("follow-drone");
  if(request.follow_ground && request.follow_body.isEmpty()) {
    error = "--follow-ground needs --follow";
    return false;
  }
  if(request.follow_drone && request.follow_body.isEmpty()) {
    error = "--follow-drone needs --follow";
    return false;
  }
  if(request.follow_drone && request.follow_ground) {
    error = "--follow-drone and --follow-ground cannot be given together";
    return false;
  }
  return true;
}

} // namespace shift::main

int main(int argc, char* argv[]) {
  shift::core::gpu::ConfigureDriverEnvironment(); // before any Vulkan call
  QApplication app(argc, argv);
  QApplication::setApplicationName("shift");
  QApplication::setStyle(QStyleFactory::create("Fusion"));

  QCommandLineParser parser;
  parser.setApplicationDescription("Shift multibody dynamics viewer");
  parser.addHelpOption();
  parser.addPositionalArgument("model", "model JSON or YAML file, or HDF5 log, to open");
  parser.addOptions({
    {"image", "render the model to an image file (PNG, JPEG, ...) and quit",
     "file"},
    {"video",
     "render the model from --start to --time to a video file (MP4, WebM, "
     "...) and quit; a .png file writes numbered images instead",
     "file"},
    {"start", "with --video: the time of the first frame (default 0 s)",
     "seconds"},
    {"fps",
     "with --video: frames per second (default 30); with --image, those of "
     "the camera whose exposure --motion-blur takes",
     "n"},
    {"speed",
     "with --video: simulated seconds per second of video, as the "
     "playback's Speed (default 1)",
     "factor"},
    {"settle",
     "with --video and --samples: ray trace the first frame this many times "
     "before recording, as if the view had been still that long",
     "n"},
    {"time", "with --image: simulate to this time first, or show it from an HDF5 log; with --video: the time of the end (s)", "seconds"},
    {"size", "with --image or --video: size in pixels (default 1200x800)", "WIDTHxHEIGHT"},
    {"view",
     "with --image or --video: camera azimuth about +z from +x towards +y, "
     "and "
     "elevation above the x-y plane, in degrees; in place of the start of "
     "the model's follow_camera",
     "AZIMUTH,ELEVATION"},
    {"frame",
     "with --image or --video: frame this sphere of the scene, not all of "
     "it, in the "
     "inertial frame; in place of the start of the model's follow_camera",
     "X,Y,Z,RADIUS"},
    {"samples",
     "with --image: ray trace, averaging this many frames; with --video: "
     "this many for each frame of the video",
     "n"},
    {"no-floor", "with --image: hide the floor"},
    {"no-overlay",
     "with --image or --video: do not draw the model's overlay (its "
     "readouts, as speed and gear)"},
    {"no-audio",
     "with --video: no sound track (the sound of the model's sound "
     "sensors, as heard from the camera)"},
    {"lod-tolerance",
     "with --image or --video: the level of detail tolerance, pixels (0: "
     "the meshes themselves); Settings > Rendering > Export level of detail "
     "tolerance by default (2)",
     "pixels"},
    {"draw-distance-scale",
     "with --image or --video: the factor of the draw distance of scenery; "
     "Settings > Rendering > Export draw distance by default (3)",
     "factor"},
    {"gpu-profile",
     "print the mean GPU time of each pass of the ray traced frames: after "
     "an --image or --video, or every 300 frames in the viewer"},
    {"frame-times",
     "with --image: render the image this many times more first, and print "
     "the time each frame takes (ms): the median, least and greatest",
     "n"},
    {"deformation-scale",
     "with --image: draw the deformation of flexible bodies this many times "
     "as large",
     "factor"},
    {"mesh-surface",
     "with --image: draw flexible bodies by the surface of their finite "
     "element mesh, not their CAD"},
    {"mesh-edges",
     "with --image: draw the edges of the finite elements of flexible "
     "bodies"},
    {"shell-facets",
     "with --image: draw layered ANCF shells as their elements are, "
     "bilinear between the nodes, not as a smooth surface through them"},
    {"stresses",
     "with --image: draw the stress on flexible bodies, on the surface "
     "drawn (the CAD solid's, or the mesh's with --mesh-surface): the "
     "quantity, color map and range of Edit > Settings"},
    {"constrained-nodes",
     "with --image: draw as points the nodes of flexible bodies that their "
     "joints' attachments tie to their frames"},
    {"no-smooth-terrain",
     "with --image: draw deformable terrain bilinearly between its nodes, as "
     "the soil models see it"},
    // temporary, until the scene has liquids: to be removed then
    {"particle-spheres",
     "with --image: draw SPH soil as its particles, not as a surface over "
     "them"},
    {"liquid-leaks",
     "with an HDF5 log of an SPH liquid and --particle-spheres: draw its "
     "particles over the box X0..X1, Y0..Y1 colored by where each is against "
     "the markers under the soil (pale free, orange among the markers, red "
     "under them), those that go under the soil large and red with a trail "
     "of the TRAIL seconds before (default 0.5), the markers as grey points "
     "and an SCM terrain's grid dotted",
     "X0,X1,Y0,Y1[,TRAIL]"},
    {"follow",
     "with --image or --video: set the view at the start, and follow this "
     "body to --time; in place of the body and mode of the model's "
     "model_parameters follow_camera",
     "body"},
    {"exposure",
     "brightness of the image in stops (default 0): each stop doubles the "
     "light before the tone curve",
     "stops"},
    {"dust",
     "the dust that tires and impacts raise on loose ground: on or off, in "
     "place of the setting",
     "on|off"},
    {"flames",
     "the flames of the bangs in an exhaust: on or off, in place of the "
     "setting",
     "on|off"},
    {"tone-map",
     "the curve from the light of the scene to the colors of the screen: "
     "reinhard (default) or aces (filmic)",
     "curve"},
    {"dlss",
     "NVIDIA DLSS for the ray traced view in this session, in place of the "
     "setting, and for --image and --video too (which otherwise do without "
     "it): off, dlaa, quality, balanced, performance or ultra_performance",
     "mode"},
    {"output-scale",
     "the share (0.25 to 1) of the window's width and height that the ray "
     "traced view is made at before it is scaled up to the window, in this "
     "session in place of the setting; for --image and --video only with "
     "--dlss or --denoiser",
     "share"},
    {"denoiser",
     "the denoiser of the ray traced view with DLSS in this session, in "
     "place of the setting, and for --image and --video too: shift "
     "(Shift's own) or ray_reconstruction (NVIDIA DLSS Ray Reconstruction)",
     "denoiser"},
    {"motion-blur",
     "the motion blur of the ray traced view, in this session in place of "
     "the setting, and for --image and --video: off, fast (each frame "
     "blurred along the motion of its pixels) or shutter (images and "
     "videos the mean of their --samples spread through the exposure)",
     "blur"},
    {"shutter-angle",
     "the share of each frame, of 360 degrees, that the shutter is open "
     "for --motion-blur, in this session in place of the setting (default "
     "180)",
     "degrees"},
    {"section",
     "show a section of the models, as the Section box of the Simulation "
     "tab: the plane x-y, y-z or z-x, seen from its + or - side (the half "
     "on that side is cut away), offset from the origin along its normal, "
     "and turned by ANGLE degrees about the x, y or z AXIS, e.g. "
     "z-x,+,0.01 or x-y,-,0,x,30",
     "PLANE,SIDE,OFFSET[,AXIS,ANGLE]"},
    {"particle-speed",
     "color the particles of DEMs by their speed, as the Particles box of the "
     "Simulation tab: opaque, in the color at 1 of the color map, from "
     "FULL (model length units per second) on; at rest, and slower than "
     "REST (default 0), seen through with OPACITY (default 0.05)",
     "FULL[,OPACITY[,REST]]"},
    {"liquid-smoothing",
     "widen the kernel of the simulation by FACTOR for the surface of a "
     "liquid that the ray tracer draws: wider smooths the jitter of the "
     "particles at the surface and rounds its smallest features "
     "(default 1.5)",
     "FACTOR"},
    {"follow-ground",
     "with --follow: follow the ground under the body, level, so that the "
     "body is seen to bounce and tilt"},
    {"follow-drone",
     "with --follow: follow the body with a camera drone, which takes off "
     "from the start's view and keeps that place from the body, behind it "
     "measured from the direction it moves in, flying over the ground and "
     "around the trees"},
    {"no-hardware-ray-tracing",
     "ray trace with compute shaders, not the GPU's ray tracing hardware"},
    {"no-opacity-micromaps",
     "with hardware ray tracing: test alpha-cut-out leaves in a shader, "
     "without opacity micromaps"},
    {"dlss-log", "log the NVIDIA NGX (DLSS) runtime verbosely"},
    {"vulkan-validation",
     "enable the Khronos Vulkan validation layer; its messages are logged "
     "as warnings"},
    {"gpu-device",
     "the Vulkan device for GPU computation (SPH soil, DEM particles): the "
     "first whose name contains this, e.g. llvmpipe (default: a discrete "
     "GPU, else an integrated one, else any)",
     "name"},
    {"tire-threads",
     "the threads that evaluate the tires (Iowa, Fiala, PAC2002, ring) at "
     "once, on rigid terrains: 1 one at a time, 0 as many as save time "
     "(default 0); the results are the same for any count",
     "count"},
  });
  parser.process(app);
  shift::gui::HardwareRayTracing::set_enabled(
    !parser.isSet("no-hardware-ray-tracing"));
  shift::gui::HardwareRayTracing::set_opacity_micromaps(
    !parser.isSet("no-opacity-micromaps"));
  shift::gui::Dlss::set_logging(parser.isSet("dlss-log"));
  shift::core::gpu::Device::set_validation(parser.isSet("vulkan-validation"));
  shift::core::gpu::Device::set_default_name(
    parser.value("gpu-device").toStdString());
  if(parser.isSet("tire-threads")) {
    shift::core::Context::set_tire_threads(
      std::max(0, parser.value("tire-threads").toInt()));
  }
  if(parser.isSet("liquid-leaks")) {
    const QStringList parts = parser.value("liquid-leaks").split(',');
    bool ok = parts.size() == 4 || parts.size() == 5;
    std::array<float, 4> box = {0.f, 0.f, 0.f, 0.f};
    float trail = 0.5f;
    for(int k = 0; ok && k < parts.size(); k++) {
      const float value = parts[k].toFloat(&ok);
      if(k < 4) {
        box[size_t(k)] = value;
      } else {
        trail = value;
      }
    }
    if(!ok || !(box[0] < box[1]) || !(box[2] < box[3]) || !(trail >= 0.f)) {
      std::fprintf(stderr, "shift: --liquid-leaks needs X0,X1,Y0,Y1[,TRAIL] "
                           "with X0 < X1, Y0 < Y1 and TRAIL not negative\n");
      return 1;
    }
    shift::gui::Simulation::set_liquid_leaks(box, trail);
  }

  shift::gui::Workspace::ImageRequest request;
  const bool image = parser.isSet("image") || parser.isSet("video");
  if(image) {
    QString error;
    if(parser.isSet("image") && parser.isSet("video")) {
      error = "--image and --video cannot be given together";
    } else if(parser.positionalArguments().isEmpty()) {
      error = parser.isSet("video") ? "--video needs a model file"
                                    : "--image needs a model file";
    }
    if(!error.isEmpty() ||
       !shift::main::ParseImageRequest(parser, request, error)) {
      std::fprintf(stderr, "shift: %s\n", error.toLocal8Bit().constData());
      return 1;
    }
  }

  QPalette palette;
  palette.setColor(QPalette::Window, QColor(45, 45, 48));
  palette.setColor(QPalette::WindowText, QColor(220, 220, 220));
  palette.setColor(QPalette::Base, QColor(30, 30, 32));
  palette.setColor(QPalette::AlternateBase, QColor(45, 45, 48));
  palette.setColor(QPalette::ToolTipBase, QColor(45, 45, 48));
  palette.setColor(QPalette::ToolTipText, QColor(220, 220, 220));
  palette.setColor(QPalette::Text, QColor(220, 220, 220));
  palette.setColor(QPalette::Button, QColor(55, 55, 58));
  palette.setColor(QPalette::ButtonText, QColor(220, 220, 220));
  palette.setColor(QPalette::Highlight, QColor(42, 130, 218));
  palette.setColor(QPalette::HighlightedText, Qt::white);
  palette.setColor(QPalette::Disabled, QPalette::Text, QColor(120, 120, 120));
  palette.setColor(QPalette::Disabled, QPalette::ButtonText,
                   QColor(120, 120, 120));
  QApplication::setPalette(palette);

  shift::gui::Workspace window;
  window.set_gpu_profile(parser.isSet("gpu-profile"));
  if(parser.isSet("exposure")) {
    bool ok = false;
    const double stops = parser.value("exposure").toDouble(&ok);
    if(!ok) {
      std::fprintf(stderr, "shift: --exposure takes a number of stops\n");
      return 1;
    }
    window.set_exposure(float(stops));
  }
  if(parser.isSet("dust")) {
    const QString dust = parser.value("dust");
    if(dust != "on" && dust != "off") {
      std::fprintf(stderr, "shift: --dust takes on or off\n");
      return 1;
    }
    window.set_dust_shown(dust == "on");
  }
  if(parser.isSet("flames")) {
    const QString flames = parser.value("flames");
    if(flames != "on" && flames != "off") {
      std::fprintf(stderr, "shift: --flames takes on or off\n");
      return 1;
    }
    window.set_flames_shown(flames == "on");
  }
  if(parser.isSet("tone-map")) {
    const QString curve = parser.value("tone-map");
    if(curve == "aces") {
      window.set_tone_curve(shift::gui::Viewport::ToneCurve::kAces);
    } else if(curve != "reinhard") {
      std::fprintf(stderr, "shift: --tone-map takes reinhard or aces\n");
      return 1;
    }
  }
  if(parser.isSet("dlss")) {
    const std::string mode = parser.value("dlss").toStdString();
    shift::gui::Dlss::Quality quality = shift::gui::Dlss::Quality::kQuality;
    if(mode == "off") {
      window.set_dlss(false, quality);
    } else if(shift::gui::Dlss::FindQuality(mode, quality)) {
      window.set_dlss(true, quality);
    } else {
      std::fprintf(stderr, "shift: --dlss takes off, dlaa, quality, "
                           "balanced, performance or ultra_performance\n");
      return 1;
    }
  }
  if(parser.isSet("output-scale")) {
    bool ok = false;
    const double scale = parser.value("output-scale").toDouble(&ok);
    if(!ok || scale < 0.25 || scale > 1.0) {
      std::fprintf(stderr, "shift: --output-scale takes a share from 0.25 "
                           "to 1\n");
      return 1;
    }
    window.set_output_scale(float(scale));
  }
  if(parser.isSet("denoiser")) {
    const QString denoiser = parser.value("denoiser");
    if(denoiser != "shift" && denoiser != "ray_reconstruction") {
      std::fprintf(stderr,
                   "shift: --denoiser takes shift or ray_reconstruction\n");
      return 1;
    }
    window.set_ray_reconstruction(denoiser == "ray_reconstruction");
  }
  if(parser.isSet("motion-blur")) {
    const QString blur = parser.value("motion-blur");
    if(blur == "off") {
      window.set_motion_blur(shift::gui::Viewport::MotionBlur::kOff);
    } else if(blur == "fast") {
      window.set_motion_blur(shift::gui::Viewport::MotionBlur::kFast);
    } else if(blur == "shutter") {
      window.set_motion_blur(shift::gui::Viewport::MotionBlur::kShutter);
    } else {
      std::fprintf(stderr,
                   "shift: --motion-blur takes off, fast or shutter\n");
      return 1;
    }
  }
  if(parser.isSet("shutter-angle")) {
    bool ok = false;
    const double degrees = parser.value("shutter-angle").toDouble(&ok);
    if(!ok || degrees < 1.0 || degrees > 360.0) {
      std::fprintf(stderr, "shift: --shutter-angle takes degrees from 1 to "
                           "360\n");
      return 1;
    }
    window.set_shutter_angle(float(degrees));
  }
  if(parser.isSet("section")) {
    const QStringList section = parser.value("section").split(',');
    const QStringList planes = {"x-y", "y-z", "z-x"};
    const QStringList sides = {"+", "-"};
    const QStringList axes = {"x", "y", "z"};
    bool ok_offset = false, ok_angle = true;
    const int size = int(section.size());
    const int plane = size > 0 ? int(planes.indexOf(section[0])) : -1;
    const int side = size > 1 ? int(sides.indexOf(section[1])) : -1;
    const double offset = size > 2 ? section[2].toDouble(&ok_offset) : 0.0;
    const int axis = size == 5 ? int(axes.indexOf(section[3])) : 0;
    const double angle = size == 5 ? section[4].toDouble(&ok_angle) : 0.0;
    if((size != 3 && size != 5) || plane < 0 || side < 0 || !ok_offset ||
       axis < 0 || !ok_angle) {
      std::fprintf(stderr, "shift: --section takes PLANE,SIDE,OFFSET or "
                           "PLANE,SIDE,OFFSET,AXIS,ANGLE: PLANE x-y, y-z or "
                           "z-x, SIDE + or -, AXIS x, y or z, e.g. "
                           "z-x,+,0.01\n");
      return 1;
    }
    window.set_section(plane, side, offset, axis, angle);
  }
  if(parser.isSet("liquid-smoothing")) {
    bool ok = false;
    const double factor = parser.value("liquid-smoothing").toDouble(&ok);
    if(!ok || !(factor >= 1.0 && factor <= 4.0)) {
      std::fprintf(stderr, "shift: --liquid-smoothing takes a factor from "
                           "1 to 4, e.g. 1.5\n");
      return 1;
    }
    window.set_liquid_smoothing(factor);
  }
  if(parser.isSet("particle-speed")) {
    const QStringList values = parser.value("particle-speed").split(',');
    bool ok_full = false, ok_opacity = true;
    const double full = values[0].toDouble(&ok_full);
    const double opacity =
      values.size() > 1 ? values[1].toDouble(&ok_opacity) : 0.05;
    bool ok_rest = true;
    const double rest =
      values.size() > 2 ? values[2].toDouble(&ok_rest) : 0.0;
    if(values.size() > 3 || !ok_full || !(full > 0.0) || !ok_opacity ||
       !(opacity > 0.0 && opacity <= 1.0) || !ok_rest ||
       !(rest >= 0.0 && rest < full)) {
      std::fprintf(stderr, "shift: --particle-speed takes "
                           "FULL[,OPACITY[,REST]]: a speed above 0, an "
                           "opacity above 0, at most 1, and a speed of rest "
                           "from 0 to below FULL, e.g. 0.02,0.05,0.001\n");
      return 1;
    }
    window.set_particle_speed_colors(full, opacity, rest);
  }
  window.show();
  if(!parser.positionalArguments().isEmpty()) {
    const QString model = parser.positionalArguments().first();
    if(image) {
      // no dialogs: nobody may be there to close them
      QString error;
      if(!window.Open(model, &error)) {
        std::fprintf(stderr, "shift: %s\n", error.toLocal8Bit().constData());
        return 1;
      }
      window.SaveImage(request);
    } else {
      window.Open(model);
    }
  }
  return app.exec();
}
