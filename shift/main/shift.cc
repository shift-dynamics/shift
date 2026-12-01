#include "shift/gui/workspace.h"
#include "shift/core/gpu/device.h"

#include <QApplication>
#include <QCommandLineParser>
#include <QPalette>
#include <QStyleFactory>

#include <cmath>
#include <cstdio>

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
    if(parser.isSet("fps")) {
      request.frame_rate = parser.value("fps").toInt(&ok);
      if(!ok || request.frame_rate < 1) {
        error = "--fps takes a number of frames per second of at least 1";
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
  } else if(parser.isSet("start") || parser.isSet("fps") ||
            parser.isSet("settle")) {
    error = "--start, --fps and --settle need --video";
    return false;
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
  request.flex_mesh_surface = parser.isSet("mesh-surface");
  request.flex_mesh_edges = parser.isSet("mesh-edges");
  request.flex_constrained_nodes = parser.isSet("constrained-nodes");
  request.flex_stresses = parser.isSet("stresses");
  request.hide_floor = parser.isSet("no-floor");
  request.bilinear_terrain = parser.isSet("no-smooth-terrain");
  request.particle_spheres = parser.isSet("particle-spheres");
  request.follow_body = parser.value("follow");
  request.follow_ground = parser.isSet("follow-ground");
  if(request.follow_ground && request.follow_body.isEmpty()) {
    error = "--follow-ground needs --follow";
    return false;
  }
  return true;
}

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
    {"fps", "with --video: frames per second (default 30)", "n"},
    {"settle",
     "with --video and --samples: ray trace the first frame this many times "
     "before recording, as if the view had been still that long",
     "n"},
    {"time", "with --image: simulate to this time first, or show it from an HDF5 log; with --video: the time of the end (s)", "seconds"},
    {"size", "with --image or --video: size in pixels (default 1200x800)", "WIDTHxHEIGHT"},
    {"view",
     "with --image or --video: camera azimuth about +z from +x towards +y, "
     "and "
     "elevation above the x-y plane, in degrees",
     "AZIMUTH,ELEVATION"},
    {"frame",
     "with --image or --video: frame this sphere of the scene, not all of "
     "it, in the "
     "inertial frame",
     "X,Y,Z,RADIUS"},
    {"samples",
     "with --image: ray trace, averaging this many frames; with --video: "
     "this many for each frame of the video",
     "n"},
    {"no-floor", "with --image: hide the floor"},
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
    {"particle-spheres",
     "with --image: draw SPH soil as its particles, not as a surface over "
     "them"},
    {"follow",
     "with --image or --video: set the view at the start, and follow this "
     "body to --time",
     "body"},
    {"exposure",
     "brightness of the image in stops (default 0): each stop doubles the "
     "light before the tone curve",
     "stops"},
    {"tone-map",
     "the curve from the light of the scene to the colors of the screen: "
     "reinhard (default) or aces (filmic)",
     "curve"},
    {"section",
     "show a section of the models, as the Section box of the Simulation "
     "tab: the plane x-y, y-z or z-x, seen from its + or - side (the half "
     "on that side is cut away), offset from the origin along its normal, "
     "and turned by ANGLE degrees about the x, y or z AXIS, e.g. "
     "z-x,+,0.01 or x-y,-,0,x,30",
     "PLANE,SIDE,OFFSET[,AXIS,ANGLE]"},
    {"grain-speed",
     "color the grains of DEMs by their speed, as the Grains box of the "
     "Simulation tab: opaque, in the color at 1 of the color map, from "
     "FULL (model length units per second) on; at rest, and slower than "
     "REST (default 0), seen through with OPACITY (default 0.05)",
     "FULL[,OPACITY[,REST]]"},
    {"follow-ground",
     "with --follow: follow the ground under the body, level, so that the "
     "body is seen to bounce and tilt"},
  });
  parser.process(app);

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
    if(!error.isEmpty() || !ParseImageRequest(parser, request, error)) {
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
  if(parser.isSet("exposure")) {
    bool ok = false;
    const double stops = parser.value("exposure").toDouble(&ok);
    if(!ok) {
      std::fprintf(stderr, "shift: --exposure takes a number of stops\n");
      return 1;
    }
    window.set_exposure(float(stops));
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
  if(parser.isSet("grain-speed")) {
    const QStringList grain = parser.value("grain-speed").split(',');
    bool ok_full = false, ok_opacity = true;
    const double full = grain[0].toDouble(&ok_full);
    const double opacity =
      grain.size() > 1 ? grain[1].toDouble(&ok_opacity) : 0.05;
    bool ok_rest = true;
    const double rest = grain.size() > 2 ? grain[2].toDouble(&ok_rest) : 0.0;
    if(grain.size() > 3 || !ok_full || !(full > 0.0) || !ok_opacity ||
       !(opacity > 0.0 && opacity <= 1.0) || !ok_rest ||
       !(rest >= 0.0 && rest < full)) {
      std::fprintf(stderr, "shift: --grain-speed takes "
                           "FULL[,OPACITY[,REST]]: a speed above 0, an "
                           "opacity above 0, at most 1, and a speed of rest "
                           "from 0 to below FULL, e.g. 0.02,0.05,0.001\n");
      return 1;
    }
    window.set_grain_speed_colors(full, opacity, rest);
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
