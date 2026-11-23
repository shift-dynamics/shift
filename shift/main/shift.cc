#include "shift/gui/workspace.h"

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
