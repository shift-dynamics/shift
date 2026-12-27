#ifndef SHIFT_GUI_WORKSPACE_H_
#define SHIFT_GUI_WORKSPACE_H_

#include "shift/core/follow_camera.h"
#include "shift/gui/settings.h"
#include "shift/gui/simulation.h"
#include "shift/gui/viewport.h"

#include <map>
#include <set>
#include <string>
#include <vector>

#include <json/json.h>

#include <QElapsedTimer>
#include <QMainWindow>
#include <QPointer>
#include <QSize>
#include "ksl/vec3.h"

class QAction;
class QCheckBox;
class QComboBox;
class QDial;
class QDoubleSpinBox;
class QAbstractSpinBox;
class QHBoxLayout;
class QGridLayout;
class QGroupBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QSlider;
class QSpinBox;
class QTabWidget;
class QToolButton;
class QVBoxLayout;
class QTimer;
class QTreeWidget;
class QTreeWidgetItem;

namespace shift {
namespace core {
class Substructure;
namespace collision_geometry {
class Base;
}
namespace body {
class Base;
class Flex;
}
class Assembly;
namespace joint {
class Base;
}
namespace parameter {
class List;
class Value;
}
} // namespace core

namespace gui {

class AudioPlayer;
class VideoEncoder;

class PlaybackSlider;
class VideoTrimmer;
class Viewport;
class ModeWindow;

/*!
@brief Main window, following the layout of the original OpenGL workspace

- left panel, Scene tab: model tree above the parameters of the selected
  object and a context panel for it. The tree follows the nesting of the
  model file: every object read from it (assemblies, bodies, joints,
  constraints, force modules, sensors, controllers, frames, geometry, ...)
  is an item in a folder named by its key, with joint values and mobility
  numbers. The parameters panel lists every parameter the selected object
  declares, read from the object as it is, and edits the selected one: a
  parameter that may change while the model runs is set at once, any other
  is written into the model's JSON and the model is loaded again from it
  (File > Save writes it to the model's files, File > Save and flatten to
  one new file). Orientations are edited as roll,
  pitch and yaw. Each coordinate frame, joint with an axis (revolute,
  prismatic, screw, gear) and body has an eye beside its icon that shows
  or hides its axes, the line of its axis, or its meshes in the viewport;
  a folder of them has an eye for all of them. When a model is opened the
  bodies are shown, the frames and joint axes hidden. Selecting a joint also shows its
  influence coefficients and jog sliders (Tx..Rz, or roll, pitch and yaw for
  the quaternion of a spherical or float joint)
- left panel, Simulation tab: model parameters and Run, and the export of
  the results as a video
- below the tabs: play/pause button and playback slider
- right: 3D viewport
*/
class Workspace : public QMainWindow {
  Q_OBJECT

public:
  /*! one step of a path into the model's JSON: a key, or an array index */
  struct JsonStep {
    std::string key;
    int index = -1;
    bool operator==(const JsonStep& other) const {
      return key == other.key && index == other.index;
    }
  };

  explicit Workspace(QWidget* parent = nullptr);
  ~Workspace() override;

  /*! \brief load a model JSON file, reporting errors in a dialog, or in
   * error if it is given (e.g. when rendering an image without a user) */
  bool Open(const QString& filename, QString* error = nullptr);

  /*! What SaveImage renders */
  struct ImageRequest {
    QString filename;          /*!< image file; the format from its suffix */
    double time = 0.0;         /*!< simulated time shown; the end of a
                                * video */
    /*! render a video from start to time, not an image: to filename, as
     * Simulation > Video exports, or, if its suffix is png, to numbered
     * PNG images, filename with _0000, _0001, ... before the suffix */
    bool video = false;
    double start = 0.0;        /*!< the time of a video's first frame */
    int frame_rate = 30;       /*!< a video's frames per second */
    double speed = 1.0;        /*!< a video's simulated seconds per second
                                * of video, as the playback's Speed */
    int settle = 0;            /*!< ray traced frames of the first frame's
                                * pose before a video's first frame, as if
                                * the view had been still that long */
    QSize size{1200, 800};     /*!< pixels */
    bool set_view = false;     /*!< use azimuth and elevation */
    float azimuth = 0.6f;      /*!< radians, see Camera */
    float elevation = 0.35f;   /*!< radians, see Camera */
    bool hide_floor = false;   /*!< hide the floor even if the model shows
                                * it (a model with a terrain hides it) */
    bool hide_overlay = false; /*!< View > Overlay off: no readouts drawn */
    bool no_audio = false; /*!< a video without its sound track */
    /*! the level of detail tolerance (pixels) and the factor of the draw
     * distance of scenery of the image or video (Settings > Rendering >
     * Export ...); below 0, as saved */
    double lod_tolerance = -1.0;
    double draw_distance_scale = -1.0;
    bool bilinear_terrain = false; /*!< View > Smooth deformable terrain
                                      off */
    bool particle_spheres = false; /*!< View > Soil surface off */
    QString follow_body;       /*!< if given, the camera is placed at the
                                * start and follows this body to time */
    bool follow_ground = false; /*!< follow the ground under the body, see
                                 * Viewport::FollowMode */
    bool follow_drone = false;  /*!< follow the body with the camera drone,
                                 * see Viewport::FollowMode */
    int samples = 0;           /*!< ray traced frames; 0 renders raster */
    double deformation_scale = -1.0; /*!< Settings > Flexible Bodies >
                                      * Deformation scale; below 0, as
                                      * saved */
    bool flex_mesh_surface = false; /*!< draw every flexible body by its
                                     * mesh's surface, not its CAD */
    bool flex_mesh_edges = false;   /*!< draw the edges of the elements of
                                     * every flexible body */
    bool shell_facets = false; /*!< Settings > Flexible bodies: shell facets */
    bool flex_constrained_nodes = false; /*!< draw the constrained nodes of
                                          * every flexible body */
    bool flex_stresses = false; /*!< draw the stress on every flexible
                                 * body */
    bool set_frame = false;    /*!< frame this sphere, not the whole scene */
    ksl_vec3f_t frame_center =
      ksl_vec3f(0.f, 0.f, 0.f); /*!< of the sphere, inertial frame */
    float frame_radius = 1.f;  /*!< of the sphere */
    /*! render the image this many times more before saving it, and print
     * how long each frame takes to render, CPU and GPU, to measure the
     * viewer's speed */
    int frame_times = 0;
  };

  /*! \brief render the open model at request.time to an image file, or
   * from request.start to request.time to a video (request.video), and
   * quit the application with exit status 0, or 1 on failure. Simulates
   * up to request.time first if it is after the start. Returns at once;
   * the work is done from the event loop once the viewport can render. */
  void SaveImage(const ImageRequest& request);

  /*! \brief the tone curve, as View > Tone mapping */
  void set_tone_curve(Viewport::ToneCurve curve);
  /*! \brief the exposure of the image in stops, as View > Exposure */
  void set_exposure(float stops);
  /*! \brief whether dust is drawn in this session, as Settings > Dust */
  void set_dust_shown(bool shown);
  /*! \brief whether exhaust flames are drawn, as Settings > Flames */
  void set_flames_shown(bool shown);
  /*! \brief see Viewport::set_gpu_profile; before the window is shown */
  void set_gpu_profile(bool profile);
  /*! \brief DLSS on in a mode, or off, for this session, over the
   * settings (Settings::is_dlss_enabled, Settings::get_dlss_quality), and
   * for images and videos too (Viewport::set_dlss_offscreen) */
  void set_dlss(bool enabled, Dlss::Quality quality);
  /*! \brief DLSS Ray Reconstruction on or off for this session, over the
   * settings (Settings::is_ray_reconstruction_enabled), and for images and
   * videos too (Viewport::set_dlss_offscreen) */
  void set_ray_reconstruction(bool enabled);
  /*! \brief the motion blur for this session, over the settings
   * (Settings::get_motion_blur), see Viewport::set_motion_blur */
  void set_motion_blur(Viewport::MotionBlur blur);
  /*! \brief the shutter angle (degrees) for this session, over the
   * settings (Settings::get_shutter_angle) and the model's follow_camera
   * shutter_angle (--shutter-angle) */
  void set_shutter_angle(float degrees);
  /*! \brief the shutter angle (degrees) the viewer takes: \p given (the
   * command line's, > 0) if given, else the model's follow_camera
   * shutter_angle if \p follow gives it, else \p setting (the viewer's
   * settings) */
  static double ShutterAngle(const shift::core::FollowCamera* follow,
                             double setting, double given);
  /*! \brief the output scale of the ray traced view for this session, over
   * the settings (Settings::get_output_scale); images and videos use it
   * with --dlss or --denoiser (Viewport::set_dlss_offscreen) */
  void set_output_scale(float scale);
  /*! \brief show a section of the models, as the Section box of the
   * Simulation tab: plane 0, 1, 2 for x-y, y-z, z-x; side 0 seen from +,
   * 1 from -; offset along the plane's normal; turned by angle (degrees)
   * about axis 0, 1, 2 for x, y, z */
  void set_section(int plane, int side, double offset, int axis,
                   double angle);
  /*! \brief color the particles of DEMs by their speed, as the Particles box of
   * the Simulation tab (Viewport::set_particle_speed_colors) */
  /*! \brief widen the ray tracer's kernel for the surface of a liquid
   * (Viewport::set_liquid_smoothing) */
  void set_liquid_smoothing(double factor);
  void set_particle_speed_colors(double full_speed, double least_opacity,
                                 double rest_speed);

  /*! \brief write the edits made to the model's parameters to the files
   * they belong to, in place (File > Save): the model file, or the model
   * file an assembly includes that the edited object comes from, keeping
   * their includes (parameter::ModelWriter::SaveInPlace). Returns false,
   * with why in error, if it could not. */
  bool SaveModel(QString* error = nullptr);

  /*! \brief write the model, with its edits, to one model file without
   * includes, with copies of the files it names in <name>_files beside it
   * (File > Save and flatten; parameter::ModelWriter::SaveFlattened); the
   * objects of each array keep the order of the model. The model open stays
   * the one opened. Returns false, with why in error, if it could not. */
  bool SaveFlattenedModel(const QString& filename, QString* error = nullptr);

  /*! \brief the settings of Edit > Settings, read at start from
   * Settings::get_default_path */
  const Settings& get_settings() const {
    return settings_;
  }

  const Viewport* get_viewport() const {
    return viewport_;
  }

private:
  /*! one jog slider row for a joint coordinate; the slider is a rate
   * control that recenters when released, the spin box sets a target value.
   * For the quaternion of a spherical or float joint the row instead drives
   * one of the roll, pitch and yaw angles, R = Rz(yaw) Ry(pitch) Rx(roll),
   * and q_index is the index of the quaternion [x, y, z, w] */
  struct SliderHandle {
    QGroupBox* box = nullptr;
    QLabel* label = nullptr;
    QSlider* slider = nullptr;
    QDoubleSpinBox* spin_box = nullptr;
    QDial* gain_dial = nullptr;
    double single_step = 0.0;
    int q_index = -1;
    int dq_index = -1;
    int euler_index = -1; /*!< 0 roll, 1 pitch, 2 yaw; -1 joint coordinate */
    shift::core::joint::Base* joint = nullptr; /*!< joint of a roll, pitch or
                                                  yaw slider */
    bool enabled = false;
    shift::core::Substructure* substructure = nullptr;
  };

  /*! moving a coordinate to a value typed in a spin box, in small steps */
  struct TargetMove {
    SliderHandle* handle = nullptr;
    double target = 0.0;
    int counter = 0;
    int max_count = 0;
  };

  void InitializeMenus();
  void InitializeLeftPanel();
  void InitializeLayout();
  QWidget* AddSliders();
  void AddSlider(SliderHandle& handle, QLayout* layout, double single_step,
                 QDial* gain_dial);
  QWidget* AddModelParametersBox();
  QWidget* AddCameraBox();
  /*! \brief apply the camera box to the viewport */
  void UpdateFollow();
  /*! \brief the camera panel's drone distances to the viewport */
  void UpdateDroneDistances();
  /*! \brief the viewport's drone distances (the model's) shown in the
   * camera panel */
  void ShowDroneDistances();
  /*! the control of one of the drone's group settings in the camera panel */
  struct DroneSettingControl {
    const core::FollowCameraSetting* setting = nullptr;
    const Drone::SettingField* field = nullptr;
    QDoubleSpinBox* number = nullptr; /*!< a number or */
    QSpinBox* count = nullptr;        /*!< a count or */
    QCheckBox* flag = nullptr;        /*!< a switch or */
    QLineEdit* list = nullptr;        /*!< a list, comma separated */
  };
  /*! \brief the drone's settings: the panel's Advanced controls (the
   * shot's and the groups') and the ground frame's, built into rows */
  void AddDroneSettings(QGridLayout* drone_grid, QVBoxLayout* rows);
  /*! \brief one of the groups' settings changed in the panel: into the
   * viewport's distances and the model's follow_camera drone */
  void SetDroneSetting(const DroneSettingControl& control);
  /*! \brief the model's follow_camera (model_parameters) in the camera
   * panel and the viewport: the drone's distances, and the body and mode.
   * With start, the camera is placed at its start and follows the body
   * (a model just opened); returns false, with error, if the body is not
   * one of the model's. */
  bool ShowFollowCamera(bool start, QString* error = nullptr);
  /*! \brief a change made in the camera panel, written to the model's
   * model_parameters follow_camera at path (as model_json_ holds it, saved
   * by File > Save): follow_camera is made, with the panel's body and
   * mode, if the model has none */
  void SetFollowCameraKey(const std::vector<std::string>& path,
                          const Json::Value& value);
  /*! \brief the camera's present pose relative to the body of the camera
   * panel, as the start of follow_camera */
  void SetFollowCameraStart();
  QWidget* AddSectionBox();
  QWidget* AddParticleBox();
  /*! \brief apply the particle box to the viewport
   * (Viewport::set_particle_speed_colors) */
  void UpdateParticleColors();
  /*! \brief apply the section box to the viewport (Viewport::set_section) */
  void UpdateSection();
  QWidget* AddVideoBox();

  /*! \brief load filename, or the model JSON model as if read from it;
   * keep_view leaves the camera and the selection as they were */
  bool LoadModel(const QString& filename, const Json::Value* model,
                 QString* error, bool keep_view);
  /*! \brief Simulation::Load of filename, or Reload of model, on a worker
   * thread, the window answering meanwhile with its controls disabled and
   * a dialog showing what is being loaded, whose Cancel stops the load;
   * what went wrong, or empty, and cancelled set if it was stopped */
  std::string LoadInBackground(const QString& filename,
                               const Json::Value* model, bool& cancelled);
  /*! \brief no closing while a model loads */
  void closeEvent(QCloseEvent* event) override;
  /*! \brief load the model again from model_json_, as edited; on failure,
   * load it as it was before the edit, previous, and give why in error */
  bool ReloadModel(const Json::Value& previous, QString& error);
  /*! \brief the file name, marked if the model has been edited */
  void UpdateWindowTitle();
  /*! \brief File > Save: SaveModel, saying why if it could not */
  void SaveModelInPlace();
  /*! \brief File > Save and flatten: SaveFlattenedModel to a file chosen */
  void SaveFlattenedAs();
  /*! \brief File > Revert model: load the model file, dropping edits */
  void RevertModel();
  void OpenDialog();
  void About();
  /*! \brief Edit > Settings: change the settings and save them */
  void SettingsDialog();
  /*! \brief give the viewport the settings */
  void ApplySettings();
  /*! \brief the eye of an item was clicked: show or hide what it draws
   * (a folder: that of all of its items with an eye) */
  void ToggleVisibility(QTreeWidgetItem* item);
  /*! \brief show the eyes of the items and their folders as the shown and
   * hidden sets have them, and give the viewport what is shown */
  void UpdateVisibility();
  void PopulateTree();
  /*! \brief the item of an object read from the model file, the element of
   * the array key of its parent, with the items of its arrays below it */
  QTreeWidgetItem* AddObjectItem(shift::core::parameter::List* object,
                                 const std::string& key,
                                 QTreeWidgetItem* parent, int depth,
                                 const std::vector<JsonStep>* path);
  /*! \brief below item, a folder for each array of the object that has
   * elements, holding their items, and an item for each object parameter
   * that holds arrays (as model_parameters) */
  void AddObjectChildren(shift::core::parameter::List* object,
                         QTreeWidgetItem* item, int depth,
                         const std::vector<JsonStep>* path);
  /*! \brief the path of an object in model_json_, nullptr if it is not in
   * the model file (as the default floor) */
  const std::vector<JsonStep>* FindObjectPath(const shift::core::parameter::List* object);
  /*! \brief list the parameters of an object in the parameters panel */
  void ShowParameters(shift::core::parameter::List* object,
                      const QString& title);
  /*! \brief the rows of the parameters of object below parent; path is
   * where the object is in model_json_, nullptr if it is not there */
  void AddParameterRows(shift::core::parameter::List* object,
                        QTreeWidgetItem* parent, int depth,
                        const std::vector<JsonStep>* path);
  /*! \brief show the editor of the selected parameter row */
  void SelectParameterRow();
  /*! \brief apply the editor to the selected parameter */
  void ApplyParameterEdit();
  /*! \brief empty the editor's fields, and return their new layout */
  QHBoxLayout* ClearEditorFields();
  /*! \brief fields for the numbers of parameter_panel_.number_shape: one
   * row of a list, a grid of a matrix, labeled fields of an object, and
   * buttons that add or remove the last number of a list of any length */
  void BuildNumberFields(bool integers);
  /*! \brief parameter_panel_.number_shape with the numbers of its fields */
  Json::Value NumberFieldsJson() const;
  /*! \brief read the shown values again; while the simulation runs, only
   * those of parameters that may change as it runs */
  void UpdateParameterPanel();
  void UpdateTree();
  void SelectTreeItem();
  void ClearSliders();
  void SetSliders(shift::core::joint::Base* joint);
  void SetSlider(SliderHandle& handle, const char* label, int q_index,
                 int dq_index, shift::core::Substructure* substructure,
                 int euler_index = -1);
  void RecenterSlider(SliderHandle& handle);
  void PressSlider(SliderHandle& handle);
  void SetTarget(SliderHandle& handle, double value);
  void UpdateJointPanel();
  void UpdateBodyPanel();
  void UpdateGeometryPanel();
  /*! \brief set the pose of the selected collision geometry, a plane, from
   * the panel */
  void ApplyGeometryPose();
  /*! \brief show the floor of the fixed body, its first plane, in the
   * viewport */
  void UpdateFloor();
  void LoadModelParameters();

  void RunSimulation();
  /*! \brief continue the unfinished run of the log loaded from its last
   * checkpoint (Simulation::Resume), playing on from the time shown;
   * false, with the reason in the status bar, if it cannot */
  bool ResumeSimulation();
  /*! \brief whether the run of the log loaded can be continued now:
   * unfinished, with a checkpoint, and not refused (read-only, or open in
   * another program) */
  bool CanResume();
  void StopSimulation();
  void ResetSimulation();
  void PlayPauseSimulation();
  /*! \brief render the computed results to a video file, frame by frame,
   * at the resolution of the video panel */
  void ExportVideo();
  /*! \brief render the previews of the trimmer from the current camera */
  void RenderThumbnails();
  /*! \brief show the range of the trimmer in the video panel */
  void UpdateVideoRange();
  /*! \brief the results are gone: empty the trimmer */
  void ClearVideoRange();
  /*! \brief show the size of the selected resolution preset */
  void UpdateVideoSize();
  void SetPlaybackTime(double t);
  /*! \brief one step of SaveImage: wait for the viewport and the results,
   * then render; returns true when done */
  bool AdvanceImage();
  /*! \brief render the frames of image_request_, a video, with the
   * offscreen render begun and the camera set at its start; false, with
   * why in error, on failure */
  bool RenderRequestedVideo(QString& error);

  /*! \brief advance playback and jogging, once per display frame */
  void Tick();
  bool loading_ = false; //!< whether a model loads on a worker thread
  /*! whether the viewport makes its pipelines on a worker thread
   * (Viewport::CompilingPipelines) */
  bool compiling_pipelines_ = false;
  void Jog();

  /*! \brief increment the coordinate of a slider; for a joint in a
   * substructure, Newton-Raphson iteration with the coordinate specified
   * keeps the loop closure constraints satisfied. Returns false if
   * Newton-Raphson failed. */
  bool IncrementCoordinate(SliderHandle& handle, double delta);
  bool SetCoordinate(SliderHandle& handle, double value);
  double get_mobility(const SliderHandle& handle);

  /*! \brief the value shown for a slider: its joint coordinate, or the roll,
   * pitch or yaw angle of its quaternion */
  double get_shown_value(const SliderHandle& handle);
  /*! \brief roll, pitch and yaw of the quaternion at q_index of the shown
   * state, continuous with the angles last shown */
  void get_shown_roll_pitch_yaw(int q_index, double rpy[3]);
  /*! \brief set the roll, pitch or yaw angle of a slider's quaternion,
   * keeping the other two angles */
  bool SetRollPitchYaw(SliderHandle& handle, double value);
  void UpdateStatus();

  /*! \brief the listener of the run's sound: the viewport's camera */
  SoundTracks::Listener CameraListener() const;
  /*! \brief the sound of video frame frame of a video's sound track, from
   * its time to the next frame's, the camera moving from where it was for
   * the frame to where it is for the next */
  void WriteVideoSound(VideoEncoder& encoder, int frame, int frame_rate,
                       double time, double next_time,
                       const SoundTracks::Listener& from,
                       const SoundTracks::Listener& to);

  Simulation simulation_;
  Viewport* viewport_ = nullptr;
  /*! the run's sound, as heard from the camera; null without an audio
   * output (or without Qt Multimedia) */
  std::unique_ptr<AudioPlayer> audio_;
  QAction* sound_action_ = nullptr; /*!< View > Sound */

  QTabWidget* tab_widget_ = nullptr;
  QTreeWidget* tree_widget_ = nullptr;
  /*! the tree item of each active joint, nullptr if not in the tree */
  std::vector<QTreeWidgetItem*> joint_items_;

  /* every parameter of the selected object; keys are the aliases of the
  value, the first the one shown and written */
  struct ParameterRow {
    QTreeWidgetItem* item = nullptr;
    shift::core::parameter::Value* value = nullptr;
    std::vector<std::string> keys;
    bool in_file = false; /*!< the object is in model_json_, at path */
    bool no_effect = false; /*!< x, y of a heightmap: shown, not edited */
    std::vector<JsonStep> path;       /*!< of the object holding the parameter */
  };
  struct {
    QGroupBox* group_box = nullptr;
    QLabel* title = nullptr;
    QTreeWidget* tree = nullptr;
    shift::core::parameter::List* selected = nullptr;
    std::vector<ParameterRow> rows;
    /* the editor of the selected row */
    QWidget* editor = nullptr;
    QLabel* editor_key = nullptr;
    QWidget* editor_fields = nullptr; /*!< rebuilt for each row */
    QLineEdit* line_edit = nullptr;   /*!< a number, string or JSON text */
    QComboBox* combo_box = nullptr;   /*!< a boolean or a string of a set */
    QDoubleSpinBox* angles[3] = {};   /*!< roll, pitch, yaw in degrees */
    /*! the value as JSON, in the form the file gives it, its numbers each
     * edited by one of numbers, in the order NumberLeaves visits them */
    Json::Value number_shape;
    std::vector<QAbstractSpinBox*> numbers;
    bool number_list = false; /*!< a list of numbers of any length */
    QPushButton* apply_button = nullptr;
    QLabel* editor_note = nullptr;
    int editing_row = -1;
  } parameter_panel_;

  /*! \brief set the parameter of row to json in model_json_, replacing
   * the keys of its aliases */
  void SetJsonParameter(const ParameterRow& row, const Json::Value& json);

  /*! the model as read from its file, with the edits made in the viewer */
  Json::Value model_json_;
  /*! the model as read from its files (or as last saved to them), against
   * which File > Save finds the edits */
  Json::Value saved_json_;
  bool model_edited_ = false;
  /*! what LoadModel selects again when it keeps the view */
  struct Reselect {
    QString path;          /*!< of the tree item, see PathKey */
    std::string parameter; /*!< key of the parameter row */
    QString follow_body;   /*!< the body the camera follows */
  } reselect_;
  QString model_filename_;
  /*! an item of the tree with an eye: a coordinate frame (its axes), a
   * joint (the line of its axis, two for a gear) or a body (its meshes) */
  struct EyeItem {
    enum Kind { kFrame, kJoint, kBody, kTerrain, kSoil };
    Kind kind = kFrame;
    QTreeWidgetItem* item = nullptr;
    QString path;       /*!< see PathKey */
    int body_index = 0; /*!< of the simulation: of the frame, or the body;
                         * a terrain's index in Scene::terrains, an SPH
                         * soil's in Scene::particles */
    ksl_SE3f_t frame = Identity(); /*!< a frame, with respect to the body
                                      origin */
    std::vector<Viewport::JointAxis> lines; /*!< a joint */
  };
  std::vector<EyeItem> eye_items_;
  /*! folders of items with an eye, whose eye is for all of them */
  std::vector<QTreeWidgetItem*> eye_folders_;
  /*! by path, kept when the model is loaded again: the frames and joints
   * shown, and the bodies and terrains hidden; a model opens with none of
   * them */
  std::set<QString> shown_frames_;
  std::set<QString> shown_joints_;
  std::set<QString> hidden_bodies_;
  std::set<QString> hidden_terrains_; /*!< as hidden_bodies_, and the SPH
                                       * soils hidden */
  /*! by body name, kept when the model is loaded again: the flexible
   * bodies drawn by their mesh's surface rather than their CAD, and those
   * with the edges of their elements drawn (Viewport::
   * set_flex_mesh_surfaces, set_flex_mesh_edges) */
  std::set<QString> flex_mesh_surface_bodies_;
  std::set<QString> flex_mesh_edge_bodies_;
  /*! bodies with the nodes their attachments tie drawn as points
   * (Viewport::set_flex_constrained_nodes) */
  std::set<QString> flex_constrained_node_bodies_;
  /*! bodies with their von Mises stress drawn on their mesh's surface
   * (Simulation::set_flex_stresses), in the color map of the settings */
  std::set<QString> flex_stress_bodies_;
  /*! \brief give the simulation the bodies whose stress is drawn and the
   * range of the settings, and show the legend */
  void ApplyStresses();
  /*! \brief the legend of the stress drawn (status bar): the color map
   * and its range */
  void UpdateStressLegend();
  QLabel* stress_legend_ = nullptr;
  QTimer* stress_legend_timer_ = nullptr;
  bool IsShown(const EyeItem& eye) const;
  Settings settings_;

  /*! where each object read from the model file is in model_json_ */
  std::map<const shift::core::parameter::List*, std::vector<JsonStep>> object_paths_;

  struct {
    QGroupBox* group_box = nullptr;
    QLabel* title = nullptr;
    QLabel* details = nullptr;
    QLabel* h[6] = {};
    shift::core::joint::Base* selected_joint = nullptr;
  } joint_panel_;

  struct {
    QGroupBox* group_box = nullptr;
    QLabel* title = nullptr;
    QLabel* m[12] = {};
    QPushButton* modes = nullptr; /*!< of a flexible body built from a mesh */
    QCheckBox* mesh_surface = nullptr; /*!< of a flexible body */
    QCheckBox* mesh_edges = nullptr;   /*!< of a flexible body */
    QCheckBox* constrained_nodes = nullptr; /*!< of a flexible body */
    /*! of a flexible body built from a mesh: each attachment in the color
     * its nodes and spider are drawn in, its frame, what uses it, its
     * spider and its role (held, or six static modes) */
    QLabel* attachments = nullptr;
    QCheckBox* stresses = nullptr; /*!< of a flexible body */
    /*! of a flexible body built from a mesh: its mesh sizes */
    QWidget* mesh = nullptr;
    QLineEdit* element_size = nullptr;
    QLineEdit* minimum_element_size = nullptr; /*!< empty: the default */
    /*! writes every change to the flexible body (its mesh sizes, the modes
     * checked in the mode window) to the model and loads it again */
    QPushButton* apply = nullptr;
    int selected_body = -1;
  } body_panel_;
  /*! the mode window open, closed when the model loads again */
  QPointer<ModeWindow> mode_window_;
  /*! \brief open the mode window of the selected flexible body */
  void OpenModeWindow();
  /*! the modes checked in the mode window and not yet applied, by the
   * name of their body; cleared when the model loads */
  std::map<std::string, std::vector<int>> pending_modes_;
  /*! \brief the model file's object of body (an index in
   * Simulation::get_bodies), or null if it was not read from the file */
  Json::Value* BodyJson(int body);
  /*! \brief fill the mesh sizes of the body panel from the model, shown for
   * a flexible body built from a mesh */
  void UpdateMeshFields();
  /*! the changes to a flexible body's model that the body panel would
   * apply: its mesh sizes as typed, and the modes checked in the mode
   * window */
  struct FlexChanges {
    bool valid = false; /*!< the sizes typed (and modes) are valid */
    bool size = false;  /*!< element_size or minimum_element_size changed */
    bool modes = false; /*!< the modes checked differ from those kept */
    double element_size = 0.0;
    double minimum_element_size = 0.0; /*!< 0: the default (removed) */
    std::vector<int> modes_kept;
  };
  FlexChanges ReadFlexChanges(const Json::Value& object,
                              const shift::core::body::Flex& flex) const;
  /*! \brief enable Apply when the selected flexible body has changes not
   * yet in the model: mesh sizes typed, or modes checked in the mode
   * window, and they are valid */
  void UpdateApplyButton();
  /*! \brief write the changes to the selected flexible body to the model
   * (element_size, minimum_element_size, modes_kept) and load it again;
   * a body whose mesh sizes changed is meshed and analysed again */
  void ApplyFlexChanges();
  /*! \brief View > Deformation scale */

  /* collision geometry of the fixed body; the pose of a plane can be set */
  struct {
    QGroupBox* group_box = nullptr;
    QLabel* title = nullptr;
    QLabel* details = nullptr;
    QCheckBox* contact = nullptr;
    QDoubleSpinBox* translation[3] = {};
    QDoubleSpinBox* rotation[3] = {}; /*!< roll, pitch, yaw in degrees */
    shift::core::collision_geometry::Base* selected = nullptr;
  } geometry_panel_;

  struct {
    QGroupBox* group_box = nullptr;
    SliderHandle tx, ty, tz, rx, ry, rz;
    QWidget* translation_group = nullptr;
    QWidget* rotation_group = nullptr;
    QDial* translation_gain_dial = nullptr;
    QDial* rotation_gain_dial = nullptr;
    float prismatic_range = 0.2f;
    float revolute_range = 0.2f;
    double rpy_reference[3] = {0.0, 0.0, 0.0}; /*!< roll, pitch, yaw last shown */
  } sliders_;

  /* the camera can follow any body of the model */
  struct {
    QGroupBox* group_box = nullptr;
    QCheckBox* follow = nullptr;
    QComboBox* body = nullptr; /*!< item i is body i of the simulation */
    QComboBox* mode = nullptr; /*!< item i is Viewport::FollowMode i */
    /*! the drone's distances (Drone::Distances), shown in drone mode */
    QWidget* drone = nullptr;
    QDoubleSpinBox* nearest = nullptr;
    QDoubleSpinBox* farthest = nullptr;
    QDoubleSpinBox* pull_back = nullptr;
    QDoubleSpinBox* pull_rise = nullptr;
    QDoubleSpinBox* pull_periods[2] = {nullptr, nullptr};
    /*! how near the ground, the trees and the bodies the drone comes; the
     * first three, while not given (by the model or here), as near as
     * nearest asks (core::FollowCameraDrone::Scaled) */
    QDoubleSpinBox* ground_clearance = nullptr;
    QDoubleSpinBox* least_height = nullptr;
    QDoubleSpinBox* tree_clearance = nullptr;
    QDoubleSpinBox* body_clearance = nullptr;
    bool clearance_given[3] = {false, false, false};
    /*! the drone's other keys, under Advanced (folded until opened): the
     * shot's (establishing_shot, greatest_height, least_distance,
     * look_ahead, pull_out_time, pull_out, tree_profile) and those of its
     * groups (core::FollowCameraSettings), one control each */
    QToolButton* advanced = nullptr;
    QWidget* advanced_box = nullptr;
    QDoubleSpinBox* establishing_shot = nullptr;
    QDoubleSpinBox* greatest_height = nullptr;
    QDoubleSpinBox* least_distance = nullptr;
    QDoubleSpinBox* look_ahead = nullptr;
    QDoubleSpinBox* pull_out_time = nullptr;
    QDoubleSpinBox* pull_out = nullptr;
    QCheckBox* tree_profile = nullptr;
    std::vector<DroneSettingControl> drone_settings;
    /*! the frame of a "ground" camera (follow_camera frame_lag and
     * frame_jump), shown in ground mode */
    QWidget* ground = nullptr;
    QDoubleSpinBox* frame_lag = nullptr;
    QDoubleSpinBox* frame_jump = nullptr;
    /*! the camera's pose relative to the body taken as follow_camera's
     * start (SetFollowCameraStart), and the start shown */
    QPushButton* set_start = nullptr;
    QLabel* start = nullptr;
    /*! the shutter angle of the motion blur, the model's follow_camera
     * shutter_angle (ShutterAngle) */
    QDoubleSpinBox* shutter_angle = nullptr;
  } camera_panel_;
  /*! degrees, the shutter angle of the command line (set_shutter_angle),
   * over the model's; 0 if not given */
  float shutter_angle_given_ = 0.f;

  /* a cross section of the models: a plane of the inertial frame, x-y, y-z
   * or z-x, rotated about the x, y or z axis and offset along its normal,
   * seen from its + or - side, whose half is cut away */
  struct {
    QGroupBox* group_box = nullptr; /*!< checked: the section is shown */
    QComboBox* plane = nullptr;     /*!< x-y, y-z, z-x */
    QComboBox* side = nullptr;      /*!< +, - */
    QDoubleSpinBox* offset = nullptr;
    QComboBox* axis = nullptr; /*!< x, y, z */
    QDoubleSpinBox* angle = nullptr; /*!< degrees */
  } section_panel_;

  /* the particles of DEMs colored by their speed, shown with models that have
   * particles */
  struct {
    QGroupBox* group_box = nullptr; /*!< checked: colored by their speed */
    QDoubleSpinBox* full_speed = nullptr;
    QDoubleSpinBox* least_opacity = nullptr;
    QDoubleSpinBox* rest_speed = nullptr;
  } particle_panel_;

  struct {
    QGroupBox* group_box = nullptr;
    QLabel* integrator_type = nullptr;
    QDoubleSpinBox* time_span = nullptr;
    QDoubleSpinBox* time_step = nullptr;
    QPushButton* run_button = nullptr;
    QPushButton* stop_button = nullptr;
    QPushButton* reset_button = nullptr;
  } model_parameters_panel_;

  struct {
    QGroupBox* group_box = nullptr;
    QComboBox* resolution = nullptr; /*!< presets, viewport or custom */
    QSpinBox* width = nullptr;
    QSpinBox* height = nullptr;
    QSpinBox* frame_rate = nullptr;
    QDoubleSpinBox* speed = nullptr; /*!< simulated time per video time */
    QSpinBox* samples = nullptr;     /*!< ray traced frames per video frame */
    VideoTrimmer* trimmer = nullptr; /*!< the part of the results to export */
    QDoubleSpinBox* start = nullptr;
    QDoubleSpinBox* end = nullptr;
    QLabel* range_info = nullptr;
    QPushButton* refresh_button = nullptr;
    QPushButton* export_button = nullptr;
    bool exporting = false;
    double thumbnails_time = -1.0; /*!< computed time they show, -1 if none */
  } video_panel_;

  struct {
    QGroupBox* group_box = nullptr;
    QPushButton* play_pause_button = nullptr;
    PlaybackSlider* slider = nullptr;
    QDoubleSpinBox* speed = nullptr;
    QIcon play_icon;
    QIcon pause_icon;
  } playback_panel_;

  QAction* floor_action_ = nullptr; /*!< View > Floor */
  QAction* overlay_action_ = nullptr; /*!< View > Overlay */
  /*! View > Smooth deformable terrain */
  QAction* smooth_terrain_action_ = nullptr;
  QAction* dust_action_ = nullptr;
  QAction* flames_action_ = nullptr;
  QAction* particle_surface_action_ = nullptr;
  QAction* flex_mesh_surface_action_ = nullptr; /*!< View menu */
  QAction* shell_facets_action_ = nullptr;      /*!< Edit > Settings */
  QAction* flex_mesh_edges_action_ = nullptr;   /*!< View menu */
  QAction* flex_constrained_nodes_action_ = nullptr; /*!< View menu */
  QAction* flex_stresses_action_ = nullptr; /*!< View menu */
  /*! \brief View > Flexible bodies: every flexible body in bodies (one of
   * the sets of flex_mesh_surface_bodies_, flex_mesh_edge_bodies_), or
   * none */
  void SetAllFlexBodies(std::set<QString>& bodies, bool on);
  QLabel* status_label_ = nullptr;
  QLabel* time_label_ = nullptr;
  QLabel* rate_label_ = nullptr;
  QLabel* fps_label_ = nullptr;

  QTimer* tick_timer_ = nullptr;
  QElapsedTimer tick_clock_;
  int tick_count_ = 0;
  QElapsedTimer fps_clock_;

  bool playing_ = false;
  double playback_time_ = 0.0;
  bool was_computing_ = false;
  SliderHandle* jogging_ = nullptr; /*!< slider currently held */
  QString jog_error_; /*!< why the last joint move failed, if known */
  TargetMove target_move_;
  bool tree_dirty_ = false;
  ImageRequest image_request_;
  QTimer* image_timer_ = nullptr;
};

} // namespace gui
} // namespace shift

#endif
