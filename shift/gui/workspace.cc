#include "shift/gui/workspace.h"

#include "shift/core/assembly.h"
#include "shift/core/collision_geometry/base.h"
#include "shift/core/collision_geometry/plane.h"
#include "shift/core/force_module/track_soil.h"
#include "shift/core/context.h"
#include "shift/core/follow_camera.h"
#include "shift/core/frame.h"
#include "shift/core/log.h"
#include "shift/core/substructure.h"
#include "shift/core/body/base.h"
#include "shift/core/body/fixed.h"
#include "shift/core/body/virtual.h"
#include "shift/core/joint/base.h"
#include "shift/core/light/base.h"
#include "shift/core/parameter/array_base.h"
#include "shift/core/parameter/list.h"
#include "shift/core/parameter/model_writer.h"
#include "shift/core/parameter/value.h"
#include "shift/core/environment/scenery.h"
#include "shift/core/terrain/base.h"
#include "shift/core/terrain/scm.h"
#include "shift/core/terrain/sph.h"
#include "shift/gui/playback_slider.h"
#ifdef SHIFT_HAVE_AUDIO
#include "shift/gui/audio_player.h"
#endif
#include "shift/gui/video_encoder.h"
#include "shift/gui/video_trimmer.h"
#include "shift/core/body/flex.h"
#include "shift/gui/color_map.h"
#include "shift/gui/mode_window.h"
#include "shift/gui/number_spin_box.h"
#include "shift/gui/viewport.h"

#include "ksl/axis.h"
#include "ksl/mat3x3.h"
#include "ksl/matrix.h"
#include "ksl/quaternion.h"

#include <QAction>
#include <QApplication>
#include <QCheckBox>
#include <QSignalBlocker>
#include <QColor>
#include <QColorDialog>
#include <QComboBox>
#include <QDial>
#include <QDialog>
#include <QElapsedTimer>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QBuffer>
#include <QDoubleValidator>
#include <QCloseEvent>
#include <QEventLoop>
#include <QFormLayout>
#include <QFileDialog>
#include <QCloseEvent>
#include <QDir>
#include <QEventLoop>
#include <QFileInfo>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QImage>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMenuBar>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPalette>
#include <QProgressDialog>
#include <QPushButton>
#include <QScrollArea>
#include <QShortcut>
#include <QSlider>
#include <QSpinBox>
#include <QStackedWidget>
#include <QSplitter>
#include <QStyledItemDelegate>
#include <QStringList>
#include <QStatusBar>
#include <QTabWidget>
#include <QTimer>
#include <QToolButton>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>
#include <QVBoxLayout>

#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <exception>
#include <fstream>
#include <iterator>
#include <mutex>
#include <set>
#include <sstream>
#include <tuple>
#include <atomic>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace shift {
namespace gui {

static constexpr int kBodyItem = QTreeWidgetItem::UserType + 1;
static constexpr int kJointItem = QTreeWidgetItem::UserType + 2;
static constexpr int kGeometryItem = QTreeWidgetItem::UserType + 3;
/*! any other object read from the model file */
static constexpr int kObjectItem = QTreeWidgetItem::UserType + 4;
static constexpr int kTickMilliseconds = 16;
/* of a frame item or a folder of frames: whether its axes are shown, 0
none, 1 all, 2 some (of a folder); items without it have no eye */
static constexpr int kVisibleRole = Qt::UserRole + 4;
/* set by a click on the eye; the workspace toggles the item */
static constexpr int kToggleRole = Qt::UserRole + 5;
static constexpr int kEyeGap = 4; /*!< pixels between the icon and the eye */

/*!
@brief Draws an eye beside the icon of the items of the model tree that can
be shown or hidden (kVisibleRole); a click on it sets kToggleRole
*/
class VisibilityDelegate : public QStyledItemDelegate {
public:
  explicit VisibilityDelegate(QObject* parent = nullptr)
    : QStyledItemDelegate(parent) {}

  void paint(QPainter* painter, const QStyleOptionViewItem& option,
             const QModelIndex& index) const override {
    if(!HasEye(index)) {
      QStyledItemDelegate::paint(painter, option, index);
      return;
    }
    QStyleOptionViewItem item(option);
    initStyleOption(&item, index);
    // the icon and the eye side by side, as one decoration
    const QSize size = item.decorationSize;
    const qreal ratio = painter->device()->devicePixelRatioF();
    QPixmap pixmap(QSize(2 * size.width() + kEyeGap, size.height()) * ratio);
    pixmap.setDevicePixelRatio(ratio);
    pixmap.fill(Qt::transparent);
    {
      QPainter p(&pixmap);
      p.drawPixmap(0, 0, item.icon.pixmap(size, ratio));
      p.drawPixmap(size.width() + kEyeGap, 0,
                   EyeIcon(index.data(kVisibleRole).toInt()).pixmap(size, ratio));
    }
    item.icon = QIcon(pixmap);
    item.decorationSize = QSize(2 * size.width() + kEyeGap, size.height());
    item.features |= QStyleOptionViewItem::HasDecoration;
    QStyle* style = item.widget ? item.widget->style() : QApplication::style();
    style->drawControl(QStyle::CE_ItemViewItem, &item, painter, item.widget);
  }

  QSize sizeHint(const QStyleOptionViewItem& option,
                 const QModelIndex& index) const override {
    QSize size = QStyledItemDelegate::sizeHint(option, index);
    if(HasEye(index)) {
      size.rwidth() += option.decorationSize.width() + kEyeGap;
    }
    return size;
  }

  bool editorEvent(QEvent* event, QAbstractItemModel* model,
                   const QStyleOptionViewItem& option,
                   const QModelIndex& index) override {
    const QEvent::Type type = event->type();
    if(HasEye(index) && (type == QEvent::MouseButtonPress ||
                         type == QEvent::MouseButtonRelease ||
                         type == QEvent::MouseButtonDblClick)) {
      auto* mouse = static_cast<QMouseEvent*>(event);
      if(mouse->button() == Qt::LeftButton &&
         EyeRect(option, index).contains(mouse->position().toPoint())) {
        if(type == QEvent::MouseButtonRelease) {
          model->setData(index, true, kToggleRole);
        }
        return true; // the click is the eye's: no selection, no expanding
      }
    }
    return QStyledItemDelegate::editorEvent(event, model, option, index);
  }

private:
  static bool HasEye(const QModelIndex& index) {
    return index.column() == 0 && index.data(kVisibleRole).isValid();
  }

  static QIcon EyeIcon(int visible) {
    static const QIcon shown(":/icons/visible.png");
    static const QIcon hidden(":/icons/invisible_grey.png");
    static const QIcon some(":/icons/visible_grey.png");
    return visible == 1 ? shown : visible == 2 ? some : hidden;
  }

  /* where paint draws the eye */
  QRect EyeRect(const QStyleOptionViewItem& option,
                const QModelIndex& index) const {
    QStyleOptionViewItem item(option);
    initStyleOption(&item, index);
    const QSize size = item.decorationSize;
    item.decorationSize = QSize(2 * size.width() + kEyeGap, size.height());
    item.features |= QStyleOptionViewItem::HasDecoration;
    QStyle* style = item.widget ? item.widget->style() : QApplication::style();
    const QRect decoration = style->subElementRect(
      QStyle::SE_ItemViewItemDecoration, &item, item.widget);
    return QRect(decoration.left() + size.width() + kEyeGap, decoration.top(),
                 size.width(), decoration.height());
  }
};

/*! gain dial 0..100 maps to a slider rate multiplier of 0.01..100 */
static double DialGain(const QDial* dial) {
  return std::pow(10.0, (dial->value() - 50) / 25.0);
}

static QString Number(double value, int decimals = 4) {
  return QString::number(value, 'f', decimals);
}

shift::gui::Workspace::Workspace(QWidget* parent)
  : QMainWindow(parent) {
  setWindowTitle("Shift");
  resize(1400, 860);
  InitializeLayout();
  InitializeMenus();

  std::string settings_error;
  if(!settings_.Load(Settings::get_default_path(), &settings_error)) {
    qWarning("%s", settings_error.c_str());
  }
  ApplySettings();

#ifdef SHIFT_HAVE_AUDIO
  audio_ = std::make_unique<AudioPlayer>(&simulation_.get_sound_tracks());
  if(!audio_->Start()) {
    audio_.reset();
  }
#endif
  if(sound_action_) {
    sound_action_->setEnabled(audio_ != nullptr);
  }

  tick_timer_ = new QTimer(this);
  connect(tick_timer_, &QTimer::timeout, this, &Workspace::Tick);
  tick_timer_->start(kTickMilliseconds);
  tick_clock_.start();
  fps_clock_.start();
  UpdateStatus();
}

shift::gui::Workspace::~Workspace() {
  // the viewport, a child widget, outlives the members: its signals (e.g.
  // CompilingPipelines, when it releases its device) must not reach slots
  // that use them
  disconnect(viewport_, nullptr, this, nullptr);
#ifdef SHIFT_HAVE_AUDIO
  audio_.reset();
#endif
  simulation_.Stop();
  viewport_->set_simulation(nullptr);
}

shift::gui::SoundTracks::Listener
shift::gui::Workspace::CameraListener() const {
  SoundTracks::Listener listener;
  const ksl_vec3f_t eye = viewport_->get_camera().get_position();
  const ksl_vec3f_t right = viewport_->get_camera().get_right();
  listener.position = ksl_vec3(eye.x, eye.y, eye.z);
  listener.right = ksl_vec3(right.x, right.y, right.z);
  return listener;
}

void shift::gui::Workspace::WriteVideoSound(
  VideoEncoder& encoder, int frame, int frame_rate, double time,
  double next_time, const SoundTracks::Listener& from,
  const SoundTracks::Listener& to) {
  if(!encoder.has_audio()) {
    return;
  }
  /* the audio frames of the video frame, a whole number of them summing to
  the video's length */
  const int64_t rate = SoundTracks::kPlaybackRate;
  const int64_t first = frame * rate / frame_rate;
  const int64_t end = (frame + 1) * rate / frame_rate;
  const size_t frames = static_cast<size_t>(end - first);
  std::vector<float> stereo(2 * frames);
  auto& tracks = simulation_.get_sound_tracks();
  if(frame == 0) {
    tracks.Restart();
  }
  /* the run's time over the frame, at the playback's speed: the sound of a
  slowed video is slowed, and lower */
  const double span = std::max(next_time - time, 1e-9);
  tracks.Mix(time, frames, static_cast<double>(frames) / span, from, to,
             SoundTracks::kFullScale, stereo.data());
  encoder.WriteAudio(stereo.data(), frames);
}

// ------------------------------------------------------------------ layout

void shift::gui::Workspace::InitializeMenus() {
  QMenu* file_menu = menuBar()->addMenu("&File");
  QAction* open_action = file_menu->addAction("&Open…");
  open_action->setShortcut(QKeySequence::Open);
  connect(open_action, &QAction::triggered, this, &Workspace::OpenDialog);
  QAction* save_action = file_menu->addAction("&Save");
  save_action->setShortcut(QKeySequence::Save);
  save_action->setToolTip("write the edits made to the model's parameters "
                          "to the files they belong to, keeping their "
                          "includes");
  connect(save_action, &QAction::triggered, this,
          &Workspace::SaveModelInPlace);
  QAction* flatten_action = file_menu->addAction("Save and &flatten…");
  flatten_action->setShortcut(QKeySequence::SaveAs);
  flatten_action->setToolTip(
    "write the model, with its edits, to one new file without includes, "
    "with copies of the files it names beside it");
  connect(flatten_action, &QAction::triggered, this,
          &Workspace::SaveFlattenedAs);
  QAction* revert_action = file_menu->addAction("&Revert model");
  revert_action->setToolTip("drop the edits and load the model file again");
  connect(revert_action, &QAction::triggered, this, &Workspace::RevertModel);
  file_menu->addSeparator();
  QAction* quit_action = file_menu->addAction("&Quit");
  quit_action->setShortcut(QKeySequence::Quit);
  connect(quit_action, &QAction::triggered, this, &QWidget::close);

  QMenu* edit_menu = menuBar()->addMenu("&Edit");
  QAction* settings_action = edit_menu->addAction("&Settings…");
  settings_action->setShortcut(QKeySequence::Preferences);
  connect(settings_action, &QAction::triggered, this,
          &Workspace::SettingsDialog);

  QMenu* view_menu = menuBar()->addMenu("&View");
  QAction* ray_traced = view_menu->addAction("&Ray traced");
  ray_traced->setCheckable(true);
  ray_traced->setShortcut(Qt::CTRL | Qt::Key_T);
  connect(ray_traced, &QAction::toggled, this, [this](bool checked) {
    viewport_->set_render_mode(checked ? Viewport::RenderMode::kRayTraced
                                       : Viewport::RenderMode::kRaster);
  });
  // the floor is the viewer's, not the model's: it has no item in the tree
  floor_action_ = view_menu->addAction(QIcon(":/icons/floor.png"), "&Floor");
  floor_action_->setCheckable(true);
  floor_action_->setChecked(true);
  connect(floor_action_, &QAction::toggled, viewport_,
          &Viewport::set_floor_enabled);
  overlay_action_ = view_menu->addAction("&Overlay");
  overlay_action_->setCheckable(true);
  overlay_action_->setChecked(true);
  overlay_action_->setToolTip(
    "the readouts of the model's overlay, as its speed and gear, drawn over "
    "the view and in the images and video exported");
  connect(overlay_action_, &QAction::toggled, viewport_,
          &Viewport::set_overlay_visible);
  sound_action_ = view_menu->addAction("&Sound");
  sound_action_->setCheckable(true);
  sound_action_->setChecked(true);
  sound_action_->setToolTip(
    "the sound of the model's sound sensors (engine_sound, tire_sound), as "
    "heard from the camera, while playing at real time (1×)");
  connect(sound_action_, &QAction::toggled, this, [this](bool on) {
#ifdef SHIFT_HAVE_AUDIO
    if(audio_) {
      audio_->set_enabled(on);
    }
#else
    (void)on;
#endif
  });
  view_menu->addSeparator();
  QAction* frame = view_menu->addAction("&Frame model");
  frame->setShortcut(Qt::Key_F);
  connect(frame, &QAction::triggered, viewport_, &Viewport::FrameScene);

  // what is drawn, set in Edit > Settings (SettingsDialog): checkable
  // actions, so that the model, the command line and the dialog set them
  // alike
  auto toggle = [this](bool checked) {
    auto* action = new QAction(this);
    action->setCheckable(true);
    action->setChecked(checked);
    return action;
  };
  smooth_terrain_action_ = toggle(true);
  connect(smooth_terrain_action_, &QAction::toggled, viewport_,
          &Viewport::set_smooth_terrain);
  dust_action_ = toggle(true);
  connect(dust_action_, &QAction::toggled, viewport_,
          &Viewport::set_dust_enabled);
  flames_action_ = toggle(true);
  connect(flames_action_, &QAction::toggled, viewport_,
          &Viewport::set_flames_enabled);
  particle_surface_action_ = toggle(true);
  connect(particle_surface_action_, &QAction::toggled, viewport_,
          &Viewport::set_particle_surface);
  // every flexible body at once; a body's panel sets its own
  auto flex_option = [this, &toggle](std::set<QString>& bodies) {
    QAction* action = toggle(false);
    connect(action, &QAction::toggled, this, [this, &bodies](bool on) {
      SetAllFlexBodies(bodies, on);
    });
    return action;
  };
  flex_mesh_surface_action_ = flex_option(flex_mesh_surface_bodies_);
  flex_mesh_edges_action_ = flex_option(flex_mesh_edge_bodies_);
  flex_constrained_nodes_action_ = flex_option(flex_constrained_node_bodies_);
  flex_stresses_action_ = flex_option(flex_stress_bodies_);
  shell_facets_action_ = toggle(false);
  connect(shell_facets_action_, &QAction::toggled, this,
          [this](bool on) { simulation_.set_shell_facets(on); });

  QMenu* help_menu = menuBar()->addMenu("&Help");
  QAction* about = help_menu->addAction("&About");
  connect(about, &QAction::triggered, this, &Workspace::About);
}

void shift::gui::Workspace::InitializeLeftPanel() {
  tab_widget_ = new QTabWidget;

  // scene tab: model tree above a context dependent panel
  auto* scene_splitter = new QSplitter(Qt::Vertical);
  scene_splitter->setHandleWidth(1);
  tab_widget_->addTab(scene_splitter, QIcon(":/icons/scene.png"), "Scene");

  tree_widget_ = new QTreeWidget;
  tree_widget_->setIconSize(QSize(24, 24));
  tree_widget_->setAlternatingRowColors(true);
  tree_widget_->setColumnCount(3);
  tree_widget_->setHeaderLabels({"", "value", "mobility"});
  // the names take the width the value and mobility columns leave
  tree_widget_->header()->setStretchLastSection(false);
  tree_widget_->header()->setSectionResizeMode(0, QHeaderView::Stretch);
  tree_widget_->setColumnWidth(1, 70);
  tree_widget_->setColumnWidth(2, 70);
  scene_splitter->addWidget(tree_widget_);
  connect(tree_widget_, &QTreeWidget::itemSelectionChanged, this,
          &Workspace::SelectTreeItem);
  // the eyes of the frames
  tree_widget_->setItemDelegateForColumn(
    0, new VisibilityDelegate(tree_widget_));
  connect(tree_widget_, &QTreeWidget::itemChanged, this,
          [this](QTreeWidgetItem* item, int column) {
            if(column == 0 && item->data(0, kToggleRole).toBool()) {
              item->setData(0, kToggleRole, QVariant());
              ToggleVisibility(item);
            }
          });

  // parameters panel: every parameter of the selected object
  auto& parameters = parameter_panel_;
  parameters.group_box = new QGroupBox;
  auto* parameters_layout = new QVBoxLayout(parameters.group_box);
  parameters.title = new QLabel;
  parameters.title->setStyleSheet("font-weight: bold");
  parameters_layout->addWidget(parameters.title);
  parameters.tree = new QTreeWidget;
  parameters.tree->setColumnCount(2);
  parameters.tree->setHeaderLabels({"parameter", "value"});
  parameters.tree->setColumnWidth(0, 180);
  parameters.tree->setAlternatingRowColors(true);
  parameters.tree->setToolTip(QString());
  parameters_layout->addWidget(parameters.tree);
  connect(parameters.tree, &QTreeWidget::itemSelectionChanged, this,
          &Workspace::SelectParameterRow);

  // the editor of the selected parameter
  parameters.editor = new QWidget;
  auto* editor_layout = new QVBoxLayout(parameters.editor);
  editor_layout->setContentsMargins(0, 0, 0, 0);
  auto* editor_row = new QHBoxLayout;
  parameters.editor_key = new QLabel;
  parameters.editor_key->setStyleSheet("font-weight: bold");
  editor_row->addWidget(parameters.editor_key);
  parameters.editor_fields = new QWidget;
  editor_row->addWidget(parameters.editor_fields, 1);
  parameters.apply_button = new QPushButton("Apply");
  connect(parameters.apply_button, &QPushButton::clicked, this,
          &Workspace::ApplyParameterEdit);
  editor_row->addWidget(parameters.apply_button);
  editor_layout->addLayout(editor_row);
  // below the fields, so that a long message wraps to its full height
  parameters.editor_note = new QLabel;
  parameters.editor_note->setWordWrap(true);
  editor_layout->addWidget(parameters.editor_note);
  parameters.editor->setVisible(false);
  parameters_layout->addWidget(parameters.editor);
  parameters.group_box->setVisible(false);
  scene_splitter->addWidget(parameters.group_box);

  auto* dynamic_box = new QWidget;
  auto* dynamic_layout = new QVBoxLayout(dynamic_box);
  dynamic_layout->setContentsMargins(0, 0, 0, 0);
  dynamic_layout->setSpacing(0);

  // joint panel: name and influence coefficients
  joint_panel_.group_box = new QGroupBox;
  auto* joint_layout = new QGridLayout(joint_panel_.group_box);
  joint_panel_.title = new QLabel;
  joint_panel_.title->setStyleSheet("font-weight: bold");
  joint_layout->addWidget(joint_panel_.title, 0, 0, 1, 6);
  joint_panel_.details = new QLabel;
  joint_panel_.details->setWordWrap(true);
  joint_layout->addWidget(joint_panel_.details, 1, 0, 1, 6);
  const char* h_names[6] = {"Tx", "Ty", "Tz", "Rx", "Ry", "Rz"};
  joint_layout->addWidget(new QLabel("influence coefficients h"), 2, 0, 1, 6);
  for(int i = 0; i < 6; i++) {
    joint_layout->addWidget(new QLabel(h_names[i]), 3, i);
    joint_panel_.h[i] = new QLabel("0.000");
    joint_layout->addWidget(joint_panel_.h[i], 4, i);
  }
  joint_panel_.group_box->setVisible(false);
  dynamic_layout->addWidget(joint_panel_.group_box);

  dynamic_layout->addWidget(AddSliders());

  // body panel: name and origin pose
  body_panel_.group_box = new QGroupBox;
  auto* body_layout = new QGridLayout(body_panel_.group_box);
  body_panel_.title = new QLabel;
  body_panel_.title->setStyleSheet("font-weight: bold");
  body_layout->addWidget(body_panel_.title, 0, 0, 1, 4);
  body_layout->addWidget(new QLabel("origin pose"), 1, 0, 1, 4);
  for(int row = 0; row < 3; row++) {
    for(int column = 0; column < 4; column++) {
      body_panel_.m[4 * row + column] = new QLabel("0.000");
      body_layout->addWidget(body_panel_.m[4 * row + column], 2 + row, column);
    }
  }
  body_panel_.modes = new QPushButton("Modes...");
  body_panel_.modes->setToolTip("the mode shapes and frequencies of the "
                                "flexible body, and the modes kept");
  connect(body_panel_.modes, &QPushButton::clicked, this,
          &Workspace::OpenModeWindow);
  body_layout->addWidget(body_panel_.modes, 5, 0, 1, 4);
  // of a flexible body: the surface drawn, and the edges of its elements
  body_panel_.mesh_surface = new QCheckBox("Draw the mesh's surface");
  body_panel_.mesh_surface->setToolTip(
    "draw the surface of the finite element mesh rather than the CAD solid "
    "(the CAD is drawn deformed only with Vulkan; otherwise the mesh's "
    "surface always is)");
  body_layout->addWidget(body_panel_.mesh_surface, 6, 0, 1, 4);
  body_panel_.mesh_edges = new QCheckBox("Draw the elements' edges");
  body_panel_.mesh_edges->setToolTip(
    "draw the edges of the finite elements over the surface, through their "
    "midside nodes (raster only)");
  body_layout->addWidget(body_panel_.mesh_edges, 7, 0, 1, 4);
  body_panel_.constrained_nodes = new QCheckBox("Draw the constrained nodes");
  body_panel_.constrained_nodes->setToolTip(
    "draw as points the nodes the joints' attachments (RBE2/RBE3 spiders) "
    "tie to the body's frames (raster only)");
  body_layout->addWidget(body_panel_.constrained_nodes, 8, 0, 1, 4);
  body_panel_.attachments = new QLabel;
  body_panel_.attachments->setWordWrap(true);
  body_panel_.attachments->setTextFormat(Qt::RichText);
  body_panel_.attachments->setToolTip(
    "each frame tied to the mesh, in the color its nodes and spider are "
    "drawn in (Draw the constrained nodes): the reference frame's "
    "attachment holds the body; each other gives six static modes, the "
    "body's deflection when that frame alone moves");
  body_layout->addWidget(body_panel_.attachments, 9, 0, 1, 4);
  body_panel_.stresses = new QCheckBox("Draw the stresses");
  body_panel_.stresses->setToolTip(
    "color the surface drawn (the CAD solid's, or the mesh's) by its "
    "stress: the quantity (von Mises, "
    "principal, a component or the safety factor), color map and range of "
    "Edit > Settings");
  body_layout->addWidget(body_panel_.stresses, 10, 0, 1, 4);
  // of a flexible body built from a mesh: its mesh sizes
  body_panel_.mesh = new QWidget;
  auto* mesh_layout = new QFormLayout(body_panel_.mesh);
  mesh_layout->setContentsMargins(0, 0, 0, 0);
  body_panel_.element_size = new QLineEdit;
  body_panel_.element_size->setValidator(
    new QDoubleValidator(0.0, 1e300, 12, body_panel_.element_size));
  body_panel_.element_size->setToolTip(
    "element_size: the longest element edge of the mesh, in the model's "
    "units of length; the surface also follows the exact geometry within "
    "a twentieth of it");
  mesh_layout->addRow("Element size", body_panel_.element_size);
  body_panel_.minimum_element_size = new QLineEdit;
  body_panel_.minimum_element_size->setValidator(
    new QDoubleValidator(0.0, 1e300, 12, body_panel_.minimum_element_size));
  body_panel_.minimum_element_size->setPlaceholderText("element size / 20");
  body_panel_.minimum_element_size->setToolTip(
    "minimum_element_size: the shortest edge that refinement at small "
    "features may make; empty for a twentieth of the element size");
  mesh_layout->addRow("Minimum size", body_panel_.minimum_element_size);
  body_layout->addWidget(body_panel_.mesh, 11, 0, 1, 4);
  body_panel_.apply = new QPushButton("Apply");
  body_panel_.apply->setToolTip(
    "write the changes to this flexible body (its mesh sizes, the modes "
    "checked in the mode window) to the model and load it again; a new "
    "mesh size meshes and analyses the body again. File > Save keeps "
    "them");
  body_layout->addWidget(body_panel_.apply, 12, 0, 1, 4);
  for(QLineEdit* edit :
      {body_panel_.element_size, body_panel_.minimum_element_size}) {
    connect(edit, &QLineEdit::textChanged, this,
            &Workspace::UpdateApplyButton);
    connect(edit, &QLineEdit::returnPressed, this, [this]() {
      if(body_panel_.apply->isEnabled()) {
        ApplyFlexChanges();
      }
    });
  }
  connect(body_panel_.apply, &QPushButton::clicked, this,
          &Workspace::ApplyFlexChanges);
  auto toggle_flex = [this](std::set<QString>& bodies, bool on) {
    const int body = body_panel_.selected_body;
    if(body < 0 || body >= static_cast<int>(simulation_.get_bodies().size())) {
      return;
    }
    const QString name =
      QString::fromStdString(simulation_.get_bodies()[body]->get_name());
    if(on) {
      bodies.insert(name);
    } else {
      bodies.erase(name);
    }
    UpdateVisibility();
  };
  connect(body_panel_.mesh_surface, &QCheckBox::toggled, this,
          [this, toggle_flex](bool on) {
            toggle_flex(flex_mesh_surface_bodies_, on);
          });
  connect(body_panel_.mesh_edges, &QCheckBox::toggled, this,
          [this, toggle_flex](bool on) {
            toggle_flex(flex_mesh_edge_bodies_, on);
          });
  connect(body_panel_.constrained_nodes, &QCheckBox::toggled, this,
          [this, toggle_flex](bool on) {
            toggle_flex(flex_constrained_node_bodies_, on);
          });
  connect(body_panel_.stresses, &QCheckBox::toggled, this,
          [this, toggle_flex](bool on) {
            toggle_flex(flex_stress_bodies_, on);
          });
  body_panel_.group_box->setVisible(false);
  dynamic_layout->addWidget(body_panel_.group_box);

  // collision geometry panel
  auto& geometry = geometry_panel_;
  geometry.group_box = new QGroupBox;
  auto* geometry_layout = new QGridLayout(geometry.group_box);
  geometry.title = new QLabel;
  geometry.title->setStyleSheet("font-weight: bold");
  geometry_layout->addWidget(geometry.title, 0, 0, 1, 4);
  geometry.details = new QLabel;
  geometry.details->setWordWrap(true);
  geometry_layout->addWidget(geometry.details, 1, 0, 1, 4);
  geometry.contact = new QCheckBox("contact");
  geometry.contact->setToolTip(
    "test this geometry for contact; a default floor starts without contact");
  geometry_layout->addWidget(geometry.contact, 2, 0, 1, 4);
  connect(geometry.contact, &QCheckBox::toggled, this, [this](bool checked) {
    if(geometry_panel_.selected && !simulation_.is_computing()) {
      geometry_panel_.selected->set_contact_enabled(checked);
    }
  });
  geometry_layout->addWidget(new QLabel("pose: translation"), 3, 0, 1, 4);
  const char* translation_names[3] = {"x", "y", "z"};
  const char* rotation_names[3] = {"roll", "pitch", "yaw"};
  for(int i = 0; i < 3; i++) {
    geometry_layout->addWidget(new QLabel(translation_names[i]), 4, i);
    geometry.translation[i] = new QDoubleSpinBox;
    geometry.translation[i]->setRange(-1e6, 1e6);
    geometry.translation[i]->setDecimals(4);
    geometry.translation[i]->setSingleStep(0.01);
    geometry_layout->addWidget(geometry.translation[i], 5, i);
  }
  geometry_layout->addWidget(new QLabel("pose: rotation (degrees)"), 6, 0, 1,
                             4);
  for(int i = 0; i < 3; i++) {
    geometry_layout->addWidget(new QLabel(rotation_names[i]), 7, i);
    geometry.rotation[i] = new QDoubleSpinBox;
    geometry.rotation[i]->setRange(-180.0, 180.0);
    geometry.rotation[i]->setDecimals(2);
    geometry.rotation[i]->setSingleStep(1.0);
    geometry.rotation[i]->setWrapping(true);
    geometry_layout->addWidget(geometry.rotation[i], 8, i);
  }
  for(int i = 0; i < 3; i++) {
    for(auto spin_box : {geometry.translation[i], geometry.rotation[i]}) {
      connect(spin_box, &QDoubleSpinBox::valueChanged, this,
              &Workspace::ApplyGeometryPose);
    }
  }
  geometry.group_box->setVisible(false);
  dynamic_layout->addWidget(geometry.group_box);

  dynamic_layout->addStretch();
  scene_splitter->addWidget(dynamic_box);

  // simulation tab: model parameters
  auto* simulation_box = new QWidget;
  auto* simulation_layout = new QVBoxLayout(simulation_box);
  simulation_layout->setContentsMargins(0, 0, 0, 0);
  simulation_layout->addWidget(AddModelParametersBox());
  simulation_layout->addWidget(AddCameraBox());
  simulation_layout->addWidget(AddSectionBox());
  simulation_layout->addWidget(AddParticleBox());
  simulation_layout->addWidget(AddVideoBox());
  simulation_layout->addStretch();
  tab_widget_->addTab(simulation_box, QIcon(":/icons/clapper.png"),
                      "Simulation");
}

QWidget* shift::gui::Workspace::AddSliders() {
  sliders_.group_box = new QGroupBox;
  auto* grid = new QGridLayout(sliders_.group_box);
  grid->setContentsMargins(0, 0, 0, 0);
  grid->setVerticalSpacing(0);

  // translation sliders and gain
  sliders_.translation_group = new QWidget;
  auto* translation_layout = new QVBoxLayout(sliders_.translation_group);
  translation_layout->setContentsMargins(0, 0, 0, 0);
  translation_layout->setSpacing(0);
  sliders_.translation_gain_dial = new QDial;
  sliders_.translation_gain_dial->setRange(0, 100);
  sliders_.translation_gain_dial->setValue(50);
  sliders_.translation_gain_dial->setMaximumSize(QSize(60, 60));
  sliders_.translation_gain_dial->setToolTip("slider gain");
  double single_step = sliders_.prismatic_range / 100.0;
  for(auto handle : {&sliders_.tx, &sliders_.ty, &sliders_.tz}) {
    AddSlider(*handle, translation_layout, single_step,
              sliders_.translation_gain_dial);
  }
  grid->addWidget(sliders_.translation_group, 0, 0);
  grid->addWidget(sliders_.translation_gain_dial, 0, 1);

  // rotation sliders and gain
  sliders_.rotation_group = new QWidget;
  auto* rotation_layout = new QVBoxLayout(sliders_.rotation_group);
  rotation_layout->setContentsMargins(0, 0, 0, 0);
  rotation_layout->setSpacing(0);
  sliders_.rotation_gain_dial = new QDial;
  sliders_.rotation_gain_dial->setRange(0, 100);
  sliders_.rotation_gain_dial->setValue(50);
  sliders_.rotation_gain_dial->setMaximumSize(QSize(60, 60));
  sliders_.rotation_gain_dial->setToolTip("slider gain");
  single_step = sliders_.revolute_range / 100.0;
  for(auto handle : {&sliders_.rx, &sliders_.ry, &sliders_.rz}) {
    AddSlider(*handle, rotation_layout, single_step,
              sliders_.rotation_gain_dial);
  }
  grid->addWidget(sliders_.rotation_group, 1, 0);
  grid->addWidget(sliders_.rotation_gain_dial, 1, 1);

  sliders_.group_box->setVisible(false);
  return sliders_.group_box;
}

void shift::gui::Workspace::AddSlider(SliderHandle& handle, QLayout* layout,
                                      double single_step, QDial* gain_dial) {
  handle.single_step = single_step;
  handle.gain_dial = gain_dial;
  handle.box = new QGroupBox;
  auto* slider_layout = new QGridLayout(handle.box);
  slider_layout->setContentsMargins(4, 0, 4, 0);
  slider_layout->setVerticalSpacing(0);

  handle.label = new QLabel;
  handle.label->setMinimumWidth(24);
  slider_layout->addWidget(handle.label, 0, 0);

  handle.slider = new QSlider(Qt::Horizontal);
  handle.slider->setRange(-100, 100);
  handle.slider->setSingleStep(1);
  handle.slider->setPageStep(5);
  handle.slider->setValue(0);
  handle.slider->setFocusPolicy(Qt::NoFocus);
  slider_layout->addWidget(handle.slider, 0, 1);

  handle.spin_box = new QDoubleSpinBox;
  handle.spin_box->setDecimals(4);
  handle.spin_box->setRange(-1e7, 1e7);
  handle.spin_box->setKeyboardTracking(false);
  handle.spin_box->setSingleStep(0.01);
  slider_layout->addWidget(handle.spin_box, 0, 2);

  // pressing the slider removes constraint violations and sets up the
  // factorization, holding it off center jogs the coordinate, releasing it
  // recenters the slider
  SliderHandle* h = &handle;
  connect(handle.slider, &QSlider::sliderPressed, this,
          [this, h]() { PressSlider(*h); });
  connect(handle.slider, &QSlider::sliderReleased, this,
          [this, h]() { RecenterSlider(*h); });
  connect(handle.spin_box, &QDoubleSpinBox::valueChanged, this,
          [this, h](double value) { SetTarget(*h, value); });

  layout->addWidget(handle.box);
  handle.box->setVisible(false);
}

QWidget* shift::gui::Workspace::AddModelParametersBox() {
  auto& panel = model_parameters_panel_;
  panel.group_box = new QGroupBox;
  auto* layout = new QGridLayout(panel.group_box);

  layout->addWidget(new QLabel("Integrator Type"), 0, 0);
  panel.integrator_type = new QLabel;
  layout->addWidget(panel.integrator_type, 0, 1);

  layout->addWidget(new QLabel("Time Span"), 1, 0);
  panel.time_span = new QDoubleSpinBox;
  panel.time_span->setDecimals(4);
  panel.time_span->setRange(0, 1e7);
  panel.time_span->setKeyboardTracking(false);
  panel.time_span->setSingleStep(0.01);
  layout->addWidget(panel.time_span, 1, 1);
  connect(panel.time_span, &QDoubleSpinBox::valueChanged, this,
          [this](double value) {
            simulation_.set_end_time(value);
            playback_panel_.slider->set_time_span(0.0,
                                                  simulation_.get_end_time());
          });

  layout->addWidget(new QLabel("Time Step"), 2, 0);
  panel.time_step = new QDoubleSpinBox;
  panel.time_step->setDecimals(4);
  panel.time_step->setRange(0.0001, 10);
  panel.time_step->setKeyboardTracking(false);
  panel.time_step->setSingleStep(0.001);
  layout->addWidget(panel.time_step, 2, 1);
  connect(panel.time_step, &QDoubleSpinBox::valueChanged, this,
          [this](double value) { simulation_.set_time_step(value); });

  panel.run_button = new QPushButton("&Run");
  layout->addWidget(panel.run_button, 3, 0, 1, 2);
  connect(panel.run_button, &QPushButton::clicked, this,
          &Workspace::RunSimulation);
  auto* run_shortcut = new QShortcut(QKeySequence(Qt::CTRL | Qt::Key_R), this);
  connect(run_shortcut, &QShortcut::activated, this,
          &Workspace::RunSimulation);

  panel.stop_button = new QPushButton("Stop");
  layout->addWidget(panel.stop_button, 4, 0);
  connect(panel.stop_button, &QPushButton::clicked, this,
          &Workspace::StopSimulation);

  panel.reset_button = new QPushButton("Reset");
  panel.reset_button->setToolTip(
    "discard results and return to the initial conditions of the model file");
  layout->addWidget(panel.reset_button, 4, 1);
  connect(panel.reset_button, &QPushButton::clicked, this,
          &Workspace::ResetSimulation);

  panel.group_box->setVisible(false);
  return panel.group_box;
}

QWidget* shift::gui::Workspace::AddCameraBox() {
  auto& camera = camera_panel_;
  camera.group_box = new QGroupBox("Camera");
  auto* camera_rows = new QVBoxLayout(camera.group_box);
  auto* camera_layout = new QHBoxLayout;
  camera_rows->addLayout(camera_layout);
  camera.follow = new QCheckBox("follow");
  camera.follow->setToolTip(
    "keep the camera where it is relative to the body: it moves and turns "
    "with the body, and orbiting, panning and zooming still work");
  camera.body = new QComboBox;
  camera.body->setToolTip("the body to follow; selecting a body in the tree "
                          "picks it here");
  camera.mode = new QComboBox;
  camera.mode->addItems({"body", "ground", "drone"});
  camera.mode->setToolTip(
    "body: move and turn with the body. ground: stay level, at the height of "
    "the ground under the body and turning with its heading, so the body is "
    "seen to bounce and tilt. drone: a camera drone takes off from where the "
    "camera is and keeps that place from the body, behind it measured from "
    "the direction it moves in, flying over the ground and around the "
    "trees, keeping the body in sight");
  camera_layout->addWidget(camera.follow);
  camera_layout->addWidget(camera.body, 1);
  camera_layout->addWidget(camera.mode);
  connect(camera.follow, &QCheckBox::toggled, this, &Workspace::UpdateFollow);
  connect(camera.body, &QComboBox::currentIndexChanged, this,
          &Workspace::UpdateFollow);
  connect(camera.mode, &QComboBox::currentIndexChanged, this,
          &Workspace::UpdateFollow);
  // what the user picks is the model's follow_camera, saved with File > Save
  connect(camera.body, &QComboBox::activated, this, [this](int) {
    SetFollowCameraKey({"body"},
                       camera_panel_.body->currentText().toStdString());
  });
  connect(camera.mode, &QComboBox::activated, this, [this](int) {
    SetFollowCameraKey({"mode"},
                       camera_panel_.mode->currentText().toStdString());
  });
  // the start: the camera's pose relative to the body now
  auto* start_layout = new QHBoxLayout;
  camera.set_start = new QPushButton("Start here");
  camera.set_start->setToolTip(
    "the camera's place and direction relative to the body, as they are "
    "now, become where the camera starts when the model opens (the model's "
    "model_parameters follow_camera start, saved with File > Save)");
  camera.start = new QLabel;
  camera.start->setToolTip("where the camera starts relative to the body "
                           "when the model opens (m, z down)");
  start_layout->addWidget(camera.set_start);
  start_layout->addWidget(camera.start, 1);
  camera_rows->addLayout(start_layout);
  connect(camera.set_start, &QPushButton::clicked, this,
          &Workspace::SetFollowCameraStart);
  // the drone's distances: the model's (its follow_camera drone) until
  // changed here
  camera.drone = new QWidget;
  auto* drone_layout = new QGridLayout(camera.drone);
  drone_layout->setContentsMargins(0, 0, 0, 0);
  auto make_box = [](double low, double high, double step, int decimals,
                     const char* suffix, const char* tip) {
    auto* box = new QDoubleSpinBox;
    box->setRange(low, high);
    box->setSingleStep(step);
    box->setDecimals(decimals);
    box->setSuffix(suffix);
    box->setToolTip(tip);
    return box;
  };
  camera.nearest = make_box(0.5, 1000.0, 1.0, 1, " m",
                            "the nearest the drone starts from the body");
  camera.farthest = make_box(0.5, 10000.0, 5.0, 1, " m",
                             "the farthest the drone starts from the body");
  camera.pull_back =
    make_box(1.0, 10.0, 0.1, 2, " ×",
             "now and then the drone pulls back to show the land about the "
             "body: out to this many times its distance; 1 for never");
  camera.pull_rise = make_box(0.0, 2.0, 0.02, 2, " ×",
                              "how much the drone climbs as it pulls back, "
                              "times its distance from the body");
  for(int k = 0; k < 2; k++) {
    camera.pull_periods[k] =
      make_box(1.0, 10000.0, 1.0, 1, " s",
               "the periods of the two slow waves that time the pulls back, "
               "which come when both are high: longer, rarer and longer pulls");
  }
  drone_layout->addWidget(new QLabel("Nearest"), 0, 0);
  drone_layout->addWidget(camera.nearest, 0, 1);
  drone_layout->addWidget(new QLabel("Farthest"), 0, 2);
  drone_layout->addWidget(camera.farthest, 0, 3);
  drone_layout->addWidget(new QLabel("Pull back"), 1, 0);
  drone_layout->addWidget(camera.pull_back, 1, 1);
  drone_layout->addWidget(new QLabel("Rise"), 1, 2);
  drone_layout->addWidget(camera.pull_rise, 1, 3);
  drone_layout->addWidget(new QLabel("Periods"), 2, 0);
  drone_layout->addWidget(camera.pull_periods[0], 2, 1);
  drone_layout->addWidget(camera.pull_periods[1], 2, 3);
  camera.ground_clearance =
    make_box(0.01, 100.0, 0.1, 2, " m",
             "the height the drone keeps over the ground; until set, 3 m, "
             "less for a nearest under 15 m in proportion");
  camera.least_height =
    make_box(0.01, 100.0, 0.1, 2, " m",
             "the least the drone comes down to over the ground; until set, "
             "1.2 m, less for a nearest under 15 m in proportion");
  camera.tree_clearance =
    make_box(0.0, 100.0, 0.1, 2, " m",
             "how far the drone keeps from the trees; until set, 2.5 m, less "
             "for a nearest under 15 m in proportion");
  camera.body_clearance =
    make_box(-1.0, 100.0, 0.05, 2, " m",
             "how far the drone's camera keeps from the box of each moving "
             "body, the one it follows too; none: not kept from them (until "
             "set, for a nearest of 15 m or more), 0.3 m nearer");
  // below 0: not kept from the bodies
  camera.body_clearance->setSpecialValueText("none");
  drone_layout->addWidget(new QLabel("Over ground"), 3, 0);
  drone_layout->addWidget(camera.ground_clearance, 3, 1);
  drone_layout->addWidget(new QLabel("Lowest"), 3, 2);
  drone_layout->addWidget(camera.least_height, 3, 3);
  drone_layout->addWidget(new QLabel("From trees"), 4, 0);
  drone_layout->addWidget(camera.tree_clearance, 4, 1);
  drone_layout->addWidget(new QLabel("From bodies"), 4, 2);
  drone_layout->addWidget(camera.body_clearance, 4, 3);
  camera_rows->addWidget(camera.drone);
  AddDroneSettings(drone_layout, camera_rows);
  // the shutter angle of the motion blur: the model's, saved with File >
  // Save
  camera.shutter_angle = new QDoubleSpinBox;
  camera.shutter_angle->setRange(1.0, 360.0);
  camera.shutter_angle->setDecimals(0);
  camera.shutter_angle->setSingleStep(15.0);
  camera.shutter_angle->setSuffix(" °");
  camera.shutter_angle->setValue(settings_.get_shutter_angle());
  camera.shutter_angle->setToolTip(
    "the share of each frame's time, of 360°, that the shutter is open in "
    "the shutter's motion blur: the model's model_parameters follow_camera "
    "shutter_angle, saved with File > Save; until set, the viewer's setting");
  // after the drone's boxes, the first of the box's spin boxes
  auto* shutter_layout = new QHBoxLayout;
  shutter_layout->addWidget(new QLabel("Shutter angle"));
  shutter_layout->addWidget(camera.shutter_angle);
  shutter_layout->addStretch(1);
  camera_rows->addLayout(shutter_layout);
  connect(camera.shutter_angle, &QDoubleSpinBox::valueChanged, this,
          [this](double degrees) {
            viewport_->set_shutter_angle(float(degrees));
            SetFollowCameraKey({"shutter_angle"}, degrees);
          });
  camera.drone->setVisible(false);
  camera.ground->setVisible(false);
  // a clearance set here is given from now on (before the
  // distances are taken from the boxes)
  QDoubleSpinBox* const clearances[3] = {
    camera.ground_clearance, camera.least_height, camera.tree_clearance};
  for(int k = 0; k < 3; k++) {
    connect(clearances[k], &QDoubleSpinBox::valueChanged, this,
            [this, k](double) { camera_panel_.clearance_given[k] = true; });
  }
  for(QDoubleSpinBox* box :
      {camera.nearest, camera.farthest, camera.pull_back, camera.pull_rise,
       camera.pull_periods[0], camera.pull_periods[1],
       camera.ground_clearance, camera.least_height, camera.tree_clearance,
       camera.body_clearance}) {
    connect(box, &QDoubleSpinBox::valueChanged, this,
            &Workspace::UpdateDroneDistances);
  }
  // shown values are set with their signals blocked: a change is the user's
  const std::pair<QDoubleSpinBox*, const char*> keys[] = {
    {camera.nearest, "nearest"},
    {camera.farthest, "farthest"},
    {camera.pull_back, "pull_back"},
    {camera.pull_rise, "pull_rise"},
    {camera.ground_clearance, "ground_clearance"},
    {camera.least_height, "least_height"},
    {camera.tree_clearance, "tree_clearance"},
    {camera.body_clearance, "body_clearance"}};
  for(const auto& [box, key] : keys) {
    const std::string name = key;
    connect(box, &QDoubleSpinBox::valueChanged, this,
            [this, name](double value) {
              SetFollowCameraKey({"drone", name}, value);
            });
  }
  for(QDoubleSpinBox* box : camera.pull_periods) {
    connect(box, &QDoubleSpinBox::valueChanged, this, [this](double) {
      Json::Value periods(Json::arrayValue);
      periods.append(camera_panel_.pull_periods[0]->value());
      periods.append(camera_panel_.pull_periods[1]->value());
      SetFollowCameraKey({"drone", "pull_periods"}, periods);
    });
  }
  camera.group_box->setVisible(false);
  return camera.group_box;
}

QWidget* shift::gui::Workspace::AddSectionBox() {
  auto& panel = section_panel_;
  panel.group_box = new QGroupBox("Section");
  panel.group_box->setCheckable(true);
  panel.group_box->setChecked(false);
  panel.group_box->setToolTip(
    "cut the models with a plane to see inside them: the half of every body "
    "on the side the plane is seen from is not drawn, and the insides of "
    "the solids cut are lit as the face of the cut. The floor is not cut");
  auto* layout = new QGridLayout(panel.group_box);
  layout->addWidget(new QLabel("Plane"), 0, 0);
  panel.plane = new QComboBox;
  panel.plane->addItems({"x-y", "y-z", "z-x"});
  panel.plane->setToolTip(
    "the plane of the inertial frame that cuts, before the rotation");
  layout->addWidget(panel.plane, 0, 1);
  layout->addWidget(new QLabel("Seen from"), 0, 2);
  panel.side = new QComboBox;
  panel.side->addItems({"+", "-"});
  panel.side->setToolTip(
    "+: seen from the side the plane's normal (z of x-y, x of y-z, y of "
    "z-x, rotated) points to, whose half is cut away; -: from the other "
    "side");
  layout->addWidget(panel.side, 0, 3);
  layout->addWidget(new QLabel("Offset"), 1, 0);
  panel.offset = new QDoubleSpinBox;
  panel.offset->setRange(-1e6, 1e6);
  panel.offset->setDecimals(4);
  panel.offset->setSingleStep(0.01);
  panel.offset->setToolTip(
    "the distance of the plane from the origin, along its normal (z of x-y, "
    "x of y-z, y of z-x, rotated), in the model's units of length");
  layout->addWidget(panel.offset, 1, 1, 1, 3);
  layout->addWidget(new QLabel("Rotation"), 2, 0);
  panel.axis = new QComboBox;
  panel.axis->addItems({"x", "y", "z"});
  panel.axis->setToolTip("the axis of the inertial frame the plane turns "
                         "about, through the origin");
  layout->addWidget(panel.axis, 2, 1);
  panel.angle = new QDoubleSpinBox;
  panel.angle->setRange(-180.0, 180.0);
  panel.angle->setDecimals(1);
  panel.angle->setSingleStep(1.0);
  panel.angle->setWrapping(true);
  panel.angle->setSuffix("°");
  panel.angle->setToolTip("the angle the plane turns about the axis");
  layout->addWidget(panel.angle, 2, 2, 1, 2);
  layout->setColumnStretch(1, 1);
  layout->setColumnStretch(3, 1);
  connect(panel.group_box, &QGroupBox::toggled, this,
          &Workspace::UpdateSection);
  for(QComboBox* box : {panel.plane, panel.side, panel.axis}) {
    connect(box, &QComboBox::currentIndexChanged, this,
            &Workspace::UpdateSection);
  }
  for(QDoubleSpinBox* box : {panel.offset, panel.angle}) {
    connect(box, &QDoubleSpinBox::valueChanged, this,
            &Workspace::UpdateSection);
  }
  panel.group_box->setVisible(false);
  return panel.group_box;
}

QWidget* shift::gui::Workspace::AddParticleBox() {
  auto& panel = particle_panel_;
  panel.group_box = new QGroupBox("Particles colored by speed");
  panel.group_box->setCheckable(true);
  panel.group_box->setChecked(false);
  panel.group_box->setToolTip(
    "color the particles of the DEM by their speed, to see a wave move through "
    "a bed: particles at rest in the color at 0 of the color map of Edit > "
    "Settings > Flexible Bodies, and seen through; faster particles in the "
    "colors further along it, and more opaque");
  auto* layout = new QGridLayout(panel.group_box);
  layout->addWidget(new QLabel("Full at"), 0, 0);
  panel.full_speed = new QDoubleSpinBox;
  panel.full_speed->setRange(1e-6, 1e6);
  panel.full_speed->setDecimals(4);
  panel.full_speed->setSingleStep(0.005);
  panel.full_speed->setValue(0.05);
  panel.full_speed->setSuffix(" /s");
  panel.full_speed->setToolTip(
    "the speed, in the model's units of length per second, from which a "
    "particle is drawn opaque, in the color at 1 of the color map");
  layout->addWidget(panel.full_speed, 0, 1);
  layout->addWidget(new QLabel("At rest below"), 1, 0);
  panel.rest_speed = new QDoubleSpinBox;
  panel.rest_speed->setRange(0.0, 1e6);
  panel.rest_speed->setDecimals(5);
  panel.rest_speed->setSingleStep(0.0001);
  panel.rest_speed->setValue(0.0);
  panel.rest_speed->setSuffix(" /s");
  panel.rest_speed->setToolTip(
    "particles slower than this speed (model length units per second) are "
    "drawn as at rest, so that particles that settle or creep do not hide a "
    "wave; the colors run from it to the speed of Full at");
  layout->addWidget(panel.rest_speed, 1, 1);
  layout->addWidget(new QLabel("Opacity at rest"), 2, 0);
  panel.least_opacity = new QDoubleSpinBox;
  panel.least_opacity->setRange(0.001, 1.0);
  panel.least_opacity->setDecimals(3);
  panel.least_opacity->setSingleStep(0.01);
  panel.least_opacity->setValue(0.05);
  panel.least_opacity->setToolTip(
    "the opacity of a particle at rest: 0 hides it, 1 draws it opaque");
  layout->addWidget(panel.least_opacity, 2, 1);
  layout->setColumnStretch(1, 1);
  connect(panel.group_box, &QGroupBox::toggled, this,
          &Workspace::UpdateParticleColors);
  for(QDoubleSpinBox* box :
      {panel.full_speed, panel.rest_speed, panel.least_opacity}) {
    connect(box, &QDoubleSpinBox::valueChanged, this,
            &Workspace::UpdateParticleColors);
  }
  panel.group_box->setVisible(false);
  return panel.group_box;
}

void shift::gui::Workspace::UpdateParticleColors() {
  const auto& panel = particle_panel_;
  viewport_->set_particle_speed_colors(panel.group_box->isChecked(),
                                       float(panel.full_speed->value()),
                                       float(panel.least_opacity->value()),
                                       float(panel.rest_speed->value()));
}

void shift::gui::Workspace::set_liquid_smoothing(double factor) {
  viewport_->set_liquid_smoothing(float(factor));
}

void shift::gui::Workspace::set_particle_speed_colors(double full_speed,
                                                      double least_opacity,
                                                      double rest_speed) {
  auto& panel = particle_panel_;
  panel.full_speed->setDecimals(10);
  panel.full_speed->setValue(full_speed);
  panel.rest_speed->setDecimals(10);
  panel.rest_speed->setValue(rest_speed);
  panel.least_opacity->setValue(least_opacity);
  panel.group_box->setChecked(true);
  UpdateParticleColors();
}

void shift::gui::Workspace::UpdateSection() {
  const auto& panel = section_panel_;
  // the normal of the plane: z of x-y, x of y-z, y of z-x
  static const int kNormalAxis[3] = {2, 0, 1};
  float a[3] = {0.f, 0.f, 0.f};
  a[kNormalAxis[std::clamp(panel.plane->currentIndex(), 0, 2)]] = 1.f;
  const ksl_vec3f_t normal = ksl_vec3f(a[0], a[1], a[2]);
  float e[3] = {0.f, 0.f, 0.f};
  e[std::clamp(panel.axis->currentIndex(), 0, 2)] = 1.f;
  const ksl_vec3f_t axis = ksl_vec3f(e[0], e[1], e[2]);
  ksl_mat3x3f_t rotation;
  ksl_mat3x3f_setFromAxisAngle(&rotation, &axis,
                               float(panel.angle->value() * M_PI / 180.0));
  ksl_vec3f_t turned;
  ksl_product_drvf(&rotation, &normal, &turned);
  // seen from the - side, the other half is cut away
  const float sign = panel.side->currentIndex() == 1 ? -1.f : 1.f;
  ksl_vec3f_scale(&turned, sign);
  viewport_->set_section(panel.group_box->isChecked(), turned,
                         sign * float(panel.offset->value()));
}

void shift::gui::Workspace::UpdateDroneDistances() {
  auto& camera = camera_panel_;
  // the clearances not given as near as nearest asks
  {
    QDoubleSpinBox* const boxes[3] = {
      camera.ground_clearance, camera.least_height, camera.tree_clearance};
    const double defaults[3] = {
      shift::core::FollowCameraDrone::kGroundClearance,
      shift::core::FollowCameraDrone::kLeastHeight,
      shift::core::FollowCameraDrone::kTreeClearance};
    for(int k = 0; k < 3; k++) {
      if(!camera.clearance_given[k]) {
        const QSignalBlocker blocker(boxes[k]);
        boxes[k]->setValue(shift::core::FollowCameraDrone::Scaled(
          defaults[k], camera.nearest->value()));
      }
    }
  }
  // the rest (the Advanced keys, set where they change) as it was
  Drone::Distances distances = viewport_->get_drone_distances();
  distances.nearest = float(camera.nearest->value());
  distances.farthest =
    float(std::max(camera.farthest->value(), camera.nearest->value()));
  distances.pull_back = float(camera.pull_back->value());
  distances.pull_rise = float(camera.pull_rise->value());
  distances.pull_periods[0] = float(camera.pull_periods[0]->value());
  distances.pull_periods[1] = float(camera.pull_periods[1]->value());
  distances.ground_clearance = float(camera.ground_clearance->value());
  distances.least_height = float(camera.least_height->value());
  distances.tree_clearance = float(camera.tree_clearance->value());
  distances.body_clearance = float(camera.body_clearance->value());
  viewport_->set_drone_distances(distances);
}

/* a list of the drone's settings as the camera panel shows it */
static QString ListText(const std::vector<float>& list) {
  QStringList parts;
  for(const float value : list) {
    parts << QString::number(double(value), 'g', 6);
  }
  return parts.join(", ");
}

/* a setting of the model's drone group into distances, through its field */
static void ApplyDroneSetting(const shift::core::FollowCameraDroneGroup& group,
                              const shift::gui::Drone::SettingField& field,
                              shift::gui::Drone::Distances& distances) {
  if(field.number) {
    distances.*field.number = float(group.get_value(field.key));
  } else if(field.count) {
    distances.*field.count = int(group.get_value(field.key));
  } else if(field.flag) {
    distances.*field.flag = group.get_value(field.key) != 0.0;
  } else if(field.list) {
    const std::vector<double>& list = group.get_list(field.key);
    (distances.*field.list).assign(list.begin(), list.end());
  }
}

void shift::gui::Workspace::ShowDroneDistances() {
  auto& camera = camera_panel_;
  const Drone::Distances& distances = viewport_->get_drone_distances();
  const std::pair<QDoubleSpinBox*, float> shown[] = {
    {camera.nearest, distances.nearest},
    {camera.farthest, distances.farthest},
    {camera.pull_back, distances.pull_back},
    {camera.pull_rise, distances.pull_rise},
    {camera.pull_periods[0], distances.pull_periods[0]},
    {camera.pull_periods[1], distances.pull_periods[1]},
    {camera.ground_clearance, distances.ground_clearance},
    {camera.least_height, distances.least_height},
    {camera.tree_clearance, distances.tree_clearance},
    {camera.body_clearance, distances.body_clearance}};
  for(const auto& [box, value] : shown) {
    const QSignalBlocker blocker(box);
    box->setValue(double(value));
  }
  const std::pair<QDoubleSpinBox*, float> shot[] = {
    {camera.establishing_shot, distances.establishing_shot},
    {camera.greatest_height, distances.greatest_height},
    {camera.least_distance, distances.least_distance},
    {camera.look_ahead,
     distances.look_ahead >= 0.f ? distances.look_ahead : Drone::kLead},
    {camera.pull_out_time, distances.pull_out_time},
    {camera.pull_out, distances.pull_out}};
  for(const auto& [box, value] : shot) {
    const QSignalBlocker blocker(box);
    box->setValue(double(value));
  }
  {
    const QSignalBlocker blocker(camera.tree_profile);
    camera.tree_profile->setChecked(distances.tree_profile);
  }
  for(const DroneSettingControl& control : camera.drone_settings) {
    const Drone::SettingField& field = *control.field;
    if(control.number) {
      const QSignalBlocker blocker(control.number);
      control.number->setValue(double(distances.*field.number));
    } else if(control.count) {
      const QSignalBlocker blocker(control.count);
      control.count->setValue(distances.*field.count);
    } else if(control.flag) {
      const QSignalBlocker blocker(control.flag);
      control.flag->setChecked(distances.*field.flag);
    } else if(control.list) {
      const QSignalBlocker blocker(control.list);
      control.list->setText(ListText(distances.*field.list));
    }
  }
}

void shift::gui::Workspace::AddDroneSettings(QGridLayout* drone_grid,
                                             QVBoxLayout* rows) {
  auto& camera = camera_panel_;
  // folded until opened, under the drone's distances
  camera.advanced = new QToolButton;
  camera.advanced->setText("Advanced");
  camera.advanced->setCheckable(true);
  camera.advanced->setAutoRaise(true);
  camera.advanced->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
  camera.advanced->setArrowType(Qt::RightArrow);
  camera.advanced->setToolTip(
    "every other key of the model's model_parameters follow_camera drone: "
    "the shot and how the drone flies, in groups; a value changed here is "
    "saved with File > Save, the others stay out of the file");
  camera.advanced_box = new QWidget;
  auto* advanced_rows = new QVBoxLayout(camera.advanced_box);
  advanced_rows->setContentsMargins(0, 0, 0, 0);
  camera.advanced_box->setVisible(false);
  connect(camera.advanced, &QToolButton::toggled, this, [this](bool open) {
    camera_panel_.advanced_box->setVisible(open);
    camera_panel_.advanced->setArrowType(open ? Qt::DownArrow
                                              : Qt::RightArrow);
  });
  const int row = drone_grid->rowCount();
  drone_grid->addWidget(camera.advanced, row, 0, 1, 4);
  drone_grid->addWidget(camera.advanced_box, row + 1, 0, 1, 4);
  // the shot: the drone's own keys the boxes above do not show
  struct ShotKey {
    QDoubleSpinBox** box;
    const char* key;
    const char* label;
    float Drone::Distances::*field;
    double low, high, step;
    int decimals;
    const char* suffix;
    const char* special; /*!< the text at low, or nullptr */
    const char* tip;
  };
  const ShotKey shot_keys[] = {
    {&camera.establishing_shot, "establishing_shot", "Establishing shot",
     &Drone::Distances::establishing_shot, 0.0, 1e4, 0.5, 1, " s", "none",
     "how long the drone opens the run pulled back as far as pull back and "
     "rise take it, before it flies in to its distance and stays there; "
     "none: the periodic pulls back"},
    {&camera.greatest_height, "greatest_height", "Greatest height",
     &Drone::Distances::greatest_height, 0.0, 1e4, 0.5, 2, " m", "none",
     "the most the drone climbs over the point it looks at to keep it in "
     "sight; none: as high as the line of sight asks"},
    {&camera.least_distance, "least_distance", "Least distance",
     &Drone::Distances::least_distance, 0.0, 1e4, 0.5, 2, " m", "none",
     "the least the drone comes to the point it looks at, level; none: as "
     "near as its flight takes it"},
    {&camera.look_ahead, "look_ahead", "Look ahead",
     &Drone::Distances::look_ahead, 0.0, 10.0, 0.05, 2, " ×", nullptr,
     "how far ahead of the body the camera looks, times how far behind it "
     "the drone is"},
    {&camera.pull_out_time, "pull_out_time", "Pull out at",
     &Drone::Distances::pull_out_time, 0.0, 1e5, 1.0, 1, " s", "never",
     "when the drone starts to pull out to pull out times its distance; "
     "never: it does not"},
    {&camera.pull_out, "pull_out", "Pull out", &Drone::Distances::pull_out,
     1.0, 10.0, 0.05, 2, " ×", nullptr,
     "how far the drone pulls out from then, times its distance"}};
  auto* shot = new QGroupBox("Shot");
  auto* shot_grid = new QGridLayout(shot);
  int index = 0;
  for(const ShotKey& entry : shot_keys) {
    auto* box = new QDoubleSpinBox;
    box->setRange(entry.low, entry.high);
    box->setSingleStep(entry.step);
    box->setDecimals(entry.decimals);
    box->setSuffix(entry.suffix);
    box->setToolTip(entry.tip);
    if(entry.special) {
      box->setSpecialValueText(entry.special);
    }
    *entry.box = box;
    box->setObjectName(QString("drone.%1").arg(entry.key));
    shot_grid->addWidget(new QLabel(entry.label), index / 2, 2 * (index % 2));
    shot_grid->addWidget(box, index / 2, 2 * (index % 2) + 1);
    index++;
    const std::string key = entry.key;
    float Drone::Distances::*const field = entry.field;
    connect(box, &QDoubleSpinBox::valueChanged, this,
            [this, key, field](double value) {
              Drone::Distances distances = viewport_->get_drone_distances();
              distances.*field = float(value);
              viewport_->set_drone_distances(distances);
              SetFollowCameraKey({"drone", key}, value);
            });
  }
  camera.tree_profile = new QCheckBox("Tree profiles");
  camera.tree_profile->setObjectName("drone.tree_profile");
  camera.tree_profile->setToolTip(
    "the drone takes each tree as wide as its mesh is at each height, its "
    "crown up there and its trunk under it, and flies under the crowns; "
    "off: each tree a cylinder as wide as its crown from the ground up");
  shot_grid->addWidget(camera.tree_profile, (index + 1) / 2, 0, 1, 4);
  connect(camera.tree_profile, &QCheckBox::toggled, this, [this](bool on) {
    Drone::Distances distances = viewport_->get_drone_distances();
    distances.tree_profile = on;
    viewport_->set_drone_distances(distances);
    SetFollowCameraKey({"drone", "tree_profile"}, on);
  });
  advanced_rows->addWidget(shot);
  // the groups, a box each, their keys two to a row
  for(const std::string& group : core::FollowCameraDrone::GroupNames()) {
    QString title = QString::fromStdString(group);
    title[0] = title[0].toUpper();
    auto* box = new QGroupBox(title);
    box->setToolTip(QString("model_parameters follow_camera drone %1")
                      .arg(QString::fromStdString(group)));
    auto* grid = new QGridLayout(box);
    int k = 0;
    for(const core::FollowCameraSetting& setting :
        core::FollowCameraSettings()) {
      if(group != setting.group) {
        continue;
      }
      DroneSettingControl control;
      control.setting = &setting;
      control.field = Drone::FindSettingField(setting.group, setting.key);
      if(!control.field) {
        continue; // every setting has one (Drone.SettingFieldsCoverTheKeys)
      }
      QString tip = QString::fromUtf8(setting.description);
      if(*setting.unit) {
        tip += QString(" (%1)").arg(setting.unit);
      }
      QWidget* widget = nullptr;
      switch(setting.kind) {
      case core::FollowCameraSetting::Kind::kNumber: {
        auto* number = new QDoubleSpinBox;
        const int decimals = 4;
        const double tick = std::pow(10.0, -decimals);
        number->setDecimals(decimals);
        number->setRange(setting.proportional
                           ? -1.0
                           : setting.least + (setting.least_open ? tick : 0.0),
                         setting.most - (setting.most_open ? tick : 0.0));
        const double size =
          std::fabs(setting.proportional ? 1.0 : setting.value);
        number->setSingleStep(size >= 10.0  ? 1.0
                              : size >= 1.0 ? 0.1
                              : size >= 0.1 ? 0.01
                                            : 0.001);
        if(*setting.unit) {
          number->setSuffix(QString(" %1").arg(setting.unit));
        }
        if(setting.proportional) {
          number->setSpecialValueText("in proportion");
        }
        control.number = number;
        widget = number;
        break;
      }
      case core::FollowCameraSetting::Kind::kCount:
        control.count = new QSpinBox;
        control.count->setRange(int(setting.least), int(setting.most));
        widget = control.count;
        break;
      case core::FollowCameraSetting::Kind::kSwitch:
        control.flag = new QCheckBox;
        widget = control.flag;
        break;
      case core::FollowCameraSetting::Kind::kList:
        control.list = new QLineEdit;
        tip += QString("; %1 numbers, comma separated")
                 .arg(int(setting.list.size()));
        widget = control.list;
        break;
      }
      widget->setToolTip(tip);
      // drone.<group>.<key>, as the model file nests it
      widget->setObjectName(
        QString("drone.%1.%2").arg(setting.group, setting.key));
      QString label = QString::fromStdString(setting.key);
      label.replace('_', ' ');
      label[0] = label[0].toUpper();
      auto* name = new QLabel(label);
      name->setToolTip(tip);
      grid->addWidget(name, k / 2, 2 * (k % 2));
      grid->addWidget(widget, k / 2, 2 * (k % 2) + 1);
      k++;
      const size_t at = camera.drone_settings.size();
      camera.drone_settings.push_back(control);
      const auto changed = [this, at] {
        SetDroneSetting(camera_panel_.drone_settings[at]);
      };
      if(control.number) {
        connect(control.number, &QDoubleSpinBox::valueChanged, this, changed);
      } else if(control.count) {
        connect(control.count, &QSpinBox::valueChanged, this, changed);
      } else if(control.flag) {
        connect(control.flag, &QCheckBox::toggled, this, changed);
      } else {
        connect(control.list, &QLineEdit::editingFinished, this, changed);
      }
    }
    advanced_rows->addWidget(box);
  }
  // the frame of a "ground" camera, shown in ground mode
  camera.ground = new QWidget;
  auto* ground_layout = new QHBoxLayout(camera.ground);
  ground_layout->setContentsMargins(0, 0, 0, 0);
  camera.frame_lag = new QDoubleSpinBox;
  camera.frame_lag->setRange(0.0, 100.0);
  camera.frame_lag->setDecimals(2);
  camera.frame_lag->setSingleStep(0.1);
  camera.frame_lag->setSuffix(" s");
  camera.frame_lag->setSpecialValueText("none");
  camera.frame_lag->setToolTip(
    "the time over which the frame the camera follows takes the body's "
    "heading and the ground's height, so that it does not sway with them "
    "(the model's model_parameters follow_camera frame_lag); none: at once");
  camera.frame_lag->setObjectName("frame_lag");
  camera.frame_jump = new QDoubleSpinBox;
  camera.frame_jump->setObjectName("frame_jump");
  camera.frame_jump->setRange(0.01, 1e4);
  camera.frame_jump->setDecimals(2);
  camera.frame_jump->setSingleStep(0.5);
  camera.frame_jump->setSuffix(" s");
  camera.frame_jump->setToolTip(
    "a jump of the playback this long or longer takes the frame at once "
    "(the model's model_parameters follow_camera frame_jump)");
  ground_layout->addWidget(new QLabel("Frame lag"));
  ground_layout->addWidget(camera.frame_lag);
  ground_layout->addWidget(new QLabel("Jump"));
  ground_layout->addWidget(camera.frame_jump);
  ground_layout->addStretch(1);
  rows->addWidget(camera.ground);
  const auto frame_changed = [this] {
    viewport_->set_follow_frame(float(camera_panel_.frame_lag->value()),
                                float(camera_panel_.frame_jump->value()));
  };
  connect(camera.frame_lag, &QDoubleSpinBox::valueChanged, this,
          [this, frame_changed](double value) {
            frame_changed();
            SetFollowCameraKey({"frame_lag"}, value);
          });
  connect(camera.frame_jump, &QDoubleSpinBox::valueChanged, this,
          [this, frame_changed](double value) {
            frame_changed();
            SetFollowCameraKey({"frame_jump"}, value);
          });
}

void shift::gui::Workspace::SetDroneSetting(
  const DroneSettingControl& control) {
  const core::FollowCameraSetting& setting = *control.setting;
  const Drone::SettingField& field = *control.field;
  Drone::Distances distances = viewport_->get_drone_distances();
  Json::Value value;
  if(control.number) {
    const double number = control.number->value();
    distances.*field.number = float(number);
    // in proportion again: the key out of the file
    value = setting.proportional && number < 0.0 ? Json::Value()
                                                 : Json::Value(number);
  } else if(control.count) {
    distances.*field.count = control.count->value();
    value = control.count->value();
  } else if(control.flag) {
    distances.*field.flag = control.flag->isChecked();
    value = control.flag->isChecked();
  } else if(control.list) {
    const QStringList parts =
      control.list->text().split(',', Qt::SkipEmptyParts);
    std::vector<float> list;
    bool ok = parts.size() == int(setting.list.size());
    for(const QString& part : parts) {
      bool read = false;
      const double number = part.trimmed().toDouble(&read);
      ok = ok && read && number >= setting.least && number <= setting.most &&
           (!setting.least_open || number > setting.least);
      list.push_back(float(number));
    }
    if(!ok) {
      // not a list it takes: the one it has
      const QSignalBlocker blocker(control.list);
      control.list->setText(ListText(distances.*field.list));
      return;
    }
    if(list == distances.*field.list) {
      return; // as it was: nothing to save
    }
    distances.*field.list = list;
    value = Json::Value(Json::arrayValue);
    for(const float number : list) {
      value.append(double(number));
    }
  }
  viewport_->set_drone_distances(distances);
  SetFollowCameraKey({"drone", setting.group, setting.key}, value);
}

/* a double of a pose as it is written to the model file: to 0.1 mm or
1e-4, so that the file shows no float noise */
static double FileValue(double value) {
  const double rounded = std::round(value * 1e4) / 1e4;
  return rounded == 0.0 ? 0.0 : rounded;
}

/* the start of follow_camera in the viewer's floats */
static ksl_SE3f_t StartPose(const shift::core::FollowCameraStart& start) {
  const ksl_SE3_t& pose = start.get_pose();
  ksl_SE3f_t d;
  for(int c = 0; c < 4; c++) {
    d.v[c] = ksl_vec3f(float(pose.v[c].x), float(pose.v[c].y),
                       float(pose.v[c].z));
  }
  return d;
}

static QString StartText(const ksl_vec3f_t& t) {
  return QString("start [%1, %2, %3] m")
    .arg(double(t.x), 0, 'f', 2)
    .arg(double(t.y), 0, 'f', 2)
    .arg(double(t.z), 0, 'f', 2);
}

bool shift::gui::Workspace::ShowFollowCamera(bool start, QString* error) {
  auto& camera = camera_panel_;
  const shift::core::FollowCamera* follow =
    simulation_.get_context()
      ? simulation_.get_context()->get_model_parameters().get_follow_camera()
      : nullptr;
  // the drone's distances: the model's, else the drone's own
  Drone::Distances distances;
  if(follow) {
    const shift::core::FollowCameraDrone& drone = follow->get_drone();
    distances.nearest = float(drone.get_nearest());
    distances.farthest = float(drone.get_farthest());
    distances.pull_back = float(drone.get_pull_back());
    distances.pull_rise = float(drone.get_pull_rise());
    distances.pull_periods[0] = float(drone.get_pull_periods()[0]);
    distances.pull_periods[1] = float(drone.get_pull_periods()[1]);
    distances.establishing_shot = float(drone.get_establishing_shot());
    distances.greatest_height = float(drone.get_greatest_height());
    distances.tree_profile = drone.get_tree_profile();
    distances.least_distance = float(drone.get_least_distance());
    distances.look_ahead = float(drone.get_look_ahead());
    distances.pull_out_time = float(drone.get_pull_out_time());
    distances.pull_out = float(drone.get_pull_out());
    distances.ground_clearance = float(drone.get_ground_clearance());
    distances.least_height = float(drone.get_least_height());
    distances.tree_clearance = float(drone.get_tree_clearance());
    distances.body_clearance = float(drone.get_body_clearance());
    for(const Drone::SettingField& field : Drone::SettingFields()) {
      if(const auto* group = drone.get_group(field.group)) {
        ApplyDroneSetting(*group, field, distances);
      }
    }
  }
  const char* const clearance_keys[3] = {"ground_clearance", "least_height",
                                         "tree_clearance"};
  for(int k = 0; k < 3; k++) {
    camera.clearance_given[k] =
      follow && follow->get_drone().is_given(clearance_keys[k]);
  }
  viewport_->set_drone_distances(distances);
  {
    const float lag = follow ? float(follow->get_frame_lag()) : 0.f;
    const float jump =
      follow ? float(follow->get_frame_jump()) : GroundFrameSmoother::kJump;
    viewport_->set_follow_frame(lag, jump);
    const QSignalBlocker block_lag(camera.frame_lag);
    const QSignalBlocker block_jump(camera.frame_jump);
    camera.frame_lag->setValue(double(lag));
    camera.frame_jump->setValue(double(jump));
  }
  ShowDroneDistances();
  {
    // the model's shutter angle, under the command line's
    const double angle = ShutterAngle(follow, settings_.get_shutter_angle(),
                                      double(shutter_angle_given_));
    viewport_->set_shutter_angle(float(angle));
    const QSignalBlocker blocker(camera.shutter_angle);
    camera.shutter_angle->setValue(angle);
  }
  const shift::core::FollowCameraStart* given =
    follow ? follow->get_start() : nullptr;
  camera.start->setText(given ? StartText(StartPose(*given).t) : QString());
  if(!follow) {
    return true;
  }
  const int body =
    camera.body->findText(QString::fromStdString(follow->get_body()));
  if(body < 0) {
    if(error) {
      *error = QString("model_parameters: follow_camera: no body named "
                       "\"%1\"; the camera panel lists the bodies")
                 .arg(QString::fromStdString(follow->get_body()));
    }
    return false;
  }
  const int mode = camera.mode->findText(
    QString::fromStdString(follow->get_mode()));
  {
    const QSignalBlocker block_body(camera.body);
    const QSignalBlocker block_mode(camera.mode);
    camera.body->setCurrentIndex(body);
    camera.mode->setCurrentIndex(std::max(mode, 0));
  }
  if(!start) {
    camera.drone->setVisible(camera.mode->currentIndex() == 2);
  camera.ground->setVisible(camera.mode->currentIndex() == 1);
    camera.ground->setVisible(camera.mode->currentIndex() == 1);
    return true;
  }
  if(given) {
    viewport_->PlaceCamera(body, StartPose(*given), !given->has_orientation(),
                           follow->get_mode() == "ground");
  }
  {
    const QSignalBlocker block(camera.follow);
    camera.follow->setChecked(true);
  }
  UpdateFollow();
  return true;
}

void shift::gui::Workspace::SetFollowCameraKey(
  const std::vector<std::string>& path, const Json::Value& value) {
  if(!simulation_.is_loaded() || model_json_.isNull()) {
    return;
  }
  Json::Value& parameters = model_json_["model_parameters"];
  if(!parameters.isMember("follow_camera")) {
    // a follow_camera needs its body; and the mode the panel shows
    Json::Value follow(Json::objectValue);
    follow["body"] = camera_panel_.body->currentText().toStdString();
    follow["mode"] = camera_panel_.mode->currentText().toStdString();
    parameters["follow_camera"] = follow;
  }
  Json::Value* object = &parameters["follow_camera"];
  std::vector<Json::Value*> parents;
  for(std::size_t i = 0; i + 1 < path.size(); i++) {
    parents.push_back(object);
    object = &(*object)[path[i]];
  }
  if(value.isNull()) {
    // back to its default: out of the file, and the groups it leaves empty
    object->removeMember(path.back());
    for(std::size_t i = parents.size(); i-- > 0;) {
      Json::Value& inner = (*parents[i])[path[i]];
      if(!inner.isObject() || !inner.empty()) {
        break;
      }
      parents[i]->removeMember(path[i]);
    }
  } else {
    (*object)[path.back()] = value;
  }
  model_edited_ = true;
  UpdateWindowTitle();
}

void shift::gui::Workspace::SetFollowCameraStart() {
  const int body = camera_panel_.body->currentIndex();
  const auto& bodies = simulation_.get_bodies();
  if(body < 0 || body >= static_cast<int>(bodies.size())) {
    return;
  }
  // in ground mode, relative to the level frame through the body (as
  // PlaceCamera takes it)
  const ksl_SE3f_t pose =
    camera_panel_.mode->currentText() == "ground"
      ? Viewport::LevelPose(viewport_->get_body_pose(body))
      : viewport_->get_body_pose(body);
  const Camera& view = viewport_->get_camera();
  // the camera's axes: x the direction it looks, y its right, z down
  ksl_SE3f_t camera;
  camera.v[0] = view.get_forward();
  camera.v[1] = view.get_right();
  ksl_cross_vvf(&camera.v[0], &camera.v[1], &camera.v[2]);
  camera.t = view.get_position();
  ksl_SE3f_t start;
  ksl_product_dinvdf(&pose, &camera, &start);
  Json::Value value(Json::objectValue);
  Json::Value t(Json::arrayValue);
  t.append(FileValue(start.t.x));
  t.append(FileValue(start.t.y));
  t.append(FileValue(start.t.z));
  value["T"] = t;
  // row-major, as the model file's rotation matrices
  Json::Value r(Json::arrayValue);
  const float rows[3][3] = {{start.v[0].x, start.v[1].x, start.v[2].x},
                            {start.v[0].y, start.v[1].y, start.v[2].y},
                            {start.v[0].z, start.v[1].z, start.v[2].z}};
  for(const auto& row : rows) {
    Json::Value line(Json::arrayValue);
    for(float element : row) {
      line.append(FileValue(element));
    }
    r.append(line);
  }
  value["R"] = r;
  SetFollowCameraKey({"start"}, value);
  camera_panel_.start->setText(StartText(start.t));
}

void shift::gui::Workspace::UpdateFollow() {
  const auto& camera = camera_panel_;
  camera.drone->setVisible(camera.mode->currentIndex() == 2);
  camera.ground->setVisible(camera.mode->currentIndex() == 1);
  if(!camera.follow->isChecked()) {
    if(viewport_->get_follow_body() >= 0) {
      viewport_->set_follow_body(-1);
    }
    return;
  }
  const Viewport::FollowMode modes[] = {Viewport::FollowMode::kBody,
                                        Viewport::FollowMode::kGround,
                                        Viewport::FollowMode::kDrone};
  viewport_->set_follow_body(
    camera.body->currentIndex(),
    modes[std::clamp(camera.mode->currentIndex(), 0, 2)]);
}

QWidget* shift::gui::Workspace::AddVideoBox() {
  auto& panel = video_panel_;
  panel.group_box = new QGroupBox("Video");
  auto* layout = new QGridLayout(panel.group_box);

  layout->addWidget(new QLabel("Resolution"), 0, 0);
  panel.resolution = new QComboBox;
  panel.resolution->addItem("1280 × 720 (720p)", QSize(1280, 720));
  panel.resolution->addItem("1920 × 1080 (1080p)", QSize(1920, 1080));
  panel.resolution->addItem("2560 × 1440 (1440p)", QSize(2560, 1440));
  panel.resolution->addItem("3840 × 2160 (4K)", QSize(3840, 2160));
  panel.resolution->addItem("Viewport", QSize());
  panel.resolution->addItem("Custom", QSize(-1, -1));
  panel.resolution->setCurrentIndex(1);
  layout->addWidget(panel.resolution, 0, 1, 1, 3);

  /* 4:2:0 video needs an even width and height */
  auto make_size = [](int value) {
    auto* spin_box = new QSpinBox;
    spin_box->setRange(16, 16384);
    spin_box->setSingleStep(2);
    spin_box->setValue(value);
    spin_box->setSuffix(" px");
    return spin_box;
  };
  layout->addWidget(new QLabel("Size"), 1, 0);
  panel.width = make_size(1920);
  layout->addWidget(panel.width, 1, 1);
  layout->addWidget(new QLabel("×"), 1, 2);
  panel.height = make_size(1080);
  layout->addWidget(panel.height, 1, 3);
  connect(panel.resolution, &QComboBox::currentIndexChanged, this,
          &Workspace::UpdateVideoSize);

  layout->addWidget(new QLabel("Frame Rate"), 2, 0);
  panel.frame_rate = new QSpinBox;
  panel.frame_rate->setRange(1, 240);
  panel.frame_rate->setValue(30);
  panel.frame_rate->setSuffix(" fps");
  layout->addWidget(panel.frame_rate, 2, 1, 1, 3);

  layout->addWidget(new QLabel("Speed"), 3, 0);
  panel.speed = new QDoubleSpinBox;
  panel.speed->setRange(0.001, 1000.0);
  panel.speed->setDecimals(3);
  panel.speed->setValue(1.0);
  panel.speed->setSuffix("×");
  panel.speed->setToolTip(
    "simulated time per second of video: 1 is real time, 0.1 slow motion");
  layout->addWidget(panel.speed, 3, 1, 1, 3);

  layout->addWidget(new QLabel("Ray Traced Samples"), 4, 0);
  panel.samples = new QSpinBox;
  panel.samples->setRange(1, 1024);
  panel.samples->setValue(16);
  panel.samples->setToolTip(
    "ray traced frames rendered and averaged for each video frame; the "
    "raster renderer takes one. With the Shutter motion blur they are "
    "spread through the exposure");
  layout->addWidget(panel.samples, 4, 1, 1, 3);

  panel.trimmer = new VideoTrimmer;
  panel.trimmer->setToolTip(
    "drag the handles to choose the part to export; the view shows the frame "
    "under a handle or on the strip as you drag");
  layout->addWidget(panel.trimmer, 5, 0, 1, 4);
  auto make_time = [](const char* tip) {
    auto* spin_box = new QDoubleSpinBox;
    spin_box->setDecimals(3);
    spin_box->setSuffix(" s");
    spin_box->setToolTip(tip);
    return spin_box;
  };
  layout->addWidget(new QLabel("Start"), 6, 0);
  panel.start = make_time("simulated time of the first frame");
  layout->addWidget(panel.start, 6, 1);
  layout->addWidget(new QLabel("End"), 6, 2);
  panel.end = make_time("simulated time of the last frame");
  layout->addWidget(panel.end, 6, 3);
  panel.range_info = new QLabel;
  layout->addWidget(panel.range_info, 7, 0, 1, 4);
  panel.refresh_button = new QPushButton("Refresh Preview");
  panel.refresh_button->setToolTip(
    "render the previews again from the current camera");
  layout->addWidget(panel.refresh_button, 8, 0, 1, 4);
  connect(panel.refresh_button, &QPushButton::clicked, this,
          &Workspace::RenderThumbnails);
  connect(panel.trimmer, &VideoTrimmer::range_changed, this,
          &Workspace::UpdateVideoRange);
  connect(panel.trimmer, &VideoTrimmer::scrubbed, this, [this](double t) {
    SetPlaybackTime(t);
    playback_panel_.slider->set_time(t);
  });
  connect(panel.start, &QDoubleSpinBox::valueChanged, this, [this](double t) {
    video_panel_.trimmer->set_range(t, video_panel_.trimmer->get_end());
  });
  connect(panel.end, &QDoubleSpinBox::valueChanged, this, [this](double t) {
    video_panel_.trimmer->set_range(video_panel_.trimmer->get_start(), t);
  });
  connect(panel.frame_rate, &QSpinBox::valueChanged, this,
          &Workspace::UpdateVideoRange);
  connect(panel.speed, &QDoubleSpinBox::valueChanged, this,
          &Workspace::UpdateVideoRange);
  // the motion blur's exposure is a share of the video's frames
  auto blur_frame = [this] {
    viewport_->set_motion_blur_frame(video_panel_.frame_rate->value(),
                                     video_panel_.speed->value());
  };
  connect(panel.frame_rate, &QSpinBox::valueChanged, this, blur_frame);
  connect(panel.speed, &QDoubleSpinBox::valueChanged, this, blur_frame);

  panel.export_button = new QPushButton("Export Video…");
  panel.export_button->setToolTip(
    "render the computed results to a video file (.mp4, .mkv, .mov, .webm)");
  layout->addWidget(panel.export_button, 9, 0, 1, 4);
  connect(panel.export_button, &QPushButton::clicked, this,
          &Workspace::ExportVideo);

  UpdateVideoSize();
  UpdateVideoRange();
  panel.group_box->setVisible(false);
  return panel.group_box;
}

void shift::gui::Workspace::UpdateVideoRange() {
  auto& panel = video_panel_;
  const double start = panel.trimmer->get_start();
  const double end = panel.trimmer->get_end();
  for(auto* spin_box : {panel.start, panel.end}) {
    spin_box->blockSignals(true);
    spin_box->setRange(0.0, panel.trimmer->get_span());
  }
  panel.start->setValue(start);
  panel.end->setValue(end);
  for(auto* spin_box : {panel.start, panel.end}) {
    spin_box->blockSignals(false);
  }
  const double speed = panel.speed->value();
  const int frame_rate = panel.frame_rate->value();
  const int frames = VideoTrimmer::FrameCount(start, end, speed, frame_rate);
  panel.range_info->setText(panel.trimmer->get_span() > 0.0
                              ? QString("%1 frames, %2 s of video")
                                  .arg(frames)
                                  .arg(double(frames) / frame_rate, 0, 'f', 2)
                              : QString("Run the model to choose a range"));
}

void shift::gui::Workspace::ClearVideoRange() {
  video_panel_.thumbnails_time = -1.0;
  video_panel_.trimmer->Clear();
  UpdateVideoRange();
}

void shift::gui::Workspace::RenderThumbnails() {
  auto& panel = video_panel_;
  if(!simulation_.has_results() || simulation_.is_computing() ||
     panel.exporting) {
    return;
  }
  // enough for a preview every few pixels of the strip; raster, because a
  // single ray traced frame is noisy
  constexpr int kThumbnails = 32;
  constexpr int kHeight = 108;
  const int width = std::max(
    16, (kHeight * panel.width->value() / std::max(panel.height->value(), 1)) &
          ~1);
  const QSize size(width, kHeight);
  QString error;
  const Viewport::RenderMode mode = viewport_->get_render_mode();
  if(!viewport_->BeginOffscreen(size, error)) {
    return; // the window is not exposed yet: the next tick tries again
  }
  if(mode != Viewport::RenderMode::kRaster) {
    viewport_->set_render_mode(Viewport::RenderMode::kRaster);
  }
  const double computed = simulation_.get_computed_time();
  // the previews are of other times than the playback's: the drone stays
  viewport_->set_drone_held(true);
  std::vector<QImage> thumbnails;
  std::vector<uint8_t> rgba;
  for(int i = 0; i < kThumbnails; i++) {
    simulation_.ShowTime(computed * i / (kThumbnails - 1));
    if(!viewport_->RenderOffscreen(1, rgba)) {
      break;
    }
    thumbnails.push_back(QImage(rgba.data(), size.width(), size.height(),
                                4 * size.width(), QImage::Format_RGBA8888)
                           .convertToFormat(QImage::Format_RGB888));
  }
  viewport_->EndOffscreen();
  if(mode != Viewport::RenderMode::kRaster) {
    viewport_->set_render_mode(mode);
  }
  simulation_.ShowTime(playback_time_);
  viewport_->set_drone_held(false);
  viewport_->update();
  panel.trimmer->set_thumbnails(std::move(thumbnails));
  panel.thumbnails_time = computed;
}

void shift::gui::Workspace::UpdateVideoSize() {
  auto& panel = video_panel_;
  QSize size = panel.resolution->currentData().toSize();
  const bool custom = size == QSize(-1, -1);
  if(size.isEmpty() && !custom) { // the viewport's pixels, rounded down to even
    const QSize pixels = viewport_ ? viewport_->size() * viewport_->devicePixelRatio()
                                   : QSize(1920, 1080);
    size = QSize(std::max(16, pixels.width() & ~1),
                 std::max(16, pixels.height() & ~1));
  }
  if(!custom) {
    panel.width->setValue(size.width());
    panel.height->setValue(size.height());
  }
  panel.width->setEnabled(custom);
  panel.height->setEnabled(custom);
}

void shift::gui::Workspace::ExportVideo() {
  auto& panel = video_panel_;
  if(!simulation_.has_results() || simulation_.is_computing() ||
     panel.exporting) {
    return;
  }
  UpdateVideoSize(); // the viewport may have been resized
  const QSize size(panel.width->value() & ~1, panel.height->value() & ~1);
  const int frame_rate = panel.frame_rate->value();
  const double speed = panel.speed->value();
  const double start = panel.trimmer->get_start();
  const double end = panel.trimmer->get_end();
  const int frames = VideoTrimmer::FrameCount(start, end, speed, frame_rate);

  const QString base = QFileInfo(QString::fromStdString(simulation_.get_filename()))
                         .completeBaseName();
  QString filename = QFileDialog::getSaveFileName(
    this, "Export Video", base + ".mp4",
    "Video (*.mp4 *.mkv *.mov *.webm *.avi);;All files (*)");
  if(filename.isEmpty()) {
    return;
  }
  if(QFileInfo(filename).suffix().isEmpty()) {
    filename += ".mp4";
  }

  playing_ = false;
  playback_panel_.play_pause_button->setIcon(playback_panel_.play_icon);
  viewport_->set_motion_blur_frame(frame_rate, speed);
  QString error;
  if(!viewport_->BeginOffscreen(size, error)) {
    QMessageBox::warning(this, "Export failed", "Could not render the video: " + error);
    return;
  }
  panel.exporting = true;
  panel.export_button->setEnabled(false);

  QProgressDialog progress(QString("Rendering %1 × %2 video…")
                             .arg(size.width())
                             .arg(size.height()),
                           "Cancel", 0, frames, this);
  progress.setWindowModality(Qt::WindowModal);
  progress.setMinimumDuration(0);
  bool cancelled = false;
  VideoEncoder encoder;
  std::vector<uint8_t> rgba;
  /* the sound of the sound sensors, as View > Sound has it */
  const bool sound = !simulation_.get_sound_tracks().empty() &&
                     (!sound_action_ || sound_action_->isChecked());
  try {
    encoder.Open(filename.toStdString(), size.width(), size.height(),
                 frame_rate, sound ? SoundTracks::kPlaybackRate : 0);
    SoundTracks::Listener last;
    double last_time = 0.0;
    for(int i = 0; i < frames; i++) {
      progress.setValue(i); // processes events, e.g. Cancel
      if(progress.wasCanceled()) {
        cancelled = true;
        break;
      }
      const double time =
        VideoTrimmer::FrameTime(i, start, end, speed, frame_rate);
      simulation_.ShowTime(time);
      // the shutter's sub-frames (Viewport::set_motion_blur)
      const auto show_offset = [this, time](double offset) {
        simulation_.ShowTime(time + offset);
      };
      if(!viewport_->RenderOffscreen(panel.samples->value(), rgba,
                                     show_offset)) {
        throw std::runtime_error("could not render frame " + std::to_string(i));
      }
      encoder.Write(rgba.data(), 4 * size.width());
      const SoundTracks::Listener listener = CameraListener();
      if(i > 0) {
        WriteVideoSound(encoder, i - 1, frame_rate, last_time, time, last,
                        listener);
      }
      last = listener;
      last_time = time;
    }
    if(!cancelled && frames > 0) {
      WriteVideoSound(encoder, frames - 1, frame_rate, last_time,
                      last_time + speed / frame_rate, last, last);
    }
    encoder.Close();
  } catch(const std::exception& e) {
    error = e.what();
  }
  progress.setValue(frames);
  viewport_->EndOffscreen();
  simulation_.ShowTime(playback_time_);
  viewport_->update();
  panel.exporting = false;
  UpdateStatus();

  if(!error.isEmpty()) {
    QMessageBox::warning(this, "Export failed",
                         QString("Could not write %1:\n%2").arg(filename, error));
  } else if(cancelled) {
    status_label_->setText("Video export cancelled; the frames rendered were saved");
  } else {
    status_label_->setText(QString("Saved %1 frames to %2 (%3)")
                             .arg(frames)
                             .arg(filename)
                             .arg(QString::fromStdString(encoder.get_encoder_name())));
  }
}

void shift::gui::Workspace::InitializeLayout() {
  InitializeLeftPanel();

  viewport_ = new Viewport;
  // the view is not drawn while its pipelines are made
  connect(viewport_, &Viewport::CompilingPipelines, this,
          [this](bool compiling) {
            compiling_pipelines_ = compiling;
            UpdateStatus();
          });
  auto* viewport_container = QWidget::createWindowContainer(viewport_);
  viewport_container->setMinimumSize(200, 200);
  viewport_container->setFocusPolicy(Qt::StrongFocus);
  QSizePolicy policy = viewport_container->sizePolicy();
  policy.setHorizontalStretch(3);
  viewport_container->setSizePolicy(policy);

  // playback panel below the tabs
  auto& playback = playback_panel_;
  playback.group_box = new QGroupBox;
  auto* playback_layout = new QGridLayout(playback.group_box);
  playback.play_icon = QIcon(":/icons/play_button.png");
  playback.pause_icon = QIcon(":/icons/pause_button.png");
  playback.play_pause_button = new QPushButton;
  playback.play_pause_button->setIcon(playback.play_icon);
  playback.play_pause_button->setToolTip("play / pause (space)");
  playback.play_pause_button->setShortcut(Qt::Key_Space);
  connect(playback.play_pause_button, &QPushButton::clicked, this,
          &Workspace::PlayPauseSimulation);
  playback_layout->addWidget(playback.play_pause_button, 0, 0);
  playback.slider = new PlaybackSlider;
  connect(playback.slider, &PlaybackSlider::time_changed, this,
          &Workspace::SetPlaybackTime);
  playback_layout->addWidget(playback.slider, 0, 1);
  playback_layout->setColumnStretch(1, 2);
  playback.speed = new QDoubleSpinBox;
  playback.speed->setRange(0.01, 1000.0);
  playback.speed->setValue(1.0);
  playback.speed->setDecimals(2);
  playback.speed->setSuffix("×");
  playback.speed->setToolTip("playback speed relative to real time");
  playback_layout->addWidget(playback.speed, 0, 2);

  auto* left_panel = new QWidget;
  auto* left_layout = new QVBoxLayout(left_panel);
  left_layout->setContentsMargins(0, 0, 0, 0);
  left_layout->setSpacing(0);
  left_layout->addWidget(tab_widget_);
  left_layout->addWidget(playback.group_box);
  // a minimum of its own, so that the splitter keeps the panel's width while
  // the text in it changes as a run is computed: otherwise the view is
  // resized by a few pixels at a time, and its images and pipelines are
  // made again each time, so that it flickers
  left_panel->setMinimumWidth(200);

  auto* main_splitter = new QSplitter;
  main_splitter->setHandleWidth(1);
  main_splitter->setOpaqueResize(true);
  main_splitter->addWidget(left_panel);
  main_splitter->addWidget(viewport_container);
  main_splitter->setStretchFactor(1, 3);
  main_splitter->setSizes({420, 980});
  setCentralWidget(main_splitter);

  status_label_ = new QLabel;
  time_label_ = new QLabel;
  rate_label_ = new QLabel;
  fps_label_ = new QLabel;
  stress_legend_ = new QLabel;
  stress_legend_->setTextFormat(Qt::RichText);
  stress_legend_->setToolTip(
    "the stress drawn on flexible bodies (in the model's units of stress: "
    "Pa in SI units); its quantity, color map and range are in Edit > "
    "Settings");
  stress_legend_->setVisible(false);
  // the largest stress is read back from the GPU as the bodies deform
  stress_legend_timer_ = new QTimer(this);
  stress_legend_timer_->setInterval(250);
  connect(stress_legend_timer_, &QTimer::timeout, this,
          &Workspace::UpdateStressLegend);
  statusBar()->addWidget(status_label_, 1);
  statusBar()->addPermanentWidget(stress_legend_);
  statusBar()->addPermanentWidget(time_label_);
  statusBar()->addPermanentWidget(rate_label_);
  statusBar()->addPermanentWidget(fps_label_);
}

// -------------------------------------------------------------- model file

/*! thrown by the load observer of Workspace::LoadInBackground to stop the
 * load when it is cancelled */
class LoadCancelled : public std::runtime_error {
public:
  LoadCancelled()
    : std::runtime_error("loading cancelled") {}
};

std::string shift::gui::Workspace::LoadInBackground(const QString& filename,
                                                   const Json::Value* model,
                                                   bool& cancelled) {
  // nothing may touch the simulation while it loads: the menus, their
  // shortcuts and the panels are disabled, and Tick waits
  loading_ = true;
  std::vector<QAction*> disabled;
  for(QAction* action : findChildren<QAction*>()) {
    if(action->isEnabled()) {
      action->setEnabled(false);
      disabled.push_back(action);
    }
  }
  menuBar()->setEnabled(false);
  centralWidget()->setEnabled(false);
  const QString name = QFileInfo(filename).fileName();
  status_label_->setText(QString("Loading %1…").arg(name));

  // what the loader is doing, set by the worker and shown by the dialog
  struct Progress {
    std::mutex mutex;
    std::string stage = "Reading the model";
    int done = 0;
    int total = 0;
    std::atomic<bool> cancel{false};
  } progress;
  simulation_.set_load_observer(
    [&progress](const std::string& stage, int done, int total) {
      if(progress.cancel) {
        throw LoadCancelled();
      }
      std::lock_guard<std::mutex> lock(progress.mutex);
      progress.stage = stage;
      progress.done = done;
      progress.total = total;
    });

  // shown if the load takes more than a moment
  QProgressDialog dialog(QString("Loading %1…").arg(name), "Cancel", 0, 0,
                         this);
  dialog.setWindowTitle("Loading");
  dialog.setWindowModality(Qt::WindowModal);
  dialog.setMinimumDuration(400);
  dialog.setAutoClose(false);
  dialog.setAutoReset(false);
  dialog.setMinimumWidth(420);
  connect(&dialog, &QProgressDialog::canceled, this, [&]() {
    // the worker stops at the next stage or item it reports
    progress.cancel = true;
    status_label_->setText(QString("Cancelling the loading of %1…").arg(name));
  });
  QTimer refresh;
  connect(&refresh, &QTimer::timeout, this, [&]() {
    if(progress.cancel) {
      return;
    }
    std::string stage;
    int done, total;
    {
      std::lock_guard<std::mutex> lock(progress.mutex);
      stage = progress.stage;
      done = progress.done;
      total = progress.total;
    }
    QString label = QString("Loading %1\n%2").arg(name,
                                                 QString::fromStdString(stage));
    if(total > 0) {
      label += QString(" (%1 of %2)").arg(done + 1).arg(total);
      dialog.setRange(0, total);
      dialog.setValue(done);
    } else {
      dialog.setRange(0, 0); // busy
    }
    dialog.setLabelText(label);
  });
  refresh.start(100);

  std::string error;
  QEventLoop loop;
  std::thread worker([&]() {
    try {
      if(model) {
        simulation_.Reload(*model);
      } else {
        simulation_.Load(filename.toStdString());
      }
    } catch(LoadCancelled&) {
      cancelled = true;
      error = "loading cancelled";
    } catch(std::exception& e) {
      error = e.what();
    }
    // queued: delivered once the loop runs, even if it has not yet started
    QMetaObject::invokeMethod(&loop, &QEventLoop::quit, Qt::QueuedConnection);
  });
  loop.exec();
  worker.join();
  refresh.stop();
  simulation_.set_load_observer(nullptr);
  // a cancel pressed just as the load finished stops nothing
  cancelled = cancelled && progress.cancel;

  centralWidget()->setEnabled(true);
  menuBar()->setEnabled(true);
  for(QAction* action : disabled) {
    action->setEnabled(true);
  }
  loading_ = false;
  return error;
}

void shift::gui::Workspace::closeEvent(QCloseEvent* event) {
  if(loading_) {
    event->ignore();
    return;
  }
  QMainWindow::closeEvent(event);
}

bool shift::gui::Workspace::Open(const QString& filename,
                                 QString* error_message) {
  return LoadModel(filename, nullptr, error_message, false);
}

static constexpr int kPathRole = Qt::UserRole + 3; /*!< QString, see PathKey */

bool shift::gui::Workspace::LoadModel(const QString& filename,
                                      const Json::Value* model,
                                      QString* error_message, bool keep_view) {
  // what to select again in the model loaded again; after a load that
  // failed (the tree is empty), what was selected before it
  auto& reselect = reselect_;
  if(!keep_view) {
    reselect = Reselect();
  } else if(tree_widget_->topLevelItemCount() > 0) {
    reselect = Reselect();
    const auto items = tree_widget_->selectedItems();
    if(!items.isEmpty()) {
      reselect.path = items.front()->data(0, kPathRole).toString();
    }
    auto& panel = parameter_panel_;
    if(panel.editing_row >= 0 &&
       panel.editing_row < static_cast<int>(panel.rows.size())) {
      reselect.parameter = panel.rows[panel.editing_row].keys.front();
    }
    if(camera_panel_.follow->isChecked()) {
      reselect.follow_body = camera_panel_.body->currentText();
    }
  }

  // the mode window shows the model loaded until now
  if(mode_window_) {
    mode_window_->close();
  }
  pending_modes_.clear();
  QApplication::setOverrideCursor(Qt::WaitCursor);
  viewport_->set_simulation(nullptr, !keep_view);
  playing_ = false;
  jogging_ = nullptr;
  target_move_ = TargetMove();
  ClearSliders();
  ShowParameters(nullptr, QString());
  tree_widget_->clear();
  joint_items_.clear();
  object_paths_.clear();
  eye_items_.clear();
  eye_folders_.clear();
  viewport_->set_frame_axes({});
  viewport_->set_joint_axes({});
  viewport_->set_hidden_bodies({});
  if(!keep_view) {
    // a model opens with its bodies shown, no frames and no joint axes
    shown_frames_.clear();
    shown_joints_.clear();
    hidden_bodies_.clear();
    hidden_terrains_.clear();
    flex_mesh_surface_bodies_.clear();
    flex_mesh_edge_bodies_.clear();
    flex_constrained_node_bodies_.clear();
    flex_stress_bodies_.clear();
    // every flexible body drawn as the settings say, once it is loaded
    const bool flex[] = {settings_.is_flex_mesh_surface(),
                         settings_.is_flex_element_edges(),
                         settings_.is_flex_constrained_nodes(),
                         settings_.is_flex_stresses()};
    QAction* actions[] = {flex_mesh_surface_action_, flex_mesh_edges_action_,
                          flex_constrained_nodes_action_,
                          flex_stresses_action_};
    for(int i = 0; i < 4; i++) {
      const QSignalBlocker block(actions[i]);
      actions[i]->setChecked(flex[i]);
    }
  }
  geometry_panel_.selected = nullptr;

  bool cancelled = false;
  const std::string error = LoadInBackground(filename, model, cancelled);
  QApplication::restoreOverrideCursor();
  if(!error.empty()) {
    const QString message = QString("Could not load %1:\n%2")
                              .arg(filename, QString::fromStdString(error));
    if(error_message) {
      *error_message = message;
    } else if(!cancelled) {
      QMessageBox::critical(this, "Open failed", message);
    }
    model_parameters_panel_.group_box->setVisible(false);
    camera_panel_.group_box->setVisible(false);
    video_panel_.group_box->setVisible(false);
    section_panel_.group_box->setVisible(false);
    particle_panel_.group_box->setVisible(false);
    UpdateStatus();
    return false;
  }
  if(!model) {
    model_json_ = simulation_.get_context()->get_model_json();
    saved_json_ = model_json_;
    model_edited_ = false;
    model_filename_ = filename;
  }

  PopulateTree();
  LoadModelParameters();
  ClearVideoRange();
  playback_time_ = 0.0;
  // an HDF5 log comes with its results, which may run past the time span
  playback_panel_.slider->set_time_span(
    0.0, std::max(simulation_.get_end_time(), simulation_.get_computed_time()));
  playback_panel_.slider->set_progress_time(simulation_.get_computed_time());
  playback_panel_.slider->set_time(0.0);
  playback_panel_.slider->Enable(simulation_.has_results());
  playback_panel_.play_pause_button->setIcon(playback_panel_.play_icon);
  viewport_->set_simulation(&simulation_, !keep_view);
  camera_panel_.follow->setChecked(false);
  camera_panel_.body->clear();
  for(const auto* body : simulation_.get_bodies()) {
    camera_panel_.body->addItem(QString::fromStdString(body->get_name()));
  }
  // the model's follow_camera: a model opened starts with it
  {
    QString follow_error;
    if(!ShowFollowCamera(!keep_view, &follow_error)) {
      SHIFT_WARNING(follow_error.toStdString());
      statusBar()->showMessage(follow_error, 10000);
    }
  }
  camera_panel_.group_box->setVisible(true);
  // the offset steps by a hundredth of the floor's grid, a power of ten
  // near a quarter of the size of the model
  {
    const double step = 0.01 * viewport_->get_grid_spacing();
    section_panel_.offset->setDecimals(
      std::max(section_panel_.offset->decimals(),
               std::clamp(int(std::ceil(-std::log10(step))) + 1, 2, 10)));
    section_panel_.offset->setSingleStep(step);
  }
  section_panel_.group_box->setVisible(true);
  UpdateSection();
  particle_panel_.group_box->setVisible(
    simulation_.get_scene().dem_particle_count > 0);
  UpdateParticleColors();
  if(!reselect.follow_body.isEmpty()) {
    const int index = camera_panel_.body->findText(reselect.follow_body);
    if(index >= 0) {
      camera_panel_.body->setCurrentIndex(index);
      camera_panel_.follow->setChecked(true);
    }
  }
  UpdateFloor();
  if(!keep_view) {
    // the floor plane would cut through a terrain
    floor_action_->setChecked(simulation_.get_scene().terrains.empty());
    simulation_.set_deformation_scale(settings_.get_deformation_scale());
    const std::pair<QAction*, std::set<QString>*> flex[] = {
      {flex_mesh_surface_action_, &flex_mesh_surface_bodies_},
      {flex_mesh_edges_action_, &flex_mesh_edge_bodies_},
      {flex_constrained_nodes_action_, &flex_constrained_node_bodies_},
      {flex_stresses_action_, &flex_stress_bodies_}};
    for(const auto& [action, bodies] : flex) {
      if(action->isChecked()) {
        SetAllFlexBodies(*bodies, true);
      }
    }
  }
  UpdateWindowTitle();

  if(!reselect.path.isEmpty()) {
    for(QTreeWidgetItemIterator it(tree_widget_); *it; ++it) {
      if((*it)->data(0, kPathRole).toString() == reselect.path) {
        tree_widget_->setCurrentItem(*it);
        tree_widget_->scrollToItem(*it);
        break;
      }
    }
    auto& panel = parameter_panel_;
    for(size_t i = 0; i < panel.rows.size(); i++) {
      if(panel.rows[i].keys.front() == reselect.parameter) {
        panel.tree->setCurrentItem(panel.rows[i].item);
        break;
      }
    }
  }
  UpdateStatus();
  return true;
}

void shift::gui::Workspace::OpenModeWindow() {
  const int body = body_panel_.selected_body;
  if(body < 0 || !simulation_.is_loaded()) {
    return;
  }
  if(mode_window_) {
    if(mode_window_->get_body() == body) {
      mode_window_->raise();
      mode_window_->activateWindow();
      return;
    }
    mode_window_->close();
  }
  auto* flex =
    dynamic_cast<shift::core::body::Flex*>(simulation_.get_bodies()[body]);
  if(!flex) {
    return;
  }
  const std::string name = flex->get_name();
  std::vector<int> checked(flex->get_modes_kept().begin(),
                           flex->get_modes_kept().end());
  auto pending = pending_modes_.find(name);
  if(pending != pending_modes_.end()) {
    checked = pending->second;
  }
  mode_window_ = new ModeWindow(
    simulation_, body, checked,
    [this, name](const std::vector<int>& modes) {
      pending_modes_[name] = modes;
      UpdateApplyButton();
    },
    [this]() { viewport_->update(); }, this);
  mode_window_->show();
}

Json::Value* shift::gui::Workspace::BodyJson(int body) {
  if(!simulation_.is_loaded() || body < 0 ||
     body >= static_cast<int>(simulation_.get_bodies().size())) {
    return nullptr;
  }
  const std::vector<JsonStep>* path =
    FindObjectPath(simulation_.get_bodies()[body]);
  if(!path) {
    return nullptr;
  }
  Json::Value* object = &model_json_;
  for(const JsonStep& step : *path) {
    object = step.index >= 0 ? &(*object)[step.index] : &(*object)[step.key];
  }
  return object;
}

void shift::gui::Workspace::UpdateMeshFields() {
  const int body = body_panel_.selected_body;
  auto* flex = body >= 0 && body < static_cast<int>(
                                     simulation_.get_bodies().size())
                 ? dynamic_cast<shift::core::body::Flex*>(
                     simulation_.get_bodies()[body])
                 : nullptr;
  const Json::Value* object =
    flex && flex->builds_model() ? BodyJson(body) : nullptr;
  body_panel_.mesh->setVisible(object != nullptr);
  body_panel_.apply->setVisible(object != nullptr);
  body_panel_.attachments->setVisible(object != nullptr);
  if(!object) {
    return;
  }
  /* the attachments, a sliding frame's stations on one line */
  QString legend = "<b>Attachments</b>";
  const auto& info = flex->get_attachment_info();
  const auto& nodes = flex->get_attachment_nodes();
  auto swatch = [](size_t k) {
    const float* c = kAttachmentColors[AttachmentColorIndex(k)];
    return QString("<span style=\"color:%1\">&#9632;</span>")
      .arg(QColor::fromRgbF(c[0], c[1], c[2]).name());
  };
  for(size_t k = 0; k < info.size() && k < nodes.size(); k++) {
    const shift::core::body::AttachmentInfo& a = info[k];
    QString line = "<br>" + swatch(k);
    size_t node_count = nodes[k].size();
    if(a.station >= 0) {
      // the rest of this frame's stations
      size_t last = k;
      while(last + 1 < info.size() && info[last + 1].frame == a.frame &&
            info[last + 1].station == info[last].station + 1) {
        last++;
        line += swatch(last);
        node_count += nodes[last].size();
      }
      line += QString(" <b>%1</b> (%2): sliding, %3 stations along the "
                      "bore, %4 nodes; 6 static modes each")
                .arg(QString::fromStdString(a.frame).toHtmlEscaped(),
                     QString::fromStdString(a.user).toHtmlEscaped())
                .arg(a.station_count)
                .arg(node_count);
      k = last;
    } else {
      line += QString(" <b>%1</b> (%2): %3 to %4 nodes; %5")
                .arg(QString::fromStdString(a.frame).toHtmlEscaped(),
                     QString::fromStdString(a.user).toHtmlEscaped(),
                     a.rbe2 ? "rigid (RBE2)" : "averaging (RBE3)")
                .arg(node_count)
                .arg(a.reference ? "the reference frame, held"
                                 : "6 static modes");
    }
    legend += line;
  }
  body_panel_.attachments->setText(legend);
  const QSignalBlocker block_size(body_panel_.element_size);
  const QSignalBlocker block_minimum(body_panel_.minimum_element_size);
  body_panel_.element_size->setText(
    object->isMember("element_size")
      ? QString::number((*object)["element_size"].asDouble(), 'g', 12)
      : QString());
  body_panel_.minimum_element_size->setText(
    object->isMember("minimum_element_size")
      ? QString::number((*object)["minimum_element_size"].asDouble(), 'g', 12)
      : QString());
  UpdateApplyButton();
}

shift::gui::Workspace::FlexChanges shift::gui::Workspace::ReadFlexChanges(
  const Json::Value& object, const shift::core::body::Flex& flex) const {
  const QString size_text = body_panel_.element_size->text();
  const QString minimum_text_in = body_panel_.minimum_element_size->text();
  const auto& pending = pending_modes_;
  FlexChanges changes;
  bool ok = false;
  changes.element_size = size_text.toDouble(&ok);
  if(!ok || !(changes.element_size > 0.0)) {
    return changes;
  }
  const QString minimum_text = minimum_text_in.trimmed();
  if(!minimum_text.isEmpty()) {
    changes.minimum_element_size = minimum_text.toDouble(&ok);
    if(!ok || !(changes.minimum_element_size > 0.0) ||
       changes.minimum_element_size > changes.element_size) {
      return changes;
    }
  }
  changes.size =
    !object.isMember("element_size") ||
    object["element_size"].asDouble() != changes.element_size ||
    (minimum_text.isEmpty()
       ? object.isMember("minimum_element_size")
       : !object.isMember("minimum_element_size") ||
           object["minimum_element_size"].asDouble() !=
             changes.minimum_element_size);
  auto entry = pending.find(flex.get_name());
  if(entry != pending.end()) {
    changes.modes_kept = entry->second;
    std::vector<int> kept(flex.get_modes_kept().begin(),
                          flex.get_modes_kept().end());
    changes.modes = changes.modes_kept != kept;
    if(changes.modes && changes.modes_kept.empty()) {
      return changes; // at least one mode
    }
  }
  changes.valid = true;
  return changes;
}

void shift::gui::Workspace::UpdateApplyButton() {
  const int body = body_panel_.selected_body;
  const Json::Value* object = BodyJson(body);
  auto* flex = object ? dynamic_cast<shift::core::body::Flex*>(
                          simulation_.get_bodies()[body])
                      : nullptr;
  if(!flex) {
    body_panel_.apply->setEnabled(false);
    return;
  }
  const FlexChanges changes = ReadFlexChanges(*object, *flex);
  body_panel_.apply->setEnabled(changes.valid &&
                                (changes.size || changes.modes));
}

void shift::gui::Workspace::ApplyFlexChanges() {
  const int body = body_panel_.selected_body;
  Json::Value* object = BodyJson(body);
  auto* flex = object ? dynamic_cast<shift::core::body::Flex*>(
                          simulation_.get_bodies()[body])
                      : nullptr;
  if(!flex) {
    return;
  }
  const FlexChanges changes = ReadFlexChanges(*object, *flex);
  if(!changes.valid || !(changes.size || changes.modes)) {
    return;
  }
  if((simulation_.has_results() || simulation_.is_computing()) &&
     QMessageBox::question(this, "Apply",
                           "Applying the changes loads the model again "
                           "and drops the computed results. Apply?") !=
       QMessageBox::Yes) {
    return;
  }
  const double end_time = simulation_.get_end_time();
  const double time_step = simulation_.get_time_step();
  const Json::Value previous = model_json_;
  if(changes.size) {
    (*object)["element_size"] = changes.element_size;
    if(changes.minimum_element_size > 0.0) {
      (*object)["minimum_element_size"] = changes.minimum_element_size;
    } else {
      object->removeMember("minimum_element_size");
    }
  }
  if(changes.modes) {
    // modes_kept replaces the other ways of choosing the modes
    object->removeMember("mode_count");
    object->removeMember("maximum_frequency");
    Json::Value kept(Json::arrayValue);
    for(int k : changes.modes_kept) {
      kept.append(k);
    }
    (*object)["modes_kept"] = kept;
  }
  QString error;
  if(!ReloadModel(previous, error)) {
    QMessageBox::critical(this, "Apply", error);
    return;
  }
  simulation_.set_end_time(end_time);
  simulation_.set_time_step(time_step);
  LoadModelParameters();
}

bool shift::gui::Workspace::ReloadModel(const Json::Value& previous,
                                        QString& error) {
  if(LoadModel(model_filename_, &model_json_, &error, true)) {
    model_edited_ = true;
    UpdateWindowTitle();
    return true;
  }
  // back to the model before the edit, which loaded
  model_json_ = previous;
  QString again;
  LoadModel(model_filename_, &model_json_, &again, true);
  return false;
}

void shift::gui::Workspace::UpdateWindowTitle() {
  if(!simulation_.is_loaded()) {
    setWindowTitle("Shift");
    return;
  }
  setWindowTitle(QString("Shift — %1%2")
                   .arg(QFileInfo(model_filename_).fileName(),
                        model_edited_ ? " (edited)" : ""));
}

void shift::gui::Workspace::SaveModelInPlace() {
  QString error;
  if(simulation_.is_loaded() && !SaveModel(&error)) {
    QMessageBox::critical(this, "Save failed", error);
  }
}

void shift::gui::Workspace::SaveFlattenedAs() {
  if(!simulation_.is_loaded()) {
    return;
  }
  const QFileInfo info(model_filename_);
  /* in the language of the model file */
  const QString suffix = info.suffix().toLower();
  const QString suggestion = info.dir().filePath(
    info.completeBaseName() + "_flat." +
    (suffix == "yaml" || suffix == "yml" ? info.suffix() : QString("json")));
  const QString filename =
    QFileDialog::getSaveFileName(this, "Save and flatten", suggestion,
                                 "Shift models (*.json *.yaml *.yml)");
  QString error;
  if(!filename.isEmpty() && !SaveFlattenedModel(filename, &error)) {
    QMessageBox::critical(this, "Save failed", error);
  }
}

bool shift::gui::Workspace::SaveModel(QString* error) {
  if(!simulation_.is_loaded()) {
    if(error) {
      *error = "no model is loaded";
    }
    return false;
  }
  // a log is not written: the edits to its model go to the model file it
  // was written from, if that is still there and can be written
  std::string target = model_filename_.toStdString();
  if(simulation_.is_log()) {
    target = simulation_.get_log_model_file();
    if(target.empty()) {
      if(error) {
        *error = "The log does not say which model file it was written "
                 "from, and none of its name lies beside it, so the edits "
                 "have nowhere to go. Use File > Save and flatten to write "
                 "the model, edits and all, to a new file.";
      }
      return false;
    }
    if(::access(target.c_str(), W_OK) != 0) {
      if(error) {
        *error = QString("The log's model file %1 cannot be written.")
                   .arg(QString::fromStdString(target));
      }
      return false;
    }
  }
  try {
    shift::core::parameter::ModelWriter::SaveInPlace(
      saved_json_, model_json_, target,
      simulation_.get_context()->get_origins());
  } catch(const std::exception& e) {
    if(error) {
      *error = QString::fromStdString(e.what());
    }
    return false;
  }
  saved_json_ = model_json_;
  model_edited_ = false;
  UpdateWindowTitle();
  return true;
}

bool shift::gui::Workspace::SaveFlattenedModel(const QString& filename,
                                               QString* error) {
  if(!simulation_.is_loaded()) {
    if(error) {
      *error = "no model is loaded";
    }
    return false;
  }
  const shift::core::Context* context = simulation_.get_context();
  try {
    shift::core::parameter::ModelWriter::SaveFlattened(
      model_json_, model_filename_.toStdString(), context->get_origins(),
      context->get_files_found(), context->get_files_read(),
      filename.toStdString());
  } catch(const std::exception& e) {
    if(error) {
      *error = QString::fromStdString(e.what());
    }
    return false;
  }
  return true;
}

void shift::gui::Workspace::RevertModel() {
  if(!simulation_.is_loaded()) {
    return;
  }
  if(model_edited_ &&
     QMessageBox::question(this, "Revert model",
                           "Drop the edits and load " +
                             QFileInfo(model_filename_).fileName() +
                             " again?") != QMessageBox::Yes) {
    return;
  }
  Open(model_filename_);
}

void shift::gui::Workspace::set_tone_curve(Viewport::ToneCurve curve) {
  viewport_->set_tone_curve(curve);
}

void shift::gui::Workspace::set_gpu_profile(bool profile) {
  viewport_->set_gpu_profile(profile);
}

void shift::gui::Workspace::set_exposure(float stops) {
  viewport_->set_exposure(stops);
}

void shift::gui::Workspace::set_dlss(bool enabled, Dlss::Quality quality) {
  settings_.set_dlss_enabled(enabled);
  settings_.set_dlss_quality(quality);
  viewport_->set_dlss_enabled(enabled);
  viewport_->set_dlss_quality(quality);
  viewport_->set_dlss_offscreen(true);
}

void shift::gui::Workspace::set_output_scale(float scale) {
  settings_.set_output_scale(scale);
  viewport_->set_output_scale(scale);
}

void shift::gui::Workspace::set_ray_reconstruction(bool enabled) {
  settings_.set_ray_reconstruction_enabled(enabled);
  viewport_->set_ray_reconstruction_enabled(enabled);
  viewport_->set_dlss_offscreen(true);
}

void shift::gui::Workspace::set_dust_shown(bool shown) {
  dust_action_->setChecked(shown);
}

void shift::gui::Workspace::set_flames_shown(bool shown) {
  flames_action_->setChecked(shown);
}

void shift::gui::Workspace::set_motion_blur(Viewport::MotionBlur blur) {
  settings_.set_motion_blur(int(blur));
  viewport_->set_motion_blur(blur);
}

void shift::gui::Workspace::set_shutter_angle(float degrees) {
  settings_.set_shutter_angle(degrees);
  shutter_angle_given_ = degrees;
  viewport_->set_shutter_angle(degrees);
  if(camera_panel_.shutter_angle) {
    const QSignalBlocker blocker(camera_panel_.shutter_angle);
    camera_panel_.shutter_angle->setValue(double(degrees));
  }
}

double shift::gui::Workspace::ShutterAngle(
  const shift::core::FollowCamera* follow, double setting, double given) {
  if(given > 0.0) {
    return given;
  }
  if(follow && follow->is_given("shutter_angle")) {
    return follow->get_shutter_angle();
  }
  return setting;
}

void shift::gui::Workspace::set_section(int plane, int side, double offset,
                                        int axis, double angle) {
  auto& panel = section_panel_;
  panel.plane->setCurrentIndex(plane);
  panel.side->setCurrentIndex(side);
  // the decimals the offset is shown with change with the model: as many
  // as the offset typed needs
  panel.offset->setDecimals(10);
  panel.offset->setValue(offset);
  panel.axis->setCurrentIndex(axis);
  panel.angle->setValue(angle);
  panel.group_box->setChecked(true);
  UpdateSection();
}

void shift::gui::Workspace::SaveImage(const ImageRequest& request) {
  image_request_ = request;
  if(request.bilinear_terrain) {
    smooth_terrain_action_->setChecked(false);
  }
  if(request.particle_spheres) {
    particle_surface_action_->setChecked(false);
  }
  if(request.hide_floor) {
    floor_action_->setChecked(false);
  }
  if(request.hide_overlay) {
    overlay_action_->setChecked(false);
  }
  if(request.lod_tolerance >= 0.0 || request.draw_distance_scale >= 0.0) {
    viewport_->set_export_quality(
      request.lod_tolerance >= 0.0 ? float(request.lod_tolerance)
                                   : viewport_->get_export_lod_tolerance(),
      request.draw_distance_scale >= 0.0
        ? float(request.draw_distance_scale)
        : viewport_->get_export_draw_distance_scale());
  }
  if(request.deformation_scale >= 0.0) {
    simulation_.set_deformation_scale(request.deformation_scale);
  }
  if(request.flex_mesh_surface) {
    flex_mesh_surface_action_->setChecked(true);
  }
  if(request.flex_mesh_edges) {
    flex_mesh_edges_action_->setChecked(true);
  }
  if(request.shell_facets) {
    shell_facets_action_->setChecked(true);
  }
  if(request.flex_constrained_nodes) {
    flex_constrained_nodes_action_->setChecked(true);
  }
  if(request.flex_stresses) {
    flex_stresses_action_->setChecked(true);
  }
  if(request.samples > 0) {
    viewport_->set_render_mode(Viewport::RenderMode::kRayTraced);
  }
  // an HDF5 log that reaches the time is shown as it is; an unfinished one
  // that does not is continued from its last checkpoint
  if(request.time > 0.0 && simulation_.is_loaded() &&
     simulation_.get_computed_time() < request.time - 1e-9) {
    std::string error;
    if(simulation_.is_resumable() &&
       request.time <= simulation_.get_end_time() + 1e-9) {
      if(!simulation_.Resume(error)) {
        std::fprintf(stderr, "shift: cannot continue the run of the log: %s\n",
                     error.c_str());
        QCoreApplication::exit(1);
        return;
      }
    } else {
      simulation_.set_end_time(request.time);
      simulation_.Run();
    }
  }
  image_timer_ = new QTimer(this);
  connect(image_timer_, &QTimer::timeout, this, [this]() {
    if(AdvanceImage()) {
      image_timer_->stop();
    }
  });
  image_timer_->start(50);
}

bool shift::gui::Workspace::AdvanceImage() {
  const ImageRequest& request = image_request_;
  auto fail = [](const QString& message) {
    std::fprintf(stderr, "shift: %s\n", message.toLocal8Bit().constData());
    QCoreApplication::exit(1);
    return true;
  };
  if(!simulation_.is_loaded()) {
    return fail("no model loaded");
  }
  if(request.time > 0.0) {
    if(simulation_.is_computing() &&
       simulation_.get_computed_time() < request.time) {
      return false;
    }
    simulation_.Stop();
    if(!simulation_.get_error().empty()) {
      return fail(QString::fromStdString(simulation_.get_error()));
    }
    if(simulation_.get_computed_time() < request.time - 1e-9) {
      return fail(QString("the simulation stopped at t = %1 s")
                    .arg(simulation_.get_computed_time()));
    }
  }
  QString error;
  if(!viewport_->BeginOffscreen(request.size, error)) {
    return false; // the window is not exposed yet
  }
  // the body followed and how: --follow, else the model's follow_camera;
  // the camera starts at the model's start unless --view or --frame place
  // it
  const shift::core::FollowCamera* model_follow =
    simulation_.get_context()->get_model_parameters().get_follow_camera();
  QString follow_name = request.follow_body;
  Viewport::FollowMode follow_mode =
    request.follow_drone    ? Viewport::FollowMode::kDrone
    : request.follow_ground ? Viewport::FollowMode::kGround
                            : Viewport::FollowMode::kBody;
  if(follow_name.isEmpty() && model_follow) {
    follow_name = QString::fromStdString(model_follow->get_body());
    follow_mode = model_follow->get_mode() == "drone"
                    ? Viewport::FollowMode::kDrone
                  : model_follow->get_mode() == "ground"
                    ? Viewport::FollowMode::kGround
                    : Viewport::FollowMode::kBody;
  }
  const int follow = camera_panel_.body->findText(follow_name);
  if(!follow_name.isEmpty() && follow < 0) {
    viewport_->EndOffscreen();
    return fail(request.follow_body.isEmpty()
                  ? "model_parameters: follow_camera: no body named " +
                      follow_name
                  : "no body named " + follow_name);
  }
  const int start_body =
    model_follow && model_follow->get_start()
      ? camera_panel_.body->findText(
          QString::fromStdString(model_follow->get_body()))
      : -1;
  // the camera the model opened with (follow_camera) set again from the
  // start of the image or video
  if(viewport_->get_follow_body() >= 0) {
    viewport_->set_follow_body(-1);
  }
  // with a body to follow, the view is set at the start and carried along;
  // a video's view is set at its first frame
  const double first = request.video ? request.start : 0.0;
  simulation_.ShowTime(follow_name.isEmpty() && !request.video
                         ? request.time
                         : first);
  viewport_->UpdatePoses();
  if(request.set_view) {
    viewport_->set_view(request.azimuth, request.elevation);
  } else {
    viewport_->FrameScene();
  }
  if(request.set_frame) {
    viewport_->FrameSphere(request.frame_center, request.frame_radius);
  }
  if(!request.set_view && !request.set_frame && start_body >= 0) {
    const shift::core::FollowCameraStart& start = *model_follow->get_start();
    viewport_->PlaceCamera(start_body, StartPose(start),
                           !start.has_orientation(),
                           model_follow->get_mode() == "ground");
  }
  if(!follow_name.isEmpty()) {
    viewport_->set_follow_body(follow, follow_mode);
    if(!request.video) {
      simulation_.ShowTime(request.time);
      viewport_->UpdatePoses();
    }
  }
  if(request.video) {
    const bool rendered = RenderRequestedVideo(error);
    viewport_->EndOffscreen();
    if(!rendered) {
      return fail(error);
    }
    QCoreApplication::exit(0);
    return true;
  }
  std::vector<uint8_t> rgba;
  if(request.frame_times > 0) {
    // each frame waits for the GPU to finish it: its time is that of the
    // CPU and the GPU together
    std::vector<double> times;
    for(int i = 0; i < request.frame_times; i++) {
      QElapsedTimer timer;
      timer.start();
      if(!viewport_->RenderOffscreen(request.samples, rgba)) {
        viewport_->EndOffscreen();
        return fail("could not render the image");
      }
      times.push_back(double(timer.nsecsElapsed()) * 1e-6);
    }
    std::sort(times.begin(), times.end());
    std::printf("shift: %d frames of %dx%d: median %.2f ms, least %.2f ms, "
                "greatest %.2f ms\n",
                request.frame_times, request.size.width(),
                request.size.height(), times[times.size() / 2], times.front(),
                times.back());
  }
  // the shutter's sub-frames about the time shown (Viewport::set_motion_blur)
  viewport_->set_motion_blur_frame(request.frame_rate, 1.0);
  const double shown = simulation_.get_shown_time();
  const auto show_offset = [this, shown](double offset) {
    simulation_.ShowTime(shown + offset);
  };
  const bool rendered =
    viewport_->RenderOffscreen(request.samples, rgba, show_offset);
  viewport_->EndOffscreen();
  if(!rendered) {
    return fail("could not render the image");
  }
  QImage image(rgba.data(), request.size.width(), request.size.height(),
               4 * request.size.width(), QImage::Format_RGBA8888);
  if(!image.convertToFormat(QImage::Format_RGB888).save(request.filename)) {
    return fail("could not write " + request.filename);
  }
  std::printf("shift: saved %s at t = %g s\n",
              request.filename.toLocal8Bit().constData(), request.time);
  QCoreApplication::exit(0);
  return true;
}

bool shift::gui::Workspace::RenderRequestedVideo(QString& error) {
  const ImageRequest& request = image_request_;
  const QSize size = request.size;
  viewport_->set_motion_blur_frame(request.frame_rate, request.speed);
  std::vector<uint8_t> rgba;
  // the view as it would be had it been still this long before playing
  if(request.settle > 0 && !viewport_->RenderOffscreen(request.settle, rgba)) {
    error = "could not render the first frame";
    return false;
  }
  const QFileInfo file(request.filename);
  const bool images = file.suffix().compare("png", Qt::CaseInsensitive) == 0;
  const QString stem = file.path() + "/" + file.completeBaseName();
  const int frames = VideoTrimmer::FrameCount(
    request.start, request.time, request.speed, request.frame_rate);
  VideoEncoder encoder;
  const bool sound = !images && !request.no_audio &&
                     !simulation_.get_sound_tracks().empty();
  try {
    if(!images) {
      encoder.Open(request.filename.toStdString(), size.width(), size.height(),
                   request.frame_rate,
                   sound ? SoundTracks::kPlaybackRate : 0);
    }
    SoundTracks::Listener last;
    double last_time = 0.0;
    /* the wall-clock time of the frames, and of their rendering */
    QElapsedTimer clock;
    clock.start();
    qint64 rendering = 0;
    for(int i = 0; i < frames; i++) {
      const double time = VideoTrimmer::FrameTime(
        i, request.start, request.time, request.speed, request.frame_rate);
      simulation_.ShowTime(time);
      viewport_->UpdatePoses();
      const qint64 before = clock.nsecsElapsed();
      const auto show_offset = [this, time](double offset) {
        simulation_.ShowTime(time + offset);
      };
      if(!viewport_->RenderOffscreen(std::max(request.samples, 1), rgba,
                                     show_offset)) {
        error = QString("could not render frame %1").arg(i);
        return false;
      }
      rendering += clock.nsecsElapsed() - before;
      if(sound) {
        const SoundTracks::Listener listener = CameraListener();
        if(i > 0) {
          WriteVideoSound(encoder, i - 1, request.frame_rate, last_time, time,
                          last, listener);
        }
        last = listener;
        last_time = time;
      }
      if(images) {
        const QString name =
          QString("%1_%2.png").arg(stem).arg(i, 4, 10, QChar('0'));
        QImage image(rgba.data(), size.width(), size.height(),
                     4 * size.width(), QImage::Format_RGBA8888);
        if(!image.convertToFormat(QImage::Format_RGB888).save(name)) {
          error = "could not write " + name;
          return false;
        }
      } else {
        encoder.Write(rgba.data(), 4 * size.width());
      }
    }
    if(sound && frames > 0) {
      WriteVideoSound(encoder, frames - 1, request.frame_rate, last_time,
                      last_time + request.speed / request.frame_rate, last,
                      last);
    }
    if(!images) {
      encoder.Close();
    }
    if(frames > 0) {
      std::printf("shift: %.1f ms a frame, %.1f ms of it rendering (%d "
                  "samples)\n",
                  1e-6 * double(clock.nsecsElapsed()) / frames,
                  1e-6 * double(rendering) / frames,
                  std::max(request.samples, 1));
    }
  } catch(const std::exception& e) {
    error = QString("could not write %1: %2").arg(request.filename, e.what());
    return false;
  }
  std::printf("shift: saved %d frames from t = %g s to %g s to %s\n", frames,
              request.start, request.time,
              request.filename.toLocal8Bit().constData());
  return true;
}

void shift::gui::Workspace::OpenDialog() {
  const QString filename = QFileDialog::getOpenFileName(
    this, "Open model", QString(), "Shift models and logs (*.json *.yaml *.yml *.h5 *.hdf5);;All files (*)");
  if(!filename.isEmpty()) {
    Open(filename);
  }
}

void shift::gui::Workspace::About() {
  QMessageBox::about(
    this, "About Shift",
    "<b>Shift</b> multibody dynamics<br>"
    "Kristopher Wehage<br>"
    "<a href=\"https://shift-dynamics.github.io/shift/\">shift-dynamics.github.io/shift</a>");
}

void shift::gui::Workspace::LoadModelParameters() {
  auto& panel = model_parameters_panel_;
  panel.group_box->setVisible(true);
  video_panel_.group_box->setVisible(true);
  panel.integrator_type->setText(
    QString::fromStdString(simulation_.get_integrator_type()));
  panel.time_span->blockSignals(true);
  panel.time_span->setValue(simulation_.get_end_time());
  panel.time_span->blockSignals(false);
  panel.time_step->blockSignals(true);
  panel.time_step->setValue(simulation_.get_time_step());
  panel.time_step->blockSignals(false);
}

// -------------------------------------------------------------- model tree

/* the keys of the arrays and objects in the order the tree shows them, as a
model file usually has them; other keys follow in alphabetical order */
static int KeyRank(const std::string& key) {
  static const char* const kOrder[] = {
    "model_parameters", "units", "solvers", "integrators", "loggers",
    "frames", "lights", "geometry", "collision_geometry", "terrain",
    "bodies", "joints", "constraints", "force_modules", "sensors",
    "controllers", "assemblies"};
  const int count = static_cast<int>(std::size(kOrder));
  for(int i = 0; i < count; i++) {
    if(key == kOrder[i]) {
      return i;
    }
  }
  return count;
}

/* the keys of the parameters of an object, in the order of KeyRank */
static std::vector<std::string> SortedKeys(
  const shift::core::parameter::List* object) {
  std::vector<std::string> keys;
  for(const auto& parameter : object->get_parameters()) {
    keys.push_back(parameter.first);
  }
  std::stable_sort(keys.begin(), keys.end(),
                   [](const std::string& a, const std::string& b) {
                     return KeyRank(a) < KeyRank(b);
                   });
  return keys;
}

/* the value of a string parameter of an object, empty if it has none */
static std::string StringParameter(shift::core::parameter::List* object,
                                   const std::string& key) {
  shift::core::parameter::Value* value = object->Find(key);
  if(value && value->has_data() &&
     value->get_value_type() == shift::core::parameter::Value::STRING) {
    return value->get<std::string>();
  }
  return std::string();
}

/* whether an object has an array with elements, itself or in an object
parameter; such an object is shown in the model tree */
static bool HasObjects(shift::core::parameter::List* object, int depth) {
  if(!object || depth > 32) {
    return false;
  }
  for(const auto& parameter : object->get_parameters()) {
    const shift::core::parameter::Value& value = parameter.second;
    if(!value.has_data()) {
      continue;
    }
    if(value.is_array()) {
      auto* array = value.get_data<shift::core::parameter::ArrayBase>();
      if(array && array->get_size() > 0) {
        return true;
      }
    } else if(value.is_list() &&
              HasObjects(value.get_data<shift::core::parameter::List>(),
                         depth + 1)) {
      return true;
    }
  }
  return false;
}

static constexpr int kObjectRole = Qt::UserRole + 1;   /*!< parameter::List* */
static constexpr int kInactiveRole = Qt::UserRole + 2; /*!< bool */

static shift::core::parameter::List* ItemObject(const QTreeWidgetItem* item) {
  return reinterpret_cast<shift::core::parameter::List*>(
    item->data(0, kObjectRole).value<quintptr>());
}

/* the value at path in a model's JSON, nullptr if there is none */
static const Json::Value* JsonAt(
  const Json::Value& root,
  const std::vector<shift::gui::Workspace::JsonStep>& path) {
  const Json::Value* json = &root;
  for(const auto& step : path) {
    if(step.index >= 0) {
      if(!json->isArray() ||
         step.index >= static_cast<int>(json->size())) {
        return nullptr;
      }
      json = &(*json)[step.index];
    } else {
      if(!json->isObject() || !json->isMember(step.key)) {
        return nullptr;
      }
      json = &(*json)[step.key];
    }
  }
  return json;
}

/* the element of the JSON array that object, element index of the array
of objects read from it, was read from: the one of its name, as names are
unique in an array, else the element at index if the array has as many
elements as objects were read; -1 if none (as the default floor) */
static int JsonElementIndex(const Json::Value& array,
                            shift::core::parameter::List* object, int index) {
  if(!array.isArray()) {
    return -1;
  }
  const std::string name = StringParameter(object, "name");
  if(!name.empty()) {
    for(Json::ArrayIndex i = 0; i < array.size(); i++) {
      if(array[i].isObject() && array[i].isMember("name") &&
         array[i]["name"].isString() &&
         array[i]["name"].asString() == name) {
        return static_cast<int>(i);
      }
    }
    return -1;
  }
  return index < static_cast<int>(array.size()) ? index : -1;
}

/* what identifies a tree item when the model is loaded again: its path in
the model's JSON, or else the names of the items to it */
static QString PathKey(
  const std::vector<shift::gui::Workspace::JsonStep>* path,
  const QTreeWidgetItem* item) {
  QStringList parts;
  if(path) {
    for(const auto& step : *path) {
      parts << (step.index >= 0 ? QString("#%1").arg(step.index)
                                : QString::fromStdString(step.key));
    }
    return "/" + parts.join("/");
  }
  for(; item; item = item->parent()) {
    parts.prepend(item->text(0));
  }
  return "~" + parts.join("/");
}

static QTreeWidgetItem* NewItem(QTreeWidgetItem* parent, QTreeWidget* tree,
                                const std::string& text, const char* icon,
                                int type = QTreeWidgetItem::Type) {
  QTreeWidgetItem* item =
    parent ? new QTreeWidgetItem(parent, {QString::fromStdString(text)}, type)
           : new QTreeWidgetItem(tree, {QString::fromStdString(text)}, type);
  if(icon) {
    item->setIcon(0, QIcon(icon));
  }
  return item;
}

static const char* GeometryIcon(const std::string& type) {
  if(type == "plane") {
    return ":/icons/floor.png";
  }
  if(type == "sphere" || type == "ellipsoid") {
    return ":/icons/sphere.png";
  }
  return ":/icons/convexhull.png";
}

/* the icon of the folder of an array */
static const char* FolderIcon(const std::string& key) {
  static const std::pair<const char*, const char*> kIcons[] = {
    {"assemblies", ":/icons/assembly_folder.png"},
    {"bodies", ":/icons/body_folder.png"},
    {"joints", ":/icons/joint_folder.png"},
    {"constraints", ":/icons/io_folder.png"},
    {"force_modules", ":/icons/restraint_folder.png"},
    {"sensors", ":/icons/sensor_folder.png"},
    {"controllers", ":/icons/controller_folder.png"},
    {"frames", ":/icons/frame_folder.png"},
    {"lights", ":/icons/light_folder.png"},
    {"terrain", ":/icons/terrain_folder.png"},
    {"regions", ":/icons/terrain_folder.png"},
    {"solvers", ":/icons/clipboard_folder.png"},
    {"integrators", ":/icons/clipboard_folder.png"},
    {"loggers", ":/icons/clipboard_folder.png"},
  };
  for(const auto& icon : kIcons) {
    if(key == icon.first) {
      return icon.second;
    }
  }
  return ":/icons/blank_folder.png";
}

/* the icon of a terrain, or of a region of one, by its class (an SPH or
 * SCM soil is also a heightmap); nullptr if object is not a terrain */
static const char* TerrainIcon(shift::core::parameter::List* object) {
  if(dynamic_cast<shift::core::terrain::Sph*>(object)) {
    return ":/icons/sph.png";
  }
  if(dynamic_cast<shift::core::terrain::Scm*>(object)) {
    return ":/icons/scm.png";
  }
  if(dynamic_cast<shift::core::terrain::Basic*>(object)) {
    return ":/icons/heightmap.png";
  }
  if(dynamic_cast<shift::core::terrain::Base*>(object)) {
    return ":/icons/terrain.png";
  }
  return nullptr;
}

/* whether terrain, or a region inside it, is region */
static bool HasRegion(const shift::core::terrain::Base& terrain,
                      const shift::core::terrain::Base* region) {
  for(const auto* inner : terrain.get_regions()) {
    if(inner == region || HasRegion(*inner, region)) {
      return true;
    }
  }
  return false;
}

/* whether the x and y of object do nothing: object is a heightmap (not a
 * soil), not a region of another terrain, with no regions of its own, and no
 * scenery strewn over it. A heightmap is sized by its map, scaled by x_scale
 * and y_scale; x and y bound only its regions and its scenery. */
static bool ExtentHasNoEffect(shift::core::parameter::List* object,
                              shift::core::Context* context) {
  auto* terrain = dynamic_cast<shift::core::terrain::Basic*>(object);
  if(!terrain || !context || dynamic_cast<shift::core::terrain::Scm*>(object) ||
     dynamic_cast<shift::core::terrain::Sph*>(object) ||
     !terrain->get_regions().empty()) {
    return false;
  }
  for(const auto* other : context->get_active_terrain()) {
    if(HasRegion(*other, terrain)) {
      return false;
    }
  }
  for(const auto& scenery : context->get_scenery()) {
    if(scenery->get_terrain_name() == terrain->get_name()) {
      return false;
    }
  }
  return true;
}

/* the icon of an element of the array key, or of the object parameter key */
static const char* ObjectIcon(const std::string& key, const std::string& type) {
  if(key == "collision_geometry") {
    return GeometryIcon(type);
  }
  if(key == "regions") {
    return ":/icons/terrain.png";
  }
  static const std::pair<const char*, const char*> kIcons[] = {
    {"assemblies", ":/icons/assembly.png"},
    {"bodies", ":/icons/body.png"},
    {"joints", ":/icons/joint.png"},
    {"constraints", ":/icons/io.png"},
    {"force_modules", ":/icons/restraint.png"},
    {"sensors", ":/icons/sensor.png"},
    {"controllers", ":/icons/controller.png"},
    {"frames", ":/icons/frame.png"},
    {"lights", ":/icons/light.png"},
    {"terrain", ":/icons/terrain.png"},
    {"geometry", ":/icons/cube.png"},
    {"model_parameters", ":/icons/clipboard.png"},
    {"solvers", ":/icons/clipboard.png"},
    {"integrators", ":/icons/clipboard.png"},
    {"loggers", ":/icons/clipboard.png"},
  };
  for(const auto& icon : kIcons) {
    if(key == icon.first) {
      return icon.second;
    }
  }
  return nullptr;
}

/* the tree follows the layout of the model file: its top level, which is
the fixed body, with a folder for each array of objects (assemblies, bodies,
joints, force modules, sensors, controllers, frames, ...) holding an item for
each object, and so on down the nested assemblies */
void shift::gui::Workspace::PopulateTree() {
  tree_widget_->clear();
  object_paths_.clear();
  eye_items_.clear();
  eye_folders_.clear();
  shift::core::Context* context = simulation_.get_context();
  joint_items_.assign(context->get_active_joints().size(), nullptr);

  // the fixed body is the first body of the simulation
  std::string name = QFileInfo(model_filename_).fileName().toStdString();
  if(name.empty()) {
    name = context->get_name();
  }
  QTreeWidgetItem* root =
    NewItem(nullptr, tree_widget_, name, ":/icons/anchor.png", kBodyItem);
  root->setToolTip(0, "the model file; its top level is the fixed body, "
                      "named \"" +
                        QString::fromStdString(context->get_name()) + "\"");
  root->setData(0, Qt::UserRole, 0);
  root->setData(0, kObjectRole,
                QVariant::fromValue(reinterpret_cast<quintptr>(
                  static_cast<shift::core::parameter::List*>(context))));
  const std::vector<JsonStep> path;
  object_paths_[context] = path;
  root->setData(0, kPathRole, PathKey(&path, root));
  AddObjectChildren(context, root, 1, &path);
  root->setExpanded(true);
  UpdateTree();
  UpdateVisibility();
}

/* a displacement in single precision */
static ksl_SE3f_t SE3Float(const ksl_SE3_t& d) {
  ksl_SE3f_t f;
  for(int k = 0; k < 12; k++) {
    f.as_array[k] = float(d.as_array[k]);
  }
  return f;
}

/* the rotation that turns the z axis onto the unit vector a, about their
common normal (a half turn about x if a is -z) */
static ksl_mat3x3f_t RotationFromZ(const ksl_vec3f_t& a) {
  const ksl_vec3f_t z = ksl_vec3f(0.f, 0.f, 1.f);
  ksl_vec3f_t normal;
  ksl_cross_vvf(&z, &a, &normal);
  const float sine = ksl_vec3f_l2norm(&normal);
  const float cosine = ksl_dot_vvf(&z, &a);
  ksl_mat3x3f_t r;
  if(sine > 1e-6f) {
    ksl_vec3f_scale(&normal, 1.f / sine);
    ksl_mat3x3f_setFromAxisAngle(&r, &normal, std::atan2(sine, cosine));
  } else {
    const ksl_vec3f_t x = ksl_vec3f(1.f, 0.f, 0.f);
    ksl_mat3x3f_setFromAxisAngle(&r, &x, cosine > 0.f ? 0.f : float(M_PI));
  }
  return r;
}

bool shift::gui::Workspace::IsShown(const EyeItem& eye) const {
  switch(eye.kind) {
  case EyeItem::kFrame:
    return shown_frames_.count(eye.path) > 0;
  case EyeItem::kJoint:
    return shown_joints_.count(eye.path) > 0;
  case EyeItem::kBody:
    return hidden_bodies_.count(eye.path) == 0;
  case EyeItem::kTerrain:
  case EyeItem::kSoil:
    return hidden_terrains_.count(eye.path) == 0;
  }
  return false;
}

/* the body (index of the simulation) a frame is on and its pose with
respect to the body origin; false if the body is not drawn */
static bool FramePlace(const shift::core::Frame& frame,
                       shift::gui::Simulation& simulation, int& body_index,
                       ksl_SE3f_t& pose) {
  const auto& bodies = simulation.get_bodies();
  const shift::core::body::Base* body = frame.get_parent_body();
  auto found = std::find(bodies.begin(), bodies.end(), body);
  if(!body || body == simulation.get_context()) {
    found = bodies.begin(); // the fixed body
  }
  if(found == bodies.end() || !frame.get_d_wrt_origin()) {
    return false;
  }
  body_index = static_cast<int>(found - bodies.begin());
  pose = SE3Float(*frame.get_d_wrt_origin());
  return true;
}

/* the lines of the axes of a joint, along the z axis of their matrices,
which points in the positive sense of the joint as the model file gives it
(its parent and child, not the way the topology may traverse it): of a
revolute, prismatic or screw joint its axis, given in its parent frame,
through the origin of that frame; of a gear joint the axes of the two
gears, the z axes of its parent and child frames, about which the line of
centers and the child gear turn for a positive q. False if it has none. */
static bool JointLines(shift::core::joint::Base& joint,
                       shift::gui::Simulation& simulation,
                       std::vector<shift::gui::Viewport::JointAxis>& lines) {
  lines.clear();
  auto add = [&](shift::core::Frame* frame, const ksl_vec3f_t& axis) {
    shift::gui::Viewport::JointAxis line;
    const float length = ksl_vec3f_l2norm(&axis);
    if(frame && length > 0.f &&
       FramePlace(*frame, simulation, line.body_index, line.line)) {
      ksl_vec3f_t unit = axis;
      ksl_vec3f_scale(&unit, 1.f / length);
      const ksl_mat3x3f_t turn = RotationFromZ(unit);
      const ksl_mat3x3f_t r = line.line.R;
      ksl_product_drdrf(&r, &turn, &line.line.R);
      lines.push_back(line);
    }
  };
  const std::string& type = joint.get_type();
  if(type == "revolute" || type == "prismatic" || type == "screw") {
    ksl_vec3f_t axis = ksl_vec3f(0.f, 0.f, 1.f);
    const shift::core::parameter::Value* value = joint.Find("axis");
    if(value && value->has_data() &&
       value->get_value_type() == shift::core::parameter::Value::KSL_VEC3) {
      const ksl_vec3_t* a = value->get_data<ksl_vec3_t>();
      axis = ksl_vec3f(float(a->x), float(a->y), float(a->z));
    }
    add(joint.get_parent_frame(), axis);
  } else if(type == "gear") {
    add(joint.get_parent_frame(), ksl_vec3f(0.f, 0.f, 1.f));
    add(joint.get_child_frame(), ksl_vec3f(0.f, 0.f, 1.f));
  }
  return !lines.empty();
}

void shift::gui::Workspace::ToggleVisibility(QTreeWidgetItem* item) {
  // a folder shows all of its items unless all are shown
  const bool show = item->data(0, kVisibleRole).toInt() != 1;
  for(const EyeItem& eye : eye_items_) {
    if(eye.item != item && eye.item->parent() != item) {
      continue;
    }
    std::set<QString>& set = eye.kind == EyeItem::kFrame   ? shown_frames_
                             : eye.kind == EyeItem::kJoint ? shown_joints_
                             : eye.kind == EyeItem::kBody  ? hidden_bodies_
                                                           : hidden_terrains_;
    const bool hides = eye.kind == EyeItem::kBody ||
                       eye.kind == EyeItem::kTerrain ||
                       eye.kind == EyeItem::kSoil;
    if(show != hides) {
      set.insert(eye.path);
    } else {
      set.erase(eye.path);
    }
  }
  UpdateVisibility();
}

void shift::gui::Workspace::UpdateVisibility() {
  std::vector<Viewport::FrameAxes> frames;
  std::vector<Viewport::JointAxis> joints;
  std::vector<bool> hidden(simulation_.is_loaded()
                             ? simulation_.get_bodies().size()
                             : 0,
                           false);
  std::vector<bool> hidden_terrains(
    simulation_.is_loaded() ? simulation_.get_scene().terrains.size() : 0,
    false);
  std::vector<bool> hidden_particles(
    simulation_.is_loaded() ? simulation_.get_scene().particles.size() : 0,
    false);
  for(const EyeItem& eye : eye_items_) {
    const bool shown = IsShown(eye);
    eye.item->setData(0, kVisibleRole, shown ? 1 : 0);
    if(eye.kind == EyeItem::kFrame && shown) {
      frames.push_back({eye.body_index, eye.frame});
    } else if(eye.kind == EyeItem::kJoint && shown) {
      joints.insert(joints.end(), eye.lines.begin(), eye.lines.end());
    } else if(eye.kind == EyeItem::kBody && !shown &&
              eye.body_index < static_cast<int>(hidden.size())) {
      hidden[eye.body_index] = true;
    } else if(eye.kind == EyeItem::kTerrain && !shown &&
              eye.body_index < static_cast<int>(hidden_terrains.size())) {
      hidden_terrains[eye.body_index] = true;
    } else if(eye.kind == EyeItem::kSoil && !shown &&
              eye.body_index < static_cast<int>(hidden_particles.size())) {
      hidden_particles[eye.body_index] = true;
    }
  }
  for(QTreeWidgetItem* folder : eye_folders_) {
    int items = 0, shown = 0;
    for(int i = 0; i < folder->childCount(); i++) {
      const QVariant visible = folder->child(i)->data(0, kVisibleRole);
      if(visible.isValid()) {
        items++;
        shown += visible.toInt() == 1 ? 1 : 0;
      }
    }
    folder->setData(0, kVisibleRole,
                    shown == 0 ? 0 : shown == items ? 1 : 2);
  }
  viewport_->set_frame_axes(std::move(frames));
  viewport_->set_joint_axes(std::move(joints));
  viewport_->set_hidden_terrains(std::move(hidden_terrains));
  viewport_->set_hidden_particles(std::move(hidden_particles));
  // the surface of each flexible body, and its elements' edges
  std::vector<bool> mesh_surface(hidden.size(), false);
  std::vector<bool> mesh_edges(hidden.size(), false);
  std::vector<bool> constrained_nodes(hidden.size(), false);
  viewport_->set_hidden_bodies(std::move(hidden));
  if(simulation_.is_loaded()) {
    for(int body : simulation_.get_flex_bodies()) {
      const QString name =
        QString::fromStdString(simulation_.get_bodies()[body]->get_name());
      if(body < static_cast<int>(mesh_surface.size())) {
        // the stress is drawn on the surface shown, the CAD's or the
        // mesh's
        mesh_surface[size_t(body)] =
          flex_mesh_surface_bodies_.count(name) > 0;
        mesh_edges[size_t(body)] = flex_mesh_edge_bodies_.count(name) > 0;
        constrained_nodes[size_t(body)] =
          flex_constrained_node_bodies_.count(name) > 0;
      }
    }
  }
  viewport_->set_flex_mesh_surfaces(std::move(mesh_surface));
  viewport_->set_flex_mesh_edges(std::move(mesh_edges));
  viewport_->set_flex_constrained_nodes(std::move(constrained_nodes));
  ApplyStresses();
}

void shift::gui::Workspace::ApplyStresses() {
  std::vector<bool> stresses;
  if(simulation_.is_loaded()) {
    stresses.assign(simulation_.get_bodies().size(), false);
    for(int body : simulation_.get_flex_bodies()) {
      const QString name =
        QString::fromStdString(simulation_.get_bodies()[body]->get_name());
      stresses[size_t(body)] = flex_stress_bodies_.count(name) > 0;
    }
  }
  viewport_->set_flex_stress_bodies(stresses);
  simulation_.set_flex_stresses(std::move(stresses),
                                settings_.is_stress_range_automatic(),
                                settings_.get_stress_minimum(),
                                settings_.get_stress_maximum());
  simulation_.set_flex_stress_quantity(settings_.get_stress_quantity(),
                                       settings_.get_safety_minimum(),
                                       settings_.get_safety_maximum());
  simulation_.set_flex_stress_peak(settings_.is_stress_peak());
  UpdateStressLegend();
}

/* a stress (Pa) with an SI prefix */
static QString FormatStress(double stress) {
  static const char* kPrefixes[] = {"", "k", "M", "G", "T"};
  int k = 0;
  while(k < 4 && std::fabs(stress) >= 1000.0) {
    stress /= 1000.0;
    k++;
  }
  return QString("%1 %2Pa").arg(stress, 0, 'g', 3).arg(kPrefixes[k]);
}

void shift::gui::Workspace::UpdateStressLegend() {
  bool drawn = false;
  if(simulation_.is_loaded()) {
    for(int body : simulation_.get_flex_bodies()) {
      const QString name =
        QString::fromStdString(simulation_.get_bodies()[body]->get_name());
      drawn = drawn || (flex_stress_bodies_.count(name) > 0 &&
                        simulation_.has_flex_stresses(body));
    }
  }
  stress_legend_->setVisible(drawn);
  if(!drawn) {
    stress_legend_timer_->stop();
    return;
  }
  if(!stress_legend_timer_->isActive()) {
    stress_legend_timer_->start();
  }
  // the quantity, and the ends of its range
  const FlexUpdate::Quantity quantity = settings_.get_stress_quantity();
  QString label = StressQuantities()[size_t(quantity)].label;
  if(settings_.is_stress_peak()) {
    label += ", greatest so far";
  }
  QString start, end;
  if(quantity == FlexUpdate::Quantity::kSafetyFactor) {
    // the map's start is the largest factor
    const float smallest = viewport_->get_flex_safety_factor_minimum();
    label = settings_.is_stress_peak() ? "safety factor, smallest so far"
                                       : "safety factor";
    start = QString("%1 &ge;%2 ")
              .arg(label)
              .arg(settings_.get_safety_maximum(), 0, 'g', 3);
    end = QString(" &le;%1").arg(settings_.get_safety_minimum(), 0, 'g', 3);
    if(smallest > 0.f) {
      end += QString(" (smallest %1)").arg(smallest, 0, 'g', 3);
    }
  } else {
    const bool automatic = settings_.is_stress_range_automatic();
    const double largest = viewport_->get_flex_stress_maximum();
    const double low = !automatic                  ? settings_.get_stress_minimum()
                       : FlexStressSigned(quantity) ? -largest
                                                    : 0.0;
    const double high = automatic ? largest : settings_.get_stress_maximum();
    start = QString("%1 %2 ").arg(label, FormatStress(low));
    end = QString(" %1%2").arg(FormatStress(high)).arg(
      automatic ? " (largest)" : "");
  }
  // the color map as a bar between its range's ends
  const auto colors = ColorMapSamples(settings_.get_stress_color_map(), 64);
  QImage bar(int(colors.size()), 1, QImage::Format_RGB32);
  for(size_t k = 0; k < colors.size(); k++) {
    bar.setPixel(int(k), 0,
                 qRgb(int(colors[k].x * 255.f + 0.5f),
                      int(colors[k].y * 255.f + 0.5f),
                      int(colors[k].z * 255.f + 0.5f)));
  }
  const QPixmap image = QPixmap::fromImage(bar.scaled(96, 12));
  stress_legend_->setText(
    start + QString("<img src=\"data:image/png;base64,%1\"/>").arg(
             [&image] {
               QByteArray bytes;
               QBuffer buffer(&bytes);
               image.save(&buffer, "PNG");
               return QString::fromLatin1(bytes.toBase64());
             }()) +
    end);
}

void shift::gui::Workspace::SetAllFlexBodies(std::set<QString>& bodies,
                                             bool on) {
  if(!on) {
    bodies.clear();
  } else if(simulation_.is_loaded()) {
    for(int body : simulation_.get_flex_bodies()) {
      bodies.insert(
        QString::fromStdString(simulation_.get_bodies()[body]->get_name()));
    }
  }
  // the panel of the body selected shows it
  const QSignalBlocker block_surface(body_panel_.mesh_surface);
  const QSignalBlocker block_edges(body_panel_.mesh_edges);
  const QSignalBlocker block_nodes(body_panel_.constrained_nodes);
  const QSignalBlocker block_stresses(body_panel_.stresses);
  const int selected = body_panel_.selected_body;
  if(selected >= 0 && simulation_.is_loaded() &&
     selected < static_cast<int>(simulation_.get_bodies().size())) {
    const QString name = QString::fromStdString(
      simulation_.get_bodies()[selected]->get_name());
    body_panel_.mesh_surface->setChecked(
      flex_mesh_surface_bodies_.count(name) > 0);
    body_panel_.mesh_edges->setChecked(flex_mesh_edge_bodies_.count(name) > 0);
    body_panel_.constrained_nodes->setChecked(
      flex_constrained_node_bodies_.count(name) > 0);
    body_panel_.stresses->setChecked(flex_stress_bodies_.count(name) > 0);
  }
  UpdateVisibility();
}

void shift::gui::Workspace::ApplySettings() {
  viewport_->set_frame_axes_scale(float(settings_.get_frame_scale()));
  viewport_->set_joint_thickness(float(settings_.get_joint_thickness()));
  viewport_->set_lod_tolerance(float(settings_.get_lod_tolerance()));
  viewport_->set_export_quality(
    float(settings_.get_export_lod_tolerance()),
    float(settings_.get_export_draw_distance_scale()));
  viewport_->set_render_scale(float(settings_.get_render_scale()));
  viewport_->set_output_scale(float(settings_.get_output_scale()));
  const QColor& color = settings_.get_joint_color();
  viewport_->set_joint_color(ksl_vec3f(
    float(color.redF()), float(color.greenF()), float(color.blueF())));
  viewport_->set_color_map(ColorMapSamples(settings_.get_stress_color_map(),
                                           Viewport::kColorMapSamples));
  ApplyStresses();
  viewport_->set_dlss_enabled(settings_.is_dlss_enabled());
  viewport_->set_dlss_quality(settings_.get_dlss_quality());
  viewport_->set_ray_reconstruction_enabled(
    settings_.is_ray_reconstruction_enabled());
  viewport_->set_tone_curve(settings_.is_tone_aces()
                              ? Viewport::ToneCurve::kAces
                              : Viewport::ToneCurve::kReinhard);
  viewport_->set_exposure(float(settings_.get_exposure()));
  viewport_->set_motion_blur(
    static_cast<Viewport::MotionBlur>(settings_.get_motion_blur()));
  viewport_->set_shutter_angle(float(settings_.get_shutter_angle()));
  smooth_terrain_action_->setChecked(settings_.is_smooth_terrain());
  dust_action_->setChecked(settings_.is_dust_shown());
  flames_action_->setChecked(settings_.is_flames_shown());
  particle_surface_action_->setChecked(settings_.is_soil_surface());
}

void shift::gui::Workspace::SettingsDialog() {
  QDialog dialog(this);
  dialog.setWindowTitle("Settings");
  dialog.resize(760, 560);
  auto* outer = new QVBoxLayout(&dialog);
  auto* body = new QHBoxLayout;
  outer->addLayout(body, 1);
  // the categories down the left, each with its page on the right
  auto* categories = new QListWidget;
  categories->setFixedWidth(190);
  categories->setIconSize(QSize(20, 20));
  categories->setSpacing(2);
  categories->setStyleSheet(
    "QListWidget { border: none; padding-top: 8px; }"
    "QListWidget::item { padding: 6px 8px; border-radius: 4px; }");
  auto* pages = new QStackedWidget;
  body->addWidget(categories);
  body->addWidget(pages, 1);
  connect(categories, &QListWidget::currentRowChanged, pages,
          &QStackedWidget::setCurrentIndex);
  // a page: its title above groups of labeled settings, scrolled if tall
  auto add_page = [&](const QString& title, const char* icon) {
    new QListWidgetItem(QIcon::fromTheme(icon), title, categories);
    auto* page = new QWidget;
    auto* layout = new QVBoxLayout(page);
    auto* heading = new QLabel(title);
    QFont font = heading->font();
    font.setPointSizeF(font.pointSizeF() * 1.5);
    font.setBold(true);
    heading->setFont(font);
    layout->addWidget(heading);
    auto* scroll = new QScrollArea;
    scroll->setWidget(page);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    pages->addWidget(scroll);
    return layout;
  };
  // a group of settings on a page, with a note under its title if given
  auto add_group = [](QVBoxLayout* page, const QString& title,
                      const QString& note = QString()) {
    auto* group = new QGroupBox(title);
    auto* form = new QFormLayout(group);
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    if(!note.isEmpty()) {
      auto* label = new QLabel(note);
      label->setWordWrap(true);
      label->setStyleSheet("color: gray");
      form->addRow(label);
    }
    page->addWidget(group);
    return form;
  };

  // ---------------------------------------------------------- Interface
  QVBoxLayout* interface_page = add_page("Interface", "preferences-desktop");
  QFormLayout* axes = add_group(interface_page, "Frames and joints");
  auto* frame_scale = new QDoubleSpinBox;
  frame_scale->setRange(0.001, 1000.0);
  frame_scale->setDecimals(3);
  frame_scale->setSingleStep(0.05);
  frame_scale->setSuffix(" m");
  frame_scale->setValue(settings_.get_frame_scale());
  frame_scale->setToolTip("the length of the arrows of the coordinate frames "
                          "shown (the eye beside a frame in the Scene tree)");
  axes->addRow("Coordinate frame scale", frame_scale);
  // the color of the joint axes: a swatch that opens a color picker
  QColor joint_color = settings_.get_joint_color();
  auto* color_button = new QPushButton;
  color_button->setToolTip("the color of the axes of the joints shown (the "
                           "eye beside a joint in the Scene tree)");
  auto show_color = [color_button](const QColor& color) {
    QPixmap swatch(40, 16);
    swatch.fill(color);
    color_button->setIcon(QIcon(swatch));
    color_button->setIconSize(swatch.size());
    color_button->setText(color.name(QColor::HexRgb));
  };
  show_color(joint_color);
  axes->addRow("Joint color", color_button);
  auto* joint_thickness = new QDoubleSpinBox;
  joint_thickness->setRange(0.0001, 10.0);
  joint_thickness->setDecimals(4);
  joint_thickness->setSingleStep(0.001);
  joint_thickness->setSuffix(" m");
  joint_thickness->setValue(settings_.get_joint_thickness());
  joint_thickness->setToolTip("the diameter of the lines of the joint axes");
  axes->addRow("Joint axis thickness", joint_thickness);
  interface_page->addStretch(1);

  // ---------------------------------------------------------- Rendering
  QVBoxLayout* rendering_page = add_page("Rendering", "video-display");
  QFormLayout* image = add_group(rendering_page, "Image");
  auto* tone = new QComboBox;
  tone->addItem("Reinhard", false);
  tone->addItem("ACES filmic", true);
  tone->setCurrentIndex(viewport_->get_tone_curve() ==
                            Viewport::ToneCurve::kAces
                          ? 1
                          : 0);
  tone->setToolTip(
    "<p>The curve from the light of the scene to the colors of the "
    "screen.</p><ul><li><b>Reinhard</b> (default): x / (1 + x), soft "
    "contrast</li><li><b>ACES filmic</b>: film-like contrast, deeper "
    "shadows, highlights rolled off</li></ul>");
  image->addRow("Tone mapping", tone);
  auto* exposure = new QDoubleSpinBox;
  exposure->setRange(-6.0, 6.0);
  exposure->setSingleStep(0.25);
  exposure->setDecimals(2);
  exposure->setSuffix(" EV");
  exposure->setValue(viewport_->get_exposure());
  exposure->setToolTip("brightness of the image in stops: each stop doubles "
                       "the light before the tone curve");
  image->addRow("Exposure", exposure);
  QFormLayout* blur_group = add_group(
    rendering_page, "Motion blur",
    "Of the ray traced view: what moves while the camera's shutter is "
    "open blurs. The exposure is the shutter angle's share of a frame of "
    "the Video panel (its frame rate and speed).");
  auto* motion_blur = new QComboBox;
  motion_blur->addItem("Off", int(Viewport::MotionBlur::kOff));
  motion_blur->addItem("Fast", int(Viewport::MotionBlur::kFast));
  motion_blur->addItem("Shutter", int(Viewport::MotionBlur::kShutter));
  motion_blur->setCurrentIndex(
    motion_blur->findData(int(viewport_->get_motion_blur())));
  motion_blur->setToolTip(
    "<p>Blur of what moves while the shutter is open.</p><ul>"
    "<li><b>Off</b> (default): every frame sharp, as at an instant</li>"
    "<li><b>Fast</b>: each frame blurred along the motion of its pixels, "
    "in real time: the bodies' motion while the shutter is open, the "
    "camera's from frame to frame</li>"
    "<li><b>Shutter</b>: images and videos are the mean of their ray traced "
    "samples, spread through the exposure, as a sensor gathers light while "
    "the shutter is open: wheels turn and the camera moves during it. The "
    "view shows Fast.</li></ul>");
  blur_group->addRow("Motion blur", motion_blur);
  auto* shutter_angle = new QDoubleSpinBox;
  shutter_angle->setRange(1.0, 360.0);
  shutter_angle->setDecimals(0);
  shutter_angle->setSingleStep(15.0);
  shutter_angle->setSuffix(" °");
  shutter_angle->setValue(viewport_->get_shutter_angle());
  shutter_angle->setToolTip(
    "<p>The share of each frame's time that the shutter is open, of 360°: "
    "180° (default) is the film look, open half the frame; 360° open the "
    "whole frame, the most blur; 45° a crisp, stuttering look.</p>");
  blur_group->addRow("Shutter angle", shutter_angle);
  QFormLayout* scene = add_group(rendering_page, "Terrain and soil");
  auto* smooth_terrain = new QCheckBox("Smooth deformable terrain");
  smooth_terrain->setChecked(smooth_terrain_action_->isChecked());
  smooth_terrain->setToolTip("draw SCM terrain by a Catmull-Rom surface "
                             "through its nodes; unchecked, bilinear between "
                             "them as the soil models see it");
  scene->addRow(smooth_terrain);
  auto* dust = new QCheckBox("Dust");
  dust->setChecked(dust_action_->isChecked());
  dust->setToolTip("draw the dust that tires raise on loose ground, and "
                   "bodies that strike deformable terrain; it does not act "
                   "on the bodies");
  scene->addRow(dust);
  auto* flames = new QCheckBox("Exhaust flames");
  flames->setChecked(flames_action_->isChecked());
  flames->setToolTip("draw the flames of the bangs in the exhaust of an "
                     "engine with a sound (engine_sound)");
  scene->addRow(flames);
  auto* soil_surface = new QCheckBox("SPH soil as a surface");
  soil_surface->setChecked(particle_surface_action_->isChecked());
  soil_surface->setToolTip("draw SPH soil as one surface over its "
                           "particles; unchecked, as the particles");
  scene->addRow(soil_surface);
  QFormLayout* quality = add_group(rendering_page, "Speed and detail");
  auto* lod_tolerance = new QDoubleSpinBox;
  // beyond 64 the coarsest levels of a vehicle's body, clustered, lose its
  // textures' layout
  lod_tolerance->setRange(0.0, 64.0);
  lod_tolerance->setDecimals(1);
  lod_tolerance->setSingleStep(1.0);
  lod_tolerance->setSuffix(" px");
  lod_tolerance->setSpecialValueText("off (full detail)");
  lod_tolerance->setValue(settings_.get_lod_tolerance());
  lod_tolerance->setToolTip(
    "<p>Lower is sharper, higher is faster.</p>"
    "<p>The viewer draws simplified copies of meshes (levels of detail) "
    "where they cannot be told apart from the mesh itself. The tolerance is "
    "the largest error, in pixels on the screen, that a copy may show; far "
    "away meshes get the coarsest copies.</p>"
    "<ul><li><b>0</b>: always the meshes themselves (slowest; for final "
    "renders)</li>"
    "<li><b>8</b> (default): the copies cannot be told apart</li>"
    "<li><b>above 8</b>: faster, with visible simplification and switching "
    "of copies</li></ul>"
    "<p>Shadows and reflected light allow four times as much.</p>");
  quality->addRow("Level of detail tolerance", lod_tolerance);
  auto* export_lod_tolerance = new QDoubleSpinBox;
  export_lod_tolerance->setRange(0.0, 64.0);
  export_lod_tolerance->setDecimals(1);
  export_lod_tolerance->setSingleStep(0.5);
  export_lod_tolerance->setSuffix(" px");
  export_lod_tolerance->setSpecialValueText("off (full detail)");
  export_lod_tolerance->setValue(settings_.get_export_lod_tolerance());
  export_lod_tolerance->setToolTip(
    "<p>The level of detail tolerance of images and videos, in place of the "
    "viewer's.</p>"
    "<p>A lower tolerance than the viewer's keeps far away scenery in finer "
    "copies, so that it changes copies less visibly as the camera moves.</p>"
    "<ul><li><b>2</b> (default): a quarter of the viewer's default</li>"
    "<li><b>0</b>: always the meshes themselves (slowest)</li></ul>");
  quality->addRow("Export level of detail tolerance", export_lod_tolerance);
  auto* export_draw_distance = new QDoubleSpinBox;
  export_draw_distance->setRange(1.0, 20.0);
  export_draw_distance->setDecimals(1);
  export_draw_distance->setSingleStep(0.5);
  export_draw_distance->setSuffix(" \u00d7");
  export_draw_distance->setValue(settings_.get_export_draw_distance_scale());
  export_draw_distance->setToolTip(
    "<p>The factor of the draw distance of scenery (grass, plants, trees, "
    "the model's draw_distance) in images and videos.</p>"
    "<p>Scenery appears where it comes within its draw distance; drawn "
    "farther away in a video, it appears where it covers fewer pixels, and "
    "is less noticed.</p>"
    "<ul><li><b>3</b> (default): three times as far as in the viewer</li>"
    "<li><b>1</b>: as in the viewer</li></ul>"
    "<p>Videos take longer to render the more scenery there is.</p>");
  quality->addRow("Export draw distance", export_draw_distance);
  auto* render_scale = new QSpinBox;
  render_scale->setRange(int(std::lround(Settings::kMinimumRenderScale * 100)),
                         100);
  render_scale->setSingleStep(5);
  render_scale->setSuffix(" %");
  render_scale->setValue(int(std::lround(settings_.get_render_scale() * 100)));
  render_scale->setToolTip(
    "<p>Higher is sharper, lower is faster.</p>"
    "<p>The share of the window's width and height that the ray traced "
    "view is rendered at. The time per frame goes about as the square of "
    "it: 50 % renders a quarter of the pixels. Each frame's rays are "
    "shifted a little within their pixels, and the frames are combined into "
    "the window's full resolution, so detail comes back over a few frames "
    "once the view holds still; while it moves, the view is softer.</p>"
    "<ul><li><b>100 %</b> (default): full resolution</li>"
    "<li><b>75 %</b>: close to full resolution, about twice as fast</li>"
    "<li><b>50 %</b>: softer while moving, about three times as fast</li>"
    "</ul>"
    "<p>Images and videos are always rendered at their full size.</p>");
  auto* output_scale = new QSpinBox;
  output_scale->setRange(int(std::lround(Settings::kMinimumRenderScale * 100)),
                         100);
  output_scale->setSingleStep(5);
  output_scale->setSuffix(" %");
  output_scale->setValue(int(std::lround(settings_.get_output_scale() * 100)));
  output_scale->setToolTip(
    "<p>Lower is faster on a large screen.</p>"
    "<p>The share of the window's width and height that the ray traced "
    "view is made at, before it is scaled up to fill the window. DLSS and "
    "the ray tracing resolution then work from that size, so the number of "
    "rays traced goes about as the square of it: 50 % traces a quarter of "
    "the rays. Text and the overlay are still drawn at the window's "
    "resolution.</p>"
    "<p>Images and videos are always rendered at their full size.</p>");
  quality->addRow("Ray traced output", output_scale);
  quality->addRow("Ray tracing resolution", render_scale);
  // upscaling of the ray traced view with NVIDIA DLSS, where the GPU and
  // driver support it; only the modes DLSS offers at the window's size are
  // listed, with the size they ray trace at
  const bool dlss_available = viewport_->is_dlss_available();
  auto* dlss = new QComboBox;
  dlss->addItem("NVIDIA DLSS", true);
  dlss->addItem("Off (Shift's own anti-aliasing)", false);
  dlss->setCurrentIndex(settings_.is_dlss_enabled() ? 0 : 1);
  dlss->setToolTip(
    "<p>The ray traced view is traced at a lower resolution and NVIDIA DLSS "
    "fills in the window's full resolution: about twice as fast in its "
    "Quality mode. It sets the resolution in place of the ray tracing "
    "resolution.</p>"
    "<p>Images and videos are always rendered at their full size.</p>");
  auto* dlss_mode = new QComboBox;
  dlss_mode->setToolTip("DLAA anti-aliases at full resolution; the other "
                        "modes trace fewer pixels, Ultra Performance the "
                        "fewest");
  for(int i = 0; i < Dlss::kQualityCount; i++) {
    const auto mode = static_cast<Dlss::Quality>(i);
    QString name = Dlss::get_quality_name(mode);
    if(dlss_available) {
      const QSize render = viewport_->get_dlss_render_size(mode);
      if(render.isEmpty()) {
        continue; // not offered at this size
      }
      name += QString(" (traces %1×%2)").arg(render.width()).arg(render.height());
    }
    dlss_mode->addItem(name, i);
  }
  // the traced sizes of the modes follow the output scale
  auto label_modes = [this, dlss_mode, dlss_available] {
    if(!dlss_available) {
      return;
    }
    for(int k = 0; k < dlss_mode->count(); k++) {
      const auto mode = static_cast<Dlss::Quality>(dlss_mode->itemData(k).toInt());
      const QSize render = viewport_->get_dlss_render_size(mode);
      dlss_mode->setItemText(
        k, Dlss::get_quality_name(mode) +
             (render.isEmpty() ? QString()
                               : QString(" (traces %1×%2)")
                                   .arg(render.width())
                                   .arg(render.height())));
    }
  };
  const int mode_index =
    dlss_mode->findData(static_cast<int>(settings_.get_dlss_quality()));
  if(mode_index >= 0) {
    dlss_mode->setCurrentIndex(mode_index);
  }
  // the denoiser of the ray traced view with DLSS: the viewer's own, or
  // DLSS Ray Reconstruction, which denoises and upscales in one
  auto* denoiser = new QComboBox;
  denoiser->addItem("Shift's own", false);
  denoiser->addItem("NVIDIA DLSS Ray Reconstruction", true);
  denoiser->setCurrentIndex(settings_.is_ray_reconstruction_enabled() ? 1 : 0);
  denoiser->setToolTip(
    "<p>How the noise of the ray traced view is removed when DLSS is on.</p>"
    "<ul><li><b>Shift's own</b>: the viewer's denoiser, then DLSS "
    "upscales the result.</li>"
    "<li><b>NVIDIA DLSS Ray Reconstruction</b>: one neural network "
    "denoises and upscales the ray traced image, guided by the colors, "
    "normals and roughness of the surfaces seen. Reflections and fine "
    "lighting detail are kept sharper; it costs more GPU time than DLSS "
    "alone.</li></ul>");
  quality->addRow("Ray traced upscaling", dlss);
  quality->addRow("DLSS mode", dlss_mode);
  quality->addRow("Denoiser", denoiser);
  const bool ray_reconstruction_available =
    viewport_->is_ray_reconstruction_available();
  if(dlss_available) {
    // DLSS's mode sets the resolution it traces at, in place of the
    // ray tracing resolution
    auto enable_mode = [dlss, dlss_mode, denoiser, render_scale,
                        ray_reconstruction_available] {
      dlss_mode->setEnabled(dlss->currentData().toBool());
      denoiser->setEnabled(dlss->currentData().toBool() &&
                           ray_reconstruction_available);
      render_scale->setEnabled(!dlss->currentData().toBool());
    };
    enable_mode();
    connect(dlss, &QComboBox::currentIndexChanged, &dialog, enable_mode);
    if(!ray_reconstruction_available) {
      auto* reason =
        new QLabel("DLSS Ray Reconstruction is not available: " +
                   viewport_->get_ray_reconstruction_reason());
      reason->setWordWrap(true);
      reason->setStyleSheet("color: gray");
      quality->addRow(reason);
    }
  } else {
    dlss->setEnabled(false);
    dlss_mode->setEnabled(false);
    denoiser->setEnabled(false);
    auto* reason = new QLabel("DLSS is not available: " +
                              viewport_->get_dlss_reason());
    reason->setWordWrap(true);
    reason->setStyleSheet("color: gray");
    quality->addRow(reason);
  }
  rendering_page->addStretch(1);

  // ---------------------------------------------------- Flexible Bodies
  QVBoxLayout* flex_page =
    add_page("Flexible Bodies", "applications-engineering");
  QFormLayout* drawing = add_group(
    flex_page, "Drawing",
    "Every flexible body when a model opens; a body's own panel then sets "
    "it alone.");
  auto* deformation = new QDoubleSpinBox;
  deformation->setRange(0.0, 1e9);
  deformation->setDecimals(3);
  deformation->setValue(simulation_.get_deformation_scale());
  deformation->setToolTip("the factor the deformation of flexible bodies is "
                          "drawn with");
  drawing->addRow("Deformation scale", deformation);
  struct FlexToggle {
    QAction* action;
    QCheckBox* box;
  };
  std::vector<FlexToggle> flex_toggles;
  auto flex_toggle = [&](QAction* action, const char* text, const char* tip) {
    auto* box = new QCheckBox(text);
    box->setChecked(action->isChecked());
    box->setToolTip(tip);
    drawing->addRow(box);
    flex_toggles.push_back({action, box});
  };
  flex_toggle(flex_mesh_surface_action_, "Mesh surface",
              "draw flexible bodies by the surface of their finite element "
              "mesh rather than their CAD");
  flex_toggle(flex_mesh_edges_action_, "Element edges",
              "draw the edges of the finite elements of flexible bodies over "
              "their surface (raster only)");
  flex_toggle(flex_constrained_nodes_action_, "Constrained nodes",
              "draw as points the nodes of flexible bodies that their joints' "
              "attachments (RBE2/RBE3 spiders) tie to their frames (raster "
              "only)");
  flex_toggle(flex_stresses_action_, "Stresses",
              "draw the stress on flexible bodies, on the surface drawn (the "
              "CAD solid's or the mesh's), as set under Stress");
  flex_toggle(shell_facets_action_, "Shell facets",
              "draw layered ANCF shells as their elements are, bilinear "
              "between the nodes; unchecked, as a smooth surface through the "
              "nodes");
  QFormLayout* stress = add_group(flex_page, "Stress");
  auto* quantity = new QComboBox;
  for(const StressQuantity& known : StressQuantities()) {
    quantity->addItem(known.label);
  }
  quantity->setCurrentIndex(int(settings_.get_stress_quantity()));
  quantity->setToolTip(
    "what the stress drawn on flexible bodies shows; components are in the "
    "body's coordinates, and the safety factor is against the body's "
    "yield_strength (bodies without one are not colored)");
  stress->addRow("Stress drawn", quantity);
  auto* peak = new QCheckBox("Greatest over the run so far");
  peak->setChecked(settings_.is_stress_peak());
  peak->setToolTip(
    "at each point, the greatest (in magnitude) over the states recorded up "
    "to the time shown, rather than the stress now");
  stress->addRow("", peak);
  // each map shown by its colors, from the start of the map to its end
  auto* color_map = new QComboBox;
  const QSize swatch_size(96, 14);
  color_map->setIconSize(swatch_size);
  for(const ColorMap& map : ColorMaps()) {
    const std::vector<ksl_vec3f_t> samples =
      ColorMapSamples(map.key, swatch_size.width());
    QImage swatch(swatch_size, QImage::Format_RGB32);
    for(int x = 0; x < swatch_size.width(); x++) {
      const ksl_vec3f_t& c = samples[size_t(x)];
      const QRgb rgb = qRgb(int(std::lround(std::clamp(c.x, 0.f, 1.f) * 255)),
                            int(std::lround(std::clamp(c.y, 0.f, 1.f) * 255)),
                            int(std::lround(std::clamp(c.z, 0.f, 1.f) * 255)));
      for(int y = 0; y < swatch_size.height(); y++) {
        swatch.setPixel(x, y, rgb);
      }
    }
    color_map->addItem(QIcon(QPixmap::fromImage(swatch)), map.label,
                       QString(map.key));
  }
  color_map->setCurrentIndex(std::max(
    0, color_map->findData(
         QString::fromStdString(settings_.get_stress_color_map()))));
  color_map->setToolTip("the colors of the stress drawn on flexible bodies");
  stress->addRow("Color map", color_map);
  auto* range = new QComboBox;
  range->addItem("Automatic: 0 (or minus the largest) to the largest on "
                 "each body");
  range->addItem("Fixed");
  range->setCurrentIndex(settings_.is_stress_range_automatic() ? 0 : 1);
  stress->addRow("Range", range);
  auto* stress_minimum = new QLineEdit(
    QString::number(settings_.get_stress_minimum(), 'g', 6));
  auto* stress_maximum = new QLineEdit(
    QString::number(settings_.get_stress_maximum(), 'g', 6));
  for(QLineEdit* edit : {stress_minimum, stress_maximum}) {
    edit->setValidator(new QDoubleValidator(edit));
    edit->setToolTip("in the model's units of stress (Pa in SI units), "
                     "e.g. 2.5e8");
  }
  stress->addRow("Stress at the map's start", stress_minimum);
  stress->addRow("Stress at the map's end", stress_maximum);
  auto* safety_minimum = new QLineEdit(
    QString::number(settings_.get_safety_minimum(), 'g', 6));
  auto* safety_maximum = new QLineEdit(
    QString::number(settings_.get_safety_maximum(), 'g', 6));
  for(QLineEdit* edit : {safety_minimum, safety_maximum}) {
    edit->setValidator(new QDoubleValidator(edit));
  }
  safety_minimum->setToolTip("this safety factor and below are drawn in the "
                             "color map's end");
  safety_maximum->setToolTip("this safety factor and above are drawn in the "
                             "color map's start");
  stress->addRow("Safety factor at the map's end", safety_minimum);
  stress->addRow("Safety factor at the map's start", safety_maximum);
  flex_page->addStretch(1);

  // each label shows the hint of its field
  for(QFormLayout* form : {axes, image, scene, quality, drawing, stress}) {
    for(int row = 0; row < form->rowCount(); row++) {
      QLayoutItem* label = form->itemAt(row, QFormLayout::LabelRole);
      QLayoutItem* field = form->itemAt(row, QFormLayout::FieldRole);
      if(label && label->widget() && field && field->widget()) {
        label->widget()->setToolTip(field->widget()->toolTip());
      }
    }
  }
  categories->setCurrentRow(0);

  // the viewport shows the settings as they are changed; Cancel puts back
  // those of before
  const Settings before = settings_;
  const double deformation_before = simulation_.get_deformation_scale();
  std::vector<bool> flex_before;
  for(const FlexToggle& toggle : flex_toggles) {
    flex_before.push_back(toggle.action->isChecked());
  }
  auto preview = [this, frame_scale, joint_thickness, lod_tolerance,
                  render_scale, output_scale, &joint_color, dlss, dlss_mode,
                  denoiser, tone, exposure, motion_blur, shutter_angle,
                  smooth_terrain, dust, flames, soil_surface] {
    viewport_->set_frame_axes_scale(float(frame_scale->value()));
    viewport_->set_joint_thickness(float(joint_thickness->value()));
    viewport_->set_lod_tolerance(float(lod_tolerance->value()));
    viewport_->set_render_scale(float(render_scale->value()) / 100.f);
    viewport_->set_output_scale(float(output_scale->value()) / 100.f);
    viewport_->set_joint_color(ksl_vec3f(float(joint_color.redF()),
                                         float(joint_color.greenF()),
                                         float(joint_color.blueF())));
    viewport_->set_dlss_enabled(dlss->currentData().toBool());
    if(dlss_mode->currentIndex() >= 0) {
      viewport_->set_dlss_quality(
        static_cast<Dlss::Quality>(dlss_mode->currentData().toInt()));
    }
    viewport_->set_ray_reconstruction_enabled(
      denoiser->currentData().toBool());
    viewport_->set_tone_curve(tone->currentData().toBool()
                                ? Viewport::ToneCurve::kAces
                                : Viewport::ToneCurve::kReinhard);
    viewport_->set_exposure(float(exposure->value()));
    viewport_->set_motion_blur(
      static_cast<Viewport::MotionBlur>(motion_blur->currentData().toInt()));
    viewport_->set_shutter_angle(float(shutter_angle->value()));
    smooth_terrain_action_->setChecked(smooth_terrain->isChecked());
    dust_action_->setChecked(dust->isChecked());
    flames_action_->setChecked(flames->isChecked());
    particle_surface_action_->setChecked(soil_surface->isChecked());
  };
  connect(frame_scale, &QDoubleSpinBox::valueChanged, &dialog, preview);
  connect(joint_thickness, &QDoubleSpinBox::valueChanged, &dialog, preview);
  connect(lod_tolerance, &QDoubleSpinBox::valueChanged, &dialog, preview);
  connect(render_scale, &QSpinBox::valueChanged, &dialog, preview);
  connect(output_scale, &QSpinBox::valueChanged, &dialog, preview);
  connect(output_scale, &QSpinBox::valueChanged, &dialog, label_modes);
  connect(dlss, &QComboBox::currentIndexChanged, &dialog, preview);
  connect(dlss_mode, &QComboBox::currentIndexChanged, &dialog, preview);
  connect(denoiser, &QComboBox::currentIndexChanged, &dialog, preview);
  connect(tone, &QComboBox::currentIndexChanged, &dialog, preview);
  connect(exposure, &QDoubleSpinBox::valueChanged, &dialog, preview);
  connect(motion_blur, &QComboBox::currentIndexChanged, &dialog, preview);
  connect(shutter_angle, &QDoubleSpinBox::valueChanged, &dialog, preview);
  connect(smooth_terrain, &QCheckBox::toggled, &dialog, preview);
  connect(dust, &QCheckBox::toggled, &dialog, preview);
  connect(flames, &QCheckBox::toggled, &dialog, preview);
  connect(soil_surface, &QCheckBox::toggled, &dialog, preview);
  connect(color_button, &QPushButton::clicked, &dialog, [&] {
    const QColor color =
      QColorDialog::getColor(joint_color, &dialog, "Joint color");
    if(color.isValid()) {
      joint_color = color;
      show_color(joint_color);
      preview();
    }
  });
  connect(deformation, &QDoubleSpinBox::valueChanged, &dialog,
          [this](double scale) {
            simulation_.set_deformation_scale(scale);
            viewport_->update();
          });
  for(const FlexToggle& toggle : flex_toggles) {
    connect(toggle.box, &QCheckBox::toggled, toggle.action,
            &QAction::setChecked);
  }
  auto fixed_range = [quantity, range, stress_minimum, stress_maximum,
                      safety_minimum, safety_maximum] {
    const bool safety =
      quantity->currentIndex() == int(FlexUpdate::Quantity::kSafetyFactor);
    range->setEnabled(!safety);
    stress_minimum->setEnabled(!safety && range->currentIndex() == 1);
    stress_maximum->setEnabled(!safety && range->currentIndex() == 1);
    safety_minimum->setEnabled(safety);
    safety_maximum->setEnabled(safety);
  };
  fixed_range();
  auto preview_stress = [this, quantity, peak, color_map, range,
                         stress_minimum, stress_maximum, safety_minimum,
                         safety_maximum, fixed_range] {
    fixed_range();
    settings_.set_stress_quantity(
      StressQuantities()[size_t(std::max(0, quantity->currentIndex()))]
        .quantity);
    settings_.set_stress_peak(peak->isChecked());
    settings_.set_safety_range(safety_minimum->text().toDouble(),
                               safety_maximum->text().toDouble());
    settings_.set_stress_color_map(
      color_map->currentData().toString().toStdString());
    settings_.set_stress_range_automatic(range->currentIndex() == 0);
    settings_.set_stress_range(stress_minimum->text().toDouble(),
                               stress_maximum->text().toDouble());
    viewport_->set_color_map(ColorMapSamples(
      settings_.get_stress_color_map(), Viewport::kColorMapSamples));
    ApplyStresses();
  };
  connect(color_map, &QComboBox::currentIndexChanged, &dialog,
          preview_stress);
  connect(range, &QComboBox::currentIndexChanged, &dialog, preview_stress);
  connect(quantity, &QComboBox::currentIndexChanged, &dialog,
          preview_stress);
  connect(peak, &QCheckBox::toggled, &dialog, preview_stress);
  for(QLineEdit* edit :
      {safety_minimum, safety_maximum, stress_minimum, stress_maximum}) {
    connect(edit, &QLineEdit::editingFinished, &dialog, preview_stress);
  }

  auto* footer = new QHBoxLayout;
  auto* note = new QLabel(QString("Saved in %1").arg(
    QDir::toNativeSeparators(QString::fromStdString(
      Settings::get_default_path()))));
  note->setStyleSheet("color: gray");
  footer->addWidget(note, 1);
  auto* buttons =
    new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  footer->addWidget(buttons);
  outer->addLayout(footer);
  if(dialog.exec() != QDialog::Accepted) {
    settings_ = before;
    ApplySettings();
    simulation_.set_deformation_scale(deformation_before);
    for(size_t i = 0; i < flex_toggles.size(); i++) {
      flex_toggles[i].action->setChecked(flex_before[i]);
    }
    viewport_->update();
    return;
  }
  preview_stress();
  settings_.set_frame_scale(frame_scale->value());
  settings_.set_joint_color(joint_color);
  settings_.set_joint_thickness(joint_thickness->value());
  settings_.set_lod_tolerance(lod_tolerance->value());
  settings_.set_export_lod_tolerance(export_lod_tolerance->value());
  settings_.set_export_draw_distance_scale(export_draw_distance->value());
  settings_.set_render_scale(render_scale->value() / 100.0);
  settings_.set_output_scale(output_scale->value() / 100.0);
  settings_.set_dlss_enabled(dlss->currentData().toBool());
  if(dlss_mode->currentIndex() >= 0) {
    settings_.set_dlss_quality(
      static_cast<Dlss::Quality>(dlss_mode->currentData().toInt()));
  }
  settings_.set_ray_reconstruction_enabled(denoiser->currentData().toBool());
  settings_.set_tone_aces(tone->currentData().toBool());
  settings_.set_exposure(exposure->value());
  settings_.set_motion_blur(motion_blur->currentData().toInt());
  settings_.set_shutter_angle(shutter_angle->value());
  settings_.set_smooth_terrain(smooth_terrain->isChecked());
  settings_.set_dust_shown(dust->isChecked());
  settings_.set_flames_shown(flames->isChecked());
  settings_.set_soil_surface(soil_surface->isChecked());
  settings_.set_deformation_scale(deformation->value());
  settings_.set_flex_mesh_surface(flex_toggles[0].box->isChecked());
  settings_.set_flex_element_edges(flex_toggles[1].box->isChecked());
  settings_.set_flex_constrained_nodes(flex_toggles[2].box->isChecked());
  settings_.set_flex_stresses(flex_toggles[3].box->isChecked());
  ApplySettings();
  std::string error;
  if(!settings_.Save(Settings::get_default_path(), &error)) {
    QMessageBox::warning(this, "Settings not saved",
                         QString::fromStdString(error));
  }
}

const std::vector<shift::gui::Workspace::JsonStep>*
shift::gui::Workspace::FindObjectPath(
  const shift::core::parameter::List* object) {
  auto found = object_paths_.find(object);
  return found == object_paths_.end() ? nullptr : &found->second;
}

void shift::gui::Workspace::AddObjectChildren(
  shift::core::parameter::List* object, QTreeWidgetItem* item, int depth,
  const std::vector<JsonStep>* path) {
  if(depth > 32) {
    return;
  }
  for(const std::string& key : SortedKeys(object)) {
    shift::core::parameter::Value* value = object->Find(key);
    if(!value || !value->has_data()) {
      continue;
    }
    std::vector<JsonStep> key_path;
    if(path) {
      key_path = *path;
      key_path.push_back({key, -1});
    }
    if(value->is_array()) {
      auto* array = value->get_data<shift::core::parameter::ArrayBase>();
      if(!array || array->get_size() == 0) {
        continue;
      }
      QTreeWidgetItem* folder = NewItem(item, nullptr, key, FolderIcon(key));
      folder->setData(0, kInactiveRole, item->data(0, kInactiveRole));
      folder->setData(0, kPathRole, PathKey(path ? &key_path : nullptr, folder));
      // the elements of the array in the file, to find each object's
      const Json::Value* json = path ? JsonAt(model_json_, key_path) : nullptr;
      for(unsigned int i = 0; i < array->get_size(); i++) {
        auto* element =
          (*array)[i].get_data<shift::core::parameter::List>();
        if(!element) {
          continue;
        }
        const int index =
          json ? JsonElementIndex(*json, element, static_cast<int>(i)) : -1;
        std::vector<JsonStep> element_path = key_path;
        element_path.push_back({std::string(), index});
        AddObjectItem(element, key, folder, depth + 1,
                      index >= 0 ? &element_path : nullptr);
      }
      if(folder->childCount() == 0) {
        delete folder;
      } else {
        folder->setExpanded(true);
        // a folder of frames, joints or bodies: an eye for all of them
        bool eyes = false;
        for(int i = 0; i < folder->childCount(); i++) {
          eyes = eyes || folder->child(i)->data(0, kVisibleRole).isValid();
        }
        if(eyes) {
          folder->setData(0, kVisibleRole, 0);
          folder->setToolTip(0, "the eye shows or hides all of these");
          eye_folders_.push_back(folder);
        }
      }
    } else if(value->is_list()) {
      // an object parameter holding arrays, as model_parameters
      auto* nested = value->get_data<shift::core::parameter::List>();
      if(HasObjects(nested, depth + 1)) {
        QTreeWidgetItem* nested_item = NewItem(
          item, nullptr, key, ObjectIcon(key, std::string()), kObjectItem);
        nested_item->setData(0, Qt::UserRole, -1);
        nested_item->setData(0, kObjectRole,
                             QVariant::fromValue(
                               reinterpret_cast<quintptr>(nested)));
        nested_item->setData(0, kInactiveRole, item->data(0, kInactiveRole));
        nested_item->setData(0, kPathRole,
                             PathKey(path ? &key_path : nullptr, nested_item));
        nested_item->setToolTip(
          0, QString::fromStdString(value->get_description()));
        if(path) {
          object_paths_[nested] = key_path;
        }
        AddObjectChildren(nested, nested_item, depth + 1,
                          path ? &key_path : nullptr);
      }
    }
  }
}

QTreeWidgetItem* shift::gui::Workspace::AddObjectItem(
  shift::core::parameter::List* object, const std::string& key,
  QTreeWidgetItem* parent, int depth, const std::vector<JsonStep>* path) {
  // virtual bodies are massless helpers generated for joints
  if(dynamic_cast<shift::core::body::Virtual*>(object)) {
    return nullptr;
  }
  const std::string name = StringParameter(object, "name");
  const std::string type = StringParameter(object, "type");
  std::string text = name;
  if(text.empty()) {
    text = key == "assemblies" ? "assembly" : (type.empty() ? key : type);
  } else if(!type.empty() && key != "assemblies" && key != "bodies") {
    text += " (" + type + ")";
  }
  const bool inactive =
    !object->is_active() || parent->data(0, kInactiveRole).toBool();

  // bodies, joints and the collision geometry of the fixed body have panels
  // of their own
  int item_type = kObjectItem;
  int index = -1;
  shift::core::Context* context = simulation_.get_context();
  if(auto* body = dynamic_cast<shift::core::body::Base*>(object)) {
    const auto& bodies = simulation_.get_bodies();
    auto found = std::find(bodies.begin(), bodies.end(), body);
    if(found != bodies.end()) {
      item_type = kBodyItem;
      index = static_cast<int>(found - bodies.begin());
    }
  } else if(auto* joint = dynamic_cast<shift::core::joint::Base*>(object)) {
    const auto& active = context->get_active_joints();
    auto found = std::find(active.begin(), active.end(), joint);
    if(found != active.end()) {
      item_type = kJointItem;
      index = static_cast<int>(found - active.begin());
    }
  } else if(auto* geometry =
              dynamic_cast<shift::core::collision_geometry::Base*>(object)) {
    const auto& fixed = context->get_fixed_collision_geometry();
    for(size_t i = 0; i < fixed.size(); i++) {
      if(fixed[i].get() == geometry) {
        item_type = kGeometryItem;
        index = static_cast<int>(i);
      }
    }
  }

  QTreeWidgetItem* item =
    NewItem(parent, nullptr, text,
            TerrainIcon(object) ? TerrainIcon(object) : ObjectIcon(key, type),
            item_type);
  item->setData(0, Qt::UserRole, index);
  item->setData(0, kObjectRole,
                QVariant::fromValue(reinterpret_cast<quintptr>(object)));
  item->setData(0, kInactiveRole, inactive);
  item->setData(0, kPathRole, PathKey(path, item));
  if(path) {
    object_paths_[object] = *path;
  }
  if(item_type == kJointItem) {
    joint_items_[index] = item;
  }
  // an eye to show a frame's axes, a joint's axis or a body's meshes
  EyeItem eye;
  eye.item = item;
  eye.path = item->data(0, kPathRole).toString();
  const char* eye_tip = nullptr;
  if(auto* frame = dynamic_cast<shift::core::Frame*>(object)) {
    if(FramePlace(*frame, simulation_, eye.body_index, eye.frame)) {
      eye.kind = EyeItem::kFrame;
      eye_tip = "the eye shows or hides the axes of the frame: x red, y "
                "green, z blue";
    }
  } else if(auto* joint = dynamic_cast<shift::core::joint::Base*>(object)) {
    if(JointLines(*joint, simulation_, eye.lines)) {
      eye.kind = EyeItem::kJoint;
      eye_tip = "the eye shows or hides the axis of the joint (a gear: of "
                "both gears), an arrow in its positive sense";
    }
  } else if(item_type == kBodyItem) {
    eye.kind = EyeItem::kBody;
    eye.body_index = index;
    eye_tip = "the eye shows or hides the body";
  } else if(auto* terrain =
              dynamic_cast<shift::core::terrain::Base*>(object)) {
    const int terrain_index = simulation_.get_terrain_index(terrain);
    const int particles_index = simulation_.get_particles_index(terrain);
    if(terrain_index >= 0) {
      eye.kind = EyeItem::kTerrain;
      eye.body_index = terrain_index;
      eye_tip = "the eye shows or hides the terrain";
    } else if(particles_index >= 0) {
      eye.kind = EyeItem::kSoil;
      eye.body_index = particles_index;
      eye_tip = "the eye shows or hides the soil's particles";
    }
  }
  if(eye_tip) {
    eye_items_.push_back(eye);
    item->setData(0, kVisibleRole, 0);
    if(item->toolTip(0).isEmpty()) {
      item->setToolTip(0, eye_tip);
    }
  }
  if(inactive) {
    item->setForeground(
      0, tree_widget_->palette().brush(QPalette::Disabled, QPalette::Text));
    item->setToolTip(0, "inactive: not part of the simulation");
  }
  AddObjectChildren(object, item, depth, path);
  // an assembly shows what it holds, and a terrain its SPH regions, each
  // with an eye; other objects show their own arrays (as the frames and
  // geometry of a body) when opened
  bool regions = false;
  for(int i = 0; key == "terrain" && i < item->childCount(); i++) {
    regions = regions || item->child(i)->data(0, kVisibleRole).isValid();
  }
  item->setExpanded(key == "assemblies" || regions);
  return item;
}

// ---------------------------------------------------------- parameters panel

static QString FormatNumber(double value) {
  return QString::number(value, 'g', 6);
}

static QString FormatNumbers(const double* values, int count) {
  QStringList list;
  for(int i = 0; i < count; i++) {
    list << FormatNumber(values[i]);
  }
  return "[" + list.join(", ") + "]";
}

/* a row of a matrix, given in column major order */
static QString FormatMatrixRow(const double* values, int rows, int columns,
                               int row) {
  QStringList list;
  for(int column = 0; column < columns; column++) {
    list << FormatNumber(values[column * rows + row]);
  }
  return "[" + list.join(", ") + "]";
}

/* roll, pitch and yaw of a rotation, R = Rz(yaw) Ry(pitch) Rx(roll), in
radians */
static void RollPitchYaw(const ksl_mat3x3_t& rotation, double rpy[3]) {
  ksl_vec3_t angles; // yaw, pitch, roll
  ksl_mat3x3_getEulerAnglesWithReference(&rotation, KSL_AXIS_ZYX, &angles,
                                         NULL);
  for(int i = 0; i < 3; i++) {
    rpy[i] = angles.at[2 - i];
  }
}

static ksl_mat3x3_t RotationOfRollPitchYaw(const double rpy[3]) {
  ksl_vec3_t angles = ksl_vec3(rpy[2], rpy[1], rpy[0]);
  ksl_mat3x3_t rotation;
  ksl_mat3x3_setFromEulerAngles(&rotation, KSL_AXIS_ZYX, &angles);
  return rotation;
}

/* the rotation of an orientation parameter: a rotation matrix or a
quaternion */
static bool IsOrientation(const shift::core::parameter::Value& value) {
  return value.get_value_type() == shift::core::parameter::Value::KSL_MAT3X3 ||
         value.get_value_type() ==
           shift::core::parameter::Value::KSL_QUATERNION;
}

static ksl_mat3x3_t OrientationOf(const shift::core::parameter::Value& value) {
  if(value.get_value_type() == shift::core::parameter::Value::KSL_QUATERNION) {
    ksl_quaternion_t quaternion = value.get<ksl_quaternion_t>();
    ksl_mat3x3_t rotation;
    ksl_quaternion_toMat3x3(&quaternion, &rotation);
    return rotation;
  }
  return value.get<ksl_mat3x3_t>();
}

static QString FormatRollPitchYaw(const ksl_mat3x3_t& rotation) {
  double rpy[3];
  RollPitchYaw(rotation, rpy);
  QStringList list;
  for(double angle : rpy) {
    const double degrees = angle * 180.0 / M_PI;
    // no -0.00
    list << QString::number(std::fabs(degrees) < 0.005 ? 0.0 : degrees, 'f',
                            2);
  }
  return "roll, pitch, yaw = [" + list.join(", ") + "]°";
}

/* the text of a value, and the rows below it of a value too long for one
line, as label and text */
static QString FormatValue(const shift::core::parameter::Value& value,
                           std::vector<std::pair<QString, QString>>& rows) {
  rows.clear();
  switch(value.get_value_type()) {
    case shift::core::parameter::Value::STRING:
      return QString::fromStdString(value.get<std::string>());
    case shift::core::parameter::Value::STRING_ARRAY: {
      QStringList list;
      for(const auto& entry : value.get<std::vector<std::string>>()) {
        list << "\"" + QString::fromStdString(entry) + "\"";
      }
      return "[" + list.join(", ") + "]";
    }
    case shift::core::parameter::Value::STRING_2DARRAY: {
      const auto& table = value.get<std::vector<std::vector<std::string>>>();
      for(size_t i = 0; i < table.size(); i++) {
        QStringList list;
        for(const auto& entry : table[i]) {
          list << "\"" + QString::fromStdString(entry) + "\"";
        }
        rows.emplace_back(QString("[%1]").arg(i), "[" + list.join(", ") + "]");
      }
      return QString("%1 rows").arg(table.size());
    }
    case shift::core::parameter::Value::INT:
      return QString::number(value.get<int>());
    case shift::core::parameter::Value::INT_ARRAY: {
      QStringList list;
      for(int entry : value.get<std::vector<int>>()) {
        list << QString::number(entry);
      }
      return "[" + list.join(", ") + "]";
    }
    case shift::core::parameter::Value::DOUBLE:
      return FormatNumber(value.get<double>());
    case shift::core::parameter::Value::DOUBLE_ARRAY: {
      const auto& array = value.get<std::vector<double>>();
      const int count = static_cast<int>(array.size());
      if(count <= 6) {
        return FormatNumbers(array.data(), count);
      }
      for(int i = 0; i < count; i += 6) {
        rows.emplace_back(QString("[%1]").arg(i),
                          FormatNumbers(array.data() + i, std::min(6, count - i)));
      }
      return QString("%1 values").arg(count);
    }
    case shift::core::parameter::Value::KSL_VEC3:
      return FormatNumbers(value.get<ksl_vec3_t>().at, 3);
    case shift::core::parameter::Value::KSL_VEC4:
      return FormatNumbers(value.get<ksl_vec4_t>().at, 4);
    case shift::core::parameter::Value::KSL_QUATERNION:
      rows.emplace_back("x, y, z, w",
                        FormatNumbers(value.get<ksl_quaternion_t>().at, 4));
      return FormatRollPitchYaw(OrientationOf(value));
    case shift::core::parameter::Value::KSL_SCREW: {
      const ksl_screw_t& screw = value.get<ksl_screw_t>();
      rows.emplace_back("lin", FormatNumbers(screw.lin.at, 3));
      rows.emplace_back("ang", FormatNumbers(screw.ang.at, 3));
      return FormatNumbers(screw.at, 6);
    }
    case shift::core::parameter::Value::KSL_COSCREW: {
      const ksl_coscrew_t& coscrew = value.get<ksl_coscrew_t>();
      rows.emplace_back("lin", FormatNumbers(coscrew.lin.at, 3));
      rows.emplace_back("ang", FormatNumbers(coscrew.ang.at, 3));
      return FormatNumbers(coscrew.at, 6);
    }
    case shift::core::parameter::Value::KSL_INERTIA: {
      const ksl_inertia_t& inertia = value.get<ksl_inertia_t>();
      rows.emplace_back("m", FormatNumber(inertia.m));
      rows.emplace_back("m t", FormatNumbers(inertia.mt.at, 3));
      rows.emplace_back("Ixx, Iyy, Izz", FormatNumbers(&inertia.Ixx, 3));
      rows.emplace_back("Ixy, Iyz, Izx", FormatNumbers(&inertia.Ixy, 3));
      return "m = " + FormatNumber(inertia.m);
    }
    case shift::core::parameter::Value::KSL_MAT3X3: {
      const ksl_mat3x3_t& matrix = value.get<ksl_mat3x3_t>();
      for(int row = 0; row < 3; row++) {
        rows.emplace_back(QString("row %1").arg(row),
                          FormatMatrixRow(matrix.as_array, 3, 3, row));
      }
      return FormatRollPitchYaw(matrix);
    }
    case shift::core::parameter::Value::KSL_MAT4X4: {
      const ksl_mat4x4_t& matrix = value.get<ksl_mat4x4_t>();
      for(int row = 0; row < 4; row++) {
        rows.emplace_back(QString("row %1").arg(row),
                          FormatMatrixRow(matrix.as_array, 4, 4, row));
      }
      return "4 × 4";
    }
    case shift::core::parameter::Value::KSL_EULERANGLES: {
      const ksl_eulerangles_t& angles = value.get<ksl_eulerangles_t>();
      QString axes;
      if(angles.axis >= KSL_AXIS_XYZ && angles.axis < KSL_AXIS_INVALID) {
        const ksl_vec3i_t axis = ksl_axis_getVector(angles.axis);
        for(int i = 0; i < 3; i++) {
          axes += QChar('X' + axis.at[i]);
        }
      }
      return FormatNumbers(angles.angles.at, 3) + " rad, " + axes;
    }
    case shift::core::parameter::Value::KSL_SE3: {
      const ksl_SE3_t& pose = value.get<ksl_SE3_t>();
      rows.emplace_back("t", FormatNumbers(pose.t.at, 3));
      for(int row = 0; row < 3; row++) {
        rows.emplace_back(QString("R row %1").arg(row),
                          FormatMatrixRow(pose.R.as_array, 3, 3, row));
      }
      return "t = " + FormatNumbers(pose.t.at, 3);
    }
    case shift::core::parameter::Value::BOOLEAN:
      return value.get<bool>() ? "true" : "false";
    case shift::core::parameter::Value::PARAMETER_LIST:
    case shift::core::parameter::Value::PARAMETER_ARRAY:
      break;
  }
  return QString();
}

static Json::Value JsonNumbers(const double* values, int count) {
  Json::Value array(Json::arrayValue);
  for(int i = 0; i < count; i++) {
    array.append(values[i]);
  }
  return array;
}

/* the rows of a matrix in column major order, as the model file has them */
static Json::Value JsonMatrix(const double* values, int size) {
  Json::Value matrix(Json::arrayValue);
  for(int row = 0; row < size; row++) {
    Json::Value json_row(Json::arrayValue);
    for(int column = 0; column < size; column++) {
      json_row.append(values[column * size + row]);
    }
    matrix.append(json_row);
  }
  return matrix;
}

/* a value in the form the model file gives it, see Value::ReadJSON */
static Json::Value ValueToJson(const shift::core::parameter::Value& value) {
  switch(value.get_value_type()) {
    case shift::core::parameter::Value::STRING:
      return Json::Value(value.get<std::string>());
    case shift::core::parameter::Value::STRING_ARRAY: {
      Json::Value array(Json::arrayValue);
      for(const auto& entry : value.get<std::vector<std::string>>()) {
        array.append(entry);
      }
      return array;
    }
    case shift::core::parameter::Value::STRING_2DARRAY: {
      Json::Value table(Json::arrayValue);
      for(const auto& row : value.get<std::vector<std::vector<std::string>>>()) {
        Json::Value json_row(Json::arrayValue);
        for(const auto& entry : row) {
          json_row.append(entry);
        }
        table.append(json_row);
      }
      return table;
    }
    case shift::core::parameter::Value::INT:
      return Json::Value(value.get<int>());
    case shift::core::parameter::Value::INT_ARRAY: {
      Json::Value array(Json::arrayValue);
      for(int entry : value.get<std::vector<int>>()) {
        array.append(entry);
      }
      return array;
    }
    case shift::core::parameter::Value::DOUBLE:
      return Json::Value(value.get<double>());
    case shift::core::parameter::Value::DOUBLE_ARRAY: {
      const auto& array = value.get<std::vector<double>>();
      return JsonNumbers(array.data(), static_cast<int>(array.size()));
    }
    case shift::core::parameter::Value::KSL_VEC3:
      return JsonNumbers(value.get<ksl_vec3_t>().at, 3);
    case shift::core::parameter::Value::KSL_VEC4:
      return JsonNumbers(value.get<ksl_vec4_t>().at, 4);
    case shift::core::parameter::Value::KSL_QUATERNION:
      return JsonNumbers(value.get<ksl_quaternion_t>().at, 4);
    case shift::core::parameter::Value::KSL_SCREW:
      return JsonNumbers(value.get<ksl_screw_t>().at, 6);
    case shift::core::parameter::Value::KSL_COSCREW:
      return JsonNumbers(value.get<ksl_coscrew_t>().at, 6);
    case shift::core::parameter::Value::KSL_INERTIA: {
      const ksl_inertia_t& inertia = value.get<ksl_inertia_t>();
      Json::Value object(Json::objectValue);
      object["mass"] = inertia.m;
      object["Ixx"] = inertia.Ixx;
      object["Iyy"] = inertia.Iyy;
      object["Izz"] = inertia.Izz;
      object["Ixy"] = inertia.Ixy;
      object["Iyz"] = inertia.Iyz;
      object["Izx"] = inertia.Izx;
      return object;
    }
    case shift::core::parameter::Value::KSL_MAT3X3:
      return JsonMatrix(value.get<ksl_mat3x3_t>().as_array, 3);
    case shift::core::parameter::Value::KSL_MAT4X4:
      return JsonMatrix(value.get<ksl_mat4x4_t>().as_array, 4);
    case shift::core::parameter::Value::KSL_EULERANGLES: {
      Json::Value object(Json::objectValue);
      object["angles"] = JsonNumbers(value.get<ksl_eulerangles_t>().angles.at, 3);
      return object;
    }
    case shift::core::parameter::Value::KSL_SE3: {
      Json::Value object(Json::objectValue);
      object["R"] = JsonMatrix(value.get<ksl_SE3_t>().R.as_array, 3);
      return object;
    }
    case shift::core::parameter::Value::BOOLEAN:
      return Json::Value(value.get<bool>());
    case shift::core::parameter::Value::PARAMETER_LIST:
    case shift::core::parameter::Value::PARAMETER_ARRAY:
      break;
  }
  return Json::Value();
}

/* whether json is a number, or a list, a list of lists or an object of
numbers: edited a number at a time (a list of any length may be empty) */
static bool IsNumberShape(const Json::Value& json, bool any_length) {
  if(json.isNumeric()) {
    return true;
  }
  if(json.isArray() && json.empty()) {
    return any_length;
  }
  if(json.isArray()) {
    // the rows of a matrix, or the numbers of a list
    bool rows = true;
    bool numbers = true;
    for(const Json::Value& element : json) {
      numbers = numbers && element.isNumeric();
      bool row = element.isArray() && !element.empty();
      for(const Json::Value& entry : element) {
        row = row && entry.isNumeric();
      }
      rows = rows && row;
    }
    return numbers || rows;
  }
  if(json.isObject() && !json.empty()) {
    for(const std::string& key : json.getMemberNames()) {
      if(!json[key].isNumeric()) {
        return false;
      }
    }
    return true;
  }
  return false;
}

/* json, a list of numbers the model file gives (or none), if a parameter
of rows rows (-1: any number, at least one) of columns numbers each (-1:
any number; 1: a number or a row of one) reads it
(parameter::Value::ReadJSON_DOUBLE_ARRAY); or else zeros, as many as it
takes */
static Json::Value ListTemplate(const Json::Value& json, int rows,
                                int columns) {
  auto is_row = [columns](const Json::Value& row) {
    if(!row.isArray() || row.empty() ||
       (columns > 0 && static_cast<int>(row.size()) != columns)) {
      return false;
    }
    for(const Json::Value& entry : row) {
      if(!entry.isNumeric()) {
        return false;
      }
    }
    return true;
  };
  bool fits = json.isArray() && !json.empty() &&
              (rows < 0 || static_cast<int>(json.size()) == rows);
  if(fits && json[0].isArray()) {
    // rows, as long as each other
    for(const Json::Value& row : json) {
      fits = fits && is_row(row) && row.size() == json[0].size();
    }
  } else if(fits) {
    // numbers, one to a row: not for rows of a fixed number of columns
    fits = columns <= 1 || rows < 0;
    for(const Json::Value& entry : json) {
      fits = fits && entry.isNumeric();
    }
  }
  if(fits) {
    return json;
  }
  Json::Value zeros(Json::arrayValue);
  const int count = rows > 0 ? rows : 1;
  for(int i = 0; i < count; i++) {
    if(columns > 1) {
      Json::Value row(Json::arrayValue);
      for(int j = 0; j < columns; j++) {
        row.append(0);
      }
      zeros.append(row);
    } else {
      zeros.append(0);
    }
  }
  return zeros;
}

/* the numbers of json, in order: by index, row by row, by key */
static void NumberLeaves(Json::Value& json, std::vector<Json::Value*>& leaves) {
  if(json.isNumeric()) {
    leaves.push_back(&json);
  } else if(json.isArray()) {
    for(Json::Value& element : json) {
      NumberLeaves(element, leaves);
    }
  } else if(json.isObject()) {
    for(const std::string& key : json.getMemberNames()) {
      NumberLeaves(json[key], leaves);
    }
  }
}

/* a rotation in the form of given, the orientation as the model file gives
it: a quaternion [x, y, z, w], Euler angles {"angles": [...], "axes": [...]}
about the same axes, or a 3x3 matrix row by row (also if the file gives
none, unless the parameter is a quaternion) */
static Json::Value OrientationToJson(
  ksl_mat3x3_t rotation, shift::core::parameter::Value::ValueType type,
  const Json::Value* given) {
  const bool quaternion =
    given ? given->isArray() && given->size() == 4 && (*given)[0].isNumeric()
          : type == shift::core::parameter::Value::KSL_QUATERNION;
  if(quaternion) {
    ksl_quaternion_t q;
    ksl_mat3x3_toQuaternion(&rotation, &q);
    return JsonNumbers(q.at, 4);
  }
  if(given && given->isObject() && given->isMember("angles")) {
    Json::Value euler = *given;
    ksl_vec3i_t axes = {{0, 1, 2}};
    if(given->isMember("axes") && (*given)["axes"].isArray() &&
       (*given)["axes"].size() == 3) {
      for(int i = 0; i < 3; i++) {
        const Json::Value& axis = (*given)["axes"][i];
        axes.at[i] = axis.isString() ? axis.asString()[0] - 'x'
                                     : axis.asInt();
      }
    }
    ksl_vec3_t angles;
    ksl_mat3x3_getEulerAnglesWithReference(
      &rotation, ksl_axis_getEulerAngles(axes), &angles, NULL);
    euler["angles"] = JsonNumbers(angles.at, 3);
    return euler;
  }
  return JsonMatrix(rotation.as_array, 3);
}

/* show a value in its row, with the rows below it of a long value */
static void SetRowValue(QTreeWidgetItem* row,
                        const shift::core::parameter::Value& value) {
  std::vector<std::pair<QString, QString>> rows;
  row->setText(1, FormatValue(value, rows));
  while(row->childCount() > static_cast<int>(rows.size())) {
    delete row->takeChild(row->childCount() - 1);
  }
  for(size_t i = 0; i < rows.size(); i++) {
    QTreeWidgetItem* child = static_cast<int>(i) < row->childCount()
                               ? row->child(static_cast<int>(i))
                               : new QTreeWidgetItem(row);
    child->setText(0, rows[i].first);
    child->setText(1, rows[i].second);
    child->setForeground(0, row->foreground(0));
    child->setForeground(1, row->foreground(1));
  }
}

void shift::gui::Workspace::ShowParameters(
  shift::core::parameter::List* object, const QString& title) {
  auto& panel = parameter_panel_;
  panel.tree->clear();
  panel.rows.clear();
  panel.editing_row = -1;
  panel.editor->setVisible(false);
  panel.selected = object;
  if(!object) {
    panel.group_box->setVisible(false);
    return;
  }
  panel.title->setText(title);
  AddParameterRows(object, nullptr, 0, FindObjectPath(object));
  panel.group_box->setVisible(true);
}

void shift::gui::Workspace::AddParameterRows(
  shift::core::parameter::List* object, QTreeWidgetItem* parent, int depth,
  const std::vector<JsonStep>* path) {
  auto& panel = parameter_panel_;
  if(depth > 32) {
    return;
  }
  const QBrush default_brush =
    panel.tree->palette().brush(QPalette::Disabled, QPalette::Text);
  // the object as the file gives it
  const Json::Value* json = path ? JsonAt(model_json_, *path) : nullptr;

  // keys that share their data are aliases of one value (as "R",
  // "rotation" and "quaternion" of a frame): one row shows them, under the
  // key the file gives, else the plainest of them
  std::map<const void*, std::vector<std::string>> aliases;
  for(const auto& parameter : object->get_parameters()) {
    if(parameter.second.has_data()) {
      aliases[parameter.second.get_address()].push_back(parameter.first);
    }
  }
  std::set<const void*> shown;
  for(const auto& parameter : object->get_parameters()) {
    shift::core::parameter::Value* value = object->Find(parameter.first);
    if(!value || !value->has_data() ||
       !shown.insert(value->get_address()).second) {
      continue;
    }
    std::vector<std::string> keys = aliases[value->get_address()];
    auto rank = [&](const std::string& key) {
      const bool in_file = json && json->isObject() && json->isMember(key);
      return std::make_tuple(!in_file,
                             object->Find(key)->maps_to_other_type(),
                             key.size(), key);
    };
    std::sort(keys.begin(), keys.end(),
              [&](const std::string& a, const std::string& b) {
                return rank(a) < rank(b);
              });
    const std::string& key = keys.front();
    value = object->Find(key);

    QTreeWidgetItem* row = parent ? new QTreeWidgetItem(parent)
                                  : new QTreeWidgetItem(panel.tree);
    row->setText(0, QString::fromStdString(key));
    QString tooltip = QString::fromStdString(value->get_description());
    if(keys.size() > 1) {
      QStringList others;
      for(size_t i = 1; i < keys.size(); i++) {
        others << QString::fromStdString(keys[i]);
      }
      tooltip += "\n(also given as " + others.join(", ") + ")";
    }
    if(value->is_required()) {
      tooltip += "\n(required)";
    }
    if(value->is_runtime()) {
      tooltip += "\n(may change while the model runs)";
    }
    std::vector<JsonStep> key_path;
    if(path) {
      key_path = *path;
      key_path.push_back({key, -1});
    }
    if(value->is_array()) {
      auto* array = value->get_data<shift::core::parameter::ArrayBase>();
      const size_t size = array ? array->get_size() : 0;
      row->setText(1, size == 0 ? QString("none")
                                : QString("%1 in the model tree").arg(size));
    } else if(value->is_list()) {
      auto* nested = value->get_data<shift::core::parameter::List>();
      if(HasObjects(nested, depth + 1)) {
        row->setText(1, "in the model tree");
      } else if(nested) {
        AddParameterRows(nested, row, depth + 1, path ? &key_path : nullptr);
      }
    } else {
      bool from_file = false;
      for(const auto& alias : keys) {
        from_file = from_file || object->Find(alias)->is_loaded_from_file();
      }
      const bool no_effect = (key == "x" || key == "y") &&
                             ExtentHasNoEffect(object,
                                               simulation_.get_context());
      if(!from_file || no_effect) {
        row->setForeground(0, default_brush);
        row->setForeground(1, default_brush);
      }
      if(no_effect) {
        tooltip += "\n(no effect on a heightmap without regions or "
                   "scenery: its size is that of its map, times x_scale "
                   "and y_scale)";
      } else if(!from_file) {
        // a default, not given in the model file
        tooltip += "\n(default: not in the model file)";
      }
      SetRowValue(row, *value);
      row->setData(0, Qt::UserRole, static_cast<int>(panel.rows.size()));
      ParameterRow parameter_row;
      parameter_row.item = row;
      parameter_row.value = value;
      parameter_row.keys = keys;
      parameter_row.no_effect = no_effect;
      parameter_row.in_file = path != nullptr;
      if(path) {
        parameter_row.path = *path;
      }
      panel.rows.push_back(parameter_row);
    }
    tooltip = tooltip.trimmed();
    row->setToolTip(0, tooltip);
    row->setToolTip(1, tooltip);
  }
}

void shift::gui::Workspace::UpdateParameterPanel() {
  auto& panel = parameter_panel_;
  if(!panel.selected || !simulation_.is_loaded()) {
    return;
  }
  const bool computing = simulation_.is_computing();
  for(const ParameterRow& row : panel.rows) {
    if(!computing || row.value->is_runtime()) {
      SetRowValue(row.item, *row.value);
    }
  }
}

// ---------------------------------------------------------- parameter editor

void shift::gui::Workspace::SelectParameterRow() {
  auto& panel = parameter_panel_;
  panel.editing_row = -1;
  panel.editor->setVisible(false);
  QTreeWidgetItem* item = panel.tree->currentItem();
  // the rows below a long value edit it
  while(item && !item->data(0, Qt::UserRole).isValid()) {
    item = item->parent();
  }
  if(!item || !simulation_.is_loaded()) {
    return;
  }
  const int index = item->data(0, Qt::UserRole).toInt();
  if(index < 0 || index >= static_cast<int>(panel.rows.size())) {
    return;
  }
  panel.editing_row = index;
  const ParameterRow& row = panel.rows[index];
  const shift::core::parameter::Value& value = *row.value;

  // new fields for the value
  QHBoxLayout* layout = ClearEditorFields();
  const auto type = value.get_value_type();
  // the value as JSON, as the file gives it if it does
  std::vector<JsonStep> key_path = row.path;
  key_path.push_back({row.keys.front(), -1});
  const Json::Value* given =
    row.in_file ? JsonAt(model_json_, key_path) : nullptr;
  Json::Value json = given ? *given : ValueToJson(value);
  // a list of numbers: as long as the parameter takes, any length only if
  // it takes any
  const bool list = type == shift::core::parameter::Value::INT_ARRAY ||
                    type == shift::core::parameter::Value::DOUBLE_ARRAY;
  const bool number_list = list && value.get_row_dim() < 0;
  if(list) {
    json = ListTemplate(json, value.get_row_dim(), value.get_column_dim());
  }
  if(type == shift::core::parameter::Value::BOOLEAN) {
    panel.combo_box = new QComboBox;
    panel.combo_box->addItems({"false", "true"});
    panel.combo_box->setCurrentIndex(value.get<bool>() ? 1 : 0);
    layout->addWidget(panel.combo_box);
  } else if(type == shift::core::parameter::Value::STRING &&
            !value.get_valid_string_values().empty()) {
    panel.combo_box = new QComboBox;
    for(const auto& option : value.get_valid_string_values()) {
      panel.combo_box->addItem(QString::fromStdString(option));
    }
    // a value the file gives that is not one of them is kept, first
    const QString current = QString::fromStdString(value.get<std::string>());
    if(panel.combo_box->findText(current) < 0) {
      panel.combo_box->insertItem(0, current);
    }
    panel.combo_box->setCurrentText(current);
    layout->addWidget(panel.combo_box);
  } else if(IsOrientation(value)) {
    double rpy[3];
    RollPitchYaw(OrientationOf(value), rpy);
    const char* names[3] = {"roll", "pitch", "yaw"};
    for(int i = 0; i < 3; i++) {
      layout->addWidget(new QLabel(names[i]));
      panel.angles[i] = new QDoubleSpinBox;
      panel.angles[i]->setRange(i == 1 ? -90.0 : -180.0, i == 1 ? 90.0 : 180.0);
      panel.angles[i]->setDecimals(3);
      panel.angles[i]->setSuffix("°");
      panel.angles[i]->setWrapping(i != 1);
      panel.angles[i]->setValue(rpy[i] * 180.0 / M_PI);
      panel.angles[i]->setToolTip(
        "R = Rz(yaw) Ry(pitch) Rx(roll), in degrees");
      layout->addWidget(panel.angles[i], 1);
    }
  } else if(type != shift::core::parameter::Value::STRING &&
            IsNumberShape(json, number_list)) {
    // a field for each number, in the form the file gives the value in
    panel.number_shape = json;
    panel.number_list = number_list;
    BuildNumberFields(type == shift::core::parameter::Value::INT ||
                      type == shift::core::parameter::Value::INT_ARRAY);
  } else {
    panel.line_edit = new QLineEdit;
    QString text;
    if(type == shift::core::parameter::Value::STRING) {
      text = QString::fromStdString(value.get<std::string>());
    } else {
      Json::StreamWriterBuilder builder;
      builder.settings_["indentation"] = "";
      text = QString::fromStdString(Json::writeString(builder, json));
      panel.line_edit->setToolTip("the value as JSON, as in the model file");
    }
    panel.line_edit->setText(text);
    connect(panel.line_edit, &QLineEdit::returnPressed, this,
            &Workspace::ApplyParameterEdit);
    layout->addWidget(panel.line_edit);
  }

  panel.editor_key->setText(QString::fromStdString(row.keys.front()));
  QString note;
  bool editable = true;
  if(row.no_effect) {
    note = "no effect on a heightmap without regions or scenery: its size "
           "is that of its map, times x_scale and y_scale";
    editable = false;
  } else if(value.is_runtime()) {
    note = "applies at once, also while the model runs";
  } else if(!row.in_file) {
    note = "made when the model loads, not read from the model file: it "
           "cannot be edited";
    editable = false;
  } else {
    note = "read when the model loads: applying loads the model again";
    if(simulation_.has_results() || simulation_.is_computing()) {
      note += ", dropping the computed results";
    }
  }
  panel.editor_note->setText(note);
  panel.editor_note->setStyleSheet(QString());
  panel.editor_fields->setEnabled(editable);
  panel.apply_button->setEnabled(editable);
  panel.editor->setVisible(true);
}

QHBoxLayout* shift::gui::Workspace::ClearEditorFields() {
  auto& panel = parameter_panel_;
  // later: an Apply or a button of the fields may be what empties them
  for(QWidget* widget : panel.editor_fields->findChildren<QWidget*>(
        QString(), Qt::FindDirectChildrenOnly)) {
    widget->hide();
    widget->setParent(nullptr);
    widget->deleteLater();
  }
  delete panel.editor_fields->layout();
  auto* layout = new QHBoxLayout(panel.editor_fields);
  layout->setContentsMargins(0, 0, 0, 0);
  panel.line_edit = nullptr;
  panel.combo_box = nullptr;
  for(auto& angle : panel.angles) {
    angle = nullptr;
  }
  panel.numbers.clear();
  panel.number_list = false;
  return layout;
}

void shift::gui::Workspace::BuildNumberFields(bool integers) {
  auto& panel = parameter_panel_;
  const bool list = panel.number_list;
  QHBoxLayout* layout = ClearEditorFields();
  panel.number_list = list;
  const Json::Value& shape = panel.number_shape;

  // a field for a number, in the order of NumberLeaves
  auto field = [this, &panel, integers](const Json::Value& number,
                                        const QString& tip) {
    QAbstractSpinBox* box;
    if(integers) {
      auto* spin = new IntegerSpinBox;
      spin->setValue(number.asInt());
      spin->on_return = [this] { ApplyParameterEdit(); };
      box = spin;
    } else {
      auto* spin = new NumberSpinBox;
      spin->setValue(number.asDouble());
      spin->on_return = [this] { ApplyParameterEdit(); };
      box = spin;
    }
    box->setToolTip(tip);
    box->setMinimumWidth(60);
    panel.numbers.push_back(box);
    return box;
  };

  if(shape.isNumeric()) {
    layout->addWidget(field(shape, QString()), 1);
  } else if(shape.isArray() && !shape.empty() && shape[0].isArray()) {
    // a matrix, row by row
    auto* grid_widget = new QWidget;
    auto* grid = new QGridLayout(grid_widget);
    grid->setContentsMargins(0, 0, 0, 0);
    grid->setSpacing(2);
    for(Json::ArrayIndex r = 0; r < shape.size(); r++) {
      for(Json::ArrayIndex c = 0; c < shape[r].size(); c++) {
        grid->addWidget(field(shape[r][c],
                              QString("row %1, column %2").arg(r).arg(c)),
                        int(r), int(c));
      }
    }
    layout->addWidget(grid_widget, 1);
  } else if(shape.isArray()) {
    for(Json::ArrayIndex i = 0; i < shape.size(); i++) {
      layout->addWidget(field(shape[i], QString("element %1").arg(i)), 1);
    }
  } else if(shape.isObject()) {
    // each number by its key, three to a row
    auto* grid_widget = new QWidget;
    auto* grid = new QGridLayout(grid_widget);
    grid->setContentsMargins(0, 0, 0, 0);
    grid->setSpacing(2);
    int k = 0;
    for(const std::string& key : shape.getMemberNames()) {
      const QString name = QString::fromStdString(key);
      grid->addWidget(new QLabel(name), k / 3, 2 * (k % 3));
      grid->addWidget(field(shape[key], name), k / 3, 2 * (k % 3) + 1);
      grid->setColumnStretch(2 * (k % 3) + 1, 1);
      k++;
    }
    layout->addWidget(grid_widget, 1);
  }

  if(panel.number_list) {
    // a list of any length: add a number after the last, or remove the last
    auto* add = new QToolButton;
    add->setText("+");
    add->setToolTip("add a number at the end");
    auto* remove = new QToolButton;
    remove->setText("\u2212");
    remove->setToolTip("remove the last number");
    remove->setEnabled(shape.isArray() && shape.size() > 1);
    connect(add, &QToolButton::clicked, this, [this, integers] {
      Json::Value json = NumberFieldsJson();
      // a copy of the last number, or row
      json.append(json.empty() ? Json::Value(0) : json[json.size() - 1]);
      parameter_panel_.number_shape = json;
      BuildNumberFields(integers);
    });
    connect(remove, &QToolButton::clicked, this, [this, integers] {
      Json::Value json = NumberFieldsJson();
      if(json.size() > 1) { // the model file needs one at least
        json.resize(json.size() - 1);
      }
      parameter_panel_.number_shape = json;
      BuildNumberFields(integers);
    });
    layout->addWidget(add);
    layout->addWidget(remove);
  }
}

Json::Value shift::gui::Workspace::NumberFieldsJson() const {
  const auto& panel = parameter_panel_;
  Json::Value json = panel.number_shape;
  if(panel.number_list && !json.isArray()) {
    json = Json::Value(Json::arrayValue);
  }
  std::vector<Json::Value*> leaves;
  NumberLeaves(json, leaves);
  for(size_t i = 0; i < leaves.size() && i < panel.numbers.size(); i++) {
    if(auto* integer = dynamic_cast<IntegerSpinBox*>(panel.numbers[i])) {
      *leaves[i] = Json::Value(integer->value());
    } else if(auto* number = dynamic_cast<NumberSpinBox*>(panel.numbers[i])) {
      // a whole number the file gives as one stays one: [0, 0, 1]
      const double value = number->value();
      const bool whole = (leaves[i]->type() == Json::intValue ||
                          leaves[i]->type() == Json::uintValue) &&
                         std::floor(value) == value &&
                         std::fabs(value) < 2147483647.0;
      *leaves[i] = whole ? Json::Value(int(value)) : Json::Value(value);
    }
  }
  return json;
}

void shift::gui::Workspace::ApplyParameterEdit() {
  auto& panel = parameter_panel_;
  if(panel.editing_row < 0 ||
     panel.editing_row >= static_cast<int>(panel.rows.size()) ||
     !simulation_.is_loaded()) {
    return;
  }
  const ParameterRow row = panel.rows[panel.editing_row];
  shift::core::parameter::Value& value = *row.value;
  const auto type = value.get_value_type();
  auto fail = [&panel](const QString& message) {
    panel.editor_note->setText(message);
    panel.editor_note->setStyleSheet("color: #c0392b");
  };

  // the new value, in the form of the model file
  Json::Value json;
  if(panel.combo_box) {
    json = type == shift::core::parameter::Value::BOOLEAN
             ? Json::Value(panel.combo_box->currentIndex() == 1)
             : Json::Value(panel.combo_box->currentText().toStdString());
  } else if(panel.angles[0]) {
    double rpy[3];
    for(int i = 0; i < 3; i++) {
      rpy[i] = panel.angles[i]->value() * M_PI / 180.0;
    }
    // in the form the file gives the orientation in, under its key
    std::vector<JsonStep> key_path = row.path;
    key_path.push_back({row.keys.front(), -1});
    const Json::Value* given =
      row.in_file ? JsonAt(model_json_, key_path) : nullptr;
    json = OrientationToJson(RotationOfRollPitchYaw(rpy), type, given);
  } else if(!panel.numbers.empty() || panel.number_list) {
    json = NumberFieldsJson();
  } else if(panel.line_edit) {
    const QString text = panel.line_edit->text().trimmed();
    bool ok = true;
    if(type == shift::core::parameter::Value::STRING) {
      json = Json::Value(text.toStdString());
    } else if(type == shift::core::parameter::Value::DOUBLE) {
      json = Json::Value(text.toDouble(&ok));
    } else if(type == shift::core::parameter::Value::INT) {
      json = Json::Value(text.toInt(&ok));
    } else {
      Json::CharReaderBuilder builder;
      std::string errors;
      std::istringstream in(text.toStdString());
      ok = Json::parseFromStream(builder, in, &json, &errors);
    }
    if(!ok) {
      fail("not a valid value");
      return;
    }
  }

  // an axis of no length has no direction
  if(row.keys.front() == "axis" && json.isArray()) {
    double length = 0.0;
    for(const Json::Value& element : json) {
      length += element.isNumeric() ? element.asDouble() * element.asDouble()
                                    : 0.0;
    }
    if(!(length > 0.0)) {
      fail("an axis needs a length above 0");
      return;
    }
  }

  if(value.is_runtime()) {
    // set at once, through the parameter's own reader
    try {
      value.ReadJSON(json);
    } catch(std::exception& e) {
      fail(QString::fromStdString(e.what()));
      return;
    }
    if(row.in_file) {
      SetJsonParameter(row, json);
      model_edited_ = true;
      UpdateWindowTitle();
    }
    UpdateParameterPanel();
    // what is drawn of it (a flexible body's yield strength)
    viewport_->update();
    return;
  }
  if(!row.in_file) {
    return;
  }
  if((simulation_.has_results() || simulation_.is_computing()) &&
     QMessageBox::question(
       this, "Apply edit",
       QString("%1 is read when the model loads. Applying it loads the model "
               "again and drops the computed results. Apply?")
         .arg(QString::fromStdString(row.keys.front()))) != QMessageBox::Yes) {
    return;
  }
  // the run settings of the Simulation tab are kept, unless the edit is of
  // the model parameters
  const bool keep_run = row.path.empty() || row.path.front().key != "model_parameters";
  const double end_time = simulation_.get_end_time();
  const double time_step = simulation_.get_time_step();
  const Json::Value previous = model_json_;
  SetJsonParameter(row, json);
  QString error;
  if(!ReloadModel(previous, error)) {
    // the model is as it was, with the parameter selected again
    fail("not applied: " + error.section('\n', 1).trimmed());
    return;
  }
  if(keep_run) {
    simulation_.set_end_time(end_time);
    simulation_.set_time_step(time_step);
    LoadModelParameters();
  }
}

void shift::gui::Workspace::SetJsonParameter(const ParameterRow& row,
                                             const Json::Value& json) {
  Json::Value* object = &model_json_;
  for(const JsonStep& step : row.path) {
    if(step.index >= 0) {
      object = &(*object)[step.index];
    } else {
      object = &(*object)[step.key]; // made if the file has none
    }
  }
  // the value replaces whichever of its keys the file gave
  for(const auto& key : row.keys) {
    object->removeMember(key);
  }
  (*object)[row.keys.front()] = json;
}

void shift::gui::Workspace::UpdateTree() {
  UpdateParameterPanel();
  if(joint_items_.empty() || !simulation_.is_loaded()) {
    return;
  }
  const auto& joints = simulation_.get_context()->get_active_joints();
  const auto& mobility = simulation_.get_context()->get_mobility_numbers();
  for(size_t i = 0; i < joint_items_.size() && i < joints.size(); i++) {
    QTreeWidgetItem* item = joint_items_[i];
    if(!item) {
      continue;
    }
    shift::core::joint::Base* joint = joints[i];
    if(joint->get_dq_count() == 1) {
      item->setText(1, Number(simulation_.get_shown_q(joint->get_q_index())));
      const int dq_index = joint->get_dq_index();
      item->setText(2, Number(joint->get_substructure() &&
                                  dq_index < static_cast<int>(mobility.size())
                                ? mobility[dq_index]
                                : 1.0,
                              3));
    } else {
      item->setText(1, QString());
      item->setText(2, QString());
    }
  }
  tree_dirty_ = false;
}

void shift::gui::Workspace::SelectTreeItem() {
  joint_panel_.group_box->setVisible(false);
  body_panel_.group_box->setVisible(false);
  geometry_panel_.group_box->setVisible(false);
  joint_panel_.selected_joint = nullptr;
  body_panel_.selected_body = -1;
  geometry_panel_.selected = nullptr;
  ClearSliders();
  ShowParameters(nullptr, QString());

  const auto items = tree_widget_->selectedItems();
  if(items.isEmpty() || !simulation_.is_loaded()) {
    return;
  }
  QTreeWidgetItem* item = items.front();
  const int index = item->data(0, Qt::UserRole).toInt();
  ShowParameters(ItemObject(item), item->text(0));
  if(index < 0) {
    return; // an object without a panel of its own
  }

  if(item->type() == kJointItem) {
    shift::core::joint::Base* joint =
      simulation_.get_context()->get_active_joints()[index];
    joint_panel_.selected_joint = joint;
    joint_panel_.title->setText(QString::fromStdString(joint->get_name()));
    joint_panel_.group_box->setVisible(true);
    SetSliders(joint);
    UpdateJointPanel();
  } else if(item->type() == kBodyItem) {
    body_panel_.selected_body = index;
    body_panel_.title->setText(QString::fromStdString(
      simulation_.get_bodies()[index]->get_name()));
    const auto flex_bodies = simulation_.get_flex_bodies();
    const bool flex = std::find(flex_bodies.begin(), flex_bodies.end(),
                                index) != flex_bodies.end();
    body_panel_.modes->setVisible(flex && !simulation_.is_cable_body(index));
    body_panel_.mesh_surface->setVisible(flex);
    body_panel_.mesh_edges->setVisible(flex);
    body_panel_.constrained_nodes->setVisible(flex);
    body_panel_.stresses->setVisible(flex && simulation_.has_flex_stresses(index));
    UpdateMeshFields();
    {
      const QString name = QString::fromStdString(
        simulation_.get_bodies()[index]->get_name());
      const QSignalBlocker block_surface(body_panel_.mesh_surface);
      const QSignalBlocker block_edges(body_panel_.mesh_edges);
      const QSignalBlocker block_nodes(body_panel_.constrained_nodes);
      const QSignalBlocker block_stresses(body_panel_.stresses);
      body_panel_.stresses->setChecked(flex_stress_bodies_.count(name) > 0);
      body_panel_.constrained_nodes->setChecked(
        flex_constrained_node_bodies_.count(name) > 0);
      body_panel_.mesh_surface->setChecked(
        flex_mesh_surface_bodies_.count(name) > 0);
      body_panel_.mesh_edges->setChecked(flex_mesh_edge_bodies_.count(name) >
                                         0);
    }
    body_panel_.group_box->setVisible(true);
    UpdateBodyPanel();
    if(!camera_panel_.follow->isChecked()) {
      camera_panel_.body->setCurrentIndex(index);
    }
  } else if(item->type() == kGeometryItem) {
    auto& geometry = simulation_.get_context()->get_fixed_collision_geometry();
    if(index >= 0 && index < static_cast<int>(geometry.size())) {
      geometry_panel_.selected = geometry[index].get();
      geometry_panel_.group_box->setVisible(true);
      UpdateGeometryPanel();
    }
  }
}

void shift::gui::Workspace::UpdateGeometryPanel() {
  auto& panel = geometry_panel_;
  shift::core::collision_geometry::Base* geometry = panel.selected;
  if(!geometry) {
    return;
  }
  panel.title->setText(QString::fromStdString(geometry->get_name()));
  QString details =
    QString("type: %1").arg(QString::fromStdString(geometry->get_type()));
  if(!geometry->get_material().empty()) {
    details +=
      QString(", material: %1")
        .arg(QString::fromStdString(geometry->get_material()));
  }
  const bool plane =
    dynamic_cast<shift::core::collision_geometry::Plane*>(geometry) != nullptr;
  if(plane) {
    details += "\npose of the plane in the fixed frame; its normal (in the "
               "pose) points out of the solid";
  }
  panel.details->setText(details);

  // show the values without applying them back
  panel.contact->blockSignals(true);
  panel.contact->setChecked(geometry->is_contact_enabled());
  panel.contact->blockSignals(false);
  const ksl_SE3_t& pose = geometry->get_pose();
  ksl_vec3_t angles; // yaw, pitch, roll
  ksl_mat3x3_getEulerAnglesWithReference(&pose.R, KSL_AXIS_ZYX, &angles, NULL);
  for(int i = 0; i < 3; i++) {
    panel.translation[i]->blockSignals(true);
    panel.translation[i]->setValue(pose.t.at[i]);
    panel.translation[i]->blockSignals(false);
    panel.translation[i]->setEnabled(plane);
    panel.rotation[i]->blockSignals(true);
    panel.rotation[i]->setValue(angles.at[2 - i] * 180.0 / M_PI);
    panel.rotation[i]->blockSignals(false);
    panel.rotation[i]->setEnabled(plane);
  }
}

void shift::gui::Workspace::ApplyGeometryPose() {
  auto& panel = geometry_panel_;
  auto plane =
    dynamic_cast<shift::core::collision_geometry::Plane*>(panel.selected);
  if(!plane || simulation_.is_computing()) {
    return;
  }
  ksl_SE3_t pose;
  for(int i = 0; i < 3; i++) {
    pose.t.at[i] = panel.translation[i]->value();
  }
  ksl_vec3_t angles = ksl_vec3(panel.rotation[2]->value() * M_PI / 180.0,
                               panel.rotation[1]->value() * M_PI / 180.0,
                               panel.rotation[0]->value() * M_PI / 180.0);
  ksl_mat3x3_setFromEulerAngles(&pose.R, KSL_AXIS_ZYX, &angles);
  plane->set_pose(pose);
  UpdateFloor();
}

void shift::gui::Workspace::UpdateFloor() {
  if(!simulation_.is_loaded()) {
    return;
  }
  for(auto& geometry :
      simulation_.get_context()->get_fixed_collision_geometry()) {
    auto plane =
      dynamic_cast<shift::core::collision_geometry::Plane*>(geometry.get());
    if(plane) {
      // the fixed body's frame is the inertial frame
      const ksl_vec3_t n = plane->get_normal_wrt_body();
      const ksl_vec3_t& p = plane->get_point_wrt_body();
      // a level plane without contact (as the default floor of a model
      // without a ground plane) only marks the ground: keep it below the
      // model; a plane with contact is where the model stands
      if(!plane->is_contact_enabled() && std::fabs(n.z) > 0.999) {
        // the ground of the soil under the tracks, where there is one
        for(const auto* module :
            simulation_.get_context()->get_active_force_modules()) {
          if(auto soil = dynamic_cast<
               const shift::core::force_module::TrackSoil*>(module)) {
            viewport_->set_floor(
              ksl_vec3f(0.f, 0.f, static_cast<float>(soil->get_ground())),
              ksl_vec3f(0.f, 0.f, -1.f));
            return;
          }
        }
        viewport_->set_floor_below_model(static_cast<float>(p.z));
      } else {
        viewport_->set_floor(ksl_vec3f(float(p.x), float(p.y), float(p.z)),
                             ksl_vec3f(float(n.x), float(n.y), float(n.z)));
      }
      return;
    }
  }
}

void shift::gui::Workspace::UpdateJointPanel() {
  shift::core::joint::Base* joint = joint_panel_.selected_joint;
  if(!joint) {
    return;
  }
  const QString details =
    QString("type: %1").arg(QString::fromStdString(joint->get_type()));
  joint_panel_.details->setText(details);

  // influence coefficients of the joint's first coordinate; they describe
  // the context configuration, which is the one shown unless results are
  // being played back
  double h[6] = {0, 0, 0, 0, 0, 0};
  const auto& dhva = simulation_.get_context()->get_dhva();
  const int dq_index = joint->get_dq_index();
  if(joint->get_dq_count() > 0 && dq_index >= 0 &&
     dq_index < static_cast<int>(dhva.get_dq_count()) &&
     !simulation_.has_results() && !simulation_.is_computing()) {
    for(int i = 0; i < 6; i++) {
      h[i] = dhva.h[dq_index].at[i];
    }
  }
  for(int i = 0; i < 6; i++) {
    joint_panel_.h[i]->setText(Number(h[i], 3));
  }
}

void shift::gui::Workspace::UpdateBodyPanel() {
  if(body_panel_.selected_body < 0) {
    return;
  }
  Poses poses;
  viewport_->get_poses(poses);
  if(body_panel_.selected_body >= static_cast<int>(poses.bodies.size())) {
    return;
  }
  const ksl_SE3f_t& m = poses.bodies[body_panel_.selected_body];
  for(int row = 0; row < 3; row++) {
    for(int column = 0; column < 4; column++) {
      // as_array is column major
      body_panel_.m[4 * row + column]->setText(
        Number(m.as_array[3 * column + row], 3));
    }
  }
}

// ---------------------------------------------------------------- sliders

void shift::gui::Workspace::ClearSliders() {
  for(auto handle : {&sliders_.tx, &sliders_.ty, &sliders_.tz, &sliders_.rx,
                     &sliders_.ry, &sliders_.rz}) {
    handle->box->setVisible(false);
    handle->q_index = handle->dq_index = -1;
    handle->euler_index = -1;
    handle->joint = nullptr;
    handle->enabled = false;
    handle->substructure = nullptr;
  }
  sliders_.group_box->setVisible(false);
  jogging_ = nullptr;
  target_move_ = TargetMove();
}

void shift::gui::Workspace::SetSliders(shift::core::joint::Base* joint) {
  const int q = joint->get_q_index();
  const int dq = joint->get_dq_index();
  shift::core::Substructure* substructure = joint->get_substructure();
  const std::string& type = joint->get_type();
  if(type == "revolute" || type == "screw" || type == "gear") {
    SetSlider(sliders_.rz, "R", q, dq, substructure);
  } else if(type == "prismatic") {
    SetSlider(sliders_.tz, "T", q, dq, substructure);
  } else if(type == "spherical" || type == "float") {
    // q = [quaternion] or [t, quaternion]; the rotation is jogged as roll,
    // pitch and yaw angles, starting from the angles of the current quaternion
    const int offset = type == "float" ? 3 : 0;
    if(type == "float") {
      SetSlider(sliders_.tx, "Tx", q, dq, substructure);
      SetSlider(sliders_.ty, "Ty", q + 1, dq + 1, substructure);
      SetSlider(sliders_.tz, "Tz", q + 2, dq + 2, substructure);
      if(substructure) {
        // dq = [v, omega] has v in the child frame, so a translation
        // coordinate has no single q entry to specify
        for(auto handle : {&sliders_.tx, &sliders_.ty, &sliders_.tz}) {
          handle->enabled = false;
          handle->box->setEnabled(false);
        }
      }
    }
    for(double& angle : sliders_.rpy_reference) {
      angle = 0.0;
    }
    SetSlider(sliders_.rx, "Roll", q + offset, dq + offset, substructure, 0);
    SetSlider(sliders_.ry, "Pitch", q + offset, dq + offset + 1, substructure,
              1);
    SetSlider(sliders_.rz, "Yaw", q + offset, dq + offset + 2, substructure,
              2);
    for(auto handle : {&sliders_.rx, &sliders_.ry, &sliders_.rz}) {
      handle->joint = joint;
    }
  } else {
    return;
  }
  // as in the original workspace, show only the slider groups and gain dials
  // of the joint's coordinates
  const bool translation = type == "prismatic" || type == "float";
  const bool rotation = type != "prismatic";
  sliders_.translation_group->setVisible(translation);
  sliders_.translation_gain_dial->setVisible(translation);
  sliders_.rotation_group->setVisible(rotation);
  sliders_.rotation_gain_dial->setVisible(rotation);
  sliders_.group_box->setVisible(true);
}

void shift::gui::Workspace::SetSlider(SliderHandle& handle, const char* label,
                                      int q_index, int dq_index,
                                      shift::core::Substructure* substructure,
                                      int euler_index) {
  handle.q_index = q_index;
  handle.dq_index = dq_index;
  handle.euler_index = euler_index;
  handle.substructure = substructure;
  // in a kinematic loop a joint coordinate is moved with
  // Substructure::IncrementSpecifiedCoordinate, and roll, pitch and yaw with
  // Substructure::SetSpecifiedRotation; SetSliders disables the translation
  // of a float joint in a loop, which has no single q entry
  handle.enabled = true;
  handle.label->setText(label);
  handle.box->setEnabled(handle.enabled);
  handle.box->setVisible(true);
  RecenterSlider(handle);
}

void shift::gui::Workspace::RecenterSlider(SliderHandle& handle) {
  if(jogging_ == &handle) {
    jogging_ = nullptr;
  }
  handle.slider->blockSignals(true);
  handle.slider->setValue(0);
  handle.slider->blockSignals(false);
  handle.spin_box->blockSignals(true);
  handle.spin_box->setValue(get_shown_value(handle));
  handle.spin_box->blockSignals(false);
}

void shift::gui::Workspace::PressSlider(SliderHandle& handle) {
  playing_ = false;
  target_move_ = TargetMove();
  jogging_ = nullptr;
  if(!handle.enabled || !simulation_.AdoptShownState()) {
    status_label_->setText("Stop the simulation to move joints");
    return;
  }
  if(handle.substructure) {
    // drive constraint error to zero before applying fast factorization, with
    // the coordinate (or all three rotation coordinates of a roll, pitch or
    // yaw slider) specified as independent
    try {
      if(handle.euler_index >= 0) {
        handle.substructure->SetupNewtonRaphsonSpecifiedRotation(
          simulation_.get_context()->get_dhva(), handle.joint);
      } else {
        handle.substructure->SetupNewtonRaphsonSpecifiedCoordinate(
          simulation_.get_context()->get_dhva(), handle.dq_index);
      }
    } catch(std::exception& e) {
      status_label_->setText(QString::fromStdString(e.what()));
      return;
    }
    simulation_.ShowContextState();
  }
  jogging_ = &handle;
  tree_dirty_ = true;
  viewport_->update();
}

void shift::gui::Workspace::SetTarget(SliderHandle& handle, double value) {
  playing_ = false;
  jogging_ = nullptr;
  PressSlider(handle);
  if(jogging_ != &handle) {
    RecenterSlider(handle);
    return;
  }
  jogging_ = nullptr;
  // allow up to 1000 steps for each radian or unit of translation
  const double distance =
    std::fabs(value - get_shown_value(handle));
  target_move_.handle = &handle;
  target_move_.target = value;
  target_move_.counter = 0;
  target_move_.max_count = static_cast<int>(distance * 1000) + 1;
}

double shift::gui::Workspace::get_mobility(const SliderHandle& handle) {
  // a rotation in a loop is checked for admissibility by
  // Substructure::SetSpecifiedRotation rather than scaled by the mobility of
  // a single rotation coordinate
  if(!handle.substructure || handle.euler_index >= 0) {
    return 1.0;
  }
  const auto& mobility = simulation_.get_context()->get_mobility_numbers();
  if(handle.dq_index < 0 ||
     handle.dq_index >= static_cast<int>(mobility.size())) {
    return 1.0;
  }
  return mobility[handle.dq_index];
}

bool shift::gui::Workspace::IncrementCoordinate(SliderHandle& handle,
                                                double delta) {
  if(handle.euler_index >= 0) {
    return SetRollPitchYaw(handle, get_shown_value(handle) + delta);
  }
  shift::core::Context* context = simulation_.get_context();
  try {
    if(handle.substructure) {
      // specify the coordinate as independent, increment it, and solve the
      // loop closure constraints by Newton-Raphson iteration
      handle.substructure->IncrementSpecifiedCoordinate(
        context->get_dhva(), handle.dq_index, delta,
        shift::core::Substructure::INCREMENT);
      if(context->get_newton_raphson_failure()) {
        return false;
      }
    } else {
      context->get_q()[handle.q_index] += delta;
      context->UpdateDH();
    }
  } catch(std::exception&) {
    return false;
  }
  simulation_.ShowContextState();
  return true;
}

bool shift::gui::Workspace::SetCoordinate(SliderHandle& handle,
                                          double value) {
  if(handle.euler_index >= 0) {
    return SetRollPitchYaw(handle, value);
  }
  shift::core::Context* context = simulation_.get_context();
  try {
    if(handle.substructure) {
      handle.substructure->IncrementSpecifiedCoordinate(
        context->get_dhva(), handle.dq_index, value,
        shift::core::Substructure::TARGET);
      if(context->get_newton_raphson_failure()) {
        return false;
      }
    } else {
      context->get_q()[handle.q_index] = value;
      context->UpdateDH();
    }
  } catch(std::exception&) {
    return false;
  }
  simulation_.ShowContextState();
  return true;
}

double shift::gui::Workspace::get_shown_value(const SliderHandle& handle) {
  if(handle.euler_index < 0) {
    return simulation_.get_shown_q(handle.q_index);
  }
  double rpy[3];
  get_shown_roll_pitch_yaw(handle.q_index, rpy);
  return rpy[handle.euler_index];
}

void shift::gui::Workspace::get_shown_roll_pitch_yaw(int q_index,
                                                     double rpy[3]) {
  // interpolated playback quaternions need not be unit length
  ksl_quaternion_t quaternion;
  for(int i = 0; i < 4; i++) {
    quaternion.at[i] = simulation_.get_shown_q(q_index + i);
  }
  ksl_quaternion_normalize(&quaternion);
  ksl_mat3x3_t r;
  ksl_quaternion_toMat3x3(&quaternion, &r);

  // R = Rz(yaw) Ry(pitch) Rx(roll) is the ZYX sequence with angles
  // [yaw, pitch, roll]; the reference keeps the angles continuous
  ksl_vec3_t reference =
    ksl_vec3(sliders_.rpy_reference[2], sliders_.rpy_reference[1],
             sliders_.rpy_reference[0]);
  ksl_vec3_t angles;
  ksl_mat3x3_getEulerAnglesWithReference(&r, KSL_AXIS_ZYX, &angles,
                                         &reference);
  rpy[0] = angles.at[2];
  rpy[1] = angles.at[1];
  rpy[2] = angles.at[0];
  for(int i = 0; i < 3; i++) {
    sliders_.rpy_reference[i] = rpy[i];
  }
}

bool shift::gui::Workspace::SetRollPitchYaw(SliderHandle& handle,
                                            double value) {
  shift::core::Context* context = simulation_.get_context();
  double rpy[3];
  get_shown_roll_pitch_yaw(handle.q_index, rpy);
  rpy[handle.euler_index] = value;

  ksl_vec3_t angles = ksl_vec3(rpy[2], rpy[1], rpy[0]);
  ksl_mat3x3_t r;
  ksl_mat3x3_setFromEulerAngles(&r, KSL_AXIS_ZYX, &angles);
  ksl_quaternion_t quaternion;
  ksl_mat3x3_toQuaternion(&r, &quaternion);

  if(handle.substructure) {
    // the dependent coordinates of the loop follow the rotation
    try {
      handle.substructure->SetSpecifiedRotation(context->get_dhva(),
                                                handle.joint, quaternion.at);
    } catch(std::exception& e) {
      jog_error_ = QString::fromStdString(e.what());
      return false;
    }
    for(int i = 0; i < 3; i++) {
      sliders_.rpy_reference[i] = rpy[i];
    }
    simulation_.ShowContextState();
    return true;
  }

  // q and -q are the same rotation; keep the sign of the current quaternion
  double* q = &context->get_q()[handle.q_index];
  double dot = 0.0;
  for(int i = 0; i < 4; i++) {
    dot += q[i] * quaternion.at[i];
  }
  const double sign = dot < 0.0 ? -1.0 : 1.0;
  for(int i = 0; i < 4; i++) {
    q[i] = sign * quaternion.at[i];
  }
  try {
    context->UpdateDH();
  } catch(std::exception&) {
    return false;
  }
  // continue from the angles as set, rather than as recovered from R
  for(int i = 0; i < 3; i++) {
    sliders_.rpy_reference[i] = rpy[i];
  }
  simulation_.ShowContextState();
  return true;
}

void shift::gui::Workspace::Jog() {
  bool moved = false;

  if(jogging_ && jogging_->slider->value() != 0) {
    // the slider deflection is a rate: increment the coordinate each frame;
    // constrained coordinates move in proportion to their mobility
    SliderHandle& h = *jogging_;
    double delta = h.slider->value() * h.single_step * DialGain(h.gain_dial);
    delta *= h.substructure ? std::pow(get_mobility(h), 1.5) : 1.5;
    if(std::fabs(delta) > 1e-16) {
      jog_error_.clear();
      if(!IncrementCoordinate(h, delta)) {
        status_label_->setText(jog_error_.isEmpty()
                                 ? "Newton-Raphson failed to converge"
                                 : jog_error_);
        RecenterSlider(h);
      }
      moved = true;
    }
    h.spin_box->blockSignals(true);
    h.spin_box->setValue(get_shown_value(h));
    h.spin_box->blockSignals(false);
  }

  if(target_move_.handle) {
    SliderHandle& h = *target_move_.handle;
    const double remaining =
      target_move_.target - get_shown_value(h);
    const double step =
      0.01 * (h.substructure ? std::pow(get_mobility(h), 1.5) : 1.0);
    bool done =
      ++target_move_.counter > target_move_.max_count || step < 1e-16;
    if(!done) {
      jog_error_.clear();
      bool ok;
      if(std::fabs(remaining) <= step) {
        ok = SetCoordinate(h, target_move_.target);
        done = true;
      } else {
        ok = IncrementCoordinate(h, remaining > 0 ? step : -step);
      }
      if(!ok) {
        status_label_->setText(jog_error_.isEmpty()
                                 ? "Newton-Raphson failed to converge"
                                 : jog_error_);
        done = true;
      }
      moved = true;
    }
    if(done) {
      target_move_ = TargetMove();
      RecenterSlider(h);
    }
  }

  if(moved) {
    tree_dirty_ = true;
    viewport_->update();
  }
}

// ------------------------------------------------------------- simulation

void shift::gui::Workspace::RunSimulation() {
  if(loading_ || !simulation_.is_loaded() || simulation_.is_computing()) {
    return;
  }
  jogging_ = nullptr;
  target_move_ = TargetMove();
  simulation_.Run();
  ClearVideoRange();
  playback_time_ = 0.0;
  playing_ = true;
  was_computing_ = true;
  playback_panel_.slider->set_time_span(0.0, simulation_.get_end_time());
  playback_panel_.slider->set_progress_time(0.0);
  playback_panel_.slider->set_time(0.0);
  playback_panel_.play_pause_button->setIcon(playback_panel_.pause_icon);
  UpdateStatus();
}

bool shift::gui::Workspace::CanResume() {
  return simulation_.is_resumable() && simulation_.ResumeRefusal().empty();
}

bool shift::gui::Workspace::ResumeSimulation() {
  if(loading_ || !simulation_.is_loaded() || simulation_.is_computing()) {
    return false;
  }
  std::string error;
  if(!simulation_.Resume(error)) {
    status_label_->setText("Cannot continue the run: " +
                           QString::fromStdString(error));
    return false;
  }
  jogging_ = nullptr;
  target_move_ = TargetMove();
  playing_ = true;
  was_computing_ = true;
  playback_panel_.slider->set_time_span(
    0.0, std::max(simulation_.get_end_time(), simulation_.get_computed_time()));
  playback_panel_.play_pause_button->setIcon(playback_panel_.pause_icon);
  UpdateStatus();
  return true;
}

void shift::gui::Workspace::StopSimulation() {
  simulation_.Stop();
  UpdateStatus();
}

void shift::gui::Workspace::ResetSimulation() {
  if(!simulation_.is_loaded()) {
    return;
  }
  QApplication::setOverrideCursor(Qt::WaitCursor);
  playing_ = false;
  jogging_ = nullptr;
  target_move_ = TargetMove();
  simulation_.Reset();
  QApplication::restoreOverrideCursor();
  ClearVideoRange();
  playback_time_ = 0.0;
  playback_panel_.slider->set_progress_time(0.0);
  playback_panel_.slider->set_time(0.0);
  playback_panel_.slider->Enable(false);
  playback_panel_.play_pause_button->setIcon(playback_panel_.play_icon);
  SelectTreeItem();
  tree_dirty_ = true;
  viewport_->update();
  UpdateStatus();
}

void shift::gui::Workspace::PlayPauseSimulation() {
  if(!simulation_.is_loaded()) {
    return;
  }
  if(!simulation_.has_results() && !simulation_.is_computing()) {
    RunSimulation();
    return;
  }
  if(playing_) {
    playing_ = false;
  } else {
    if(!simulation_.is_computing() &&
       playback_time_ >= simulation_.get_computed_time()) {
      // at the end of an unfinished log: continue its run; otherwise
      // restart from the beginning once the end has been reached
      if(CanResume() && ResumeSimulation()) {
        return;
      }
      playback_time_ = 0.0;
    }
    playing_ = true;
  }
  playback_panel_.play_pause_button->setIcon(
    playing_ ? playback_panel_.pause_icon : playback_panel_.play_icon);
}

void shift::gui::Workspace::SetPlaybackTime(double t) {
  // dragging the playback slider pauses playback
  playing_ = false;
  playback_panel_.play_pause_button->setIcon(playback_panel_.play_icon);
  playback_time_ = t;
  simulation_.ShowTime(t);
  tree_dirty_ = true;
  viewport_->update();
}

void shift::gui::Workspace::Tick() {
  const double dt = tick_clock_.restart() / 1000.0;
  if(loading_) {
    return;
  }
  if(!simulation_.is_loaded()) {
    if(++tick_count_ % 15 == 0) {
      UpdateStatus();
    }
    return;
  }

  const bool computing = simulation_.is_computing();
  const bool has_results = simulation_.has_results();
  const double computed = simulation_.get_computed_time();
  if(computing || has_results) {
    playback_panel_.slider->set_progress_time(computed);
  }
  playback_panel_.slider->Enable(has_results);
  if(has_results) {
    video_panel_.trimmer->set_span(computed);
    if(!computing && computed != video_panel_.thumbnails_time &&
       !video_panel_.exporting && video_panel_.trimmer->isVisible()) {
      RenderThumbnails();
    }
  }

  if(playing_ && has_results) {
    playback_time_ += dt * playback_panel_.speed->value();
    if(playback_time_ >= computed) {
      // wait for the worker to catch up, continue the run of an unfinished
      // log, or stop at the end of the results
      playback_time_ = computed;
      if(!computing && !(CanResume() && ResumeSimulation())) {
        playing_ = false;
        playback_panel_.play_pause_button->setIcon(playback_panel_.play_icon);
      }
    }
    simulation_.ShowTime(playback_time_);
    playback_panel_.slider->set_time(playback_time_);
    tree_dirty_ = true;
    // a frame only if the poses moved, e.g. not while waiting for the worker
    viewport_->RequestPoses();
  }
#ifdef SHIFT_HAVE_AUDIO
  if(audio_) {
    audio_->Update(playback_time_, playing_ && has_results,
                   playback_panel_.speed->value(), CameraListener());
  }
#endif

  if(was_computing_ && !computing) {
    // the run ended: report a failure once
    was_computing_ = false;
    const std::string error = simulation_.get_error();
    if(!error.empty()) {
      QMessageBox::warning(this, "Simulation stopped",
                           QString::fromStdString(error));
    }
  }

  Jog();

  if(++tick_count_ % 15 == 0) {
    if(tree_dirty_) {
      UpdateTree();
      UpdateJointPanel();
      UpdateBodyPanel();
    }
    UpdateStatus();
  }
}

void shift::gui::Workspace::UpdateStatus() {
  const bool loaded = simulation_.is_loaded();
  const bool computing = loaded && simulation_.is_computing();

  QString text;
  if(compiling_pipelines_) {
    text = "Compiling shaders…";
  } else if(!loaded) {
    text = "Open a model (Ctrl+O)";
  } else if(computing) {
    text = "Computing…";
  } else if(!simulation_.get_error().empty()) {
    text = "Stopped: " + QString::fromStdString(simulation_.get_error());
  } else if(simulation_.has_results() && simulation_.is_resumable()) {
    /* an unfinished log: it continues from its last checkpoint */
    const std::string refusal = simulation_.ResumeRefusal();
    text = QString("%1: the run stopped at t = %2 s, before its end; ")
             .arg(playing_ ? "Playing" : "Paused")
             .arg(simulation_.get_computed_time(), 0, 'f', 3);
    text += refusal.empty()
              ? QString("playing past the end continues it from its "
                        "checkpoint at t = %1 s")
                  .arg(simulation_.get_resume_time(), 0, 'f', 3)
              : "it cannot be continued: " + QString::fromStdString(refusal);
  } else if(simulation_.has_results()) {
    text = playing_ ? "Playing" : "Paused";
  } else {
    text = "Ready: press Play or Run (Ctrl+R), or drag a joint slider";
  }
  if(!jogging_ && !target_move_.handle) {
    status_label_->setText(text);
  }
  playback_panel_.slider->set_resume_time(
    loaded && simulation_.is_resumable() ? simulation_.get_resume_time()
                                         : std::nan(""));

  auto& panel = model_parameters_panel_;
  panel.run_button->setEnabled(loaded && !computing);
  panel.stop_button->setEnabled(computing);
  panel.reset_button->setEnabled(loaded);
  panel.time_span->setEnabled(!computing);
  panel.time_step->setEnabled(!computing);
  video_panel_.export_button->setEnabled(loaded && !computing &&
                                         simulation_.has_results() &&
                                         !video_panel_.exporting);
  sliders_.group_box->setEnabled(!computing);
  geometry_panel_.group_box->setEnabled(!computing);

  if(loaded) {
    time_label_->setText(QString("t = %1 s, computed %2 / %3 s")
                           .arg(playback_time_, 0, 'f', 3)
                           .arg(simulation_.get_computed_time(), 0, 'f', 3)
                           .arg(simulation_.get_end_time(), 0, 'f', 3));
  } else {
    time_label_->clear();
  }
  const double rate = simulation_.get_real_time_factor();
  rate_label_->setText(computing && rate > 0.0
                         ? QString("  %1× real time").arg(rate, 0, 'f', 2)
                         : QString());

  const double seconds = fps_clock_.restart() / 1000.0;
  if(seconds > 0.0) {
    fps_label_->setText(QString("  %1 fps").arg(
      std::lround(viewport_->TakeFrameCount() / seconds)));
  }
}

} // namespace gui
} // namespace shift
