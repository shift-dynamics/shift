/* the model tree of the viewer follows the nesting of the model file, and the
parameters panel lists every parameter of the selected object */
#include "shift/config.h"
#include "shift/core/follow_camera.h"
#include "shift/gui/camera.h"
#include "shift/gui/drone.h"
#include "shift/gui/settings.h"
#include "shift/gui/viewport.h"
#include "shift/gui/workspace.h"

#include <gtest/gtest.h>

#include <json/json.h>

#include "ksl/SE3.h"
#include "ksl/vec3.h"

#include <QApplication>
#include <QCheckBox>
#include <QStatusBar>
#include <QColor>
#include <QDoubleSpinBox>
#include <QSpinBox>
#include <QGroupBox>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMouseEvent>
#include <QPushButton>
#include <QTreeWidgetItemIterator>
#include <QFile>
#include <sstream>
#include <QComboBox>
#include <QToolButton>
#include "shift/gui/number_spin_box.h"
#include <QTreeWidget>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

/* the window needs an application; the offscreen platform needs no display */
static void EnsureWorkspaceApplication() {
  static int argc = 1;
  static char name[] = "shift-test";
  static char* argv[] = {name, nullptr};
  if(!QApplication::instance()) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    new QApplication(argc, argv);
  }
}

/* the application deleted after the last test, before the process exits:
Qt Multimedia, which the workspace's audio player starts, tears down its
audio backend with the application, and crashes in its exit handlers when
the application is still there at exit */
class WorkspaceApplicationTeardown : public ::testing::Environment {
public:
  void TearDown() override {
    delete QApplication::instance();
  }
};

static ::testing::Environment* const kWorkspaceApplicationTeardown =
  ::testing::AddGlobalTestEnvironment(new WorkspaceApplicationTeardown);

static std::vector<std::string> ChildTexts(const QTreeWidgetItem* item) {
  std::vector<std::string> texts;
  for(int i = 0; i < item->childCount(); i++) {
    texts.push_back(item->child(i)->text(0).toStdString());
  }
  return texts;
}

static QTreeWidgetItem* Child(QTreeWidgetItem* item, const std::string& text) {
  for(int i = 0; i < item->childCount(); i++) {
    if(item->child(i)->text(0).toStdString() == text) {
      return item->child(i);
    }
  }
  return nullptr;
}

/* the model's loggers write their files into the working directory: run in
one under the build tree */
struct InBuildDirectory {
  std::filesystem::path previous = std::filesystem::current_path();
  InBuildDirectory() {
    const std::filesystem::path directory =
      std::filesystem::path(SHIFT_BINARY_DIR) / "test" / "workspace_tree";
    std::filesystem::create_directories(directory);
    std::filesystem::current_path(directory);
  }
  ~InBuildDirectory() {
    std::filesystem::current_path(previous);
  }
};

/* the model tree, with the columns of joint values and mobility numbers,
and the parameters tree */
static void FindTrees(shift::gui::Workspace& workspace, QTreeWidget*& tree,
                      QTreeWidget*& parameters) {
  tree = parameters = nullptr;
  for(QTreeWidget* widget : workspace.findChildren<QTreeWidget*>()) {
    (widget->columnCount() == 3 ? tree : parameters) = widget;
  }
}

static QTreeWidgetItem* FindItem(QTreeWidget* tree, const QString& text) {
  for(QTreeWidgetItemIterator it(tree); *it; ++it) {
    if((*it)->text(0) == text) {
      return *it;
    }
  }
  return nullptr;
}

/* the fields of the parameter editor for numbers, in order */
static std::vector<QAbstractSpinBox*> NumberFields(QWidget* panel) {
  std::vector<QAbstractSpinBox*> fields;
  for(auto* box : panel->findChildren<QAbstractSpinBox*>()) {
    if(dynamic_cast<shift::gui::NumberSpinBox*>(box) ||
       dynamic_cast<shift::gui::IntegerSpinBox*>(box)) {
      fields.push_back(box);
    }
  }
  return fields;
}

/* the editor's text field, not one inside a spin box */
static QLineEdit* TextField(QWidget* panel) {
  for(auto* line_edit : panel->findChildren<QLineEdit*>()) {
    if(!qobject_cast<QAbstractSpinBox*>(line_edit->parentWidget())) {
      return line_edit;
    }
  }
  return nullptr;
}

static void ClickApply(QWidget* panel) {
  for(auto* button : panel->findChildren<QPushButton*>()) {
    if(button->text() == "Apply") {
      button->click();
    }
  }
}

/* the numbers of json, in the order of the editor's fields */
static void JsonNumbers(const Json::Value& json, std::vector<double>& numbers) {
  if(json.isNumeric()) {
    numbers.push_back(json.asDouble());
  } else if(json.isArray()) {
    for(const Json::Value& element : json) {
      JsonNumbers(element, numbers);
    }
  } else if(json.isObject()) {
    for(const std::string& key : json.getMemberNames()) {
      JsonNumbers(json[key], numbers);
    }
  }
}

/* select the parameter key of the selected object, enter text into its
editor (a number or list of numbers into its number fields, as JSON) and
apply it */
static void EditParameter(QTreeWidget* parameters, const QString& key,
                          const QString& text) {
  QTreeWidgetItem* row = FindItem(parameters, key);
  ASSERT_TRUE(row) << key.toStdString();
  parameters->setCurrentItem(row);
  QWidget* panel = parameters->parentWidget();
  const std::vector<QAbstractSpinBox*> fields = NumberFields(panel);
  if(!fields.empty()) {
    Json::Value json;
    std::istringstream in(text.toStdString());
    ASSERT_TRUE(Json::parseFromStream(Json::CharReaderBuilder(), in, &json,
                                      nullptr));
    std::vector<double> numbers;
    JsonNumbers(json, numbers);
    ASSERT_EQ(numbers.size(), fields.size()) << key.toStdString();
    for(size_t i = 0; i < fields.size(); i++) {
      if(auto* number = dynamic_cast<shift::gui::NumberSpinBox*>(fields[i])) {
        number->setValue(numbers[i]);
      } else {
        static_cast<QSpinBox*>(fields[i])->setValue(int(numbers[i]));
      }
    }
  } else {
    QLineEdit* line_edit = TextField(panel);
    ASSERT_TRUE(line_edit);
    line_edit->setText(text);
  }
  ClickApply(panel);
}

TEST(WorkspaceTree, FollowsTheModelFile) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  shift::gui::Workspace workspace;
  QString error;
  ASSERT_TRUE(workspace.Open(
    QString(SHIFT_EXAMPLES_DIR) + "/force_modules/gear_mesh.json", &error))
    << error.toStdString();
  QTreeWidget* tree;
  QTreeWidget* parameters;
  FindTrees(workspace, tree, parameters);
  ASSERT_TRUE(tree);
  ASSERT_TRUE(parameters);

  // the top level of the file: the model parameters, the frames of the fixed
  // body, its collision geometry (the default floor) and the assemblies
  ASSERT_EQ(tree->topLevelItemCount(), 1);
  QTreeWidgetItem* root = tree->topLevelItem(0);
  EXPECT_EQ(root->text(0).toStdString(), "gear_mesh.json");
  EXPECT_EQ(ChildTexts(root),
            (std::vector<std::string>{"model_parameters", "frames",
                                      "collision_geometry", "assemblies"}));
  QTreeWidgetItem* model_parameters = Child(root, "model_parameters");
  EXPECT_EQ(ChildTexts(model_parameters),
            (std::vector<std::string>{"solvers", "integrators", "loggers"}));

  QTreeWidgetItem* assemblies = Child(root, "assemblies");
  ASSERT_TRUE(assemblies);
  ASSERT_EQ(ChildTexts(assemblies), std::vector<std::string>{"gearbox"});
  QTreeWidgetItem* gearbox = assemblies->child(0);
  EXPECT_EQ(ChildTexts(gearbox),
            (std::vector<std::string>{"bodies", "joints", "force_modules",
                                      "sensors", "controllers"}));
  EXPECT_EQ(ChildTexts(Child(gearbox, "bodies")),
            (std::vector<std::string>{"pinion", "wheel"}));
  ASSERT_EQ(Child(gearbox, "sensors")->childCount(), 1);
  ASSERT_EQ(Child(gearbox, "controllers")->childCount(), 1);
  QTreeWidgetItem* mesh = Child(gearbox, "force_modules")->child(0);
  ASSERT_TRUE(mesh);
  EXPECT_EQ(mesh->text(0).toStdString(), "mesh (gear_mesh)");

  // selecting an object lists its parameters, those not in the file too
  tree->setCurrentItem(mesh);
  ASSERT_GT(parameters->topLevelItemCount(), 3);
  std::vector<std::string> keys;
  for(int i = 0; i < parameters->topLevelItemCount(); i++) {
    keys.push_back(parameters->topLevelItem(i)->text(0).toStdString());
  }
  for(const char* key : {"name", "type", "active"}) {
    EXPECT_NE(std::find(keys.begin(), keys.end(), key), keys.end()) << key;
  }
  const auto found = parameters->findItems("name", Qt::MatchExactly, 0);
  ASSERT_EQ(found.size(), 1);
  EXPECT_EQ(found[0]->text(1).toStdString(), "mesh");

  // a folder has no parameters of its own
  tree->setCurrentItem(Child(gearbox, "sensors"));
  EXPECT_EQ(parameters->topLevelItemCount(), 0);
}

TEST(WorkspaceTree, EditReloadsTheModel) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  shift::gui::Workspace workspace;
  QString error;
  ASSERT_TRUE(workspace.Open(
    QString(SHIFT_EXAMPLES_DIR) + "/force_modules/gear_mesh.json", &error))
    << error.toStdString();
  QTreeWidget* tree;
  QTreeWidget* parameters;
  FindTrees(workspace, tree, parameters);
  tree->setCurrentItem(FindItem(tree, "mesh (gear_mesh)"));
  ASSERT_EQ(FindItem(parameters, "pitch_radius_1")->text(1).toStdString(),
            "0.05");

  // read when the model loads: the model is loaded again, with the edit,
  // and the same object and parameter are selected
  EditParameter(parameters, "pitch_radius_1", "0.06");
  ASSERT_TRUE(tree->currentItem());
  EXPECT_EQ(tree->currentItem()->text(0).toStdString(), "mesh (gear_mesh)");
  EXPECT_EQ(FindItem(parameters, "pitch_radius_1")->text(1).toStdString(),
            "0.06");
  EXPECT_EQ(parameters->currentItem()->text(0).toStdString(),
            "pitch_radius_1");
  EXPECT_TRUE(workspace.windowTitle().contains("(edited)"));

  // a value the model rejects is not applied, and the model is as it was
  EditParameter(parameters, "teeth_1", "-3");
  ASSERT_TRUE(FindItem(parameters, "contact_ratio"));
  // a number is edited in one number field, not as text
  parameters->setCurrentItem(FindItem(parameters, "contact_ratio"));
  EXPECT_EQ(NumberFields(parameters->parentWidget()).size(), 1u);
  EXPECT_FALSE(TextField(parameters->parentWidget()));
  EXPECT_EQ(FindItem(parameters, "contact_ratio")->text(1).toStdString(),
            "1.6");
  EXPECT_EQ(FindItem(parameters, "pitch_radius_1")->text(1).toStdString(),
            "0.06");
}

#if SHIFT_HAVE_FEA
/* the body panel of a flexible body built from a mesh: its mesh sizes and
the modes checked in the mode window are applied together by its Apply,
which loads the model again */
TEST(WorkspaceTree, FlexApplyWritesMeshSizesAndModes) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  const std::string base = testing::TempDir() + "/flex_apply";
  const std::string path = base + ".json";
  {
    std::ofstream file(path);
    file << R"({"model_parameters": {"version": "0.2",
      "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
                "time": "seconds"},
      "gravity": [0, 9.81, 0], "solvers": [{"type": "rnca"}],
      "include_directories": [")"
         << SHIFT_EXAMPLES_DIR << R"(/cad"],
      "integrators": [{"type": "ode113", "time_span": 0.002,
                       "time_step": 0.001}]},
      "assemblies": [{"name": "test", "bodies": [{"name": "plate",
        "type": "modal", "mode_count": 2, "fe_cache": ")"
         << base << R"(.fe.h5",
        "density": 7850, "youngs_modulus": 2.1e11, "poisson_ratio": 0.3,
        "fe_geometry": "solid", "element_size": 0.02,
        "frames": [{"name": "pin", "T": [0, 0, 0.01]}],
        "geometry": [{"name": "solid", "type": "cad",
                      "filename": "plate_hole.step"}]}],
      "joints": [{"name": "hinge", "type": "revolute",
                  "parent": [["fixed"], "origin"],
                  "child": [["plate"], "pin"], "axis": [0, 0, 1]}]}]})";
  }
  std::remove((base + ".fe.h5").c_str());
  shift::gui::Workspace workspace;
  QString error;
  ASSERT_TRUE(workspace.Open(QString::fromStdString(path), &error))
    << error.toStdString();
  QTreeWidget* tree;
  QTreeWidget* parameters;
  FindTrees(workspace, tree, parameters);
  auto select_plate = [&]() {
    for(QTreeWidgetItemIterator it(tree); *it; ++it) {
      if((*it)->text(0).startsWith("plate")) {
        tree->setCurrentItem(*it);
        return;
      }
    }
    FAIL() << "no plate";
  };
  select_plate();
  QLineEdit* size = nullptr;
  QLineEdit* minimum = nullptr;
  QPushButton* apply = nullptr;
  QPushButton* modes = nullptr;
  auto find_widgets = [&]() {
    for(auto* edit : workspace.findChildren<QLineEdit*>()) {
      if(edit->toolTip().startsWith("element_size")) {
        size = edit;
      } else if(edit->toolTip().startsWith("minimum_element_size")) {
        minimum = edit;
      }
    }
    for(auto* button : workspace.findChildren<QPushButton*>()) {
      if(button->toolTip().startsWith("write the changes to this flexible")) {
        apply = button;
      } else if(button->text() == "Modes...") {
        modes = button;
      }
    }
  };
  find_widgets();
  ASSERT_TRUE(size && minimum && apply && modes);
  EXPECT_EQ(size->text().toStdString(), "0.02");
  EXPECT_TRUE(minimum->text().isEmpty());
  /* the legend of the attachments: the pin's holds the plate */
  bool legend = false;
  for(auto* label : workspace.findChildren<QLabel*>()) {
    if(label->text().startsWith("<b>Attachments</b>")) {
      legend = true;
      EXPECT_TRUE(label->text().contains(
        "<b>pin</b> (revolute joint &#x27;hinge&#x27;): averaging (RBE3)") ||
        label->text().contains(
        "<b>pin</b> (revolute joint 'hinge'): averaging (RBE3)"))
        << label->text().toStdString();
      EXPECT_TRUE(label->text().contains("the reference frame, held"));
    }
  }
  EXPECT_TRUE(legend);
  EXPECT_FALSE(apply->isEnabled());

  // a minimum above the size, or no size, cannot be applied
  size->setText("0.015");
  EXPECT_TRUE(apply->isEnabled());
  minimum->setText("0.03");
  EXPECT_FALSE(apply->isEnabled());
  minimum->setText("0.003");
  EXPECT_TRUE(apply->isEnabled());

  // one mode unchecked in the mode window, then one Apply for both
  modes->click();
  QListWidget* list = nullptr;
  for(auto* widget : workspace.findChildren<QListWidget*>()) {
    if(widget->window() != &workspace) {
      list = widget;
    }
  }
  ASSERT_TRUE(list);
  QListWidgetItem* mode_1 = nullptr;
  for(int row = 0; row < list->count(); row++) {
    if(list->item(row)->text().startsWith("mode 1:")) {
      mode_1 = list->item(row);
    }
  }
  ASSERT_TRUE(mode_1);
  EXPECT_EQ(mode_1->checkState(), Qt::Checked);
  mode_1->setCheckState(Qt::Unchecked);
  apply->click();

  EXPECT_TRUE(workspace.windowTitle().contains("(edited)"));
  ASSERT_TRUE(tree->currentItem());
  EXPECT_TRUE(tree->currentItem()->text(0).startsWith("plate"));
  ASSERT_TRUE(FindItem(parameters, "element_size"));
  EXPECT_EQ(FindItem(parameters, "element_size")->text(1).toStdString(),
            "0.015");
  ASSERT_TRUE(FindItem(parameters, "minimum_element_size"));
  EXPECT_EQ(
    FindItem(parameters, "minimum_element_size")->text(1).toStdString(),
    "0.003");
  ASSERT_TRUE(FindItem(parameters, "modes_kept"));
  EXPECT_EQ(FindItem(parameters, "modes_kept")->text(1).toStdString(), "[0]");

  // the panel shows the model's values again, with nothing to apply
  find_widgets();
  EXPECT_EQ(size->text().toStdString(), "0.015");
  EXPECT_EQ(minimum->text().toStdString(), "0.003");
  EXPECT_FALSE(apply->isEnabled());

  // the minimum cleared goes back to its default
  minimum->setText("");
  EXPECT_TRUE(apply->isEnabled());
  apply->click();
  find_widgets();
  EXPECT_TRUE(minimum->text().isEmpty());
  EXPECT_FALSE(apply->isEnabled());

  std::remove(path.c_str());
  std::remove((base + ".fe.h5").c_str());
}
#endif

TEST(WorkspaceTree, EditOrientationAsRollPitchYaw) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  shift::gui::Workspace workspace;
  QString error;
  ASSERT_TRUE(workspace.Open(
    QString(SHIFT_EXAMPLES_DIR) + "/force_modules/gear_mesh.json", &error))
    << error.toStdString();
  QTreeWidget* tree;
  QTreeWidget* parameters;
  FindTrees(workspace, tree, parameters);
  tree->setCurrentItem(FindItem(tree, "axis_2"));
  // the keys of a frame's orientation are one row, under the plainest key
  QTreeWidgetItem* row = FindItem(parameters, "R");
  ASSERT_TRUE(row);
  EXPECT_FALSE(FindItem(parameters, "rotation"));
  EXPECT_FALSE(FindItem(parameters, "quaternion"));
  EXPECT_EQ(row->text(1).toStdString(), "roll, pitch, yaw = [0.00, 0.00, 0.00]°");

  parameters->setCurrentItem(row);
  const auto angles =
    parameters->parentWidget()->findChildren<QDoubleSpinBox*>();
  ASSERT_EQ(angles.size(), 3);
  angles[0]->setValue(10.0);
  angles[2]->setValue(90.0);
  for(auto* button : parameters->parentWidget()->findChildren<QPushButton*>()) {
    if(button->text() == "Apply") {
      button->click();
    }
  }
  row = FindItem(parameters, "R");
  ASSERT_TRUE(row);
  EXPECT_EQ(row->text(1).toStdString(),
            "roll, pitch, yaw = [10.00, 0.00, 90.00]°");
}

TEST(WorkspaceTree, RuntimeEditAppliesAtOnce) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  shift::gui::Workspace workspace;
  QString error;
  ASSERT_TRUE(workspace.Open(
    QString(SHIFT_EXAMPLES_DIR) + "/force_modules/powertrain.json", &error))
    << error.toStdString();
  QTreeWidget* tree;
  QTreeWidget* parameters;
  FindTrees(workspace, tree, parameters);
  QTreeWidgetItem* module = nullptr;
  for(QTreeWidgetItemIterator it(tree); *it; ++it) {
    if((*it)->text(0).endsWith("(powertrain)")) {
      module = *it;
    }
  }
  ASSERT_TRUE(module);
  tree->setCurrentItem(module);
  EditParameter(parameters, "throttle", "0.5");
  // set on the object as it is: the model is not loaded again
  EXPECT_EQ(tree->currentItem(), module);
  EXPECT_EQ(FindItem(parameters, "throttle")->text(1).toStdString(), "0.5");
  EXPECT_TRUE(workspace.windowTitle().contains("(edited)"));
}

TEST(WorkspaceTree, EditKeepsTheFormOfTheOrientation) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  // gear_mesh.json, with the orientation of a frame given as a quaternion
  Json::Value model;
  std::ifstream(std::string(SHIFT_EXAMPLES_DIR) +
                "/force_modules/gear_mesh.json") >>
    model;
  for(auto& frame : model["frames"]) {
    if(frame["name"].asString() == "axis_2") {
      frame["quaternion"] = Json::Value(Json::arrayValue);
      for(double value : {0.0, 0.0, 0.0, 1.0}) {
        frame["quaternion"].append(value);
      }
    }
  }
  const std::string path =
    (std::filesystem::current_path() / "gear_mesh_quaternion.json").string();
  std::ofstream(path) << model;

  shift::gui::Workspace workspace;
  QString error;
  ASSERT_TRUE(workspace.Open(QString::fromStdString(path), &error))
    << error.toStdString();
  QTreeWidget* tree;
  QTreeWidget* parameters;
  FindTrees(workspace, tree, parameters);
  tree->setCurrentItem(FindItem(tree, "axis_2"));
  // the row of the orientation has the key the file gives
  QTreeWidgetItem* row = FindItem(parameters, "quaternion");
  ASSERT_TRUE(row);
  EXPECT_FALSE(FindItem(parameters, "R"));
  parameters->setCurrentItem(row);
  const auto angles =
    parameters->parentWidget()->findChildren<QDoubleSpinBox*>();
  ASSERT_EQ(angles.size(), 3);
  angles[1]->setValue(30.0);
  for(auto* button : parameters->parentWidget()->findChildren<QPushButton*>()) {
    if(button->text() == "Apply") {
      button->click();
    }
  }
  // loaded again, still given as a quaternion
  row = FindItem(parameters, "quaternion");
  ASSERT_TRUE(row);
  EXPECT_EQ(row->text(1).toStdString(),
            "roll, pitch, yaw = [0.00, 30.00, 0.00]°");
}

static Json::Value ReadJson(const std::string& path) {
  Json::Value json;
  std::ifstream(path) >> json;
  return json;
}

/* the names of the elements of every array, by the path of the array */
static void ArrayOrders(const Json::Value& json, const std::string& path,
                        std::vector<std::string>& orders) {
  if(json.isArray()) {
    std::string names;
    for(Json::ArrayIndex i = 0; i < json.size(); i++) {
      if(json[i].isObject() && json[i].isMember("name")) {
        names += json[i]["name"].asString() + " ";
      }
      ArrayOrders(json[i], path + "/" + std::to_string(i), orders);
    }
    orders.push_back(path + ": " + names);
  } else if(json.isObject()) {
    for(const auto& key : json.getMemberNames()) {
      ArrayOrders(json[key], path + "/" + key, orders);
    }
  }
}

TEST(WorkspaceTree, SavedModelKeepsTheOrderOfArrays) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  // a model with many arrays: saved without edits, nothing is written
  {
    shift::gui::Workspace workspace;
    QString error;
    const std::string original =
      std::string(SHIFT_EXAMPLES_DIR) + "/excavator/excavator_drive.json";
    const auto time = std::filesystem::last_write_time(original);
    ASSERT_TRUE(workspace.Open(QString::fromStdString(original), &error))
      << error.toStdString();
    ASSERT_TRUE(workspace.SaveModel(&error)) << error.toStdString();
    EXPECT_EQ(std::filesystem::last_write_time(original), time);
  }
  // with an edit, saved in place to a copy: only the edited value differs,
  // every array in its order
  const std::string original =
    std::string(SHIFT_EXAMPLES_DIR) + "/force_modules/gear_mesh.json";
  std::filesystem::copy_file(
    original, "gear_mesh_saved.json",
    std::filesystem::copy_options::overwrite_existing);
  shift::gui::Workspace workspace;
  QString error;
  ASSERT_TRUE(workspace.Open("gear_mesh_saved.json", &error))
    << error.toStdString();
  QTreeWidget* tree;
  QTreeWidget* parameters;
  FindTrees(workspace, tree, parameters);
  tree->setCurrentItem(FindItem(tree, "wheel_bearing (revolute)"));
  ASSERT_TRUE(tree->currentItem());
  QTreeWidgetItem* row = FindItem(parameters, "initial_displacement");
  ASSERT_TRUE(row);
  EditParameter(parameters, "initial_displacement", "0.25");
  ASSERT_TRUE(workspace.SaveModel(&error)) << error.toStdString();
  Json::Value expected = ReadJson(original);
  for(auto& joint : expected["assemblies"][0]["joints"]) {
    if(joint["name"].asString() == "wheel_bearing") {
      joint["initial_displacement"] = 0.25;
    }
  }
  const Json::Value saved = ReadJson("gear_mesh_saved.json");
  std::vector<std::string> saved_orders, expected_orders;
  ArrayOrders(saved, "", saved_orders);
  ArrayOrders(expected, "", expected_orders);
  EXPECT_EQ(saved_orders, expected_orders);
  EXPECT_EQ(saved, expected);
}

/* the frames on the bodies the viewport draws */
static size_t FramesShown(const shift::gui::Workspace& workspace) {
  return workspace.get_viewport()->get_frame_axes().size();
}

/* whether the axes of an item are shown: 0 no, 1 yes, 2 some of a folder's;
-1 if it has no eye */
static int Eye(const QTreeWidgetItem* item) {
  const QVariant visible = item->data(0, Qt::UserRole + 4);
  return visible.isValid() ? visible.toInt() : -1;
}

/* click the eye of an item, as the user does: along the row from its left
until a click changes it; the icon before the eye takes no clicks */
static void ClickEye(QTreeWidget* tree, QTreeWidgetItem* item) {
  tree->scrollToItem(item);
  const QRect rect = tree->visualItemRect(item);
  const int before = Eye(item);
  for(int x = rect.left(); x < rect.left() + 120; x += 2) {
    const QPointF point(x, rect.center().y());
    for(QEvent::Type type :
        {QEvent::MouseButtonPress, QEvent::MouseButtonRelease}) {
      QMouseEvent event(type, point, tree->viewport()->mapToGlobal(point),
                        Qt::LeftButton,
                        type == QEvent::MouseButtonPress ? Qt::LeftButton
                                                         : Qt::NoButton,
                        Qt::NoModifier);
      QApplication::sendEvent(tree->viewport(), &event);
    }
    if(Eye(item) != before) {
      return;
    }
  }
  ADD_FAILURE() << "no eye on " << item->text(0).toStdString();
}

TEST(WorkspaceTree, EyeShowsTheAxesOfFrames) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  shift::gui::Workspace workspace;
  QString error;
  ASSERT_TRUE(workspace.Open(
    QString(SHIFT_EXAMPLES_DIR) + "/force_modules/gear_mesh.json", &error))
    << error.toStdString();
  QTreeWidget* tree;
  QTreeWidget* parameters;
  FindTrees(workspace, tree, parameters);

  // the frames of the fixed body and of each body, all hidden at first;
  // bodies have an eye, shown; the model file has none
  QTreeWidgetItem* root = tree->topLevelItem(0);
  QTreeWidgetItem* fixed_frames = Child(root, "frames");
  ASSERT_TRUE(fixed_frames);
  EXPECT_EQ(Eye(fixed_frames), 0);
  QTreeWidgetItem* axis_2 = Child(fixed_frames, "axis_2");
  ASSERT_TRUE(axis_2);
  EXPECT_EQ(Eye(axis_2), 0);
  QTreeWidgetItem* pinion = FindItem(tree, "pinion");
  ASSERT_TRUE(pinion);
  QTreeWidgetItem* pinion_frames = Child(pinion, "frames");
  ASSERT_TRUE(pinion_frames);
  EXPECT_EQ(Eye(pinion_frames), 0);
  EXPECT_EQ(Eye(Child(pinion_frames, "origin")), 0);
  EXPECT_EQ(Eye(pinion), 1);
  EXPECT_EQ(Eye(root), -1);
  EXPECT_EQ(FramesShown(workspace), 0u);

  // one frame
  ClickEye(tree, axis_2);
  EXPECT_EQ(Eye(axis_2), 1);
  ASSERT_EQ(FramesShown(workspace), 1u);
  const auto& shown = workspace.get_viewport()->get_frame_axes().front();
  EXPECT_EQ(shown.body_index, 0);
  EXPECT_FLOAT_EQ(shown.frame.t.x, 0.15f);
  EXPECT_EQ(Eye(fixed_frames), Child(fixed_frames, "origin") ? 2 : 1);

  // a folder shows all of its frames, then hides them
  ClickEye(tree, pinion_frames);
  EXPECT_EQ(Eye(pinion_frames), 1);
  EXPECT_EQ(Eye(Child(pinion_frames, "origin")), 1);
  const size_t with_pinion = FramesShown(workspace);
  EXPECT_EQ(with_pinion, 1u + pinion_frames->childCount());

  // the frames shown stay shown when an edit loads the model again
  tree->setCurrentItem(FindItem(tree, "mesh (gear_mesh)"));
  EditParameter(parameters, "pitch_radius_1", "0.06");
  EXPECT_EQ(FramesShown(workspace), with_pinion);
  pinion_frames = Child(FindItem(tree, "pinion"), "frames");
  EXPECT_EQ(Eye(pinion_frames), 1);

  ClickEye(tree, pinion_frames);
  EXPECT_EQ(Eye(pinion_frames), 0);
  EXPECT_EQ(FramesShown(workspace), 1u);

  // opening a model shows none
  ASSERT_TRUE(workspace.Open(
    QString(SHIFT_EXAMPLES_DIR) + "/force_modules/gear_mesh.json", &error));
  EXPECT_EQ(FramesShown(workspace), 0u);
}

/* the Section box of the Simulation tab gives the viewport the plane cut:
 * its normal, towards the half cut away, turned by the rotation, and its
 * offset along it */
TEST(WorkspaceTree, SectionBoxCutsTheModels) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  shift::gui::Workspace workspace;
  QString error;
  ASSERT_TRUE(workspace.Open(
    QString(SHIFT_EXAMPLES_DIR) + "/force_modules/gear_mesh.json", &error))
    << error.toStdString();
  const shift::gui::Viewport* viewport = workspace.get_viewport();
  EXPECT_FALSE(viewport->get_section_enabled());

  // z-x seen from -: the half at -y is cut away, the plane at y = 0.02
  workspace.set_section(2, 1, 0.02, 0, 0.0);
  EXPECT_TRUE(viewport->get_section_enabled());
  EXPECT_NEAR(viewport->get_section_normal().x, 0.f, 1e-6f);
  EXPECT_NEAR(viewport->get_section_normal().y, -1.f, 1e-6f);
  EXPECT_NEAR(viewport->get_section_normal().z, 0.f, 1e-6f);
  EXPECT_NEAR(viewport->get_section_offset(), -0.02f, 1e-6f);

  // x-y seen from +, turned 90 degrees about x: z turns to -y
  workspace.set_section(0, 0, 0.5, 0, 90.0);
  EXPECT_NEAR(viewport->get_section_normal().x, 0.f, 1e-6f);
  EXPECT_NEAR(viewport->get_section_normal().y, -1.f, 1e-6f);
  EXPECT_NEAR(viewport->get_section_normal().z, 0.f, 1e-6f);
  EXPECT_NEAR(viewport->get_section_offset(), 0.5f, 1e-6f);

  // unchecking the box shows the whole models
  QGroupBox* box = nullptr;
  for(QGroupBox* b : workspace.findChildren<QGroupBox*>()) {
    if(b->title() == "Section") {
      box = b;
    }
  }
  ASSERT_TRUE(box);
  box->setChecked(false);
  EXPECT_FALSE(viewport->get_section_enabled());
}

/* the particles box of the Simulation tab is shown for a model with the
 * particles of a DEM, and colors them by their speed (Viewport::
 * set_particle_speed_colors) */
TEST(WorkspaceTree, ParticleBoxColorsParticlesBySpeed) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  shift::gui::Workspace workspace;
  QGroupBox* box = nullptr;
  for(QGroupBox* b : workspace.findChildren<QGroupBox*>()) {
    if(b->title() == "Particles colored by speed") {
      box = b;
    }
  }
  ASSERT_TRUE(box);
  QString error;
  ASSERT_TRUE(workspace.Open(
    QString(SHIFT_EXAMPLES_DIR) + "/dem/particle_shapes.json", &error))
    << error.toStdString();
  EXPECT_FALSE(box->isHidden());
  const shift::gui::Viewport* viewport = workspace.get_viewport();
  EXPECT_FALSE(viewport->get_particle_speed_colors());

  workspace.set_particle_speed_colors(0.2, 0.1, 0.01);
  EXPECT_TRUE(box->isChecked());
  EXPECT_TRUE(viewport->get_particle_speed_colors());
  EXPECT_FLOAT_EQ(viewport->get_particle_full_speed(), 0.2f);
  EXPECT_FLOAT_EQ(viewport->get_particle_least_opacity(), 0.1f);
  EXPECT_FLOAT_EQ(viewport->get_particle_rest_speed(), 0.01f);
  box->setChecked(false);
  EXPECT_FALSE(viewport->get_particle_speed_colors());

  // a model without particles: no box
  ASSERT_TRUE(workspace.Open(
    QString(SHIFT_EXAMPLES_DIR) + "/force_modules/gear_mesh.json", &error))
    << error.toStdString();
  EXPECT_TRUE(box->isHidden());
}

TEST(WorkspaceTree, EyeHidesTerrainAndSoil) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  shift::gui::Workspace workspace;
  QString error;
  ASSERT_TRUE(workspace.Open(
    QString(SHIFT_EXAMPLES_DIR) + "/terramechanics/sph_blade.json", &error))
    << error.toStdString();
  QTreeWidget* tree;
  QTreeWidget* parameters;
  FindTrees(workspace, tree, parameters);
  const shift::gui::Viewport* viewport = workspace.get_viewport();

  // an SCM ground and an SPH pit in it, both shown at first
  QTreeWidgetItem* ground = FindItem(tree, "ground");
  QTreeWidgetItem* pit = FindItem(tree, "pit");
  ASSERT_TRUE(ground && pit);
  // the pit is in view at once: the ground and its regions open
  EXPECT_TRUE(ground->isExpanded());
  EXPECT_TRUE(pit->parent()->isExpanded());
  // each with the icon of its type
  for(const char* icon : {":/icons/heightmap.png", ":/icons/scm.png",
                          ":/icons/sph.png"}) {
    EXPECT_TRUE(QFile::exists(icon)) << icon;
  }
  EXPECT_FALSE(ground->icon(0).isNull());
  EXPECT_FALSE(pit->icon(0).isNull());
  EXPECT_NE(ground->icon(0).pixmap(32).toImage(),
            pit->icon(0).pixmap(32).toImage());
  EXPECT_EQ(Eye(ground), 1);
  EXPECT_EQ(Eye(pit), 1);
  auto any = [](const std::vector<bool>& hidden) {
    return std::find(hidden.begin(), hidden.end(), true) != hidden.end();
  };
  EXPECT_FALSE(any(viewport->get_hidden_terrains()));
  EXPECT_FALSE(any(viewport->get_hidden_particles()));

  // the eye of the ground hides its surface, not the soil's particles
  ClickEye(tree, ground);
  EXPECT_EQ(Eye(ground), 0);
  EXPECT_TRUE(any(viewport->get_hidden_terrains()));
  EXPECT_FALSE(any(viewport->get_hidden_particles()));

  // the eye of the pit hides its particles
  ClickEye(tree, pit);
  EXPECT_EQ(Eye(pit), 0);
  EXPECT_TRUE(any(viewport->get_hidden_particles()));

  // and shows them again
  ClickEye(tree, ground);
  ClickEye(tree, pit);
  EXPECT_FALSE(any(viewport->get_hidden_terrains()));
  EXPECT_FALSE(any(viewport->get_hidden_particles()));
}

TEST(WorkspaceTree, EyeShowsJointAxesAndHidesBodies) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  shift::gui::Workspace workspace;
  QString error;
  ASSERT_TRUE(workspace.Open(
    QString(SHIFT_EXAMPLES_DIR) + "/joints/screw_and_gear.json", &error))
    << error.toStdString();
  QTreeWidget* tree;
  QTreeWidget* parameters;
  FindTrees(workspace, tree, parameters);
  const shift::gui::Viewport* viewport = workspace.get_viewport();

  // joints with an axis have an eye, hidden at first; a rigid joint has none
  QTreeWidgetItem* bearing = FindItem(tree, "gear_a_bearing (revolute)");
  QTreeWidgetItem* gear = FindItem(tree, "gear_a_to_gear_b (gear)");
  QTreeWidgetItem* screw = FindItem(tree, "screw_right (screw)");
  QTreeWidgetItem* rigid = FindItem(tree, "board_fixed (rigid)");
  ASSERT_TRUE(bearing && gear && screw && rigid);
  EXPECT_EQ(Eye(bearing), 0);
  EXPECT_EQ(Eye(gear), 0);
  EXPECT_EQ(Eye(screw), 0);
  EXPECT_EQ(Eye(rigid), -1);
  EXPECT_TRUE(viewport->get_joint_axes().empty());

  // a revolute joint: one line, along the z axis of its parent frame on the
  // fixed body
  ClickEye(tree, bearing);
  ASSERT_EQ(viewport->get_joint_axes().size(), 1u);
  EXPECT_EQ(viewport->get_joint_axes()[0].body_index, 0);
  EXPECT_EQ(Eye(bearing->parent()), 2);

  // a gear joint: the axes of both gears, on their bodies
  ClickEye(tree, gear);
  ASSERT_EQ(viewport->get_joint_axes().size(), 3u);
  const int gear_a = viewport->get_joint_axes()[1].body_index;
  const int gear_b = viewport->get_joint_axes()[2].body_index;
  EXPECT_NE(gear_a, 0);
  EXPECT_NE(gear_b, 0);
  EXPECT_NE(gear_a, gear_b);
  // in the world the axis of gear a is that of its bearing: the same line
  // (the poses come with the first frame drawn, which offscreen never is)
  const_cast<shift::gui::Viewport*>(viewport)->UpdatePoses();
  shift::gui::Poses poses;
  viewport->get_poses(poses);
  ASSERT_FALSE(poses.bodies.empty());
  auto world = [&](const shift::gui::Viewport::JointAxis& axis) {
    ksl_SE3f_t pose;
    ksl_product_ddf(&poses.bodies[axis.body_index], &axis.line, &pose);
    return std::make_pair(pose.t, pose.R.v2);
  };
  const auto [bearing_point, bearing_axis] =
    world(viewport->get_joint_axes()[0]);
  const auto [gear_point, gear_axis] = world(viewport->get_joint_axes()[1]);
  EXPECT_NEAR(std::fabs(ksl_dot_vvf(&bearing_axis, &gear_axis)), 1.f, 1e-5f);
  ksl_vec3f_t apart;
  ksl_subtract_vvf(&bearing_point, &gear_point, &apart);
  EXPECT_NEAR(ksl_vec3f_l2norm(&apart), 0.f, 1e-5f);

  // the joint color, purple
  EXPECT_NEAR(viewport->get_joint_color().x, 0xa0 / 255.f, 1e-6f);

  // hiding a body; then all of them with their folder, and back
  QTreeWidgetItem* body = FindItem(tree, "gear_a");
  ASSERT_TRUE(body);
  EXPECT_EQ(Eye(body), 1);
  ClickEye(tree, body);
  EXPECT_EQ(Eye(body), 0);
  const std::vector<bool>& hidden = viewport->get_hidden_bodies();
  ASSERT_EQ(std::count(hidden.begin(), hidden.end(), true), 1);
  EXPECT_TRUE(hidden[gear_a]);
  EXPECT_EQ(Eye(body->parent()), 2);
  ClickEye(tree, body->parent());
  EXPECT_EQ(Eye(body->parent()), 1);
  EXPECT_EQ(std::count(viewport->get_hidden_bodies().begin(),
                       viewport->get_hidden_bodies().end(), true),
            0);
  ClickEye(tree, body->parent());
  EXPECT_EQ(std::count(viewport->get_hidden_bodies().begin(),
                       viewport->get_hidden_bodies().end(), true),
            body->parent()->childCount());
}

/* the world direction of the arrow of joint axis i, +z of its line */
static ksl_vec3f_t ArrowDirection(shift::gui::Workspace& workspace,
                                  size_t i) {
  auto* viewport = const_cast<shift::gui::Viewport*>(workspace.get_viewport());
  viewport->UpdatePoses();
  shift::gui::Poses poses;
  viewport->get_poses(poses);
  const auto& axis = viewport->get_joint_axes().at(i);
  ksl_SE3f_t pose;
  ksl_product_ddf(&poses.bodies.at(axis.body_index), &axis.line, &pose);
  ksl_vec3f_t z = pose.R.v2;
  ksl_vec3f_normalize(&z);
  return z;
}

TEST(WorkspaceTree, JointArrowPointsAlongTheGivenAxis) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  shift::gui::Workspace workspace;
  QString error;
  ASSERT_TRUE(workspace.Open(
    QString(SHIFT_EXAMPLES_DIR) + "/joints/screw_and_gear.json", &error))
    << error.toStdString();
  QTreeWidget* tree;
  QTreeWidget* parameters;
  FindTrees(workspace, tree, parameters);
  QTreeWidgetItem* bearing = FindItem(tree, "gear_a_bearing (revolute)");
  ASSERT_TRUE(bearing);
  ClickEye(tree, bearing);
  ASSERT_EQ(workspace.get_viewport()->get_joint_axes().size(), 1u);
  const ksl_vec3f_t given = ArrowDirection(workspace, 0);

  // the axis the file gives, reversed: the arrow turns around
  tree->setCurrentItem(bearing);
  EditParameter(parameters, "axis", "[0, 0, -1]");
  ASSERT_EQ(workspace.get_viewport()->get_joint_axes().size(), 1u);
  const ksl_vec3f_t reversed = ArrowDirection(workspace, 0);
  EXPECT_NEAR(ksl_dot_vvf(&reversed, &given), -1.f, 1e-5f);
}

/* numbers are edited in spin boxes that take only numbers, one for each
number of a vector, with buttons to lengthen or shorten a list of any
length; a string of a set of values is picked from a list */
TEST(WorkspaceTree, ParameterEditorFields) {
  EnsureWorkspaceApplication();
  // only numbers are typed
  shift::gui::NumberSpinBox number;
  int position = 0;
  for(const char* text : {"1", "-2.5e3", " 4E+06", "0.001", "1."}) {
    QString typed(text);
    EXPECT_EQ(number.validate(typed, position), QValidator::Acceptable)
      << text;
  }
  for(const char* text : {"", "-", ".", "2e", "2e-"}) {
    QString typed(text);
    EXPECT_EQ(number.validate(typed, position), QValidator::Intermediate)
      << text;
  }
  for(const char* text : {"x", "[1, 2]", "1,2", "nan", "1e3x"}) {
    QString typed(text);
    EXPECT_EQ(number.validate(typed, position), QValidator::Invalid) << text;
  }
  // its arrows step by a tenth of the place of its leading digit
  number.setValue(9.81);
  number.stepBy(1);
  EXPECT_NEAR(number.value(), 9.91, 1e-12);
  number.setValue(2.0e6);
  number.stepBy(-1);
  EXPECT_NEAR(number.value(), 1.9e6, 1e-6);

  InBuildDirectory directory;
  shift::gui::Workspace workspace;
  QString error;
  ASSERT_TRUE(workspace.Open(
    QString(SHIFT_EXAMPLES_DIR) + "/joints/screw_and_gear.json", &error))
    << error.toStdString();
  QTreeWidget* tree;
  QTreeWidget* parameters;
  FindTrees(workspace, tree, parameters);
  QWidget* panel = parameters->parentWidget();
  auto select = [&](const char* key) {
    tree->setCurrentItem(FindItem(tree, "gear_a_bearing (revolute)"));
    QTreeWidgetItem* row = FindItem(parameters, key);
    EXPECT_TRUE(row) << key;
    parameters->setCurrentItem(row);
  };

  // a vector: a field for each of its numbers, and no text
  select("axis");
  std::vector<QAbstractSpinBox*> fields = NumberFields(panel);
  ASSERT_EQ(fields.size(), 3u);
  EXPECT_FALSE(TextField(panel));
  EXPECT_EQ(fields[2]->text().toStdString(), "1");

  // an axis of no length is not applied: the model stays loaded as it was
  for(auto* field : fields) {
    static_cast<shift::gui::NumberSpinBox*>(field)->setValue(0.0);
  }
  ClickApply(panel);
  QLabel* note = nullptr;
  for(auto* label : panel->findChildren<QLabel*>()) {
    if(label->text().contains("axis needs")) {
      note = label;
    }
  }
  EXPECT_TRUE(note);
  const std::string axis = FindItem(parameters, "axis")->text(1).toStdString();
  EXPECT_NE(axis.find('1'), std::string::npos) << axis;

  // a list of any length: + adds a number after the last, - removes it
  select("damping_coefficients");
  const size_t count = NumberFields(panel).size();
  // the buttons are made again with the fields
  auto click = [&](const QString& text) {
    QToolButton* found = nullptr;
    for(auto* button : panel->findChildren<QToolButton*>()) {
      if(button->text() == text) {
        found = button;
      }
    }
    ASSERT_TRUE(found) << text.toStdString();
    found->click();
    QApplication::processEvents();
  };
  const QString minus = QString::fromUtf8("\u2212");
  click("+");
  EXPECT_EQ(NumberFields(panel).size(), count + 1);
  click(minus);
  EXPECT_EQ(NumberFields(panel).size(), count);
  // a list of one number, applied
  while(NumberFields(panel).size() > 1) {
    click(minus);
  }
  if(NumberFields(panel).empty()) {
    click("+");
  }
  EditParameter(parameters, "damping_coefficients", "[0.25]");
  select("damping_coefficients");
  ASSERT_EQ(NumberFields(panel).size(), 1u);
  EXPECT_EQ(NumberFields(panel)[0]->text().toStdString(), "0.25");

  // the extent x of a heightmap with no regions or scenery does nothing:
  // shown, greyed, with its fields, but not editable
  ASSERT_TRUE(workspace.Open(
    QString(SHIFT_EXAMPLES_DIR) + "/terrain/bricard.json", &error))
    << error.toStdString();
  FindTrees(workspace, tree, parameters);
  panel = parameters->parentWidget();
  tree->setCurrentItem(FindItem(tree, "sinxx+cosyy"));
  ASSERT_TRUE(FindItem(parameters, "x"));
  EXPECT_TRUE(FindItem(parameters, "x")->toolTip(0).contains("no effect"));
  parameters->setCurrentItem(FindItem(parameters, "x"));
  ASSERT_EQ(NumberFields(panel).size(), 2u);
  EXPECT_FALSE(NumberFields(panel)[0]->isEnabled());
  bool noted = false;
  for(auto* label : panel->findChildren<QLabel*>()) {
    noted = noted || label->text().startsWith("no effect");
  }
  EXPECT_TRUE(noted);

  // a list of a fixed length (the extent x of a soil, [first, last]): that
  // many fields, and no buttons to lengthen or shorten it; applied as given
  ASSERT_TRUE(workspace.Open(
    QString(SHIFT_EXAMPLES_DIR) + "/terramechanics/sph_blade.json", &error))
    << error.toStdString();
  FindTrees(workspace, tree, parameters);
  panel = parameters->parentWidget();
  tree->setCurrentItem(FindItem(tree, "ground"));
  ASSERT_TRUE(FindItem(parameters, "x"));
  EXPECT_FALSE(FindItem(parameters, "x")->toolTip(0).contains("no effect"));
  parameters->setCurrentItem(FindItem(parameters, "x"));
  ASSERT_EQ(NumberFields(panel).size(), 2u);
  EXPECT_TRUE(NumberFields(panel)[0]->isEnabled());
  EXPECT_TRUE(panel->findChildren<QToolButton*>().empty());
  EditParameter(parameters, "x", "[-0.6, 2]");
  for(auto* label : panel->findChildren<QLabel*>()) {
    EXPECT_FALSE(label->text().startsWith("not applied"))
      << label->text().toStdString();
  }
  tree->setCurrentItem(FindItem(tree, "ground"));
  ASSERT_TRUE(FindItem(parameters, "x"));
  EXPECT_EQ(FindItem(parameters, "x")->text(1).toStdString(), "[-0.6, 2]");

  // a string of a set of values is picked from them
  ASSERT_TRUE(workspace.Open(
    QString(SHIFT_EXAMPLES_DIR) + "/vehicle/tire_fiala_control.json", &error))
    << error.toStdString();
  FindTrees(workspace, tree, parameters);
  panel = parameters->parentWidget();
  QTreeWidgetItem* tire = nullptr;
  for(QTreeWidgetItemIterator it(tree); *it; ++it) {
    if((*it)->text(0).startsWith("tire (") &&
       (*it)->text(0) != "tire (body)") {
      tire = *it;
    }
  }
  ASSERT_TRUE(tire);
  tree->setCurrentItem(tire);
  ASSERT_TRUE(FindItem(parameters, "tire_type"));
  parameters->setCurrentItem(FindItem(parameters, "tire_type"));
  QComboBox* choices = panel->findChild<QComboBox*>();
  ASSERT_TRUE(choices);
  QStringList items;
  for(int i = 0; i < choices->count(); i++) {
    items << choices->itemText(i);
  }
  EXPECT_EQ(items.join(",").toStdString(), "fiala,pac2002,bekker_wong,iowa,ancf,ring");
  EXPECT_EQ(choices->currentText().toStdString(), "fiala");
}

TEST(WorkspaceTree, SettingsPersist) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  const std::string path =
    (std::filesystem::current_path() / "settings" / "settings.json").string();
  std::filesystem::remove_all(std::filesystem::current_path() / "settings");

  // no file yet: the defaults
  shift::gui::Settings settings;
  ASSERT_TRUE(settings.Load(path));
  EXPECT_EQ(settings.get_frame_scale(),
            shift::gui::Settings::kDefaultFrameScale);

  // saved, with its directory made, keeping keys it does not know
  settings.set_frame_scale(0.5);
  ASSERT_TRUE(settings.Save(path));
  {
    std::ifstream file(path);
    Json::Value json;
    file >> json;
    json["from_a_later_version"] = 7;
    std::ofstream(path) << json;
  }
  shift::gui::Settings read;
  ASSERT_TRUE(read.Load(path));
  EXPECT_EQ(read.get_frame_scale(), 0.5);
  read.set_frame_scale(0.75);
  ASSERT_TRUE(read.Save(path));
  std::ifstream file(path);
  Json::Value json;
  file >> json;
  // grouped as the pages of the Settings dialog
  EXPECT_EQ(json["interface"]["frame_scale"].asDouble(), 0.75);
  EXPECT_EQ(json["interface"]["joint_color"].asString(), "#a040e0");
  EXPECT_EQ(json["interface"]["joint_thickness"].asDouble(),
            shift::gui::Settings::kDefaultJointThickness);
  EXPECT_EQ(json["from_a_later_version"].asInt(), 7);
  EXPECT_FALSE(json.isMember("frame_scale"));

  EXPECT_EQ(json["rendering"]["lod_tolerance"].asDouble(),
            shift::gui::Settings::kDefaultLodTolerance);
  EXPECT_EQ(json["rendering"]["tone_mapping"].asString(), "reinhard");
  EXPECT_EQ(json["flexible_bodies"]["stress_quantity"].asString(),
            "von_mises");

  // the level of detail tolerance, 0 (the meshes themselves) allowed
  read.set_lod_tolerance(0.0);
  ASSERT_TRUE(read.Save(path));
  shift::gui::Settings full;
  ASSERT_TRUE(full.Load(path));
  EXPECT_EQ(full.get_lod_tolerance(), 0.0);
  read.set_lod_tolerance(shift::gui::Settings::kDefaultLodTolerance);

  // of images and videos: the tolerance, 0 allowed, and the factor of the
  // draw distance, at least 1
  EXPECT_EQ(json["rendering"]["export_lod_tolerance"].asDouble(),
            shift::gui::Settings::kDefaultExportLodTolerance);
  EXPECT_EQ(json["rendering"]["export_draw_distance_scale"].asDouble(),
            shift::gui::Settings::kDefaultExportDrawDistanceScale);
  read.set_export_lod_tolerance(0.0);
  read.set_export_draw_distance_scale(5.0);
  ASSERT_TRUE(read.Save(path));
  shift::gui::Settings exported;
  ASSERT_TRUE(exported.Load(path));
  EXPECT_EQ(exported.get_export_lod_tolerance(), 0.0);
  EXPECT_EQ(exported.get_export_draw_distance_scale(), 5.0);
  read.set_export_lod_tolerance(
    shift::gui::Settings::kDefaultExportLodTolerance);
  read.set_export_draw_distance_scale(
    shift::gui::Settings::kDefaultExportDrawDistanceScale);
  for(const char* bad : {"{\"export_lod_tolerance\": -1}",
                         "{\"export_draw_distance_scale\": 0.5}"}) {
    std::ofstream(path) << bad;
    shift::gui::Settings refused;
    std::string refused_error;
    EXPECT_FALSE(refused.Load(path, &refused_error)) << bad;
    EXPECT_NE(refused_error.find("export_"), std::string::npos) << bad;
  }

  // the ray tracer's render scale, from kMinimumRenderScale to 1
  EXPECT_EQ(json["rendering"]["render_scale"].asDouble(),
            shift::gui::Settings::kDefaultRenderScale);
  read.set_render_scale(0.5);
  ASSERT_TRUE(read.Save(path));
  shift::gui::Settings scaled;
  ASSERT_TRUE(scaled.Load(path));
  EXPECT_EQ(scaled.get_render_scale(), 0.5);
  read.set_render_scale(shift::gui::Settings::kDefaultRenderScale);

  // the ray traced view's output scale, 1 by default, from
  // kMinimumRenderScale to 1
  EXPECT_EQ(json["rendering"]["output_scale"].asDouble(), 1.0);
  read.set_output_scale(0.5);
  ASSERT_TRUE(read.Save(path));
  shift::gui::Settings output_scaled;
  ASSERT_TRUE(output_scaled.Load(path));
  EXPECT_EQ(output_scaled.get_output_scale(), 0.5);
  read.set_output_scale(1.0);
  for(const char* scale : {"0.1", "1.5"}) {
    std::ofstream(path) << "{\"output_scale\": " << scale << "}";
    shift::gui::Settings bad_output;
    std::string output_error;
    EXPECT_FALSE(bad_output.Load(path, &output_error)) << scale;
    EXPECT_NE(output_error.find("output_scale"), std::string::npos);
  }

  // the joint color, as #rrggbb
  read.set_joint_color(QColor(0x20, 0x80, 0x40));
  ASSERT_TRUE(read.Save(path));
  shift::gui::Settings colored;
  ASSERT_TRUE(colored.Load(path));
  EXPECT_EQ(colored.get_joint_color(), QColor(0x20, 0x80, 0x40));
  std::ofstream(path) << "{\"joint_color\": \"not a color\"}";
  shift::gui::Settings bad_color;
  EXPECT_FALSE(bad_color.Load(path));
  EXPECT_EQ(bad_color.get_joint_color(),
            shift::gui::Settings::get_default_joint_color());

  // the thickness of the joint axes
  read.set_joint_thickness(0.02);
  ASSERT_TRUE(read.Save(path));
  shift::gui::Settings thick;
  ASSERT_TRUE(thick.Load(path));
  EXPECT_EQ(thick.get_joint_thickness(), 0.02);
  std::ofstream(path) << "{\"joint_thickness\": 0}";
  shift::gui::Settings bad_thickness;
  std::string thickness_error;
  EXPECT_FALSE(bad_thickness.Load(path, &thickness_error));
  EXPECT_NE(thickness_error.find("joint_thickness"), std::string::npos);

  std::ofstream(path) << "{\"lod_tolerance\": -1}";
  shift::gui::Settings bad_tolerance;
  std::string tolerance_error;
  EXPECT_FALSE(bad_tolerance.Load(path, &tolerance_error));
  EXPECT_NE(tolerance_error.find("lod_tolerance"), std::string::npos);

  for(const char* scale : {"0.1", "1.5", "\"half\""}) {
    std::ofstream(path) << "{\"render_scale\": " << scale << "}";
    shift::gui::Settings bad_scale;
    std::string scale_error;
    EXPECT_FALSE(bad_scale.Load(path, &scale_error)) << scale;
    EXPECT_NE(scale_error.find("render_scale"), std::string::npos);
    EXPECT_EQ(bad_scale.get_render_scale(),
              shift::gui::Settings::kDefaultRenderScale);
  }

  // DLSS for the ray traced view: on, in Quality mode, by default, without
  // Ray Reconstruction
  EXPECT_TRUE(thick.is_dlss_enabled());
  EXPECT_EQ(thick.get_dlss_quality(), shift::gui::Dlss::Quality::kQuality);
  EXPECT_FALSE(thick.is_ray_reconstruction_enabled());
  thick.set_dlss_enabled(false);
  thick.set_dlss_quality(shift::gui::Dlss::Quality::kUltraPerformance);
  thick.set_ray_reconstruction_enabled(true);
  ASSERT_TRUE(thick.Save(path));
  {
    std::ifstream saved_file(path);
    Json::Value saved_json;
    saved_file >> saved_json;
    EXPECT_FALSE(saved_json["rendering"]["dlss"].asBool());
    EXPECT_EQ(saved_json["rendering"]["dlss_mode"].asString(),
              "ultra_performance");
    EXPECT_TRUE(saved_json["rendering"]["ray_reconstruction"].asBool());
  }
  shift::gui::Settings upscaled;
  ASSERT_TRUE(upscaled.Load(path));
  EXPECT_FALSE(upscaled.is_dlss_enabled());
  EXPECT_EQ(upscaled.get_dlss_quality(),
            shift::gui::Dlss::Quality::kUltraPerformance);
  EXPECT_TRUE(upscaled.is_ray_reconstruction_enabled());
  std::ofstream(path) << "{\"ray_reconstruction\": \"yes\"}";
  shift::gui::Settings bad_reconstruction;
  std::string reconstruction_error;
  EXPECT_FALSE(bad_reconstruction.Load(path, &reconstruction_error));
  EXPECT_NE(reconstruction_error.find("ray_reconstruction"),
            std::string::npos);
  std::ofstream(path) << "{\"dlss_mode\": \"fast\"}";
  shift::gui::Settings bad_mode;
  std::string mode_error;
  EXPECT_FALSE(bad_mode.Load(path, &mode_error));
  EXPECT_NE(mode_error.find("dlss_mode"), std::string::npos);

  // the tone curve, the exposure, how terrain and soil are drawn, and how
  // flexible bodies are drawn
  thick.set_tone_aces(true);
  thick.set_exposure(-1.5);
  thick.set_smooth_terrain(false);
  thick.set_soil_surface(false);
  thick.set_deformation_scale(20.0);
  thick.set_flex_mesh_surface(true);
  thick.set_flex_element_edges(true);
  thick.set_flex_constrained_nodes(true);
  thick.set_flex_stresses(true);
  ASSERT_TRUE(thick.Save(path));
  shift::gui::Settings drawn;
  ASSERT_TRUE(drawn.Load(path));
  EXPECT_TRUE(drawn.is_tone_aces());
  EXPECT_EQ(drawn.get_exposure(), -1.5);
  EXPECT_FALSE(drawn.is_smooth_terrain());
  EXPECT_FALSE(drawn.is_soil_surface());
  EXPECT_EQ(drawn.get_deformation_scale(), 20.0);
  EXPECT_TRUE(drawn.is_flex_mesh_surface());
  EXPECT_TRUE(drawn.is_flex_element_edges());
  EXPECT_TRUE(drawn.is_flex_constrained_nodes());
  EXPECT_TRUE(drawn.is_flex_stresses());
  std::ofstream(path) << "{\"rendering\": {\"tone_mapping\": \"filmic\"}}";
  shift::gui::Settings bad_tone;
  std::string tone_error;
  EXPECT_FALSE(bad_tone.Load(path, &tone_error));
  EXPECT_NE(tone_error.find("tone_mapping"), std::string::npos);

  // a file of an earlier version, its keys at the top level, is read and
  // written grouped
  std::ofstream(path) << "{\"frame_scale\": 0.3, \"render_scale\": 0.5}";
  shift::gui::Settings earlier;
  ASSERT_TRUE(earlier.Load(path));
  EXPECT_EQ(earlier.get_frame_scale(), 0.3);
  EXPECT_EQ(earlier.get_render_scale(), 0.5);
  ASSERT_TRUE(earlier.Save(path));
  {
    std::ifstream grouped_file(path);
    Json::Value grouped;
    grouped_file >> grouped;
    EXPECT_FALSE(grouped.isMember("frame_scale"));
    EXPECT_EQ(grouped["interface"]["frame_scale"].asDouble(), 0.3);
    EXPECT_EQ(grouped["rendering"]["render_scale"].asDouble(), 0.5);
  }

  // a bad value is reported and the defaults kept
  std::ofstream(path) << "{\"frame_scale\": -1}";
  shift::gui::Settings bad;
  std::string error;
  EXPECT_FALSE(bad.Load(path, &error));
  EXPECT_NE(error.find("frame_scale"), std::string::npos);
  EXPECT_EQ(bad.get_frame_scale(), shift::gui::Settings::kDefaultFrameScale);

  // the viewer reads ~/.shift/settings.json at start
  const QByteArray home = qgetenv("HOME");
  const std::filesystem::path fake_home =
    std::filesystem::current_path() / "home";
  std::filesystem::remove_all(fake_home);
  qputenv("HOME", QByteArray::fromStdString(fake_home.string()));
  shift::gui::Settings saved;
  saved.set_frame_scale(1.5);
  saved.set_joint_color(QColor(255, 0, 0));
  saved.set_joint_thickness(0.03);
  saved.set_dlss_enabled(false);
  saved.set_dlss_quality(shift::gui::Dlss::Quality::kBalanced);
  ASSERT_TRUE(saved.Save(shift::gui::Settings::get_default_path()));
  EXPECT_TRUE(std::filesystem::exists(fake_home / ".shift" / "settings.json"));
  {
    shift::gui::Workspace workspace;
    EXPECT_EQ(workspace.get_settings().get_frame_scale(), 1.5);
    EXPECT_EQ(workspace.get_viewport()->get_frame_axes_scale(), 1.5f);
    const ksl_vec3f_t color = workspace.get_viewport()->get_joint_color();
    EXPECT_EQ(color.x, 1.f);
    EXPECT_EQ(color.y, 0.f);
    EXPECT_EQ(color.z, 0.f);
    EXPECT_EQ(workspace.get_viewport()->get_joint_thickness(), 0.03f);
    EXPECT_FALSE(workspace.get_viewport()->is_dlss_enabled());
    EXPECT_EQ(workspace.get_viewport()->get_dlss_quality(),
              shift::gui::Dlss::Quality::kBalanced);
  }
  qputenv("HOME", home);
}

/* a pendulum turned 0.5 rad about z, so that its body's frame is not the
world's, with keys added to its model_parameters (each followed by a
comma); written to name in the working directory */
static void WriteFollowModel(const std::string& name, const std::string& keys) {
  std::ofstream file(name);
  file << R"({
  "model_parameters": {
    )" << keys << R"(
    "version": "0.2",
    "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
              "time": "seconds"},
    "gravity": [0.0, 0.0, 9.81],
    "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_span": 0.0, "time_step": 0.01}]
  },
  "assemblies": [{"name": "a",
    "bodies": [{"name": "bob", "center_of_mass": [1.0, 0.0, 0.0],
                "inertia": {"mass": 1.0, "Ixx": 0.1, "Iyy": 0.1, "Izz": 0.1,
                            "Ixy": 0.0, "Iyz": 0.0, "Izx": 0.0}}],
    "joints": [{"name": "pin", "type": "revolute",
                "parent": [["fixed"], "origin"], "child": [["bob"], "origin"],
                "initial_displacement": 0.5}]}]
})";
}

/* the widgets of the camera box */
struct CameraBox {
  QComboBox* body = nullptr;
  QComboBox* mode = nullptr;
  QCheckBox* follow = nullptr;
  QDoubleSpinBox* nearest = nullptr;
  QPushButton* start = nullptr;
  explicit CameraBox(shift::gui::Workspace& workspace) {
    QGroupBox* box = nullptr;
    for(QGroupBox* b : workspace.findChildren<QGroupBox*>()) {
      if(b->title() == "Camera") {
        box = b;
      }
    }
    if(!box) {
      return;
    }
    const auto combos = box->findChildren<QComboBox*>();
    body = combos.size() > 0 ? combos[0] : nullptr;
    mode = combos.size() > 1 ? combos[1] : nullptr;
    follow = box->findChild<QCheckBox*>();
    const auto boxes = box->findChildren<QDoubleSpinBox*>();
    nearest = boxes.empty() ? nullptr : boxes[0];
    for(QPushButton* button : box->findChildren<QPushButton*>()) {
      if(button->text() == "Start here") {
        start = button;
      }
    }
  }
};

/* the point p of the body's frame in the world */
static ksl_vec3f_t OnBody(const ksl_SE3f_t& pose, const ksl_vec3f_t& p) {
  ksl_vec3f_t world;
  ksl_product_dvf(&pose, &p, &world);
  return world;
}

static void ExpectNear(const ksl_vec3f_t& a, const ksl_vec3f_t& b,
                       float tolerance) {
  EXPECT_NEAR(a.x, b.x, tolerance);
  EXPECT_NEAR(a.y, b.y, tolerance);
  EXPECT_NEAR(a.z, b.z, tolerance);
}

/* a model without follow_camera opens as before: following nothing */
TEST(WorkspaceTree, FollowCameraNoneFollowsNothing) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  WriteFollowModel("follow_none.json", "");
  shift::gui::Workspace workspace;
  QString error;
  ASSERT_TRUE(workspace.Open("follow_none.json", &error))
    << error.toStdString();
  EXPECT_LT(workspace.get_viewport()->get_follow_body(), 0);
  const shift::gui::Drone::Distances& distances =
    workspace.get_viewport()->get_drone_distances();
  EXPECT_EQ(distances.nearest, 15.f);
  EXPECT_EQ(distances.pull_back, 2.5f);
}

/* each mode starts following the body, the camera at the start relative
to the body: looking at its origin without R, along R's x with it */
TEST(WorkspaceTree, FollowCameraStartsInItsMode) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  const std::pair<const char*, shift::gui::Viewport::FollowMode> modes[] = {
    {"body", shift::gui::Viewport::FollowMode::kBody},
    {"ground", shift::gui::Viewport::FollowMode::kGround},
    {"drone", shift::gui::Viewport::FollowMode::kDrone}};
  for(const auto& [mode, expected] : modes) {
    SCOPED_TRACE(mode);
    WriteFollowModel("follow_mode.json",
                     std::string(R"("follow_camera": {"body": "bob", "mode": ")") +
                       mode +
                       R"(", "start": {"T": [-9.0, 2.0, -4.0]},
                         "drone": {"nearest": 6.0}},)");
    shift::gui::Workspace workspace;
    QString error;
    ASSERT_TRUE(workspace.Open("follow_mode.json", &error))
      << error.toStdString();
    const shift::gui::Viewport* viewport = workspace.get_viewport();
    ASSERT_GE(viewport->get_follow_body(), 0);
    EXPECT_EQ(viewport->get_follow_mode(), expected);
    CameraBox box(workspace);
    ASSERT_TRUE(box.follow && box.mode && box.body && box.nearest);
    EXPECT_TRUE(box.follow->isChecked());
    EXPECT_EQ(box.body->currentText(), "bob");
    EXPECT_EQ(box.mode->currentText(), mode);
    EXPECT_EQ(box.nearest->value(), 6.0);
    EXPECT_EQ(viewport->get_drone_distances().nearest, 6.f);
    // the clearances not given, as near as nearest asks: 6 / 15 of 3 m
    EXPECT_NEAR(viewport->get_drone_distances().ground_clearance, 1.2f,
                1e-5f);
    const ksl_SE3f_t& pose =
      viewport->get_body_pose(viewport->get_follow_body());
    // the body's frame turned by the joint: the start is in it
    EXPECT_NEAR(pose.v[0].y, std::sin(0.5f), 1e-4f);
    const ksl_vec3f_t eye = OnBody(pose, ksl_vec3f(-9.f, 2.f, -4.f));
    const shift::gui::Camera& camera = viewport->get_camera();
    const ksl_vec3f_t position = camera.get_position();
    // looking at the body's origin
    ksl_vec3f_t to_body;
    ksl_subtract_vvf(&pose.t, &position, &to_body);
    ksl_vec3f_normalize(&to_body);
    const ksl_vec3f_t forward = camera.get_forward();
    EXPECT_NEAR(ksl_dot_vvf(&forward, &to_body), 1.f, 1e-4f);
    if(expected == shift::gui::Viewport::FollowMode::kDrone) {
      // the drone keeps the bearing, its distance and elevation its own
      // (Drone::Start), no nearer than nearest
      ksl_vec3f_t offset;
      ksl_subtract_vvf(&position, &pose.t, &offset);
      EXPECT_GE(ksl_vec3f_l2norm(&offset), 6.f - 1e-3f);
    } else {
      ExpectNear(position, eye, 1e-3f);
    }
  }

  // with R, the camera looks along its x: here the body's +y
  WriteFollowModel("follow_r.json", R"("follow_camera": {"body": "bob",
    "start": {"T": [0.0, -5.0, -1.0],
              "R": [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]}},)");
  shift::gui::Workspace workspace;
  QString error;
  ASSERT_TRUE(workspace.Open("follow_r.json", &error)) << error.toStdString();
  const shift::gui::Viewport* viewport = workspace.get_viewport();
  const ksl_SE3f_t& pose = viewport->get_body_pose(viewport->get_follow_body());
  const shift::gui::Camera& camera = viewport->get_camera();
  ExpectNear(camera.get_position(), OnBody(pose, ksl_vec3f(0.f, -5.f, -1.f)),
             1e-3f);
  ExpectNear(camera.get_forward(), pose.v[1], 1e-4f);
}

/* a body that is not the model's is reported, and the model still opens */
TEST(WorkspaceTree, FollowCameraMissingBodyIsReported) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  WriteFollowModel("follow_missing.json",
                   R"("follow_camera": {"body": "chassis"},)");
  shift::gui::Workspace workspace;
  QString error;
  ASSERT_TRUE(workspace.Open("follow_missing.json", &error))
    << error.toStdString();
  EXPECT_LT(workspace.get_viewport()->get_follow_body(), 0);
  EXPECT_TRUE(workspace.statusBar()->currentMessage().contains(
    "follow_camera: no body named \"chassis\""))
    << workspace.statusBar()->currentMessage().toStdString();
}

/* the camera box's changes are written to follow_camera by File > Save, and
the model opened again starts with them */
TEST(WorkspaceTree, FollowCameraSavedFromThePanel) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  WriteFollowModel("follow_saved.json", "");
  ksl_vec3f_t start_world;
  {
    shift::gui::Workspace workspace;
    QString error;
    ASSERT_TRUE(workspace.Open("follow_saved.json", &error))
      << error.toStdString();
    CameraBox box(workspace);
    ASSERT_TRUE(box.body && box.mode && box.nearest && box.start);
    const int bob = box.body->findText("bob");
    ASSERT_GE(bob, 0);
    box.body->setCurrentIndex(bob);
    emit box.body->activated(bob);
    box.mode->setCurrentIndex(1);
    emit box.mode->activated(1);
    box.nearest->setValue(7.0);
    box.start->click();
    start_world = workspace.get_viewport()->get_camera().get_position();
    // live in the viewport before it is saved
    EXPECT_EQ(workspace.get_viewport()->get_drone_distances().nearest, 7.f);
    ASSERT_TRUE(workspace.SaveModel(&error)) << error.toStdString();
  }
  const Json::Value saved = ReadJson("follow_saved.json");
  const Json::Value& follow = saved["model_parameters"]["follow_camera"];
  EXPECT_EQ(follow["body"].asString(), "bob");
  EXPECT_EQ(follow["mode"].asString(), "ground");
  // only what the panel changed: the drone's nearest, not its other keys
  EXPECT_EQ(follow["drone"].getMemberNames(),
            std::vector<std::string>{"nearest"});
  EXPECT_EQ(follow["drone"]["nearest"].asDouble(), 7.0);
  EXPECT_EQ(follow["start"]["T"].size(), 3u);
  EXPECT_EQ(follow["start"]["R"].size(), 3u);

  shift::gui::Workspace workspace;
  QString error;
  ASSERT_TRUE(workspace.Open("follow_saved.json", &error))
    << error.toStdString();
  const shift::gui::Viewport* viewport = workspace.get_viewport();
  ASSERT_GE(viewport->get_follow_body(), 0);
  EXPECT_EQ(viewport->get_follow_mode(),
            shift::gui::Viewport::FollowMode::kGround);
  EXPECT_EQ(viewport->get_drone_distances().nearest, 7.f);
  CameraBox box(workspace);
  EXPECT_EQ(box.mode->currentText(), "ground");
  EXPECT_EQ(box.nearest->value(), 7.0);
  // the camera where it was when the start was taken, to the file's 0.1 mm
  ExpectNear(viewport->get_camera().get_position(), start_world, 2e-3f);
}

/* every key of follow_camera's drone and its groups, given another value
than its default, comes to the viewport and the camera panel; saved after
an edit and opened again, the model holds and gives them all; a group
setting changed in the panel is live and is the only key the file gains */
TEST(WorkspaceTree, FollowCameraEveryDroneKeyRoundTrips) {
  EnsureWorkspaceApplication();
  InBuildDirectory directory;
  // the groups' keys from the table: a number 1.5 times its default (a
  // share half way to 1, a key in proportion 0.25 m), a count one more, a
  // switch turned, a list 0.5 more each
  Json::Value drone(Json::objectValue);
  drone["nearest"] = 6.0;
  drone["establishing_shot"] = 2.0;
  drone["greatest_height"] = 3.0;
  drone["least_distance"] = 7.5;
  drone["look_ahead"] = 0.25;
  drone["pull_out_time"] = 30.0;
  drone["pull_out"] = 1.3;
  drone["tree_profile"] = true;
  for(const shift::core::FollowCameraSetting& setting :
      shift::core::FollowCameraSettings()) {
    Json::Value& value = drone[setting.group][setting.key];
    switch(setting.kind) {
    case shift::core::FollowCameraSetting::Kind::kSwitch:
      value = setting.value == 0.0;
      break;
    case shift::core::FollowCameraSetting::Kind::kCount:
      value = int(setting.value) + 1;
      break;
    case shift::core::FollowCameraSetting::Kind::kList:
      value = Json::Value(Json::arrayValue);
      for(const double number : setting.list) {
        value.append(number + 0.5);
      }
      break;
    case shift::core::FollowCameraSetting::Kind::kNumber:
      value = setting.proportional ? 0.25
              : setting.most <= 1.0 ? 0.5 * (setting.value + setting.most) -
                                        0.01
                                    : 1.5 * setting.value;
      break;
    }
  }
  Json::StreamWriterBuilder writer;
  writer["indentation"] = "";
  const std::string keys =
    R"("follow_camera": {"body": "bob", "mode": "drone", "frame_lag": 0.5,
      "frame_jump": 2.0, "drone": )" +
    Json::writeString(writer, drone) + "},";
  WriteFollowModel("follow_every.json", keys);
  const auto expect_given = [&](const shift::gui::Workspace& workspace) {
    const shift::gui::Viewport* viewport = workspace.get_viewport();
    const shift::gui::Drone::Distances& d = viewport->get_drone_distances();
    EXPECT_EQ(d.nearest, 6.f);
    EXPECT_EQ(d.establishing_shot, 2.f);
    EXPECT_EQ(d.greatest_height, 3.f);
    EXPECT_EQ(d.least_distance, 7.5f);
    EXPECT_EQ(d.look_ahead, 0.25f);
    EXPECT_EQ(d.pull_out_time, 30.f);
    EXPECT_EQ(d.pull_out, 1.3f);
    EXPECT_TRUE(d.tree_profile);
    for(const shift::core::FollowCameraSetting& setting :
        shift::core::FollowCameraSettings()) {
      SCOPED_TRACE(std::string(setting.group) + "." + setting.key);
      const shift::gui::Drone::SettingField* field =
        shift::gui::Drone::FindSettingField(setting.group, setting.key);
      ASSERT_NE(field, nullptr);
      const Json::Value& value = drone[setting.group][setting.key];
      if(field->number) {
        EXPECT_EQ(d.*field->number, float(value.asDouble()));
      } else if(field->count) {
        EXPECT_EQ(d.*field->count, value.asInt());
      } else if(field->flag) {
        EXPECT_EQ(d.*field->flag, value.asBool());
      } else {
        const std::vector<float>& list = d.*field->list;
        ASSERT_EQ(list.size(), value.size());
        for(Json::ArrayIndex i = 0; i < value.size(); i++) {
          EXPECT_EQ(list[i], float(value[i].asDouble()));
        }
      }
      // and in the panel
      const QString name =
        QString("drone.%1.%2").arg(setting.group, setting.key);
      if(field->number) {
        const auto* box = workspace.findChild<QDoubleSpinBox*>(name);
        ASSERT_NE(box, nullptr);
        EXPECT_NEAR(box->value(), value.asDouble(), 1e-4);
      } else if(field->count) {
        const auto* box = workspace.findChild<QSpinBox*>(name);
        ASSERT_NE(box, nullptr);
        EXPECT_EQ(box->value(), value.asInt());
      } else if(field->flag) {
        const auto* box = workspace.findChild<QCheckBox*>(name);
        ASSERT_NE(box, nullptr);
        EXPECT_EQ(box->isChecked(), value.asBool());
      } else {
        EXPECT_NE(workspace.findChild<QLineEdit*>(name), nullptr);
      }
    }
    const auto* lag = workspace.findChild<QDoubleSpinBox*>("frame_lag");
    const auto* jump = workspace.findChild<QDoubleSpinBox*>("frame_jump");
    ASSERT_TRUE(lag && jump);
    EXPECT_EQ(lag->value(), 0.5);
    EXPECT_EQ(jump->value(), 2.0);
    const auto* shot = workspace.findChild<QDoubleSpinBox*>("drone.pull_out");
    ASSERT_NE(shot, nullptr);
    EXPECT_NEAR(shot->value(), 1.3, 1e-9);
  };
  {
    shift::gui::Workspace workspace;
    QString error;
    ASSERT_TRUE(workspace.Open("follow_every.json", &error))
      << error.toStdString();
    expect_given(workspace);
    // an edit, and saved
    auto* speed =
      workspace.findChild<QDoubleSpinBox*>("drone.flight.max_speed");
    ASSERT_NE(speed, nullptr);
    speed->setValue(33.0);
    EXPECT_EQ(workspace.get_viewport()->get_drone_distances().max_speed,
              33.f);
    ASSERT_TRUE(workspace.SaveModel(&error)) << error.toStdString();
  }
  drone["flight"]["max_speed"] = 33.0;
  const Json::Value saved = ReadJson("follow_every.json");
  EXPECT_EQ(saved["model_parameters"]["follow_camera"]["drone"], drone);
  {
    shift::gui::Workspace workspace;
    QString error;
    ASSERT_TRUE(workspace.Open("follow_every.json", &error))
      << error.toStdString();
    expect_given(workspace);
  }

  // none given: one changed in the panel is the only key written; a key in
  // proportion set back to "in proportion" leaves the file again
  WriteFollowModel("follow_one.json",
                   R"("follow_camera": {"body": "bob", "mode": "drone"},)");
  {
    shift::gui::Workspace workspace;
    QString error;
    ASSERT_TRUE(workspace.Open("follow_one.json", &error))
      << error.toStdString();
    auto* lag = workspace.findChild<QDoubleSpinBox*>("drone.water.lag");
    auto* margin =
      workspace.findChild<QDoubleSpinBox*>("drone.trees.camera_margin");
    auto* reach = workspace.findChild<QLineEdit*>("drone.framing.side_reach");
    ASSERT_TRUE(lag && margin && reach);
    EXPECT_EQ(lag->value(), 1.0);
    EXPECT_EQ(reach->text(), "8, 16, 24");
    lag->setValue(2.5);
    margin->setValue(0.4);
    margin->setValue(-1.0);
    reach->setText("5, 10, 15");
    emit reach->editingFinished();
    reach->setText("5, 10"); // not three: refused, the list as it was
    emit reach->editingFinished();
    EXPECT_EQ(reach->text(), "5, 10, 15");
    const shift::gui::Drone::Distances& d =
      workspace.get_viewport()->get_drone_distances();
    EXPECT_EQ(d.water_lag, 2.5f);
    EXPECT_EQ(d.tree_camera_margin, -1.f);
    EXPECT_EQ(d.side_reach, (std::vector<float>{5.f, 10.f, 15.f}));
    ASSERT_TRUE(workspace.SaveModel(&error)) << error.toStdString();
  }
  const Json::Value one = ReadJson("follow_one.json");
  const Json::Value& written = one["model_parameters"]["follow_camera"]["drone"];
  EXPECT_EQ(written.getMemberNames(),
            (std::vector<std::string>{"framing", "water"}));
  EXPECT_EQ(written["water"].getMemberNames(),
            std::vector<std::string>{"lag"});
  EXPECT_EQ(written["water"]["lag"].asDouble(), 2.5);
  EXPECT_EQ(written["framing"]["side_reach"].size(), 3u);
}

/* the shutter angle the viewer takes: the command line's over the model's
follow_camera shutter_angle, the model's over the viewer's setting */
TEST(WorkspaceShutter, CommandLineOverTheModelOverTheSetting) {
  shift::core::FollowCamera follow;
  EXPECT_EQ(shift::gui::Workspace::ShutterAngle(nullptr, 180.0, 0.0), 180.0);
  EXPECT_EQ(shift::gui::Workspace::ShutterAngle(&follow, 120.0, 0.0), 120.0);
  Json::Value keys(Json::objectValue);
  keys["body"] = "bob";
  keys["shutter_angle"] = 60.0;
  follow.ReadJSON(keys);
  EXPECT_EQ(shift::gui::Workspace::ShutterAngle(&follow, 180.0, 0.0), 60.0);
  EXPECT_EQ(shift::gui::Workspace::ShutterAngle(&follow, 180.0, 90.0), 90.0);
}
