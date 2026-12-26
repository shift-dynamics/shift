#include "shift/core/checkpoint.h"

#include <H5Cpp.h>

#include <cmath>
#include <cstring>
#include <filesystem>
#include <map>
#include <memory>
#include <set>

#include "shift/core/exception.h"

namespace shift {
namespace core {
namespace checkpoint {

/*! \brief an HDF5 identifier closed with its object */
class Handle {
public:
  Handle(hid_t id, herr_t (*close)(hid_t))
    : id_(id)
    , close_(close) {
    if(id_ < 0) {
      throw shift::core::Exception("checkpoint: an HDF5 call failed");
    }
  }
  ~Handle() {
    if(id_ >= 0) {
      close_(id_);
    }
  }
  Handle(const Handle&) = delete;
  Handle& operator=(const Handle&) = delete;
  hid_t get() const {
    return id_;
  }

private:
  hid_t id_;
  herr_t (*close_)(hid_t);
};

/* the HDF5 integer type of kind, native in memory or little-endian in the
file */
static hid_t IntegerType(shift::core::checkpoint::Type::Kind kind,
                         bool memory) {
  using Kind = shift::core::checkpoint::Type::Kind;
  switch(kind) {
  case Kind::kInt8:
    return memory ? H5T_NATIVE_INT8 : H5T_STD_I8LE;
  case Kind::kInt16:
    return memory ? H5T_NATIVE_INT16 : H5T_STD_I16LE;
  case Kind::kInt32:
    return memory ? H5T_NATIVE_INT32 : H5T_STD_I32LE;
  case Kind::kInt64:
    return memory ? H5T_NATIVE_INT64 : H5T_STD_I64LE;
  case Kind::kUint8:
  case Kind::kBool:
    return memory ? H5T_NATIVE_UINT8 : H5T_STD_U8LE;
  case Kind::kUint16:
    return memory ? H5T_NATIVE_UINT16 : H5T_STD_U16LE;
  case Kind::kUint32:
    return memory ? H5T_NATIVE_UINT32 : H5T_STD_U32LE;
  case Kind::kUint64:
  default:
    return memory ? H5T_NATIVE_UINT64 : H5T_STD_U64LE;
  }
}

/* a new HDF5 type of the description: the native one of memory, or the
portable one of the file, its compound members packed */
static hid_t CreateType(const shift::core::checkpoint::Type& type,
                        bool memory) {
  using Kind = shift::core::checkpoint::Type::Kind;
  switch(type.kind) {
  case Kind::kFloat64:
    return H5Tcopy(memory ? H5T_NATIVE_DOUBLE : H5T_IEEE_F64LE);
  case Kind::kFloat32:
    return H5Tcopy(memory ? H5T_NATIVE_FLOAT : H5T_IEEE_F32LE);
  case Kind::kBool: {
    const hid_t id = H5Tenum_create(IntegerType(Kind::kUint8, memory));
    uint8_t value = 0;
    H5Tenum_insert(id, "FALSE", &value);
    value = 1;
    H5Tenum_insert(id, "TRUE", &value);
    return id;
  }
  case Kind::kEnum: {
    const hid_t base = IntegerType(type.base, memory);
    const hid_t id = H5Tenum_create(base);
    for(const auto& [value, name] : type.names) {
      /* the value as the base integer, converted from int64 */
      unsigned char bytes[8] = {};
      std::memcpy(bytes, &value, sizeof(value));
      H5Tconvert(H5T_NATIVE_INT64, base, 1, bytes, nullptr, H5P_DEFAULT);
      H5Tenum_insert(id, name.c_str(), bytes);
    }
    return id;
  }
  case Kind::kArray: {
    Handle element(CreateType(*type.element, memory), H5Tclose);
    const hsize_t length = type.length;
    return H5Tarray_create2(element.get(), 1, &length);
  }
  case Kind::kCompound: {
    std::vector<std::unique_ptr<Handle>> members;
    size_t size = 0;
    for(const auto& member : type.members) {
      members.push_back(
        std::make_unique<Handle>(CreateType(*member.type, memory), H5Tclose));
      size += H5Tget_size(members.back()->get());
    }
    const hid_t id = H5Tcreate(H5T_COMPOUND, memory ? type.size : size);
    size_t offset = 0;
    for(size_t i = 0; i < members.size(); i++) {
      const hid_t member = members[i]->get();
      H5Tinsert(id, type.members[i].name.c_str(),
                memory ? type.members[i].offset : offset, member);
      offset += H5Tget_size(member);
    }
    return id;
  }
  default:
    return H5Tcopy(IntegerType(type.kind, memory));
  }
}

/* a description of an HDF5 type of the file, for messages */
static std::string Describe(hid_t id) {
  switch(H5Tget_class(id)) {
  case H5T_FLOAT:
    return std::to_string(8 * H5Tget_size(id)) + "-bit floating point";
  case H5T_INTEGER:
    return std::to_string(8 * H5Tget_size(id)) + "-bit integer";
  case H5T_ENUM:
    return "enumeration";
  case H5T_ARRAY:
    return "array";
  case H5T_COMPOUND:
    return "struct";
  case H5T_STRING:
    return "string";
  default:
    return "unsupported type";
  }
}

/* why the type of the file does not hold values of the description, empty
if it does; where names the value */
static std::string Mismatch(hid_t file, const shift::core::checkpoint::Type& type,
                            const std::string& where) {
  using Kind = shift::core::checkpoint::Type::Kind;
  const H5T_class_t found = H5Tget_class(file);
  auto expected = [&](const std::string& what) {
    return where + " is a " + Describe(file) + ", not a " + what;
  };
  switch(type.kind) {
  case Kind::kFloat64:
  case Kind::kFloat32:
    return found == H5T_FLOAT ? "" : expected("floating point number");
  case Kind::kBool:
  case Kind::kEnum: {
    if(found != H5T_ENUM) {
      return expected(type.kind == Kind::kBool ? "boolean" : "enumeration");
    }
    std::set<std::string> names;
    if(type.kind == Kind::kBool) {
      names = {"FALSE", "TRUE"};
    }
    for(const auto& entry : type.names) {
      names.insert(entry.second);
    }
    const int count = H5Tget_nmembers(file);
    for(int i = 0; i < count; i++) {
      char* name = H5Tget_member_name(file, unsigned(i));
      const std::string text = name ? name : "";
      H5free_memory(name);
      if(!names.count(text)) {
        return where + " has the value '" + text +
               "', which this shift does not know";
      }
    }
    return "";
  }
  case Kind::kArray: {
    if(found != H5T_ARRAY || H5Tget_array_ndims(file) != 1) {
      return expected("array of " + std::to_string(type.length));
    }
    hsize_t length = 0;
    H5Tget_array_dims2(file, &length);
    if(length != type.length) {
      return where + " is an array of " + std::to_string(length) + ", not " +
             std::to_string(type.length);
    }
    Handle element(H5Tget_super(file), H5Tclose);
    return Mismatch(element.get(), *type.element, where + "[]");
  }
  case Kind::kCompound: {
    if(found != H5T_COMPOUND) {
      return expected("struct");
    }
    std::map<std::string, int> members;
    const int count = H5Tget_nmembers(file);
    for(int i = 0; i < count; i++) {
      char* name = H5Tget_member_name(file, unsigned(i));
      members[name ? name : ""] = i;
      H5free_memory(name);
    }
    std::string missing, extra;
    for(const auto& member : type.members) {
      auto it = members.find(member.name);
      if(it == members.end()) {
        missing += (missing.empty() ? "" : ", ") + member.name;
        continue;
      }
      Handle stored(H5Tget_member_type(file, unsigned(it->second)), H5Tclose);
      const std::string why =
        Mismatch(stored.get(), *member.type, where + "." + member.name);
      if(!why.empty()) {
        return why;
      }
      members.erase(it);
    }
    for(const auto& [name, index] : members) {
      extra += (extra.empty() ? "" : ", ") + name;
    }
    if(!missing.empty() || !extra.empty()) {
      return where + " has " +
             (missing.empty() ? "" : "no member " + missing +
                                       (extra.empty() ? "" : " and "))
             + (extra.empty() ? "" : "the unknown member " + extra);
    }
    return "";
  }
  default:
    return found == H5T_INTEGER ? "" : expected("integer");
  }
}

/* what was read from a group and the versions stated in it, kept for the
group and its groups however many archives are made of them */
struct Record {
  std::set<std::string> read;
  std::map<std::string, std::shared_ptr<Record>> children;
  /* schema, the version of the checkpoint and that of this shift */
  struct Version {
    std::string schema;
    int stored;
    int current;
  };
  std::vector<Version> versions;
};

struct Archive::Node {
  std::shared_ptr<Node> parent;
  std::string name;
  std::unique_ptr<H5::Group> group;
  std::shared_ptr<Record> record = std::make_shared<Record>();
};

} // namespace checkpoint
} // namespace core
} // namespace shift

shift::core::checkpoint::Archive::Archive(const H5::Group& group, bool saving)
  : node_(std::make_shared<Node>())
  , saving_(saving) {
  node_->group = std::make_unique<H5::Group>(group);
}

shift::core::checkpoint::Archive::Archive(std::shared_ptr<Node> node,
                                          bool saving)
  : node_(std::move(node))
  , saving_(saving) {}

shift::core::checkpoint::Archive::~Archive() {}

H5::Group& shift::core::checkpoint::Archive::Get() const {
  if(!node_->group) {
    Archive parent(node_->parent, saving_);
    H5::Group& group = parent.Get();
    if(saving_ && !group.nameExists(node_->name)) {
      node_->group = std::make_unique<H5::Group>(group.createGroup(node_->name));
    } else if(group.nameExists(node_->name)) {
      node_->group = std::make_unique<H5::Group>(group.openGroup(node_->name));
      node_->parent->record->read.insert(node_->name);
    } else {
      parent.Missing(node_->name);
    }
  }
  return *node_->group;
}

std::string shift::core::checkpoint::Archive::get_path() const {
  if(node_->group) {
    return node_->group->getObjName();
  }
  return Archive(node_->parent, saving_).get_path() + "/" + node_->name;
}

std::string shift::core::checkpoint::Archive::Versions() const {
  std::string text;
  for(const Node* node = node_.get(); node; node = node->parent.get()) {
    for(const auto& v : node->record->versions) {
      text += (text.empty() ? "" : "; ") + v.schema + " version " +
              std::to_string(v.stored) + " in the checkpoint, " +
              std::to_string(v.current) + " in this shift";
    }
  }
  return text.empty() ? "no version stated" : text;
}

void shift::core::checkpoint::Archive::Missing(const std::string& name) const {
  throw shift::core::Exception(
    "checkpoint: " + get_path() + "/" + name + " is missing (" + Versions() +
    "); was the checkpoint taken of this model, or does it need a migration "
    "(shift-cli --migrate-checkpoint)?");
}

int shift::core::checkpoint::Archive::Version(const std::string& schema,
                                              int current) {
  const std::string attribute = "version:" + schema;
  H5::Group& group = Get();
  if(saving_) {
    if(group.attrExists(attribute)) {
      throw shift::core::Exception("checkpoint: " + get_path() +
                                   " states the version of " + schema +
                                   " twice");
    }
    const int32_t value = current;
    H5::DataSpace scalar;
    group.createAttribute(attribute, H5::PredType::STD_I32LE, scalar)
      .write(H5::PredType::NATIVE_INT32, &value);
    node_->record->versions.push_back({schema, current, current});
    return current;
  }
  if(!group.attrExists(attribute)) {
    throw shift::core::Exception(
      "checkpoint: " + get_path() + " has no version of " + schema +
      " (this shift reads version " + std::to_string(current) +
      "); it was taken of another model or by another shift");
  }
  int32_t stored = 0;
  group.openAttribute(attribute).read(H5::PredType::NATIVE_INT32, &stored);
  node_->record->versions.push_back({schema, stored, current});
  if(stored > current || stored < 1) {
    throw shift::core::Exception(
      "checkpoint: " + get_path() + " holds version " +
      std::to_string(stored) + " of " + schema + "; this shift reads up to " +
      "version " + std::to_string(current) +
      (stored > current ? " (the checkpoint was written by a newer shift)"
                        : ""));
  }
  return stored;
}

shift::core::checkpoint::Archive
shift::core::checkpoint::Archive::Group(const std::string& name) {
  auto node = std::make_shared<Node>();
  node->parent = node_;
  node->name = name;
  std::shared_ptr<Record>& record = node_->record->children[name];
  if(!record) {
    if(saving_ && Has(name)) {
      throw shift::core::Exception("checkpoint: " + get_path() + "/" + name +
                                   " is written twice");
    }
    record = std::make_shared<Record>();
  }
  node->record = record;
  return Archive(node, saving_);
}

bool shift::core::checkpoint::Archive::Has(const std::string& name) const {
  if(!node_->group) {
    /* a group not yet written holds nothing; one that is not in the file
    neither */
    if(saving_) {
      return false;
    }
    Archive parent(node_->parent, saving_);
    if(!parent.Has(node_->name)) {
      return false;
    }
  }
  return Get().nameExists(name);
}

size_t shift::core::checkpoint::Archive::Count(const std::string& name) const {
  if(!Has(name)) {
    Missing(name);
  }
  H5::DataSet dataset = Get().openDataSet(name);
  return size_t(dataset.getSpace().getSimpleExtentNpoints());
}

void shift::core::checkpoint::Archive::Data(const std::string& name,
                                            void* data, size_t count,
                                            const Type& type, bool scalar) {
  const std::string where = get_path() + "/" + name;
  Handle memory(CreateType(type, true), H5Tclose);
  if(saving_) {
    if(Has(name)) {
      throw shift::core::Exception("checkpoint: " + where +
                                   " is written twice");
    }
    Handle file(CreateType(type, false), H5Tclose);
    const hsize_t length = count;
    Handle space(scalar ? H5Screate(H5S_SCALAR)
                        : H5Screate_simple(1, &length, nullptr),
                 H5Sclose);
    Handle properties(H5Pcreate(H5P_DATASET_CREATE), H5Pclose);
    /* large values, such as the nodes of a terrain or the particles of a
    DEM, are compressed */
    const size_t element = H5Tget_size(file.get());
    if(!scalar && count * element > 65536) {
      const hsize_t chunk =
        std::min<hsize_t>(length, std::max<hsize_t>(1, (1 << 20) / element));
      H5Pset_chunk(properties.get(), 1, &chunk);
      H5Pset_deflate(properties.get(), 1);
    }
    Handle dataset(H5Dcreate2(Get().getId(), name.c_str(), file.get(),
                              space.get(), H5P_DEFAULT, properties.get(),
                              H5P_DEFAULT),
                   H5Dclose);
    if(count > 0 &&
       H5Dwrite(dataset.get(), memory.get(), H5S_ALL, H5S_ALL, H5P_DEFAULT,
                data) < 0) {
      throw shift::core::Exception("checkpoint: cannot write " + where);
    }
    return;
  }
  if(!Has(name)) {
    Missing(name);
  }
  H5::Group& group = Get();
  if(group.childObjType(name) != H5O_TYPE_DATASET) {
    throw shift::core::Exception("checkpoint: " + where +
                                 " is a group, not a value (" + Versions() +
                                 ")");
  }
  Handle dataset(H5Dopen2(group.getId(), name.c_str(), H5P_DEFAULT),
                 H5Dclose);
  Handle file(H5Dget_type(dataset.get()), H5Tclose);
  const std::string why = Mismatch(file.get(), type, where);
  if(!why.empty()) {
    throw shift::core::Exception("checkpoint: " + why + " (" + Versions() +
                                 ")");
  }
  Handle space(H5Dget_space(dataset.get()), H5Sclose);
  const size_t stored = size_t(H5Sget_simple_extent_npoints(space.get()));
  if(stored != count) {
    throw shift::core::Exception(
      "checkpoint: " + where + " holds " + std::to_string(stored) +
      " values, not " + std::to_string(count) + " (" + Versions() +
      "); was the checkpoint taken of this model?");
  }
  if(count > 0 && H5Dread(dataset.get(), memory.get(), H5S_ALL, H5S_ALL,
                          H5P_DEFAULT, data) < 0) {
    throw shift::core::Exception("checkpoint: cannot read " + where);
  }
  node_->record->read.insert(name);
}

void shift::core::checkpoint::Archive::Values(const std::string& name,
                                              std::vector<bool>& values) {
  std::unique_ptr<bool[]> flags(new bool[std::max<size_t>(1, values.size())]);
  if(saving_) {
    std::copy(values.begin(), values.end(), flags.get());
  } else {
    values.assign(Count(name), false);
    flags.reset(new bool[std::max<size_t>(1, values.size())]);
  }
  Data(name, flags.get(), values.size(), TypeOf<bool>(), false);
  if(!saving_) {
    std::copy(flags.get(), flags.get() + values.size(), values.begin());
  }
}

void shift::core::checkpoint::Archive::String(const std::string& name,
                                              std::string& value) {
  const std::string where = get_path() + "/" + name;
  Handle type(H5Tcopy(H5T_C_S1), H5Tclose);
  H5Tset_size(type.get(), H5T_VARIABLE);
  H5Tset_cset(type.get(), H5T_CSET_UTF8);
  if(saving_) {
    if(Has(name)) {
      throw shift::core::Exception("checkpoint: " + where +
                                   " is written twice");
    }
    Handle space(H5Screate(H5S_SCALAR), H5Sclose);
    Handle dataset(H5Dcreate2(Get().getId(), name.c_str(), type.get(),
                              space.get(), H5P_DEFAULT, H5P_DEFAULT,
                              H5P_DEFAULT),
                   H5Dclose);
    const char* text = value.c_str();
    H5Dwrite(dataset.get(), type.get(), H5S_ALL, H5S_ALL, H5P_DEFAULT, &text);
    return;
  }
  if(!Has(name)) {
    Missing(name);
  }
  Handle dataset(H5Dopen2(Get().getId(), name.c_str(), H5P_DEFAULT),
                 H5Dclose);
  Handle file(H5Dget_type(dataset.get()), H5Tclose);
  if(H5Tget_class(file.get()) != H5T_STRING ||
     H5Tis_variable_str(file.get()) <= 0) {
    throw shift::core::Exception("checkpoint: " + where + " is a " +
                                 Describe(file.get()) + ", not a string (" +
                                 Versions() + ")");
  }
  char* text = nullptr;
  H5Dread(dataset.get(), type.get(), H5S_ALL, H5S_ALL, H5P_DEFAULT, &text);
  value = text ? text : "";
  Handle space(H5Dget_space(dataset.get()), H5Sclose);
  H5Treclaim(type.get(), space.get(), H5P_DEFAULT, &text);
  node_->record->read.insert(name);
}

void shift::core::checkpoint::Archive::Finish() const {
  if(saving_) {
    if(node_->group && node_->record->versions.empty()) {
      throw shift::core::Exception(
        "checkpoint: " + get_path() +
        " holds values but states no version (Archive::Version)");
    }
    return;
  }
  if(!node_->group) {
    /* never opened: an object that saves nothing, or one whose values were
    not read */
    if(!node_->parent || !Archive(node_->parent, saving_).Has(node_->name)) {
      return;
    }
  }
  H5::Group& group = Get();
  for(hsize_t k = 0; k < group.getNumObjs(); k++) {
    const std::string name = group.getObjnameByIdx(k);
    if(!node_->record->read.count(name)) {
      throw shift::core::Exception(
        "checkpoint: " + get_path() + "/" + name +
        " is in the checkpoint but not read by this shift (" + Versions() +
        "); was the checkpoint taken of this model, or does it need a "
        "migration (shift-cli --migrate-checkpoint)?");
    }
    auto child = node_->record->children.find(name);
    if(child != node_->record->children.end() &&
       group.childObjType(name) == H5O_TYPE_GROUP) {
      auto node = std::make_shared<Node>();
      node->parent = node_;
      node->name = name;
      node->record = child->second;
      Archive(node, saving_).Finish();
    }
  }
}

void shift::core::checkpoint::FindLatest(const std::string& filename,
                                         double time, double& found_time,
                                         int& index) {
  H5::Exception::dontPrint();
  try {
    H5::H5File file(filename, H5F_ACC_RDONLY);
    if(!file.nameExists("/checkpoints")) {
      throw shift::core::Exception(filename +
                                   " holds no checkpoints (set checkpoint in "
                                   "the model's hdf5 logger)");
    }
    H5::Group checkpoints = file.openGroup("/checkpoints");
    int32_t format = 0;
    if(checkpoints.attrExists("format_version")) {
      checkpoints.openAttribute("format_version")
        .read(H5::PredType::NATIVE_INT32, &format);
    }
    if(format != kFormatVersion) {
      throw shift::core::Exception(
        "the checkpoints of " + filename +
        (format == 0
           ? std::string(" have no format version: they hold the bytes of one "
                         "build of an earlier shift and cannot be read")
           : " are of format " + std::to_string(format) +
               ", this shift reads format " +
               std::to_string(kFormatVersion) +
               (format < kFormatVersion
                  ? " (shift-cli --migrate-checkpoint brings them up to date)"
                  : " (they were written by a newer shift)")));
    }
    bool found = false;
    int best = -1;
    double best_time = 0.0;
    for(hsize_t k = 0; k < checkpoints.getNumObjs(); k++) {
      const std::string name = checkpoints.getObjnameByIdx(k);
      H5::Group group = checkpoints.openGroup(name);
      if(!group.attrExists("time") || !group.attrExists("complete")) {
        continue; /* interrupted while it was written */
      }
      double t = 0.0;
      group.openAttribute("time").read(H5::PredType::NATIVE_DOUBLE, &t);
      const int index = std::stoi(name);
      if(!std::isnan(time) && t > time) {
        continue;
      }
      if(!found || t > best_time || (t == best_time && index > best)) {
        found = true;
        best = index;
        best_time = t;
      }
    }
    if(!found) {
      throw shift::core::Exception(
        filename + " holds no complete checkpoint" +
        (std::isnan(time) ? std::string()
                          : " at or before t = " + std::to_string(time)));
    }
    found_time = best_time;
    index = best;
  } catch(const H5::Exception& e) {
    throw shift::core::Exception("cannot read the checkpoints of " + filename +
                                 ": " + e.getDetailMsg());
  }
}

// ------------------------------------------------------------ migrations

/* the migrations registered, by schema and the version each starts from */
static std::map<std::pair<std::string, int>,
                shift::core::checkpoint::Migration::Step>&
MigrationRegistry() {
  static std::map<std::pair<std::string, int>,
                  shift::core::checkpoint::Migration::Step>
    registry;
  return registry;
}

bool shift::core::checkpoint::Migration::Register(const std::string& schema,
                                                  int version, Step step) {
  MigrationRegistry()[{schema, version}] = std::move(step);
  return true;
}

void shift::core::checkpoint::Migration::Unregister(const std::string& schema) {
  auto& registry = MigrationRegistry();
  for(auto it = registry.begin(); it != registry.end();) {
    it = it->first.first == schema ? registry.erase(it) : std::next(it);
  }
}

shift::core::checkpoint::Migration::Migration(H5::Group& group)
  : group_(group) {}

void shift::core::checkpoint::Migration::Rename(const std::string& from,
                                                const std::string& to) {
  if(!group_.nameExists(from)) {
    throw shift::core::Exception("migration: " + group_.getObjName() + "/" +
                                 from + " is missing");
  }
  group_.move(from, to);
}

void shift::core::checkpoint::Migration::Add(const std::string& name,
                                             double value) {
  H5::DataSpace scalar;
  group_.createDataSet(name, H5::PredType::IEEE_F64LE, scalar)
    .write(&value, H5::PredType::NATIVE_DOUBLE);
}

void shift::core::checkpoint::Migration::Remove(const std::string& name) {
  group_.unlink(name);
}

void shift::core::checkpoint::Migration::Scale(const std::string& name,
                                               double factor) {
  H5::DataSet dataset = group_.openDataSet(name);
  if(dataset.getTypeClass() != H5T_FLOAT) {
    throw shift::core::Exception("migration: " + group_.getObjName() + "/" +
                                 name + " holds no floating point numbers");
  }
  std::vector<double> values(
    size_t(dataset.getSpace().getSimpleExtentNpoints()));
  if(!values.empty()) {
    dataset.read(values.data(), H5::PredType::NATIVE_DOUBLE);
    for(double& value : values) {
      value *= factor;
    }
    dataset.write(values.data(), H5::PredType::NATIVE_DOUBLE);
  }
}

/* apply the migrations to group and the groups it holds; returns the number
applied */
static int MigrateGroup(H5::Group& group) {
  int applied = 0;
  for(int a = 0; a < group.getNumAttrs(); a++) {
    H5::Attribute attribute = group.openAttribute(unsigned(a));
    const std::string name = attribute.getName();
    if(name.rfind("version:", 0) != 0) {
      continue;
    }
    const std::string schema = name.substr(8);
    int32_t version = 0;
    attribute.read(H5::PredType::NATIVE_INT32, &version);
    const int32_t start = version;
    auto& registry = MigrationRegistry();
    for(auto it = registry.find({schema, version}); it != registry.end();
        it = registry.find({schema, version})) {
      shift::core::checkpoint::Migration migration(group);
      it->second(migration);
      version++;
      applied++;
    }
    if(version != start) {
      attribute.write(H5::PredType::NATIVE_INT32, &version);
    }
  }
  for(hsize_t k = 0; k < group.getNumObjs(); k++) {
    if(group.getObjTypeByIdx(k) == H5G_GROUP) {
      H5::Group child = group.openGroup(group.getObjnameByIdx(k));
      applied += MigrateGroup(child);
    }
  }
  return applied;
}

int shift::core::checkpoint::Migration::Migrate(const std::string& filename,
                                                const std::string& output) {
  std::string target = filename;
  if(!output.empty()) {
    std::filesystem::copy_file(filename, output,
                               std::filesystem::copy_options::overwrite_existing);
    target = output;
  }
  H5::Exception::dontPrint();
  int applied = 0;
  try {
    H5::H5File file(target, H5F_ACC_RDWR);
    if(!file.nameExists("/checkpoints")) {
      throw shift::core::Exception("migration: " + filename +
                                   " holds no checkpoints");
    }
    H5::Group checkpoints = file.openGroup("/checkpoints");
    if(!checkpoints.attrExists("format_version")) {
      throw shift::core::Exception(
        "migration: the checkpoints of " + filename +
        " have no format version; they hold the bytes of one build of shift "
        "and cannot be migrated");
    }
    int32_t format = 0;
    H5::Attribute attribute = checkpoints.openAttribute("format_version");
    attribute.read(H5::PredType::NATIVE_INT32, &format);
    /* the format of the checkpoints as a whole, then the values of each
    class */
    auto& registry = MigrationRegistry();
    for(auto it = registry.find({"format", format}); it != registry.end();
        it = registry.find({"format", format})) {
      Migration migration(checkpoints);
      it->second(migration);
      format++;
      applied++;
    }
    attribute.write(H5::PredType::NATIVE_INT32, &format);
    if(format != kFormatVersion) {
      throw shift::core::Exception(
        "migration: the checkpoints of " + filename + " are of format " +
        std::to_string(format) + "; this shift reads format " +
        std::to_string(kFormatVersion));
    }
    for(hsize_t k = 0; k < checkpoints.getNumObjs(); k++) {
      if(checkpoints.getObjTypeByIdx(k) == H5G_GROUP) {
        H5::Group group = checkpoints.openGroup(checkpoints.getObjnameByIdx(k));
        applied += MigrateGroup(group);
      }
    }
    file.flush(H5F_SCOPE_GLOBAL);
  } catch(const H5::Exception& e) {
    throw shift::core::Exception("migration: " + target + ": " +
                                 e.getDetailMsg());
  }
  return applied;
}
