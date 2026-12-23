#include "shift/core/checkpoint.h"

#include <H5Cpp.h>

#include "shift/core/exception.h"

/* the HDF5 type a value of type is stored as */
static H5::PredType StoredType(shift::core::checkpoint::Archive::Type type) {
  using Type = shift::core::checkpoint::Archive::Type;
  switch(type) {
  case Type::kDouble:
    return H5::PredType::NATIVE_DOUBLE;
  case Type::kFloat:
    return H5::PredType::NATIVE_FLOAT;
  case Type::kInt8:
    return H5::PredType::NATIVE_INT8;
  case Type::kInt16:
    return H5::PredType::NATIVE_INT16;
  case Type::kInt32:
    return H5::PredType::NATIVE_INT32;
  case Type::kInt64:
    return H5::PredType::NATIVE_INT64;
  case Type::kUint16:
    return H5::PredType::NATIVE_UINT16;
  case Type::kUint32:
    return H5::PredType::NATIVE_UINT32;
  case Type::kUint64:
    return H5::PredType::NATIVE_UINT64;
  case Type::kUint8:
  case Type::kBytes:
  default:
    return H5::PredType::NATIVE_UINT8;
  }
}

struct shift::core::checkpoint::Archive::Node {
  std::shared_ptr<Node> parent;
  std::string name;
  std::unique_ptr<H5::Group> group;
};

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
    if(saving_) {
      node_->group = std::make_unique<H5::Group>(group.createGroup(node_->name));
    } else if(group.nameExists(node_->name)) {
      node_->group = std::make_unique<H5::Group>(group.openGroup(node_->name));
    } else {
      throw shift::core::Exception("checkpoint: " + get_path() +
                                   " is missing; was the checkpoint taken of "
                                   "this model?");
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

shift::core::checkpoint::Archive
shift::core::checkpoint::Archive::Group(const std::string& name) {
  if(saving_ && Has(name)) {
    throw shift::core::Exception("checkpoint: " + get_path() + "/" + name +
                                 " is written twice");
  }
  auto node = std::make_shared<Node>();
  node->parent = node_;
  node->name = name;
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

size_t shift::core::checkpoint::Archive::Count(const std::string& name,
                                               size_t element_size) const {
  if(!Has(name)) {
    throw shift::core::Exception("checkpoint: " + get_path() + "/" + name +
                                 " is missing; was the checkpoint taken of "
                                 "this model?");
  }
  H5::DataSet dataset = Get().openDataSet(name);
  const size_t bytes = size_t(dataset.getSpace().getSimpleExtentNpoints()) *
                       dataset.getDataType().getSize();
  if(dataset.attrExists("element_size")) {
    uint64_t stored = 0;
    dataset.openAttribute("element_size")
      .read(H5::PredType::NATIVE_UINT64, &stored);
    if(stored != element_size) {
      throw shift::core::Exception(
        "checkpoint: the elements of " + get_path() + "/" + name + " have " +
        std::to_string(stored) + " bytes, not " +
        std::to_string(element_size) +
        "; the checkpoint was written by another build of shift");
    }
  }
  return bytes / element_size;
}

void shift::core::checkpoint::Archive::Data(const std::string& name,
                                            void* data, size_t element_size,
                                            size_t count, Type type) {
  const H5::PredType stored = StoredType(type);
  const size_t bytes = element_size * count;
  /* the number of elements of the stored type */
  const hsize_t length = bytes / stored.getSize();
  if(saving_) {
    if(Has(name)) {
      throw shift::core::Exception("checkpoint: " + get_path() + "/" + name +
                                   " is written twice");
    }
    H5::DataSpace space(1, &length);
    H5::DSetCreatPropList properties;
    /* large values, such as the nodes of a terrain or the particles of a
    DEM, are compressed */
    if(bytes > 65536) {
      const hsize_t chunk = std::min<hsize_t>(length, 1 << 20);
      properties.setChunk(1, &chunk);
      properties.setDeflate(1);
    }
    H5::DataSet dataset = Get().createDataSet(name, stored, space,
                                              properties);
    if(length > 0) {
      dataset.write(data, stored);
    }
    if(type == Type::kBytes) {
      const uint64_t size = element_size;
      H5::DataSpace scalar;
      dataset
        .createAttribute("element_size", H5::PredType::NATIVE_UINT64, scalar)
        .write(H5::PredType::NATIVE_UINT64, &size);
    }
    return;
  }
  const size_t stored_count = Count(name, element_size);
  if(stored_count != count) {
    throw shift::core::Exception(
      "checkpoint: " + get_path() + "/" + name + " holds " +
      std::to_string(stored_count) + " values, not " + std::to_string(count) +
      "; was the checkpoint taken of this model?");
  }
  if(length > 0) {
    Get().openDataSet(name).read(data, stored);
  }
}

void shift::core::checkpoint::Archive::Values(const std::string& name,
                                              std::vector<bool>& values) {
  std::vector<uint8_t> bytes(values.begin(), values.end());
  Values(name, bytes);
  if(!saving_) {
    values.assign(bytes.begin(), bytes.end());
  }
}

void shift::core::checkpoint::Archive::String(const std::string& name,
                                              std::string& value) {
  std::vector<char> characters(value.begin(), value.end());
  Values(name, characters);
  if(!saving_) {
    value.assign(characters.begin(), characters.end());
  }
}
