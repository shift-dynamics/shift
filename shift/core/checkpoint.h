#ifndef SHIFT_CHECKPOINT_H_
#define SHIFT_CHECKPOINT_H_

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "ksl/types.h"

namespace H5 {
class Group;
}

namespace shift {
namespace core {
namespace checkpoint {

/*! \brief the version of the layout of a checkpoint as a whole, the
 * format_version attribute of /checkpoints: the attributes of a checkpoint
 * and the encoding of the values (Archive). The values each object saves
 * have versions of their own (Archive::Version). Version 1 is the first
 * portable one; a log with checkpoints of no version holds them as bytes of
 * one build of shift and is not read. */
constexpr int kFormatVersion = 1;

/*! \brief the latest complete checkpoint of the HDF5 log filename at or
 * before time, or the last one if time is not a number: its time and its
 * index k, the group /checkpoints/\<k\>; throws if the log holds none, or
 * holds checkpoints of another format (kFormatVersion) */
void FindLatest(const std::string& filename, double time, double& found_time,
                int& index);

/*!
@brief the description of the type of a value of a checkpoint: a number, a
boolean, an enumeration by name, a fixed size array, or a struct of named
members, each stored in a checkpoint as the portable HDF5 type of the same
description

Numbers are stored as little-endian IEEE floating point numbers or
fixed-width integers, booleans as an HDF5 enumeration FALSE = 0, TRUE = 1
of one byte, an enumeration as an HDF5 enumeration of its names (Names), and
a struct as an HDF5 compound type of its members by name (Layout), so that
any HDF5 tool reads a checkpoint and a value is found by its name, not by the
layout of the struct in memory.
*/
struct Type {
  enum class Kind {
    kFloat64,
    kFloat32,
    kInt8,
    kInt16,
    kInt32,
    kInt64,
    kUint8,
    kUint16,
    kUint32,
    kUint64,
    kBool,
    kEnum,
    kArray,
    kCompound
  };
  struct Member {
    std::string name;
    size_t offset = 0; //!< in memory
    std::shared_ptr<const Type> type;
  };
  Kind kind = Kind::kFloat64;
  size_t size = 0; //!< of a value in memory
  /*! the integer of an enumeration (kEnum), its names and values */
  Kind base = Kind::kInt32;
  std::vector<std::pair<int64_t, std::string>> names;
  /*! the elements of an array (kArray) and their number */
  std::shared_ptr<const Type> element;
  size_t length = 0;
  /*! the members of a struct (kCompound) */
  std::vector<Member> members;
};

/*!
@brief the names of the values of an enumeration E, as a checkpoint stores
them; specialize it for an enumeration a checkpoint holds:

\code
template <>
struct shift::core::checkpoint::Names<Foo::Mode> {
  static std::vector<std::pair<Foo::Mode, const char*>> Get() {
    return {{Foo::Mode::kSlow, "slow"}, {Foo::Mode::kFast, "fast"}};
  }
};
\endcode

A value renamed in the code keeps its name in the checkpoint, or a migration
(Migration) renames it there.
*/
template <typename E>
struct Names;

template <typename T>
class Fields;

/*!
@brief the members of a struct T, as a checkpoint stores them, by name;
specialize it for a struct a checkpoint holds:

\code
template <>
struct shift::core::checkpoint::Layout<Foo::Pair> {
  static void Describe(shift::core::checkpoint::Fields<Foo::Pair>& fields) {
    fields.Add("a", &Foo::Pair::a);
    fields.Add("normal", &Foo::Pair::normal);
  }
};
\endcode

Each member is a number, a boolean, an enumeration with Names, a fixed size
array of them, a KSL vector, matrix, transform, screw or quaternion, or a
struct with a Layout of its own. A member that holds pointers or a container
is not one: the class saves it by itself.
*/
template <typename T>
struct Layout;

/*! \brief the type of the values of T (see Type) */
template <typename T>
const Type& TypeOf();

template <typename T>
class Fields {
public:
  explicit Fields(Type& type)
    : type_(type) {}
  template <typename M>
  void Add(const std::string& name, M T::*member) {
    alignas(T) unsigned char storage[sizeof(T)] = {};
    const T* object = reinterpret_cast<const T*>(storage);
    const size_t offset =
      size_t(reinterpret_cast<const unsigned char*>(&(object->*member)) -
             storage);
    Add<M>(name, offset);
  }
  /*! \brief a member of type M at offset bytes from the start of T, such as
   * a member of an anonymous struct of a union */
  template <typename M>
  void Add(const std::string& name, size_t offset) {
    type_.members.push_back(
      {name, offset, std::make_shared<const Type>(TypeOf<M>())});
  }

private:
  Type& type_;
};

/* the KSL types, by the names of their members */
#define SHIFT_CHECKPOINT_LAYOUT_(T, body)                                      \
  template <>                                                                  \
  struct Layout<T> {                                                           \
    static void Describe(Fields<T>& fields) body                               \
  };
SHIFT_CHECKPOINT_LAYOUT_(ksl_vec3_t, {
  fields.Add<double>("x", offsetof(ksl_vec3_t, x));
  fields.Add<double>("y", offsetof(ksl_vec3_t, y));
  fields.Add<double>("z", offsetof(ksl_vec3_t, z));
})
SHIFT_CHECKPOINT_LAYOUT_(ksl_vec3f_t, {
  fields.Add<float>("x", offsetof(ksl_vec3f_t, x));
  fields.Add<float>("y", offsetof(ksl_vec3f_t, y));
  fields.Add<float>("z", offsetof(ksl_vec3f_t, z));
})
SHIFT_CHECKPOINT_LAYOUT_(ksl_vec3i_t, {
  fields.Add<int>("x", offsetof(ksl_vec3i_t, x));
  fields.Add<int>("y", offsetof(ksl_vec3i_t, y));
  fields.Add<int>("z", offsetof(ksl_vec3i_t, z));
})
SHIFT_CHECKPOINT_LAYOUT_(ksl_mat3x3_t, {
  /* column major: m<row><column> */
  fields.Add<ksl_vec3_t>("column0", offsetof(ksl_mat3x3_t, v0));
  fields.Add<ksl_vec3_t>("column1", offsetof(ksl_mat3x3_t, v1));
  fields.Add<ksl_vec3_t>("column2", offsetof(ksl_mat3x3_t, v2));
})
SHIFT_CHECKPOINT_LAYOUT_(ksl_SE3_t, {
  fields.Add<ksl_mat3x3_t>("R", offsetof(ksl_SE3_t, R));
  fields.Add<ksl_vec3_t>("t", offsetof(ksl_SE3_t, t));
})
SHIFT_CHECKPOINT_LAYOUT_(ksl_screw_t, {
  fields.Add<ksl_vec3_t>("lin", offsetof(ksl_screw_t, lin));
  fields.Add<ksl_vec3_t>("ang", offsetof(ksl_screw_t, ang));
})
SHIFT_CHECKPOINT_LAYOUT_(ksl_coscrew_t, {
  fields.Add<ksl_vec3_t>("lin", offsetof(ksl_coscrew_t, lin));
  fields.Add<ksl_vec3_t>("ang", offsetof(ksl_coscrew_t, ang));
})
SHIFT_CHECKPOINT_LAYOUT_(ksl_quaternion_t, {
  fields.Add<double>("x", offsetof(ksl_quaternion_t, x));
  fields.Add<double>("y", offsetof(ksl_quaternion_t, y));
  fields.Add<double>("z", offsetof(ksl_quaternion_t, z));
  fields.Add<double>("w", offsetof(ksl_quaternion_t, w));
})
SHIFT_CHECKPOINT_LAYOUT_(ksl_quaternionf_t, {
  fields.Add<float>("x", offsetof(ksl_quaternionf_t, x));
  fields.Add<float>("y", offsetof(ksl_quaternionf_t, y));
  fields.Add<float>("z", offsetof(ksl_quaternionf_t, z));
  fields.Add<float>("w", offsetof(ksl_quaternionf_t, w));
})
SHIFT_CHECKPOINT_LAYOUT_(ksl_mat3x3f_t, {
  fields.Add<ksl_vec3f_t>("column0", offsetof(ksl_mat3x3f_t, v0));
  fields.Add<ksl_vec3f_t>("column1", offsetof(ksl_mat3x3f_t, v1));
  fields.Add<ksl_vec3f_t>("column2", offsetof(ksl_mat3x3f_t, v2));
})
SHIFT_CHECKPOINT_LAYOUT_(ksl_SE3f_t, {
  fields.Add<ksl_mat3x3f_t>("R", offsetof(ksl_SE3f_t, R));
  fields.Add<ksl_vec3f_t>("t", offsetof(ksl_SE3f_t, t));
})
SHIFT_CHECKPOINT_LAYOUT_(ksl_screwf_t, {
  fields.Add<ksl_vec3f_t>("lin", offsetof(ksl_screwf_t, lin));
  fields.Add<ksl_vec3f_t>("ang", offsetof(ksl_screwf_t, ang));
})
SHIFT_CHECKPOINT_LAYOUT_(ksl_coscrewf_t, {
  fields.Add<ksl_vec3f_t>("lin", offsetof(ksl_coscrewf_t, lin));
  fields.Add<ksl_vec3f_t>("ang", offsetof(ksl_coscrewf_t, ang));
})
SHIFT_CHECKPOINT_LAYOUT_(ksl_vec4_t, {
  fields.Add<double>("x", offsetof(ksl_vec4_t, x));
  fields.Add<double>("y", offsetof(ksl_vec4_t, y));
  fields.Add<double>("z", offsetof(ksl_vec4_t, z));
  fields.Add<double>("w", offsetof(ksl_vec4_t, w));
})
SHIFT_CHECKPOINT_LAYOUT_(ksl_inertia_t, {
  fields.Add<double>("m", offsetof(ksl_inertia_t, m));
  fields.Add<ksl_vec3_t>("mt", offsetof(ksl_inertia_t, mt));
  fields.Add<double>("Ixx", offsetof(ksl_inertia_t, Ixx));
  fields.Add<double>("Iyy", offsetof(ksl_inertia_t, Iyy));
  fields.Add<double>("Izz", offsetof(ksl_inertia_t, Izz));
  fields.Add<double>("Ixy", offsetof(ksl_inertia_t, Ixy));
  fields.Add<double>("Iyz", offsetof(ksl_inertia_t, Iyz));
  fields.Add<double>("Izx", offsetof(ksl_inertia_t, Izx));
})
#undef SHIFT_CHECKPOINT_LAYOUT_

template <typename T>
struct IsStdArray : std::false_type {};
template <typename E, size_t N>
struct IsStdArray<std::array<E, N>> : std::true_type {};

template <typename T, typename = void>
struct HasLayout : std::false_type {};
template <typename T>
struct HasLayout<T, std::void_t<decltype(&Layout<T>::Describe)>>
  : std::true_type {};

template <typename T, typename = void>
struct HasNames : std::false_type {};
template <typename T>
struct HasNames<T, std::void_t<decltype(&Names<T>::Get)>> : std::true_type {};

template <typename I>
constexpr Type::Kind IntegerKind() {
  if constexpr(std::is_signed_v<I>) {
    return sizeof(I) == 1   ? Type::Kind::kInt8
           : sizeof(I) == 2 ? Type::Kind::kInt16
           : sizeof(I) == 4 ? Type::Kind::kInt32
                            : Type::Kind::kInt64;
  } else {
    return sizeof(I) == 1   ? Type::Kind::kUint8
           : sizeof(I) == 2 ? Type::Kind::kUint16
           : sizeof(I) == 4 ? Type::Kind::kUint32
                            : Type::Kind::kUint64;
  }
}

template <typename T>
Type BuildType() {
  Type type;
  type.size = sizeof(T);
  if constexpr(std::is_same_v<T, double>) {
    type.kind = Type::Kind::kFloat64;
  } else if constexpr(std::is_same_v<T, float>) {
    type.kind = Type::Kind::kFloat32;
  } else if constexpr(std::is_same_v<T, bool>) {
    type.kind = Type::Kind::kBool;
  } else if constexpr(std::is_integral_v<T>) {
    type.kind = IntegerKind<T>();
  } else if constexpr(std::is_enum_v<T>) {
    static_assert(HasNames<T>::value,
                  "a checkpoint stores an enumeration by the names its "
                  "shift::core::checkpoint::Names specialization gives");
    type.kind = Type::Kind::kEnum;
    type.base = IntegerKind<std::underlying_type_t<T>>();
    for(const auto& [value, name] : Names<T>::Get()) {
      type.names.emplace_back(int64_t(value), name);
    }
  } else if constexpr(std::is_array_v<T>) {
    using E = std::remove_extent_t<T>;
    type.kind = Type::Kind::kArray;
    type.element = std::make_shared<const Type>(TypeOf<E>());
    type.length = std::extent_v<T>;
  } else if constexpr(IsStdArray<T>::value) {
    using E = typename T::value_type;
    static_assert(sizeof(T) == sizeof(E) * std::tuple_size<T>::value);
    type.kind = Type::Kind::kArray;
    type.element = std::make_shared<const Type>(TypeOf<E>());
    type.length = std::tuple_size<T>::value;
  } else {
    static_assert(HasLayout<T>::value,
                  "a checkpoint stores a struct by the members its "
                  "shift::core::checkpoint::Layout specialization names");
    type.kind = Type::Kind::kCompound;
    Fields<T> fields(type);
    Layout<T>::Describe(fields);
  }
  return type;
}

template <typename T>
const Type& TypeOf() {
  static const Type type = BuildType<T>();
  return type;
}

/*!
@brief the state of one component of a simulation at a checkpoint, as named
datasets of an HDF5 group, written or read with the same calls

A checkpoint holds every value that the rest of a simulation depends on and
that the model file does not give: the states of the integrator, the
partition of the solver and the histories of the force modules, controllers,
sensors and terrains (see shift::core::Base::Checkpoint). A component states
the version of what it saves and then its values, in the order of its
choice; the archive writes them when it saves a checkpoint and reads them
back into the same variables when it loads one:

\code
void Foo::Checkpoint(shift::core::checkpoint::Archive& archive) {
  shift::core::Bar::Checkpoint(archive);
  const int version = archive.Version("Foo", 2);
  archive.Value("speed", speed_);
  if(version >= 2 || archive.is_saving()) {
    archive.Values("history", history_);
  } else {
    history_.clear(); // version 1 kept no history: none
  }
}
\endcode

Every value is a dataset of its name, of a portable type (see Type):
numbers, booleans, enumerations by name, KSL types and structs by the names
of their members (Layout), strings as UTF-8. Nothing is stored as the bytes
of a struct in memory, so a checkpoint is read by any build of shift whose
classes read the versions it holds, and a migration (Migration) brings an
older one up to date by editing the file.

Loading reads a value by its name and throws an Exception naming the value
and the versions, both that of the checkpoint and that of the code, when it
is missing, has another type or another number of values, or when a value of
the checkpoint is not read (Finish).
*/
class Archive {
public:
  /*! \brief an archive of the values in \p group: saving writes them to it,
   * loading reads them from it */
  Archive(const H5::Group& group, bool saving);
  ~Archive();

  bool is_saving() const {
    return saving_;
  }
  bool is_loading() const {
    return !saving_;
  }

  /*! \brief the path of the group in the file, for messages */
  std::string get_path() const;

  /*! \brief the version of what a class saves, schema naming the class:
   * saving writes \p current, as the attribute version:\<schema\> of the
   * group, and returns it; loading returns the version the checkpoint was
   * written with, throwing if it is newer than current (written by a newer
   * shift) or missing. A class increments its version when it changes what
   * it saves, and reads the older versions it can, filling what they lack
   * with documented defaults, or leaves them to a migration (Migration). A
   * class that derives from another states its own, after the other's
   * Checkpoint. */
  int Version(const std::string& schema, int current);

  /*! \brief the archive of a group in this one, for the values of a part
   * of a component; when saving, the group is created with its first
   * value, so that an object without any adds nothing to the file */
  Archive Group(const std::string& name);

  /*! \brief whether the group holds a value or a group of this name */
  bool Has(const std::string& name) const;

  /*! \brief a value: a number, a boolean, an enumeration (Names), a fixed
   * size array, a KSL type or a struct (Layout) */
  template <typename T>
  void Value(const std::string& name, T& value) {
    Data(name, &value, 1, TypeOf<T>(), true);
  }

  /*! \brief a vector of values, resized when loading */
  template <typename T>
  void Values(const std::string& name, std::vector<T>& values) {
    if(!saving_) {
      values.resize(Count(name));
    }
    Data(name, values.data(), values.size(), TypeOf<T>(), false);
  }

  /*! \brief count values at \p values, whose number the model fixes */
  template <typename T>
  void Values(const std::string& name, T* values, size_t count) {
    Data(name, values, count, TypeOf<T>(), false);
  }

  void Values(const std::string& name, std::vector<bool>& values);

  /*! \brief a vector of vectors, as its values one after another and the
   * number of each, \<name\>.counts */
  template <typename T>
  void Values(const std::string& name, std::vector<std::vector<T>>& values) {
    std::vector<uint64_t> counts;
    std::vector<T> flat;
    if(saving_) {
      for(const auto& v : values) {
        counts.push_back(v.size());
        flat.insert(flat.end(), v.begin(), v.end());
      }
    }
    Values(name + ".counts", counts);
    Values(name, flat);
    if(!saving_) {
      values.assign(counts.size(), {});
      size_t k = 0;
      for(size_t i = 0; i < counts.size(); i++) {
        values[i].assign(flat.begin() + k, flat.begin() + k + counts[i]);
        k += counts[i];
      }
    }
  }

  /*! \brief a string, as UTF-8 */
  void String(const std::string& name, std::string& value);

  /*! \brief a map, as its keys in order, \<name\>.keys, and its values */
  template <typename K, typename V, typename C, typename A>
  void Map(const std::string& name, std::map<K, V, C, A>& map) {
    std::vector<K> keys;
    std::vector<V> values;
    if(saving_) {
      for(const auto& [key, value] : map) {
        keys.push_back(key);
        values.push_back(value);
      }
    }
    Values(name + ".keys", keys);
    Values(name, values);
    if(!saving_) {
      map.clear();
      for(size_t i = 0; i < keys.size(); i++) {
        map.emplace(keys[i], values[i]);
      }
    }
  }

  /*! \brief an unordered map, as its keys in increasing order and their
   * values; loading inserts them in that order, so a map that is iterated
   * where the order matters must be rebuilt in the order of the run */
  template <typename K, typename V, typename H, typename E, typename A>
  void Map(const std::string& name, std::unordered_map<K, V, H, E, A>& map) {
    std::map<K, V> ordered;
    if(saving_) {
      ordered.insert(map.begin(), map.end());
    }
    Map(name, ordered);
    if(!saving_) {
      map.clear();
      map.insert(ordered.begin(), ordered.end());
    }
  }

  /*! \brief a set, as its keys in order */
  template <typename K, typename C, typename A>
  void Set(const std::string& name, std::set<K, C, A>& set) {
    std::vector<K> keys(set.begin(), set.end());
    Values(name, keys);
    if(!saving_) {
      set.clear();
      set.insert(keys.begin(), keys.end());
    }
  }

  template <typename K, typename H, typename E, typename A>
  void Set(const std::string& name, std::unordered_set<K, H, E, A>& set) {
    std::vector<K> keys(set.begin(), set.end());
    std::sort(keys.begin(), keys.end());
    Values(name, keys);
    if(!saving_) {
      set.clear();
      set.insert(keys.begin(), keys.end());
    }
  }

  /*! \brief the number of values of the dataset \p name; throws if it is
   * missing */
  size_t Count(const std::string& name) const;

  /*! \brief write or read count values of type at data, as a scalar
   * dataset if scalar, else as a dataset of count values; loading throws
   * unless the dataset holds exactly count values of the same description
   * (Type) */
  void Data(const std::string& name, void* data, size_t count,
            const Type& type, bool scalar);

  /*! \brief after an object's Checkpoint: when saving, throws if the group
   * holds values but no version (Version); when loading, throws if the
   * group or one of its groups holds a value or a group that was not
   * read */
  void Finish() const;

private:
  /*! \brief a group of the file, opened or created when it is first used,
   * shared by the copies of an archive */
  struct Node;
  Archive(std::shared_ptr<Node> node, bool saving);
  /*! \brief the group, created (when saving) or opened (when loading,
   * throwing if it is missing) on first use */
  H5::Group& Get() const;
  /*! \brief the versions of this group and those it is in, for messages */
  std::string Versions() const;
  /*! \brief throw that name is missing, with the versions */
  [[noreturn]] void Missing(const std::string& name) const;
  std::shared_ptr<Node> node_;
  bool saving_ = true;
};

/*!
@brief the edits that bring the values a class saves (Archive::Version) from
one version to the next in a checkpoint of a file, for a release of shift
that reads only the newer one

A migration is registered for a schema and the version it starts from; Migrate
applies every migration that applies to a group of a checkpoint, in order,
and sets the group's version to the one each reaches:

\code
static bool registered = shift::core::checkpoint::Migration::Register(
  "integrator::ode113", 1, [](shift::core::checkpoint::Migration& m) {
    m.Rename("step", "h");      // a value renamed
    m.Add("order_limit", 12.0); // a value added, its default
    m.Scale("time", 1e-3);      // milliseconds to seconds
  });
\endcode
*/
class Migration {
public:
  using Step = std::function<void(Migration&)>;

  /*! \brief register the migration of schema from version to version + 1
   * (for the duration of the program); returns true */
  static bool Register(const std::string& schema, int version, Step step);
  /*! \brief remove the migrations registered for schema (for tests) */
  static void Unregister(const std::string& schema);

  /*! \brief bring every checkpoint of the HDF5 log filename up to date, in
   * place, or in a copy, output, if it is given; returns the number of
   * migrations applied. Throws if the log holds no checkpoints of a known
   * format. */
  static int Migrate(const std::string& filename,
                     const std::string& output = "");

  explicit Migration(H5::Group& group);
  /*! \brief the dataset or group from renamed to, in the group */
  void Rename(const std::string& from, const std::string& to);
  /*! \brief a scalar float64 dataset name of value value */
  void Add(const std::string& name, double value);
  /*! \brief a dataset removed */
  void Remove(const std::string& name);
  /*! \brief the float64 values of a dataset multiplied by factor, such as
   * for a change of units */
  void Scale(const std::string& name, double factor);
  H5::Group& get_group() {
    return group_;
  }

private:
  H5::Group& group_;
};

} // namespace checkpoint
} // namespace core
} // namespace shift

#endif
