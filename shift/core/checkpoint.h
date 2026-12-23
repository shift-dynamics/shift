#ifndef SHIFT_CHECKPOINT_H_
#define SHIFT_CHECKPOINT_H_

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace H5 {
class Group;
}

namespace shift {
namespace core {
namespace checkpoint {

/*!
@brief the state of one component of a simulation at a checkpoint, as
datasets of an HDF5 group, written or read with the same calls

A checkpoint holds every value that the rest of a simulation depends on and
that the model file does not give: the states of the integrator, the
partition of the solver and the histories of the force modules, controllers,
sensors and terrains (see shift::core::Base::Checkpoint). A component states
its values once, in the order of its choice, and the archive writes them when
it saves a checkpoint and reads them back into the same variables when it
loads one:

\code
void Foo::Checkpoint(shift::core::checkpoint::Archive& archive) {
  archive.Value("speed", speed_);
  archive.Values("history", history_);
}
\endcode

A double, float or integer is stored as a dataset of that type, so that a
restart reads back the value it wrote to the last digit; any other value
that can be copied byte for byte (a struct of numbers, an enumeration, a
KSL vector or transform) is stored as its bytes, which only a program built
with the same layout of the struct reads. A value that holds pointers is
stated member by member. Loading reads every value that saving wrote, and
throws an Exception when a value is missing or has another size, such as
when the model is not the one the checkpoint was taken of.
*/
class Archive {
public:
  /*! \brief the type of the elements of a dataset */
  enum class Type {
    kDouble,
    kFloat,
    kInt8,
    kInt16,
    kInt32,
    kInt64,
    kUint8,
    kUint16,
    kUint32,
    kUint64,
    kBytes //!< bytes, with the size of an element as an attribute
  };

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

  /*! \brief the archive of a group in this one, for the values of a part
   * of a component; when saving, the group is created with its first
   * value, so that an object without any adds nothing to the file */
  Archive Group(const std::string& name);

  /*! \brief whether the group holds a value or a group of this name */
  bool Has(const std::string& name) const;

  /*! \brief a value that can be copied byte for byte: a number, an
   * enumeration, a fixed size array, or a struct of them */
  template <typename T>
  void Value(const std::string& name, T& value) {
    static_assert(std::is_trivially_copyable_v<T>,
                  "a checkpoint value must be copyable byte for byte");
    Data(name, &value, ElementSize<T>(), ElementCount<T>(), TypeOf<T>());
  }

  /*! \brief a vector of values that can be copied byte for byte, resized
   * when loading */
  template <typename T>
  void Values(const std::string& name, std::vector<T>& values) {
    static_assert(std::is_trivially_copyable_v<T>,
                  "a checkpoint value must be copyable byte for byte");
    if(!saving_) {
      values.resize(Count(name, ElementSize<T>()) / ElementCount<T>());
    }
    Data(name, values.data(), ElementSize<T>(),
         values.size() * ElementCount<T>(), TypeOf<T>());
  }

  /*! \brief count values at \p values, whose number the model fixes */
  template <typename T>
  void Values(const std::string& name, T* values, size_t count) {
    static_assert(std::is_trivially_copyable_v<T>,
                  "a checkpoint value must be copyable byte for byte");
    Data(name, values, ElementSize<T>(), count * ElementCount<T>(),
         TypeOf<T>());
  }

  void Values(const std::string& name, std::vector<bool>& values);

  /*! \brief a vector of vectors, as its values one after another and the
   * number of each */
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

  void String(const std::string& name, std::string& value);

  /*! \brief a map of values that can be copied byte for byte, as its keys
   * and its values in order */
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

  /*! \brief the number of bytes of the dataset \p name divided by
   * element_size; throws if it is missing */
  size_t Count(const std::string& name, size_t element_size) const;

  /*! \brief write or read count elements of element_size bytes at data;
   * loading throws unless the dataset holds exactly count elements */
  void Data(const std::string& name, void* data, size_t element_size,
            size_t count, Type type);

  /*! \brief the type of the elements of T as stored */
  template <typename T>
  static constexpr Type TypeOf() {
    using E = std::remove_all_extents_t<T>;
    if constexpr(std::is_same_v<E, double>) {
      return Type::kDouble;
    } else if constexpr(std::is_same_v<E, float>) {
      return Type::kFloat;
    } else if constexpr(std::is_integral_v<E> && !std::is_same_v<E, bool>) {
      if constexpr(std::is_signed_v<E>) {
        return sizeof(E) == 1   ? Type::kInt8
               : sizeof(E) == 2 ? Type::kInt16
               : sizeof(E) == 4 ? Type::kInt32
                                : Type::kInt64;
      } else {
        return sizeof(E) == 1   ? Type::kUint8
               : sizeof(E) == 2 ? Type::kUint16
               : sizeof(E) == 4 ? Type::kUint32
                                : Type::kUint64;
      }
    } else {
      return Type::kBytes;
    }
  }

private:
  /*! \brief the size of an element of T: a number of an array of numbers,
   * otherwise the whole value */
  template <typename T>
  static constexpr size_t ElementSize() {
    return TypeOf<T>() == Type::kBytes ? sizeof(T)
                                       : sizeof(std::remove_all_extents_t<T>);
  }
  template <typename T>
  static constexpr size_t ElementCount() {
    return sizeof(T) / ElementSize<T>();
  }

  /*! \brief a group of the file, opened or created when it is first used,
   * shared by the copies of an archive */
  struct Node;
  Archive(std::shared_ptr<Node> node, bool saving);
  /*! \brief the group, created (when saving) or opened (when loading,
   * throwing if it is missing) on first use */
  H5::Group& Get() const;
  std::shared_ptr<Node> node_;
  bool saving_ = true;
};

} // namespace checkpoint
} // namespace core
} // namespace shift

#endif
