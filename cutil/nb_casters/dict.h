#pragma once

#include <cutil/dictionary.hpp>
#include <cutil/hash_map.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/unordered_map.h>

// hash_map<K,V,H,E> / dictionary<V> <-> dict (nanobind の std::map caster と同方式)
namespace nanobind {
namespace detail {

template <typename Map, typename Key, typename Val> struct cutil_map_caster {
  NB_TYPE_CASTER(Map, io_name("collections.abc.Mapping", "dict") + const_name("[") + make_caster<Key>::Name + const_name(", ") + make_caster<Val>::Name + const_name("]"))
  using KeyCaster = make_caster<Key>;
  using ValCaster = make_caster<Val>;

  bool from_python(handle src, uint8_t flags, cleanup_list* cl) noexcept {
    value.clear();
    PyObject* items = PyMapping_Items(src.ptr());
    if(!items) {
      PyErr_Clear();
      return false;
    }
    Py_ssize_t n = NB_LIST_GET_SIZE(items);
    bool ok      = n >= 0;
    uint8_t fk = flags_for_local_caster<Key>(flags), fv = flags_for_local_caster<Val>(flags);
    KeyCaster kc;
    ValCaster vc;
    for(Py_ssize_t i = 0; ok && i < n; ++i) {
      PyObject* item = NB_LIST_GET_ITEM(items, i);
      if(!kc.from_python(NB_TUPLE_GET_ITEM(item, 0), fk, cl) || !kc.template can_cast<Key>()) ok = false;
      else if(!vc.from_python(NB_TUPLE_GET_ITEM(item, 1), fv, cl) || !vc.template can_cast<Val>()) ok = false;
      else value.insert(kc.operator cast_t<Key>(), vc.operator cast_t<Val>());
    }
    Py_DECREF(items);
    return ok;
  }

  template <typename T> static handle from_cpp(T&& src, rv_policy p, cleanup_list* cl) {
    dict ret;
    if(!ret.is_valid()) return handle();
    for(auto& kv : src) {
      object k = steal(KeyCaster::from_cpp(forward_like_<T>(kv.first), p, cl));
      object v = steal(ValCaster::from_cpp(forward_like_<T>(kv.second), p, cl));
      if(!k.is_valid() || !v.is_valid() || PyDict_SetItem(ret.ptr(), k.ptr(), v.ptr()) != 0) {
        ret.reset();
        break;
      }
    }
    return ret.release();
  }
};

template <typename K, typename V, typename H, typename E> struct type_caster<cutil::hash_map<K, V, H, E>> : cutil_map_caster<cutil::hash_map<K, V, H, E>, K, V> {};
template <typename V> struct type_caster<cutil::dictionary<V>> : cutil_map_caster<cutil::dictionary<V>, std::string, V> {};

} // namespace detail
} // namespace nanobind
