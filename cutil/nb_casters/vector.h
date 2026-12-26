#pragma once

#include <cutil/vec.hpp>
#include <cutil/vector.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/vector.h>

// uiVector<T> <-> list, NVec<N,T> / _Vec<T,N> <-> list|tuple (長さ N 固定)
namespace nanobind {
namespace detail {

// 固定長 (NVec, _Vec) 共通実装
template <typename V, typename T, size_t N> struct cutil_fixed_caster {
  NB_TYPE_CASTER(V, io_name("collections.abc.Sequence", "list") + const_name("[") + make_caster<T>::Name + const_name("]"))
  using Caster = make_caster<T>;

  bool from_python(handle src, uint8_t flags, cleanup_list* cl) noexcept {
    PyObject* tmp = nullptr;
    PyObject** o  = seq_get_with_size(src.ptr(), N, &tmp);
    bool ok       = o != nullptr;
    flags         = flags_for_local_caster<T>(flags);
    Caster c;
    for(size_t i = 0; ok && i < N; ++i) {
      if(!c.from_python(o[i], flags, cl) || !c.template can_cast<T>()) ok = false;
      else value[(unsigned)i] = c.operator cast_t<T>();
    }
    Py_XDECREF(tmp);
    return ok;
  }

  static handle from_cpp(const V& src, rv_policy p, cleanup_list* cl) noexcept {
    object ret = steal(PyList_New(N));
    if(!ret.is_valid()) return handle();
    for(size_t i = 0; i < N; ++i) {
      handle h = Caster::from_cpp(src[(unsigned)i], p, cl);
      if(!h.is_valid()) return handle();
      PyList_SET_ITEM(ret.ptr(), (Py_ssize_t)i, h.ptr());
    }
    return ret.release();
  }
};

template <unsigned N, typename T> struct type_caster<cutil::NVec<N, T>> : cutil_fixed_caster<cutil::NVec<N, T>, T, N> {};
template <typename T, unsigned N> struct type_caster<cutil::_Vec<T, N>> : cutil_fixed_caster<cutil::_Vec<T, N>, T, N> {};

template <typename T> struct type_caster<cutil::uiVector<T>> {
  NB_TYPE_CASTER(cutil::uiVector<T>, io_name("collections.abc.Sequence", "list") + const_name("[") + make_caster<T>::Name + const_name("]"))
  using Caster = make_caster<T>;

  bool from_python(handle src, uint8_t flags, cleanup_list* cl) noexcept {
    PyObject* tmp = nullptr;
    size_t size   = 0;
    PyObject** o  = seq_get(src.ptr(), &size, &tmp);
    bool ok       = o != nullptr;
    flags         = flags_for_local_caster<T>(flags);
    value.clear();
    Caster c;
    for(size_t i = 0; ok && i < size; ++i) {
      if(!c.from_python(o[i], flags, cl) || !c.template can_cast<T>()) ok = false;
      else value.push_back(c.operator cast_t<T>());
    }
    Py_XDECREF(tmp);
    return ok;
  }

  static handle from_cpp(const cutil::uiVector<T>& src, rv_policy p, cleanup_list* cl) noexcept {
    object ret = steal(PyList_New(src.size()));
    if(!ret.is_valid()) return handle();
    for(int i = 0; i < src.size(); ++i) {
      handle h = Caster::from_cpp(src[i], p, cl);
      if(!h.is_valid()) return handle();
      PyList_SET_ITEM(ret.ptr(), i, h.ptr());
    }
    return ret.release();
  }
};

} // namespace detail
} // namespace nanobind
