#pragma once

#include <cutil/string.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/string.h>

namespace nanobind {
namespace detail {

// cutil::Str <-> Python str (UTF-8, 埋め込みNULも保持)
template <> struct type_caster<cutil::Str> {
  NB_TYPE_CASTER(cutil::Str, const_name("str"));

  bool from_python(handle src, uint8_t, cleanup_list*) noexcept {
    if(!PyUnicode_Check(src.ptr())) return false;
    Py_ssize_t n  = 0;
    const char* s = PyUnicode_AsUTF8AndSize(src.ptr(), &n);
    if(!s) {
      PyErr_Clear(); // サロゲート等の不正文字
      return false;
    }
    value = cutil::Str(s, (size_t)n);
    return true;
  }

  static handle from_cpp(const cutil::Str& src, rv_policy, cleanup_list*) noexcept {
    PyObject* o = PyUnicode_FromStringAndSize(src.data(), (Py_ssize_t)src.size());
    if(!o) PyErr_Clear();
    return o;
  }
};

} // namespace detail
} // namespace nanobind

namespace cutil {

/// 後方互換の補助関数
inline Str from_python_str(const std::string& s) { return Str(s); }
inline std::string to_std_string(const Str& s) { return s.to_std_string(); }

} // namespace cutil
