#pragma once

#include <cutil/nb_casters/string.h>
#include <cutil/path.hpp>
#include <filesystem>
#include <nanobind/stl/filesystem.h>

namespace nanobind {
namespace detail {

// cutil::Path <-> str / os.PathLike (nanobind の std::filesystem::path caster に委譲)
template <> struct type_caster<cutil::Path> {
  NB_TYPE_CASTER(cutil::Path, const_name("os.PathLike"));

  bool from_python(handle src, uint8_t flags, cleanup_list* cl) noexcept {
    make_caster<std::filesystem::path> c;
    if(!c.from_python(src, flags, cl)) return false;
    value = cutil::Path(c.value.string().c_str());
    return true;
  }

  static handle from_cpp(const cutil::Path& src, rv_policy p, cleanup_list* cl) noexcept {
    return make_caster<std::filesystem::path>::from_cpp(std::filesystem::path(src.c_str()), p, cl);
  }
};

} // namespace detail
} // namespace nanobind
