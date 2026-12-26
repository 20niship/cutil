#pragma once

#include <cutil/variant.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/variant.h>
#include <utility>

namespace nanobind {
namespace detail {

// cutil::variant<Ts...> <-> Python。nanobind の std::variant と同じ2パス方式
// (まず convert 無しで厳密一致、次に convert 有りで暗黙変換)。先頭型は default 構築可能であること。
template <typename... Ts> struct type_caster<cutil::variant<Ts...>> {
  NB_TYPE_CASTER(cutil::variant<Ts...>, union_name(make_caster<Ts>::Name...));

  template <typename T> bool try_one(const handle& src, uint8_t flags, cleanup_list* cl) {
    make_caster<T> c;
    if(!c.from_python(src, flags_for_local_caster<T>(flags), cl) || !c.template can_cast<T>()) return false;
    value = cutil::variant<Ts...>(T(c.operator cast_t<T>()));
    return true;
  }

  bool from_python(handle src, uint8_t flags, cleanup_list* cl) noexcept {
    if(flags & (uint8_t)cast_flags::convert) {
      if((try_one<Ts>(src, flags & ~(uint8_t)cast_flags::convert, cl) || ...)) return true;
    }
    return (try_one<Ts>(src, flags, cl) || ...);
  }

  template <size_t I, typename V> static handle emit(V&& v, rv_policy p, cleanup_list* cl) {
    using T = std::tuple_element_t<I, std::tuple<Ts...>>;
    return make_caster<T>::from_cpp(forward_like_<V>(v.template get<I>()), p, cl);
  }

  template <typename V, size_t... Is> static handle dispatch(V&& v, rv_policy p, cleanup_list* cl, std::index_sequence<Is...>) {
    handle r;
    ((v.index() == Is ? (r = emit<Is>(std::forward<V>(v), p, cl), true) : false) || ...);
    return r;
  }

  template <typename V> static handle from_cpp(V&& v, rv_policy p, cleanup_list* cl) {
    return dispatch(std::forward<V>(v), p, cl, std::index_sequence_for<Ts...>{});
  }
};

} // namespace detail
} // namespace nanobind
