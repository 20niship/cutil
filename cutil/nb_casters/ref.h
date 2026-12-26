#pragma once

#include <cutil/ref.hpp>
#include <nanobind/nanobind.h>
#include <type_traits>

// Ref<T> / WeakPtr<T> の nanobind caster。nanobind/stl/shared_ptr.h と同方式:
//  - Python -> C++ : Python オブジェクトへの参照を deleter で保持する Ref を作る
//  - C++ -> Python : 既存 Python オブジェクトがあれば再利用。新規なら Ref のコピーを keep_alive で束縛
namespace nanobind {
namespace detail {

// Ref の deleter: Python オブジェクトの参照を 1 つ減らす
struct cutil_py_deleter {
  void operator()(void*) noexcept {
    if(!is_alive()) return; // インタプリタ終了後は何もしない
    gil_scoped_acquire guard;
    Py_DECREF(o);
  }
  PyObject* o;
};

template <typename T> using cutil_has_rft = std::is_base_of<cutil::enable_ref_from_this<T>, T>;

template <typename T> struct type_caster<cutil::Ref<T>> {
  static constexpr bool IsClass = true;
  using Caster                  = make_caster<T>;
  using Td                      = std::decay_t<T>;

  NB_TYPE_CASTER(cutil::Ref<T>, Caster::Name)

  static_assert(is_base_caster_v<Caster>, "Ref<T> requires T to be a nanobind-bound class");

  bool from_python(handle src, uint8_t flags, cleanup_list* cleanup) noexcept {
    Caster caster;
    if(!caster.from_python(src, flags, cleanup)) return false;
    Td* ptr = caster.operator Td*();
    if(!ptr) {
      value = cutil::Ref<T>();
      return true;
    }
    if constexpr(cutil_has_rft<Td>::value) {
      // 既に生きている Ref があればそれを共有
      if(auto r = ptr->weak_from_this().lock()) {
        value = std::move(r);
        return true;
      }
    }
    value = cutil::Ref<T>(ptr, cutil_py_deleter{src.inc_ref().ptr()});
    if constexpr(cutil_has_rft<Td>::value) ptr->rebind_ref_from_this(value);
    return true;
  }

  static handle from_cpp(const cutil::Ref<T>& value, rv_policy, cleanup_list* cleanup) noexcept {
    Td* ptr = (Td*)value.get();
    if(!ptr) return none().release();

    bool is_new = false;
    handle result;
    if constexpr(!std::is_polymorphic_v<Td>) {
      result = nb_type_put(&typeid(Td), ptr, rv_policy::reference, cleanup, &is_new);
    } else {
      result = nb_type_put_p(&typeid(Td), &typeid(*ptr), ptr, rv_policy::reference, cleanup, &is_new);
    }
    if(is_new) {
      // Python オブジェクトが生きている間は C++ 側の Ref を保持する
      keep_alive(result.ptr(), new cutil::Ref<T>(value), [](void* p) noexcept { delete(cutil::Ref<T>*)p; });
    }
    return result;
  }
};

// WeakPtr<T>: 生存中なら Ref と同じ扱い、期限切れなら None。
// Python -> C++ は「既に生きている Ref を持つ」オブジェクトのみ (enable_ref_from_this 必須)。
// それ以外は Ref を作ると一時 Ref の破棄で即 expired になるため変換失敗とする。
template <typename T> struct type_caster<cutil::WeakPtr<T>> {
  using RefCaster = type_caster<cutil::Ref<T>>;
  NB_TYPE_CASTER(cutil::WeakPtr<T>, RefCaster::Name + const_name(" | None"))

  bool from_python(handle src, uint8_t flags, cleanup_list* cleanup) noexcept {
    if(src.is_none()) {
      value = cutil::WeakPtr<T>();
      return true;
    }
    make_caster<T> caster;
    if(!caster.from_python(src, flags, cleanup)) return false;
    using Td = std::decay_t<T>;
    if constexpr(cutil_has_rft<Td>::value) {
      Td* ptr = caster.operator Td*();
      if(!ptr) return false;
      value = ptr->weak_from_this();
      return !value.expired();
    } else {
      return false;
    }
  }

  static handle from_cpp(const cutil::WeakPtr<T>& w, rv_policy p, cleanup_list* cleanup) noexcept {
    cutil::Ref<T> r = w.lock();
    if(!r) return none().release();
    return RefCaster::from_cpp(r, p, cleanup);
  }
};

} // namespace detail
} // namespace nanobind
