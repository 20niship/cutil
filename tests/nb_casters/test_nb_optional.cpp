#include "common.h"

using cutil::Str;

struct Box {
  static inline int live = 0;
  int v;
  Box(int v = 0) : v(v) { ++live; }
  Box(const Box& o) : v(o.v) { ++live; }
  virtual ~Box() { --live; }
};

NBT_MODULE(nbt_optional, m) {
  nb::class_<Box>(m, "Box").def(nb::init<int>()).def_rw("v", &Box::v);
  m.def("live", [] { return Box::live; });
  m.def("opt_int", [](std::optional<int> x) { return x; }, nb::arg("x") = nb::none());
  m.def("opt_str", [](std::optional<Str> x) { return x; }, nb::arg("x") = nb::none());
  m.def("opt_vec", [](std::optional<cutil::Vec3f> x) { return x; }, nb::arg("x") = nb::none());
  m.def("opt_path", [](std::optional<cutil::Path> x) { return x; }, nb::arg("x") = nb::none());
  m.def("opt_ref", [](std::optional<cutil::Ref<Box>> x) { return x; }, nb::arg("x") = nb::none());
  m.def("make_opt_ref", [](bool has) -> std::optional<cutil::Ref<Box>> {
    if(has) return cutil::make_ref<Box>(11);
    return std::nullopt;
  });
  m.def("opt_vector_str", [](std::optional<std::vector<Str>> x) { return x; }, nb::arg("x") = nb::none());
  m.def("has_value", [](const std::optional<Str>& x) { return x.has_value(); }, nb::arg("x") = nb::none());
}

TEST_CASE("nb_casters: std::optional with cutil types") {
  NBT_RUN(R"PY(
import gc
import pathlib
import nbt_optional as m

assert m.opt_int() is None and m.opt_int(None) is None and m.opt_int(3) == 3
assert m.opt_str() is None and m.opt_str("a") == "a" and m.opt_str("") == ""
assert m.opt_vec() is None and m.opt_vec([1, 2, 3]) == [1.0, 2.0, 3.0]
assert m.opt_path() is None and m.opt_path("a/b") == pathlib.Path("a/b")
assert m.opt_vector_str() is None and m.opt_vector_str(["a"]) == ["a"]
assert m.has_value() is False and m.has_value("") is True
for bad in [1, b"x"]:
    try:
        m.opt_str(bad)
        assert False
    except TypeError:
        pass

# optional<Ref<T>>
assert m.opt_ref() is None
b = m.Box(5)
assert m.opt_ref(b) is b
r = m.make_opt_ref(True)
assert r.v == 11
assert m.make_opt_ref(False) is None
del b, r
gc.collect()
assert m.live() == 0, m.live()
)PY");
}
