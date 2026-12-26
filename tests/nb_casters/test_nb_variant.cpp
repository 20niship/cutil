#include "common.h"
#include <variant>

using cutil::Str;
using V = cutil::variant<int, double, Str, cutil::Vec3f>;

NBT_MODULE(nbt_variant, m) {
  m.def("echo", [](const V& v) { return v; });
  m.def("index", [](const V& v) { return v.index(); });
  m.def("make", [](int idx) {
    switch(idx) {
    case 0: return V(7);
    case 1: return V(2.5);
    case 2: return V(Str("str"));
    default: return V(cutil::Vec3f(1, 2, 3));
    }
  });
  m.def("echo_vec", [](const std::vector<V>& v) { return v; });
  m.def("echo_opt", [](std::optional<V> v) { return v; }, nb::arg("v") = nb::none());
  // std::variant との往復
  m.def("echo_std", [](const std::variant<int, std::string>& v) { return v; });
  m.def("to_std", [](const V& v) -> std::variant<int, std::string> {
    if(v.index() == 0) return v.get<int>();
    return std::string("other");
  });
}

TEST_CASE("nb_casters: cutil::variant <-> Python") {
  NBT_RUN(R"PY(
import nbt_variant as m

def raises(f, *a):
    try:
        f(*a)
    except TypeError:
        return True
    return False

# 型ごとの振り分け (int が double より優先される)
for val, idx in [(3, 0), (2.5, 1), ("s", 2), ([1, 2, 3], 3), ((1, 2, 3), 3)]:
    assert m.index(val) == idx, (val, idx)
assert m.echo(3) == 3 and isinstance(m.echo(3), int)
assert m.echo(2.5) == 2.5
assert m.echo("日本") == "日本"
assert m.echo([1, 2, 3]) == [1.0, 2.0, 3.0]
# C++ 側で生成した各 alternative
assert [m.make(i) for i in range(4)] == [7, 2.5, "str", [1.0, 2.0, 3.0]]

# 不一致
assert raises(m.echo, None)
assert raises(m.echo, b"x")
assert raises(m.echo, [1, 2])

# コンテナ・optional との組合せ
assert m.echo_vec([1, "a", 2.5, [1, 2, 3]]) == [1, "a", 2.5, [1.0, 2.0, 3.0]]
assert m.echo_opt() is None
assert m.echo_opt(None) is None
assert m.echo_opt("x") == "x"

# std::variant との往復
assert m.echo_std(1) == 1 and m.echo_std("a") == "a"
assert m.to_std(5) == 5 and m.to_std("s") == "other"
)PY");
}
