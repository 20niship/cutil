#include "common.h"

using cutil::NVec;
using cutil::uiVector;

NBT_MODULE(nbt_vector, m) {
  m.def("echo_vec3f", [](const cutil::Vec3f& v) { return v; });
  m.def("scale", [](const cutil::Vec3f& v, float s) { return v * s; });
  m.def("echo_vec2i", [](const cutil::Vec2i& v) { return v; });
  m.def("echo_vector3", [](const cutil::Vector3& v) { return v; });
  m.def("sum_vector3", [](const cutil::Vector3& v) { return v.value[0] + v.value[1] + v.value[2]; });
  m.def("echo_vecs", [](const std::vector<cutil::Vec3f>& v) { return v; });
  m.def("echo_ui_int", [](const uiVector<int>& v) { return v; });
  m.def("echo_ui_str", [](const uiVector<cutil::Str>& v) { return v; });
  m.def("ui_sum", [](const uiVector<double>& v) {
    double s = 0;
    for(int i = 0; i < v.size(); i++) s += v[i];
    return s;
  });
  m.def("make_ui", [](int n) {
    uiVector<int> v;
    for(int i = 0; i < n; i++) v.push_back(i);
    return v;
  });
  m.def("echo_std_array", [](const std::array<int, 3>& a) { return a; });
}

TEST_CASE("nb_casters: NVec / _Vec / uiVector <-> list") {
  NBT_RUN(R"PY(
import nbt_vector as m

def raises(f, *a):
    try:
        f(*a)
    except TypeError:
        return True
    return False

# NVec: list/tuple どちらも受け取り list で返す
assert m.echo_vec3f([1, 2, 3]) == [1.0, 2.0, 3.0]
assert m.echo_vec3f((1.5, 2.5, 3.5)) == [1.5, 2.5, 3.5]
assert m.scale([1, 2, 3], 2.0) == [2.0, 4.0, 6.0]
assert m.echo_vec2i([4, 5]) == [4, 5]
# 長さ違い / 要素型違い / 型違い
assert raises(m.echo_vec3f, [1, 2])
assert raises(m.echo_vec3f, [1, 2, 3, 4])
assert raises(m.echo_vec3f, ["a", "b", "c"])
assert raises(m.echo_vec3f, 5)
assert raises(m.echo_vec3f, None)
assert raises(m.echo_vec3f, "abc")   # str はシーケンスとして扱わない

# _Vec (旧 Vector3 = _Vec<double,3>)
assert m.echo_vector3([1, 2, 3]) == [1.0, 2.0, 3.0]
assert m.sum_vector3((1, 2, 3.5)) == 6.5
assert raises(m.echo_vector3, [1])

# std::vector<NVec>
assert m.echo_vecs([]) == []
assert m.echo_vecs([[1, 2, 3], (4, 5, 6)]) == [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]
assert raises(m.echo_vecs, [[1, 2, 3], [1]])

# uiVector
assert m.echo_ui_int([]) == []
assert m.echo_ui_int(list(range(1000))) == list(range(1000))
assert m.echo_ui_int((1, 2, 3)) == [1, 2, 3]
assert m.echo_ui_str(["a", "日本"]) == ["a", "日本"]
assert m.ui_sum([1, 2.5, 3]) == 6.5
assert m.make_ui(5) == [0, 1, 2, 3, 4]
assert raises(m.echo_ui_int, ["x"])
assert raises(m.echo_ui_int, 3)

# std::array (公式 caster) との併用
assert m.echo_std_array([1, 2, 3]) == [1, 2, 3]
assert raises(m.echo_std_array, [1, 2])
)PY");
}
