#include "common.h"

using cutil::Str;

NBT_MODULE(nbt_dict, m) {
  m.def("echo_dictionary", [](const cutil::dictionary<int>& d) { return d; });
  m.def("dictionary_size", [](const cutil::dictionary<int>& d) { return d.size(); });
  m.def("dictionary_get", [](const cutil::dictionary<int>& d, const std::string& k) { return d.at(k); });
  m.def("echo_hm_int_str", [](const cutil::hash_map<int, Str>& d) { return d; });
  m.def("echo_hm_str_int", [](const cutil::hash_map<Str, int, std::hash<Str>>& d) { return d; });
  m.def("echo_dict_list", [](const cutil::dictionary<std::vector<Str>>& d) { return d; });
  m.def("echo_dict_vec", [](const cutil::dictionary<cutil::Vec3f>& d) { return d; });
  // std::map / unordered_map <-> cutil
  m.def("to_std_map", [](const cutil::dictionary<int>& d) {
    std::map<std::string, int> r;
    for(auto& kv : d) r[kv.first] = kv.second;
    return r;
  });
  m.def("from_std_map", [](const std::map<std::string, int>& s) {
    cutil::dictionary<int> r;
    for(auto& kv : s) r.insert(kv.first, kv.second);
    return r;
  });
}

TEST_CASE("nb_casters: dictionary / hash_map <-> dict") {
  NBT_RUN(R"PY(
import nbt_dict as m

def raises(f, *a):
    try:
        f(*a)
    except TypeError:
        return True
    return False

assert m.echo_dictionary({}) == {}
assert m.echo_dictionary({"a": 1, "b": 2}) == {"a": 1, "b": 2}
big = {f"k{i}": i for i in range(2000)}     # リハッシュを跨ぐ
assert m.echo_dictionary(big) == big
assert m.dictionary_size(big) == 2000
assert m.dictionary_get({"x": 42}, "x") == 42

assert m.echo_hm_int_str({1: "one", 2: "二"}) == {1: "one", 2: "二"}
assert m.echo_hm_str_int({"a": 1, "日本": 2}) == {"a": 1, "日本": 2}
assert m.echo_dict_list({"a": ["x", "y"], "b": []}) == {"a": ["x", "y"], "b": []}
assert m.echo_dict_vec({"p": [1, 2, 3]}) == {"p": [1.0, 2.0, 3.0]}

# std::map と相互運用
assert m.to_std_map({"a": 1, "b": 2}) == {"a": 1, "b": 2}
assert m.from_std_map({"z": 9}) == {"z": 9}

# 不正入力
assert raises(m.echo_dictionary, {1: 2})        # キーが str でない
assert raises(m.echo_dictionary, {"a": "b"})    # 値が int でない
assert raises(m.echo_dictionary, [1, 2])
assert raises(m.echo_dictionary, None)
assert raises(m.echo_dict_vec, {"p": [1, 2]})
)PY");
}
