#include "common.h"

NBT_MODULE(nbt_string, m) {
  m.def("echo", [](const cutil::Str& s) { return s; });
  m.def("length", [](const cutil::Str& s) { return s.size(); });
  m.def("echo_vec", [](const std::vector<cutil::Str>& v) { return v; });
  m.def("echo_std", [](const std::string& s) { return cutil::Str(s); }); // std::string -> Str
  m.def("to_std", [](const cutil::Str& s) { return s.to_std_string(); }); // Str -> std::string
  m.def("upper", [](const cutil::Str& s) { return s.to_upper(); });
}

TEST_CASE("nb_casters: Str <-> str") {
  NBT_RUN(R"PY(
import nbt_string as m

# 往復 (SSO / 空 / 長文 / 日本語 / NUL)
for s in ["", "a", "hello", "x" * 1000, "日本語テキスト🎌", "a\0b"]:
    assert m.echo(s) == s, repr(s)
    assert m.to_std(s) == s
    assert m.echo_std(s) == s
assert m.length("日本語") == 9      # UTF-8 バイト数
assert m.length("a\0b") == 3        # NUL を含んでも切れない
assert m.upper("abc") == "ABC"

# std::vector<Str>
assert m.echo_vec([]) == []
assert m.echo_vec(["a", "bb", "日本"]) == ["a", "bb", "日本"]

# 型違いは TypeError (bytes / int / None / vector 内の不正要素)
for bad in [b"abc", 1, None, 1.5]:
    try:
        m.echo(bad)
        assert False, bad
    except TypeError:
        pass
try:
    m.echo_vec(["a", 1])
    assert False
except TypeError:
    pass
# 不正サロゲートは変換失敗
try:
    m.echo("\ud800")
    assert False
except TypeError:
    pass
)PY");
}
