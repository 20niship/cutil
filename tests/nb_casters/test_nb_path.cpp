#include "common.h"

NBT_MODULE(nbt_path, m) {
  m.def("echo", [](const cutil::Path& p) { return p; });
  m.def("filename", [](const cutil::Path& p) { return p.filename(); });
  m.def("child", [](const cutil::Path& p, const cutil::Str& c) { return p / c; });
  m.def("echo_vec", [](const std::vector<cutil::Path>& v) { return v; });
}

TEST_CASE("nb_casters: Path <-> pathlib.Path") {
  NBT_RUN(R"PY(
import pathlib
import nbt_path as m

# str / pathlib どちらも受け取り、pathlib.Path で返す
assert m.echo("a/b.txt") == pathlib.Path("a/b.txt")
assert m.echo(pathlib.Path("/tmp/x")) == pathlib.Path("/tmp/x")
assert isinstance(m.echo("a"), pathlib.PurePath)
assert m.echo("日本語/ファイル.txt") == pathlib.Path("日本語/ファイル.txt")

assert str(m.filename("/tmp/dir/x.txt")) == "x.txt"
assert m.child("/tmp", "x") == pathlib.Path("/tmp/x")
assert m.echo_vec(["a", pathlib.Path("b/c")]) == [pathlib.Path("a"), pathlib.Path("b/c")]

for bad in [1, None, 1.5]:
    try:
        m.echo(bad)
        assert False, bad
    except TypeError:
        pass
)PY");
}
