#include "common.h"

using cutil::Ref;
using cutil::Str;

struct Item {
  static inline int live = 0;
  Str name;
  Item(const Str& n = Str()) : name(n) { ++live; }
  Item(const Item& o) : name(o.name) { ++live; }
  ~Item() { --live; }
};
using Any = cutil::variant<int, Str, Ref<Item>>;

static std::vector<Ref<Item>> g_store;

NBT_MODULE(nbt_leak, m) {
  nb::class_<Item>(m, "Item").def(nb::init<Str>()).def_rw("name", &Item::name);
  m.def("live", [] { return Item::live; });
  m.def("make", [](const Str& n) { return cutil::make_ref<Item>(n); });
  m.def("pass_all",
        [](const std::vector<Ref<Item>>& v, const cutil::dictionary<Ref<Item>>& d, const Any& a, std::optional<Ref<Item>> o) {
          std::vector<Ref<Item>> out = v;
          for(auto& kv : d) out.push_back(kv.second);
          if(a.index() == 2) out.push_back(a.get<Ref<Item>>());
          if(o) out.push_back(*o);
          return out;
        });
  m.def("echo_dict", [](const cutil::dictionary<Ref<Item>>& d) { return d; });
  m.def("echo_any", [](const Any& a) { return a; });
  m.def("store", [](const std::vector<Ref<Item>>& v) { g_store = v; });
  m.def("clear_store", [] { g_store.clear(); });
  m.def("store_size", [] { return g_store.size(); });
}

TEST_CASE("nb_casters: leak check (全型往復)") {
  NBT_RUN(R"PY(
import gc
import nbt_leak as m

def loop():
    for i in range(300):
        a, b, c = m.Item("a"), m.make("b"), m.Item("日本語")
        r = m.pass_all([a, b], {"k": c, "j": a}, c, b)
        assert len(r) == 6
        d = m.echo_dict({"x": a, "y": b})
        assert d["x"] is a and d["y"] is b
        assert m.echo_any(a) is a and m.echo_any(5) == 5 and m.echo_any("s") == "s"
        m.store(r)
        assert m.store_size() == 6
        m.clear_store()

loop()
gc.collect()
assert m.live() == 0, m.live()

# C++ が保持している間は生存、解放後に 0
def hold():
    m.store([m.Item(str(i)) for i in range(50)])

hold()
gc.collect()
assert m.live() == 50
m.clear_store()
gc.collect()
assert m.live() == 0, m.live()
)PY");
}
