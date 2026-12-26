#include "common.h"

using cutil::Ref;
using cutil::WeakPtr;

struct W : cutil::enable_ref_from_this<W> {
  static inline int live = 0;
  int v;
  W(int v = 0) : v(v) { ++live; }
  ~W() { --live; }
};
// 弱参照で対象を観察する
struct Observer {
  WeakPtr<W> target;
  void attach(const Ref<W>& w) { target = w; }
  bool alive() const { return !target.expired(); }
};
struct NoRft { int v = 0; }; // enable_ref_from_this を持たない型

static Ref<W> g;
static WeakPtr<W> g_weak; // g から作った弱参照 (g を手放しても残る)

NBT_MODULE(nbt_weakref, m) {
  nb::class_<W>(m, "W").def(nb::init<int>()).def_rw("v", &W::v);
  nb::class_<Observer>(m, "Observer").def(nb::init<>()).def("attach", &Observer::attach).def("alive", &Observer::alive)
    .def("target", [](Observer& o) { return o.target; });
  nb::class_<NoRft>(m, "NoRft").def(nb::init<>());

  m.def("live", [] { return W::live; });
  m.def("set_global", [](int v) {
    g      = cutil::make_ref<W>(v);
    g_weak = g;
  });
  m.def("reset_global", [] { g = Ref<W>(); });
  m.def("get_weak", [] { return g_weak; });
  m.def("weak_alive", [] { return !g_weak.expired(); });
  m.def("weak_expired_arg", [](const WeakPtr<W>& w) { return w.expired(); }, nb::arg("w").none());
  m.def("make_weak_of", [](const Ref<W>& r) { return WeakPtr<W>(r); });
  m.def("weak_nort", [](const WeakPtr<NoRft>&) { return 0; });
}

TEST_CASE("nb_casters: WeakPtr<T> <-> Python") {
  NBT_RUN(R"PY(
import gc
import nbt_weakref as m

def raises(f, *a):
    try:
        f(*a)
    except TypeError:
        return True
    return False

# --- C++ 保持の Ref に対する WeakPtr ---
assert m.get_weak() is None                  # null 由来 -> None
m.set_global(3)
w = m.get_weak()
assert w is not None and w.v == 3
assert m.get_weak() is w                     # 既存ラッパを再利用
assert m.weak_alive()
m.reset_global()
# Python ラッパが Ref のコピーを握っているのでまだ生存している
assert m.weak_alive() and w.v == 3
del w
gc.collect()
assert not m.weak_alive()                    # 全 Ref 消滅で期限切れ
assert m.get_weak() is None
assert m.live() == 0

# --- Python -> C++ の WeakPtr 引数 ---
m.set_global(4)
w = m.get_weak()
assert m.weak_expired_arg(w) is False
assert m.weak_expired_arg(None) is True      # None -> 空の WeakPtr
assert m.make_weak_of(w) is w
m.reset_global()
del w
gc.collect()
assert m.live() == 0

# Ref を持たない Python 生成オブジェクトは WeakPtr 化できない (一時 Ref が即消えるため)
p = m.W(9)
assert raises(m.weak_expired_arg, p)
# enable_ref_from_this を持たない型は常に不可
assert raises(m.weak_nort, m.NoRft())
del p
gc.collect()
assert m.live() == 0

# --- Observer: 弱参照メンバ ---
obs = m.Observer()
assert obs.alive() is False and obs.target() is None
t = m.W(5)
obs.attach(t)                                # Python 生成の Ref は呼び出し後に消える
assert obs.alive() is False
del t
m.set_global(6)
g = m.get_weak()
obs.attach(g)
assert obs.alive() is True
assert obs.target() is g                     # WeakPtr -> 同じ Python オブジェクト
m.reset_global()
assert obs.alive() is True                   # g のラッパが保持している間は生存
del g
gc.collect()
assert obs.alive() is False
assert obs.target() is None
del obs
gc.collect()
assert m.live() == 0
)PY");
}
