#include "common.h"

using cutil::Ref;

struct Obj {
  static inline int live = 0;
  int v;
  Obj(int v = 0) : v(v) { ++live; }
  Obj(const Obj&) = delete;
  virtual ~Obj() { --live; }
};
struct Sub : Obj {
  using Obj::Obj;
  int sub() const { return v * 10; }
};
// enable_ref_from_this を使うクラス
struct RObj : cutil::enable_ref_from_this<RObj> {
  static inline int live = 0;
  int v;
  RObj(int v = 0) : v(v) { ++live; }
  ~RObj() { --live; }
  Ref<RObj> self() { return ref_from_this(); }
};

static Ref<Obj> g_held;           // C++ 側が保持し続ける Ref
static Ref<Obj> g_cpp_owned;      // C++ で生成して保持
static Ref<RObj> g_robj;

NBT_MODULE(nbt_ref, m) {
  nb::class_<Obj>(m, "Obj").def(nb::init<int>()).def_rw("v", &Obj::v);
  nb::class_<Sub, Obj>(m, "Sub").def(nb::init<int>()).def("sub", &Sub::sub);
  nb::class_<RObj>(m, "RObj").def(nb::init<int>()).def_rw("v", &RObj::v).def("self", &RObj::self);

  m.def("live", [] { return Obj::live; });
  m.def("rlive", [] { return RObj::live; });

  m.def("make_obj", [](int v) { return cutil::make_ref<Obj>(v); });
  m.def("make_sub_as_obj", [](int v) -> Ref<Obj> { return cutil::make_ref<Sub>(v); }); // Ref<Sub> -> Ref<Obj>
  m.def("value_of", [](const Ref<Obj>& o) { return o->v; });
  m.def("is_null", [](const Ref<Obj>& o) { return !o; }, nb::arg("o").none());
  m.def("echo", [](Ref<Obj> o) { return o; }, nb::arg("o").none());
  m.def("echo_null", []() { return Ref<Obj>(); });
  m.def("use_count_in_call", [](const Ref<Obj>& o) { return o.use_count(); });

  m.def("hold", [](Ref<Obj> o) { g_held = o; });
  m.def("held", [] { return g_held; });
  m.def("held_count", [] { return g_held.use_count(); });
  m.def("release", [] { g_held = Ref<Obj>(); });

  m.def("cpp_owned", [] {
    if(!g_cpp_owned) g_cpp_owned = cutil::make_ref<Obj>(100);
    return g_cpp_owned;
  });
  m.def("cpp_owned_count", [] { return g_cpp_owned.use_count(); });
  m.def("drop_cpp_owned", [] { g_cpp_owned = Ref<Obj>(); });

  m.def("make_vec", [](int n) {
    std::vector<Ref<Obj>> r;
    for(int i = 0; i < n; i++) r.push_back(cutil::make_ref<Obj>(i));
    return r;
  });
  m.def("sum_vec", [](const std::vector<Ref<Obj>>& v) {
    int s = 0;
    for(auto& o : v) s += o->v;
    return s;
  });
  m.def("echo_vec", [](const std::vector<Ref<Obj>>& v) { return v; });

  m.def("make_robj", [](int v) { return cutil::make_ref<RObj>(v); });
  m.def("robj_use_count", [](const Ref<RObj>& o) { return o.use_count(); });
  m.def("robj_self_in_cpp", [](const Ref<RObj>& o) { return o->self(); });
  m.def("hold_robj", [](Ref<RObj> o) { g_robj = o; });
  m.def("release_robj", [] { g_robj = Ref<RObj>(); });
}

TEST_CASE("nb_casters: Ref<T> <-> Python (ownership)") {
  NBT_RUN(R"PY(
import gc
import nbt_ref as m

def raises(f, *a):
    try:
        f(*a)
    except TypeError:
        return True
    return False

def collect():
    gc.collect()
    return m.live()

# --- C++ 生成 (make_ref) を Python が受け取る ---
o = m.make_obj(5)
assert o.v == 5 and m.live() == 1
assert m.value_of(o) == 5
o.v = 6
assert m.value_of(o) == 6
del o
assert collect() == 0                       # Python 側破棄で C++ も解放

# --- Python 生成を C++ に渡す。同一性 (is) が保たれる ---
o = m.Obj(7)
assert m.echo(o) is o
assert m.use_count_in_call(o) == 1           # 呼び出し中は Python 参照を 1 本保持する Ref
del o
assert collect() == 0

# --- C++ が Ref を握る間は Python オブジェクトも生き続ける (py_deleter) ---
o = m.Obj(8)
m.hold(o)
assert m.held_count() == 1
assert m.held() is o
del o
assert collect() == 1                        # C++ が保持中なので生存
h = m.held()
assert h.v == 8
del h
m.release()
assert collect() == 0                        # 解放後は消える

# --- C++ 生成の Ref を C++ が保持し、Python ラッパが出入りする ---
a = m.cpp_owned()
assert m.cpp_owned_count() == 2              # C++ global + Python ラッパが持つコピー
assert m.cpp_owned() is a                    # 生きているラッパは使い回し
a.v = 101
del a
gc.collect()
assert m.cpp_owned_count() == 1              # ラッパ破棄で Python 分が減る
b = m.cpp_owned()                            # 新しいラッパでも同じ C++ オブジェクト
assert b.v == 101
del b
m.drop_cpp_owned()
assert collect() == 0

# --- None / null ---
assert m.echo_null() is None
assert m.echo(None) is None
assert m.is_null(None) is True
assert raises(m.value_of, 1)
assert raises(m.value_of, "x")

# --- 継承: Ref<Sub> -> Ref<Obj> でも Python では派生型として見える ---
s = m.make_sub_as_obj(3)
assert type(s) is m.Sub and s.sub() == 30
sub = m.Sub(4)
assert m.value_of(sub) == 4                  # 派生 -> 基底 Ref
del s, sub
assert collect() == 0

# --- std::vector<Ref<T>> ---
v = m.make_vec(4)
assert [x.v for x in v] == [0, 1, 2, 3] and m.live() == 4
assert m.sum_vec(v) == 6
w = m.echo_vec(v)
assert all(x is y for x, y in zip(v, w))
del v, w
assert collect() == 0
assert m.sum_vec([m.Obj(1), m.Obj(2)]) == 3
assert collect() == 0

# --- enable_ref_from_this: 既存の Ref を共有 / Python 生成でも self() が使える ---
r = m.make_robj(1)
assert m.robj_use_count(r) == 2              # ラッパのコピー + 引数の Ref (同一 control block)
assert m.robj_self_in_cpp(r) is r
p = m.RObj(2)
assert m.robj_self_in_cpp(p) is p            # Python 生成でも ref_from_this が null にならない
p.self()                                     # メソッド経由 (this から Ref を逆引き) でも例外にならない
m.hold_robj(p)
del p, r
gc.collect()
assert m.rlive() == 1                        # hold_robj が生存させている
m.release_robj()
gc.collect()
assert m.rlive() == 0
)PY");
}
