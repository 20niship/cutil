#pragma once
// nanobind caster テスト共通: 組み込み Python の初期化と PyRun_SimpleString ラッパ
#include <cutil/nb_casters/all.h>
#include <doctest.h>
#include <nanobind/nanobind.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

namespace nb = nanobind;

namespace nbt {

// 全 TU の組み込みモジュール登録 (static 初期化) が終わった後、初回使用時に起動する。
// プロセス終了時の Py_Finalize で nanobind が "leaked instances/types/functions" を stderr に出す。
struct Interp {
  Interp() { Py_Initialize(); } // leak warning は nanobind 既定で有効
  ~Interp() { Py_FinalizeEx(); }
};

inline int run(const char* code) {
  static Interp interp;
  return PyRun_SimpleString(code);
}

} // namespace nbt

// 組み込みモジュールを Py_Initialize 前に登録する (NB_MODULE の前に置く)
#define NBT_MODULE(name, var)                                                \
  extern "C" PyObject* PyInit_##name();                                      \
  static const int nbt_reg_##name = PyImport_AppendInittab(#name, PyInit_##name); \
  NB_MODULE(name, var)

// Python スクリプトを実行し、assert 失敗/例外なら doctest を失敗させる
#define NBT_RUN(code) REQUIRE(nbt::run(code) == 0)
