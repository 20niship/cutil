include_directories(${CMAKE_CURRENT_SOURCE_DIR}/..)

# Create test executable
add_executable(tests_main
    main.cpp
    test_rect.cpp
    test_vector.cpp
    test_color.cpp
    test_ref.cpp
    test_ref_integration.cpp
    test_pool.cpp
    test_entity.cpp
    test_entity_benchmark.cpp
    test_entity_prop.cpp
    test_vec_new.cpp
    test_mat_new.cpp
    test_variant.cpp
    test_hash_map.cpp
    test_dictionary.cpp
    test_quaternion.cpp
    test_rect3d.cpp
    test_path.cpp
    test_prop_info.cpp
    test_prop.cpp
    test_prop_registry.cpp
    test_prop_binary.cpp
    test_prop_json.cpp
    test_prop_pointer_binary.cpp
    test_prop_fuzz.cpp
    test_prop_version_fallback.cpp
    cutil_impl.cpp
    nb_casters/test_nb_string.cpp
    nb_casters/test_nb_path.cpp
    nb_casters/test_nb_vector.cpp
    nb_casters/test_nb_dict.cpp
    nb_casters/test_nb_variant.cpp
    nb_casters/test_nb_optional.cpp
    nb_casters/test_nb_ref.cpp
    nb_casters/test_nb_weakref.cpp
    nb_casters/test_nb_leak.cpp
)

# nanobind casters のテストは組み込み Python 上で動かす (PyRun_SimpleString)
nanobind_build_library(nanobind-static)
target_link_libraries(tests_main PRIVATE nanobind-static Python::Python)

# Link doctest header
target_include_directories(tests_main PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../ext)

# Register tests
add_test(NAME tests COMMAND tests_main)
