# Standalone tests for hop-godot glue code that depends only on hop core
# (no godot-cpp). Build & run:
#
#   cmake -S extern/hop-godot/tests -B extern/hop-godot/tests/build
#   cmake --build extern/hop-godot/tests/build
#   ctest --test-dir extern/hop-godot/tests/build --output-on-failure
#
cmake_minimum_required(VERSION 3.22)
project(hop-godot-tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

enable_testing()

# Tests rely on assert() — keep it live regardless of build type.
add_compile_options(-UNDEBUG)

# hop core headers + the hop-godot source dir (for the traceable headers).
function(add_hop_godot_test name)
    add_executable(${name} ${name}.cpp)
    target_include_directories(${name} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../extern/hop/include
        ${CMAKE_CURRENT_SOURCE_DIR}/../src)
    add_test(NAME ${name} COMMAND ${name})
endfunction()

add_hop_godot_test(test_bsp_traceable)
add_hop_godot_test(test_broadphase_capacity)
add_hop_godot_test(test_bsp_hull_fixed)
add_hop_godot_test(test_heightfield_hull)
add_hop_godot_test(test_heightfield_traceable)

# The hop::lite level (hop_bsp_lite_traceable.h, hop_heightfield_lite_traceable.h,
# hop_lite_level.h) needs a hop whose hop/lite.h has lite::traceable, which extern/hop's
# pin predates. HOP_LITE_INCLUDE names a hop include dir that has it (CI fetches hop's
# main); the test is built only when the one it names does.
set(HOP_LITE_INCLUDE ${CMAKE_CURRENT_SOURCE_DIR}/../extern/hop/include CACHE PATH
    "A hop include dir whose hop/lite.h has lite::traceable, for test_lite_level")
set(_hop_lite_h ${HOP_LITE_INCLUDE}/hop/lite.h)
set(_hop_lite_has_traceable FALSE)
if(EXISTS ${_hop_lite_h})
    file(STRINGS ${_hop_lite_h} _hop_lite_traceable REGEX "class traceable")
    if(_hop_lite_traceable)
        set(_hop_lite_has_traceable TRUE)
    endif()
endif()
if(_hop_lite_has_traceable)
    add_executable(test_lite_level test_lite_level.cpp)
    target_include_directories(test_lite_level PRIVATE ${HOP_LITE_INCLUDE} ${CMAKE_CURRENT_SOURCE_DIR}/../src)
    add_test(NAME test_lite_level COMMAND test_lite_level)
else()
    message(STATUS "test_lite_level: skipped, ${_hop_lite_h} has no lite::traceable (set HOP_LITE_INCLUDE)")
endif()

# Benchmarks are built but not registered with ctest — they report timings, they
# do not pass or fail. Build explicitly: cmake --build <dir> --target bench_bsp_traceable
function(add_hop_godot_bench name)
    add_executable(${name} EXCLUDE_FROM_ALL ${name}.cpp)
    target_include_directories(${name} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../extern/hop/include
        ${CMAKE_CURRENT_SOURCE_DIR}/../extern/hop
        ${CMAKE_CURRENT_SOURCE_DIR}/../src)
    target_compile_options(${name} PRIVATE -O2)
endfunction()

add_hop_godot_bench(bench_bsp_traceable)
