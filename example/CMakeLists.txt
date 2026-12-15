cmake_minimum_required(VERSION 3.16)
project(AlgExamples LANGUAGES CXX)

# -----------------------------------------------------------------------------
# 算子调用示例 + 自检程序。
# 用途：演示各层对外 C API 的调用方式，并在运行时逐算子自检功能是否正常。
# 每个 example 是可独立运行的 exe，打印 PASS/FAIL 与汇总，退出码 0 = 全通过。
#
# 两种构建方式：
#   1) 作为主工程的一部分：主工程 configure 时自动纳入（见 src/CMakeLists.txt
#      末尾的 add_subdirectory(../example ...)），example 复用主工程已构建的 DLL。
#   2) 独立构建：cmake -S example -B build_example -G "Visual Studio 17 2022" -A x64，
#      此时本文件用 add_subdirectory 引入主工程来构建 DLL（见下方 ALG_STANDALONE）。
# -----------------------------------------------------------------------------

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(MSVC)
    add_compile_options(/utf-8)
endif()

# 仓库根 = 本目录的上一级；主工程 source = 仓库根的 src/。
get_filename_component(ALG_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
set(ALG_SRC_ROOT ${ALG_REPO_ROOT}/src)
set(ALG_OUTPUT_DIR ${ALG_REPO_ROOT}/output)

# 独立构建时，先引入主工程构建 6 个 DLL（ALG_STANDALONE_EXAMPLE 用于防循环）。
if(NOT TARGET Point3DAlg)
    set(ALG_STANDALONE_EXAMPLE ON)
    add_subdirectory(${ALG_SRC_ROOT} ${CMAKE_BINARY_DIR}/alg_build)
endif()

# 公共 include：对外 api.h + AlgoTypes.h + 公共工具头。
set(ALG_EXAMPLE_INCLUDES
    ${CMAKE_CURRENT_SOURCE_DIR}/common
    ${ALG_SRC_ROOT}
    ${ALG_SRC_ROOT}/Image2DAlg/include
    ${ALG_SRC_ROOT}/Point3DAlg/include
    ${ALG_SRC_ROOT}/BusinessAlg/include
    ${ALG_SRC_ROOT}/CommonAlg/include
    ${ALG_SRC_ROOT}/Shapely2DCore/include
    ${ALG_SRC_ROOT}/Shapely2DCore
    ${ALG_SRC_ROOT}/MathCore/include      # MathCore/MathCore.h（header-only）
    ${ALG_SRC_ROOT}/MathOptim/include     # MathOptim/MathOptim_*.h（inline 函数）
)

function(add_alg_example name)
    add_executable(${name} ${ARGN})
    target_include_directories(${name} PRIVATE ${ALG_EXAMPLE_INCLUDES})
    target_link_libraries(${name} PRIVATE
        CommonAlg Shapely2DCore Shapely3DCore Image2DAlg Point3DAlg BusinessAlg
    )
    set_target_properties(${name} PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${ALG_OUTPUT_DIR}
        RUNTIME_OUTPUT_DIRECTORY_RELEASE ${ALG_OUTPUT_DIR}
        RUNTIME_OUTPUT_DIRECTORY_DEBUG ${ALG_OUTPUT_DIR}/Debug
    )
endfunction()

add_alg_example(example_core    core/core_example.cpp)
add_alg_example(example_image2d image2d/image2d_example.cpp)
add_alg_example(example_point3d point3d/point3d_example.cpp)

# 业务层算子：区域缺陷率统计 + bump 高度 NG 判定（跨模块编排，全内存合成样本）
add_alg_example(example_business business/business_example.cpp)

# 3D 接口逐项自检：按功能分组，每组独立 exe，退出码 0 = 全通过。
add_alg_example(test3d_search  test3d/search_example.cpp)
add_alg_example(test3d_measure test3d/measure_example.cpp)
add_alg_example(test3d_feature test3d/feature_example.cpp)
add_alg_example(test3d_heightmap test3d/heightmap_example.cpp)
