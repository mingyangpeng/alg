cmake_minimum_required(VERSION 3.16)
project(Shapely3DCore LANGUAGES CXX)

# Shapely3DCore —— 3D 点云原子算子与组合 DLL。
# G4：PCL 必选，无 PCL_FOUND 降级路径（docs/架构设计.md §5.4）。
# R3：零 GEOS、零 Shapely2DCore；R2：DLL 间与第三方链接一律 PRIVATE。
if(NOT PCL_FOUND)
    message(FATAL_ERROR "Shapely3DCore requires PCL 1.15.1; no PCL_FOUND fallback is allowed")
endif()

file(GLOB_RECURSE SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp")
file(GLOB HEADERS
    "${CMAKE_CURRENT_SOURCE_DIR}/include/*.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/include/*.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/l2_atom/*.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/BoostCompat.h")
list(APPEND SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/Shapely3DCore_api.cpp)

add_library(${PROJECT_NAME} SHARED ${SOURCES} ${HEADERS})

setup_export_macro(${PROJECT_NAME})
setup_shared_library_props(${PROJECT_NAME})

if(MSVC)
    target_compile_options(${PROJECT_NAME} PRIVATE /utf-8)
endif()

# CloudProcessorImpl.cpp 含 PCL 重型模板：COFF 段数超限，必须 /bigobj。
# CloudProcessorMesh.cpp 为纯 POD 数学 TU，沿用原 /openmp:llvm（热点加速）。
if(MSVC)
    set_source_files_properties(${CMAKE_CURRENT_SOURCE_DIR}/src/l2_atom/CloudProcessor.cpp
        PROPERTIES COMPILE_OPTIONS "/bigobj")
    # CloudFitSelfDev.cpp：3 个自研拟合 × 3 点型 = 9 条模板实例化，含 Eigen SVD，
    # COFF 段数可能超限（C1128），与 CloudProcessor.cpp 同级加 /bigobj。
    set_source_files_properties(${CMAKE_CURRENT_SOURCE_DIR}/src/l2_atom/CloudFitSelfDev.cpp
        PROPERTIES COMPILE_OPTIONS "/bigobj")
    set_source_files_properties(${CMAKE_CURRENT_SOURCE_DIR}/src/l2_atom/CloudProcessorMesh.cpp
        PROPERTIES COMPILE_OPTIONS "/openmp:llvm")
endif()

# 数学底座（header-only + 静态库）：R2 PRIVATE。
target_link_libraries(${PROJECT_NAME} PRIVATE MathCore MathOptim)

# 第三方：PCL 必选；GEOS/OpenCV 不在本 DLL 的依赖表内（R3）。
private_third_party_libs(${PROJECT_NAME} PCL)

setup_deployment(${PROJECT_NAME})
