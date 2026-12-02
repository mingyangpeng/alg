cmake_minimum_required(VERSION 3.16)
project(Shapely2DCore LANGUAGES CXX)

# Shapely2DCore —— 2D 几何与图像原子算子 DLL。
# R3：零 PCL、零 Shapely3DCore；R2：DLL 间与第三方链接一律 PRIVATE。
# 源码按层分目录：l1_base 为 header-only，l2_atom 为 Geom/ImageProcessor，
# l3_compose 与 l4_boundary 为 header-only 门面/适配器。

file(GLOB SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/src/l2_atom/*.cpp")
file(GLOB HEADERS
    "${CMAKE_CURRENT_SOURCE_DIR}/include/*.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/include/*.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/l2_atom/*.h")
list(APPEND SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/Shapely2DCore_api.cpp)

add_library(${PROJECT_NAME} SHARED ${SOURCES} ${HEADERS})

setup_export_macro(${PROJECT_NAME})
setup_shared_library_props(${PROJECT_NAME})

if(MSVC)
    target_compile_options(${PROJECT_NAME} PRIVATE /utf-8)
endif()

# 数学底座（header-only + 静态库）：R2 PRIVATE。
target_link_libraries(${PROJECT_NAME} PRIVATE MathCore MathOptim)

# 第三方：GEOS 二维几何、OpenCV 图像；全部 PRIVATE。
private_third_party_libs(${PROJECT_NAME} OPENCV GEOS)

setup_deployment(${PROJECT_NAME})
