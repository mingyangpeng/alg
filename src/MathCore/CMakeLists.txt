cmake_minimum_required(VERSION 3.16)
project(MathCore LANGUAGES CXX)

# MathCore —— header-only 数学底座（INTERFACE 目标，无编译产物）。
# 本模块无第三方依赖、无进程级可变状态（R6）；链接本目标即获得 include 路径。
add_library(${PROJECT_NAME} INTERFACE)

target_include_directories(${PROJECT_NAME} INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# C++17 要求（std::nth_element / constexpr 等）
target_compile_features(${PROJECT_NAME} INTERFACE cxx_std_17)
