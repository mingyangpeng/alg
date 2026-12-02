cmake_minimum_required(VERSION 3.16)
project(MathOptim LANGUAGES CXX)

# MathOptim —— 稳健拟合静态库（无第三方依赖；只依赖 MathCore 与错误码常量）。
# 一期只 CPU 后端；无进程级可变状态（R6）。
file(GLOB_RECURSE SOURCES "src/*.cpp")

add_library(${PROJECT_NAME} STATIC ${SOURCES})

target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/src>   # AlgoTypes.h（错误码 / AlgoBackend）
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME} PUBLIC MathCore)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

if(MSVC)
    target_compile_options(${PROJECT_NAME} PRIVATE /utf-8)
endif()
