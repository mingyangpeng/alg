cmake_minimum_required(VERSION 3.16)
project(AlgProject VERSION 1.0.0 LANGUAGES CXX)

# =============================================================================
# 本文件是项目唯一的顶层 CMakeLists.txt（仓库根无 CMakeLists.txt）。
# cmake-gui / cmake -S 的 source 目录直接选 D:/pmy/alg/src。
# 仓库根相对本目录为 ..：第三方库 third/ 与输出目录 output/ 都在仓库根。
# =============================================================================

# 全局 include 目录：AlgoTypes.h 位于本目录（src/），多个头用裸
# #include "AlgoTypes.h"，必须让所有目标都能搜到 src/。
include_directories(${CMAKE_SOURCE_DIR})

option(BUILD_SHARED_LIBS "Build shared libraries" ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 全仓源码为 UTF-8（BOM + 中文注释）；MSVC 默认按代码页 936/GBK 解析会把中文
# 注释误读为非法标识符并产生 C4819 + 连锁语法错误。全局 /utf-8 覆盖所有目标。
if(MSVC)
    add_compile_options(/utf-8)
endif()

# -----------------------------------------------------------------------------
# 仓库根与第三方库目录（source = src/，仓库根 = ../）
# -----------------------------------------------------------------------------
set(ALG_REPO_ROOT ${CMAKE_SOURCE_DIR}/..)
set(THIRD_PARTY_DIR ${ALG_REPO_ROOT}/third)

# -----------------------------------------------------------------------------
# 输出目录：动态库/可执行文件/第三方运行时 DLL 统一输出到仓库根 output/
# （= 部署目录，alg/.gitignore 已忽略）。Release 平铺，Debug 隔离到 output/Debug。
# -----------------------------------------------------------------------------
set(ALG_OUTPUT_DIR ${ALG_REPO_ROOT}/output)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${ALG_OUTPUT_DIR})
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${ALG_OUTPUT_DIR})
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${ALG_OUTPUT_DIR})
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_DEBUG ${ALG_OUTPUT_DIR}/Debug)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY_DEBUG ${ALG_OUTPUT_DIR}/Debug)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY_DEBUG ${ALG_OUTPUT_DIR}/Debug)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_RELEASE ${ALG_OUTPUT_DIR})
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY_RELEASE ${ALG_OUTPUT_DIR})
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY_RELEASE ${ALG_OUTPUT_DIR})

# -----------------------------------------------------------------------------
# OpenCV 查找
# -----------------------------------------------------------------------------
find_package(OpenCV REQUIRED PATHS ${THIRD_PARTY_DIR}/opencv-4.4.0 NO_DEFAULT_PATH)

# -----------------------------------------------------------------------------
# PCL 查找（3D 链必选：Shapely3DCore 与 Point3DAlg 依赖 PCL 1.15.1；
# 与 OpenCV 查找同级 REQUIRED，无 PCL_FOUND 降级路径——docs/架构设计.md §5.4）
# -----------------------------------------------------------------------------
find_package(PCL REQUIRED PATHS ${THIRD_PARTY_DIR}/PCL-1.15.1 NO_DEFAULT_PATH)

# -----------------------------------------------------------------------------
# nlohmann/json（header-only，直接引头文件目录）
# -----------------------------------------------------------------------------
add_library(nlohmann_json_headers INTERFACE)
target_include_directories(nlohmann_json_headers INTERFACE ${THIRD_PARTY_DIR}/nlohmann_json/single_include)

# -----------------------------------------------------------------------------
# GEOS（预编译二进制：include/lib/bin，C API geos_c）
# -----------------------------------------------------------------------------
set(GEOS_DIR ${THIRD_PARTY_DIR}/geos-3.15.0)
add_library(GEOS::GEOS INTERFACE IMPORTED)
target_include_directories(GEOS::GEOS INTERFACE ${GEOS_DIR}/include)
target_link_libraries(GEOS::GEOS INTERFACE ${GEOS_DIR}/lib/geos_c.lib ${GEOS_DIR}/lib/geos.lib)

# -----------------------------------------------------------------------------
# 通用编译选项
# -----------------------------------------------------------------------------
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 警告等级（COMMON_OPTIONS = 接口库，供各子目标 link 进编译选项）
add_library(COMMON_OPTIONS INTERFACE)
if(MSVC)
    target_compile_options(COMMON_OPTIONS INTERFACE
        /W4 /permissive- /MP
    )
else()
    target_compile_options(COMMON_OPTIONS INTERFACE
        -Wall -Wextra -Wpedantic -Wno-unused-parameter
    )
endif()

# -----------------------------------------------------------------------------
# 导出宏设置辅助函数
# 机制：源码树静态头 AlgExport.h 定义 <MODULE>_EXPORT 属性宏；
#       编译本 DLL 时定义 <MODULE>_BUILD_DLL → dllexport，外部使用 → dllimport。
#       不再使用 GenerateExportHeader（少一个生成步骤、少一处构建产物）。
# -----------------------------------------------------------------------------
function(setup_export_macro target_name)
    string(TOUPPER "${target_name}" TARGET_UPPER)   # 与各头文件的 <TARGET>_EXPORT 用法一致

    # 编译本库：定义 <MODULE>_BUILD_DLL，属性宏展开为 dllexport
    target_compile_definitions(${target_name} PRIVATE ${TARGET_UPPER}_BUILD_DLL)

    target_include_directories(${target_name}
        PUBLIC
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
            $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}>   # AlgExport.h 所在目录（本文件即 src/）
    )
endfunction()

# -----------------------------------------------------------------------------
# 通用动态库属性设置
# -----------------------------------------------------------------------------
function(setup_shared_library_props target_name)
    if(NOT MSVC)
        set_target_properties(${target_name} PROPERTIES
            CXX_VISIBILITY_PRESET hidden
            VISIBILITY_INLINES_HIDDEN ON
        )
    else()
        set_target_properties(${target_name} PROPERTIES
            WINDOWS_EXPORT_ALL_SYMBOLS OFF
        )
    endif()

    set_target_properties(${target_name} PROPERTIES
        POSITION_INDEPENDENT_CODE ON
    )
endfunction()

# -----------------------------------------------------------------------------
# 第三方库链接（G2 / R2）：一律 PRIVATE，禁止向链接方传递第三方库或头文件。
#   每个模块自己 include 到的第三方头，由本函数给该 target 显式加 PRIVATE
#   include 目录；消费方需要第三方头时须在自己的 CMakeLists 中显式声明。
# -----------------------------------------------------------------------------
function(private_third_party_libs target_name)
    set(options OPENCV PCL JSON GEOS)
    set(oneValueArgs)
    set(multiValueArgs)
    cmake_parse_arguments(ARG "${options}" "${oneValueArgs}" "${multiValueArgs}" ${ARGN})

    if(ARG_OPENCV)
        target_include_directories(${target_name} PRIVATE ${OpenCV_INCLUDE_DIRS})
        target_link_libraries(${target_name} PRIVATE ${OpenCV_LIBS})
    endif()

    # PCL 是 3D 链必选依赖（G4），find_package 已 REQUIRED；ARG_PCL 仅控制模块是否链接 PCL。
    if(ARG_PCL)
        target_include_directories(${target_name} PRIVATE ${PCL_INCLUDE_DIRS})
        target_compile_options(${target_name} PRIVATE ${PCL_CXX_FLAGS})
        target_link_libraries(${target_name} PRIVATE ${PCL_LIBRARIES})
        if(MSVC)
            # PCL 模板展开段数超 COFF 对象格式限制（Debug 无优化时更甚），必须 /bigobj
            target_compile_options(${target_name} PRIVATE /bigobj)
        endif()
    endif()

    if(ARG_JSON)
        target_include_directories(${target_name} PRIVATE ${THIRD_PARTY_DIR}/nlohmann_json/single_include)
        target_link_libraries(${target_name} PRIVATE nlohmann_json_headers)
    endif()

    if(ARG_GEOS)
        target_include_directories(${target_name} PRIVATE ${GEOS_DIR}/include)
        target_link_libraries(${target_name} PRIVATE GEOS::GEOS)
    endif()
endfunction()

# -----------------------------------------------------------------------------
# 部署文件收集：复制 JSON、源码交付物（src/）到 output/
# -----------------------------------------------------------------------------
function(setup_deployment target_name)
    # 复制当前目录下的 *.json 文件到 output/（算子参数/配置，非 ComUI 声明）
    # ComUI 节点声明以对外 api.h 中的 @comui-node 标注为唯一事实源，不由 CMake 复制。
    file(GLOB JSON_FILES ${CMAKE_CURRENT_SOURCE_DIR}/*.json)
    if(JSON_FILES)
        add_custom_command(TARGET ${target_name} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
            ${JSON_FILES}
            $<TARGET_FILE_DIR:${target_name}>
            COMMENT "Copy JSON files to output directory"
        )
    endif()
endfunction()

# -----------------------------------------------------------------------------
# 收集第三方运行时 DLL 到 output/。
# 不创建任何 add_custom_target —— 那样会在 VS 解决方案资源管理器里多出
# copy_*/deploy_* 等非算法项目（用户要求解决方案只显示算法模块）。
# 改为把拷贝动作挂到载体 DLL 的 POST_BUILD：构建载体时自动拷贝，
# 既保证 output/ 运行时齐全，又不引入额外解决方案项目。
# [in] target_name  载体目标（业务层最顶层 BusinessAlg，构建它即触发拷贝）
# -----------------------------------------------------------------------------
function(collect_third_party_runtime_dlls target_name)
    if(NOT MSVC)
        return()
    endif()
    if(NOT TARGET ${target_name})
        return()
    endif()

    set(DEPLOY_DIR ${ALG_OUTPUT_DIR})

    # OpenCV DLLs
    file(GLOB OPENCV_DLLS ${THIRD_PARTY_DIR}/opencv-4.4.0/x64/vc16/bin/*.dll
                        ${THIRD_PARTY_DIR}/opencv-4.4.0/bin/*.dll
                        ${THIRD_PARTY_DIR}/opencv-4.4.0/*.dll)
    # PCL DLLs（1.15.1 AllInOne 自带全部运行时；OpenNI2 已不再随包发布，本项目不使用）
    file(GLOB PCL_DLLS ${THIRD_PARTY_DIR}/PCL-1.15.1/bin/*.dll
                      ${THIRD_PARTY_DIR}/PCL-1.15.1/*.dll)
    # Boost DLLs (PCL 依赖)
    file(GLOB BOOST_DLLS ${THIRD_PARTY_DIR}/PCL-1.15.1/3rdParty/Boost/bin/*.dll
                          ${THIRD_PARTY_DIR}/boost_*/lib64-msvc-*/*.dll
                          ${THIRD_PARTY_DIR}/boost_*/stage/lib/*.dll)
    # GEOS DLLs
    file(GLOB GEOS_DLLS ${THIRD_PARTY_DIR}/geos-*/bin/*.dll)
    # VTK 9.4 DLLs（PCL 1.15.1 的 pcl_io/pcl_visualization 动态依赖 VTK；
    # 1.9.1 的 VTK 8.1 静态链接进 pcl_visualization，无需单独拷贝）。
    # 只拷 Release 版，排除 -gd.dll 调试版。
    file(GLOB VTK_ALL_DLLS ${THIRD_PARTY_DIR}/PCL-1.15.1/3rdParty/VTK/bin/*.dll)
    set(VTK_DLLS ${VTK_ALL_DLLS})
    list(FILTER VTK_DLLS EXCLUDE REGEX "-gd\\.dll$")

    set(ALL_RUNTIME_DLLS ${OPENCV_DLLS} ${PCL_DLLS} ${BOOST_DLLS} ${GEOS_DLLS} ${VTK_DLLS})
    if(ALL_RUNTIME_DLLS)
        add_custom_command(TARGET ${target_name} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E make_directory ${DEPLOY_DIR}
            COMMAND ${CMAKE_COMMAND} -E copy_if_different ${ALL_RUNTIME_DLLS} ${DEPLOY_DIR}
            COMMENT "Copy third-party runtime DLLs to output directory"
            VERBATIM
        )
    endif()
endfunction()

# -----------------------------------------------------------------------------
# 包含子项目
# -----------------------------------------------------------------------------
# 包含子项目（顺序：基础模块在前，业务层依赖它们）
# ComUI 集成层已移除：节点声明随 @comui-node 标注迁入各模块对外 api.h。
add_subdirectory(MathCore)
add_subdirectory(MathOptim)
add_subdirectory(CommonAlg)
# G4：ShapelyAlg 源码目录保留（供最终删除决策），但不再构建旧聚合 DLL。
# 2D/3D 分别由独立 Core 产出，R3/R4 由构建图直接保证。
add_subdirectory(Shapely2DCore)
add_subdirectory(Shapely3DCore)
add_subdirectory(Image2DAlg)
add_subdirectory(Point3DAlg)
add_subdirectory(BusinessAlg)

# 第三方运行时 DLL 收集：函数定义在本文件，调用在 BusinessAlg/CMakeLists.txt
# 的末尾（add_custom_command(TARGET ...) 要求目标定义与调用在同一目录）。
# 挂到业务层最顶层 DLL 的 POST_BUILD，不创建附加目标。

# 算子调用示例 + 自检程序（example/）。独立构建 example 时本工程被其
# add_subdirectory 引入，ALG_STANDALONE_EXAMPLE=ON，此处不再反向纳入避免循环。
option(ALG_BUILD_EXAMPLES "Build operator API examples" ON)
if(ALG_BUILD_EXAMPLES AND NOT ALG_STANDALONE_EXAMPLE)
    add_subdirectory(${CMAKE_SOURCE_DIR}/../example ${CMAKE_BINARY_DIR}/alg_examples)
endif()