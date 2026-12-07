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
# 按构建配置生成"拷贝运行时 DLL"脚本。
# VS 多配置生成器下，`copy_if_different ${RelList} $<$<CONFIG:Debug>:${DbgList}>`
# 这类写法会在 .vcxproj 里生成 `$<0:a.dll b.dll>` 的坏参数（CMake 3.16 实测），
# 因此改为配置期 file(GENERATE) 写出两个显式清单脚本，POST_BUILD 用
# `cmake -P copy_runtime_$<CONFIG>.cmake` 执行。目标目录在配置期已确定
# （Release → output/，Debug → output/Debug/），脚本内无需再做配置判断。
# -----------------------------------------------------------------------------
function(alg_generate_deploy_script cfg dst out_dir files)
    set(body "# 由 CMake 生成，勿手改：${cfg} 配置的第三方运行时拷贝脚本\n")
    string(APPEND body "file(MAKE_DIRECTORY \"${dst}\")\n")
    foreach(f IN LISTS files)
        string(APPEND body "file(COPY \"${f}\" DESTINATION \"${dst}\")\n")
    endforeach()
    file(MAKE_DIRECTORY "${out_dir}")
    file(GENERATE OUTPUT "${out_dir}/copy_runtime_${cfg}.cmake" CONTENT "${body}")
endfunction()

# -----------------------------------------------------------------------------
# 在 VS 安装目录里定位可再分发的运行时 DLL（OpenMP / 并发运行时）。
# vcomp140.dll（PCL 的 /openmp）与 libomp140.x86_64.dll（CloudProcessorMesh.cpp
# 的 /openmp:llvm）对本库是**硬导入**，必须随包；opencv_world 还硬导入 CONCRT140。
# 推导：CMAKE_CXX_COMPILER = <VC>/Tools/MSVC/<ver>/bin/Hostx64/x64/cl.exe，上溯到 <VC>。
# -----------------------------------------------------------------------------
function(alg_find_vc_runtime out_var cfg dll_name)
    set(candidates)
    if(DEFINED ENV{VCToolsRedistDir} AND NOT "$ENV{VCToolsRedistDir}" STREQUAL "")
        string(REPLACE "\\" "/" redist_root "$ENV{VCToolsRedistDir}")
        list(APPEND candidates "${redist_root}/x64/Microsoft.VC*.*/${dll_name}")
        list(APPEND candidates "${redist_root}/debug_nonredist/x64/Microsoft.VC*.*/${dll_name}")
    endif()
    if(MSVC AND CMAKE_CXX_COMPILER)
        get_filename_component(_bin  "${CMAKE_CXX_COMPILER}" DIRECTORY)   # .../bin/Hostx64/x64
        get_filename_component(_bin2 "${_bin}" DIRECTORY)                 # .../bin/Hostx64
        get_filename_component(_bin3 "${_bin2}" DIRECTORY)                # .../bin
        get_filename_component(_tver "${_bin3}" DIRECTORY)                # .../MSVC/<ver>
        get_filename_component(_msvc "${_tver}" DIRECTORY)                # .../Tools/MSVC
        get_filename_component(_tools "${_msvc}" DIRECTORY)               # .../VC/Tools
        get_filename_component(_vc   "${_tools}" DIRECTORY)               # .../VC
        list(APPEND candidates "${_vc}/Redist/MSVC/*/x64/Microsoft.VC*.*/${dll_name}")
        list(APPEND candidates "${_vc}/Redist/MSVC/*/debug_nonredist/x64/Microsoft.VC*.*/${dll_name}")
    endif()
    # 最后兜底：系统目录（目标机装了 Redist 时同样可用）
    list(APPEND candidates "C:/Windows/System32/${dll_name}")

    set(found "")
    foreach(cand IN LISTS candidates)
        file(GLOB hits "${cand}")
        if(hits)
            # 同一条通配可能命中多个工具集版本（如 14.16.27012 与 14.44.35112），
            # 取版本号最大的，保证与本工程实际使用的 MSVC 工具集一致。
            list(SORT hits COMPARE NATURAL ORDER DESCENDING)
            list(GET hits 0 found)
            break()
        endif()
    endforeach()
    if(NOT found)
        message(WARNING "找不到运行时 ${dll_name}（${cfg}）；对应档位在目标机需自行安装 VC++ Redistributable")
    endif()
    set(${out_var} "${found}" PARENT_SCOPE)
endfunction()

# -----------------------------------------------------------------------------
# 收集第三方运行时 DLL 到 output/。
# 不创建任何 add_custom_target —— 那样会在 VS 解决方案资源管理器里多出
# copy_*/deploy_* 等非算法项目（用户要求解决方案只显示算法模块）。
# 改为把拷贝动作挂到载体 DLL 的 POST_BUILD：构建载体时自动拷贝，
# 既保证 output/ 运行时齐全，又不引入额外解决方案项目。
#
# 配置隔离（PCL 1.15.1 命名口径：Release = pcl_common.dll，Debug = pcl_commond.dll；
# VTK = vtkX-9.4.dll / vtkX-9.4-gd.dll；OpenCV = opencv_world440.dll / ...440d.dll）：
#   Release → output/        只拷 Release 版
#   Debug   → output/Debug/  只拷 Debug 版
# 混装不仅是体积翻倍，还是隐性断链：Debug pcl 导入的是 -gd VTK，Release 目录里没有。
# [in] target_name  载体目标（业务层最顶层 BusinessAlg，构建它即触发拷贝）
# -----------------------------------------------------------------------------
function(collect_third_party_runtime_dlls target_name)
    if(NOT MSVC)
        return()
    endif()
    if(NOT TARGET ${target_name})
        return()
    endif()

    set(DEPLOY_OUT_DIR ${ALG_OUTPUT_DIR})
    set(DEPLOY_DBG_DIR ${ALG_OUTPUT_DIR}/Debug)

    # ---- 收集原始集合（先 glob 全部，再按配置二分）----
    file(GLOB OPENCV_ALL ${THIRD_PARTY_DIR}/opencv-4.4.0/x64/vc16/bin/*.dll
                         ${THIRD_PARTY_DIR}/opencv-4.4.0/bin/*.dll
                         ${THIRD_PARTY_DIR}/opencv-4.4.0/*.dll)
    file(GLOB PCL_ALL ${THIRD_PARTY_DIR}/PCL-1.15.1/bin/*.dll
                      ${THIRD_PARTY_DIR}/PCL-1.15.1/*.dll)
    file(GLOB BOOST_ALL ${THIRD_PARTY_DIR}/PCL-1.15.1/3rdParty/Boost/bin/*.dll
                        ${THIRD_PARTY_DIR}/boost_*/lib64-msvc-*/*.dll
                        ${THIRD_PARTY_DIR}/boost_*/stage/lib/*.dll)
    # GEOS 无 d 后缀（配置无关，两档都带）
    file(GLOB GEOS_ALL ${THIRD_PARTY_DIR}/geos-*/bin/*.dll)
    file(GLOB VTK_ALL ${THIRD_PARTY_DIR}/PCL-1.15.1/3rdParty/VTK/bin/*.dll)
    # OpenNI2：PCL 1.15.1 AllInOne 不再随包，但 pcl_io.dll 对它 30 个 oni* 符号是
    # **硬导入**（Delay Import Directory = 0），缺失则 pcl_io → Shapely3DCore 整链
    # 加载失败。仓库在 third/openni2/ 自带一份（源自 OpenNI 官方 Redist）。
    file(GLOB OPENNI2_ALL ${THIRD_PARTY_DIR}/openni2/*.dll)

    set(CFG_REL_FILES ${GEOS_ALL} ${OPENNI2_ALL})
    set(CFG_DBG_FILES ${GEOS_ALL} ${OPENNI2_ALL})
    foreach(f IN LISTS OPENCV_ALL PCL_ALL BOOST_ALL VTK_ALL)
        get_filename_component(_name "${f}" NAME)
        if(_name MATCHES "-gd\\.dll$" OR _name MATCHES "d\\.dll$")
            list(APPEND CFG_DBG_FILES "${f}")
        else()
            list(APPEND CFG_REL_FILES "${f}")
        endif()
    endforeach()

    # 运行时闭包补丁（全部是硬导入，缺失即整链加载失败）
    # 变量名以 _rel / _dbg 结尾，据此归入对应配置清单。
    alg_find_vc_runtime(_vcomp_rel  Release vcomp140.dll)
    alg_find_vc_runtime(_libomp_rel Release libomp140.x86_64.dll)
    alg_find_vc_runtime(_concrt_rel Release concrt140.dll)
    alg_find_vc_runtime(_vcomp_dbg  Debug   vcomp140d.dll)
    alg_find_vc_runtime(_libomp_dbg Debug   libomp140d.x86_64.dll)
    alg_find_vc_runtime(_concrt_dbg Debug   concrt140d.dll)
    foreach(var IN ITEMS _vcomp_rel _libomp_rel _concrt_rel _vcomp_dbg _libomp_dbg _concrt_dbg)
        if(NOT ${var})
            continue()
        endif()
        if("${var}" MATCHES "_dbg$")
            list(APPEND CFG_DBG_FILES "${${var}}")
        else()
            list(APPEND CFG_REL_FILES "${${var}}")
        endif()
    endforeach()

    list(REMOVE_DUPLICATES CFG_REL_FILES)
    list(REMOVE_DUPLICATES CFG_DBG_FILES)

    set(SCRIPT_DIR ${CMAKE_BINARY_DIR}/deploy)
    alg_generate_deploy_script(Release "${DEPLOY_OUT_DIR}" "${SCRIPT_DIR}" "${CFG_REL_FILES}")
    alg_generate_deploy_script(Debug   "${DEPLOY_DBG_DIR}" "${SCRIPT_DIR}" "${CFG_DBG_FILES}")

    add_custom_command(TARGET ${target_name} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -P "${SCRIPT_DIR}/copy_runtime_$<CONFIG>.cmake"
        COMMENT "Copy third-party runtime DLLs to ${ALG_OUTPUT_DIR}"
        VERBATIM
    )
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