cmake_minimum_required(VERSION 3.16)
project(AlgProject VERSION 1.0.0 LANGUAGES CXX)

# 默认构建动态库
option(BUILD_SHARED_LIBS "Build shared libraries" ON)

# 设置 C++ 标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 全仓源码为 UTF-8（BOM + 中文注释）；MSVC 默认按当前代码页（936/GBK）解析，
# 会把中文注释误读为非法标识符并产生 C4819 + 连锁语法错误。全局 /utf-8 覆盖
# 所有目标（含 INTERFACE 库与各模块），模块级重复设置无副作用。
if(MSVC)
    add_compile_options(/utf-8)
endif()

# -----------------------------------------------------------------------------
# 第三方库根目录（必须在顶层定义：collect_third_party_runtime_dlls 在顶层调用，
# 定义在 src/ 里的话此处展开为空，DLL 收集会静默失效）
# -----------------------------------------------------------------------------
set(THIRD_PARTY_DIR ${CMAKE_SOURCE_DIR}/third)

# -----------------------------------------------------------------------------
# 输出目录设置：动态库/可执行文件/第三方运行时 DLL 统一输出到与本 CMakeLists.txt
# 同级的 output/（= 部署目录，alg/.gitignore 已忽略）。
# Release（开发/交付配置）平铺到 output/ —— ComUI 宿主从这里读 DLL；
# Debug 隔离到 output/Debug 子目录，避免同名 DLL 覆盖 Release 产物。
# 节点声明不由 CMake 复制：以各模块对外 api.h 中的 @comui-node 标注为唯一事实源，
# 由 ComUI 侧 tools/gen_node_json.py 生成到 output/。
# -----------------------------------------------------------------------------
set(ALG_OUTPUT_DIR ${CMAKE_SOURCE_DIR}/output)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${ALG_OUTPUT_DIR})
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${ALG_OUTPUT_DIR})
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${ALG_OUTPUT_DIR})

# 多配置生成器 (MSVC)：Release 平铺到 output/，Debug 隔离到 output/Debug
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_DEBUG ${ALG_OUTPUT_DIR}/Debug)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY_DEBUG ${ALG_OUTPUT_DIR}/Debug)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY_DEBUG ${ALG_OUTPUT_DIR}/Debug)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_RELEASE ${ALG_OUTPUT_DIR})
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY_RELEASE ${ALG_OUTPUT_DIR})
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY_RELEASE ${ALG_OUTPUT_DIR})

# 包含源码目录
add_subdirectory(src)

# -----------------------------------------------------------------------------
# 收集第三方运行时 DLL 到 output/ (仅 Windows/MSVC；无参数，
# 依赖目标在函数内用 add_dependencies 挂到 deploy_runtime_dlls)
# -----------------------------------------------------------------------------
collect_third_party_runtime_dlls()

# 便捷目标：一键部署所有运行时依赖
add_custom_target(deploy_all
    DEPENDS deploy_runtime_dlls
    COMMENT "Deploy all runtime DLLs to output directory"
)