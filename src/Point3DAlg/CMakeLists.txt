cmake_minimum_required(VERSION 3.16)
project(Point3DAlg LANGUAGES CXX)

# 算法源文件（本目录，不含 ComUI 与 tools/；排除测试入口，测试 exe 单独成目标）
#   tools/ 下是配准交互工具（exe）+ 其算法层（Regist*.cpp 编入库）
file(GLOB_RECURSE SOURCES "*.cpp" "*.cc" "*.cxx")
list(FILTER SOURCES EXCLUDE REGEX ".*_test\\.cpp$")
list(FILTER SOURCES EXCLUDE REGEX ".*[/\\\\]tools[/\\\\].*")
# G4 目录重整：sick/ 与 facade/ 的源文件由各自 CMakeLists 显式登记，
# 从递归 GLOB 摘出以免重复编入。
list(FILTER SOURCES EXCLUDE REGEX ".*[/\\\\]sick[/\\\\].*")
list(FILTER SOURCES EXCLUDE REGEX ".*[/\\\\]facade[/\\\\].*")
# 点云算子 C 封装依赖 PCL（CloudIO/CloudProcessor）——从 GLOB 摘出，按 PCL 必选无条件编入
list(FILTER SOURCES EXCLUDE REGEX ".*Point3DAlg_CloudOps\\.cpp$")
file(GLOB_RECURSE HEADERS "*.h" "*.hpp" "*.hxx")
list(FILTER HEADERS EXCLUDE REGEX ".*[/\\\\]tools[/\\\\].*")

include(${CMAKE_CURRENT_SOURCE_DIR}/sick/CMakeLists.txt)
include(${CMAKE_CURRENT_SOURCE_DIR}/facade/CMakeLists.txt)
list(APPEND SOURCES ${SICK_SOURCES} ${FACADE_SOURCES})

# 配准算法层（纯函数、零 UI）编入库，供 ComUI 节点调用。
# PCL 是 3D 链必选依赖（G4），点云算子 C 封装与 tools/ 配准层无条件编入。
# 点云算子 C 封装（LoadCloud/SaveCloudEx/Filter/Extract/Transform）：
# 依赖 PCL——POINT3DALG_HAS_PCL 恒为 1，符号始终导出（见 Point3DAlg_api.h 守卫说明）。
list(APPEND SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/Point3DAlg_CloudOps.cpp)
list(APPEND SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/tools/Point3DAlg_Regist.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/tools/Point3DAlg_DomeFit.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/tools/Point3DAlg_RegionPlane.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/tools/Point3DAlg_CloudDiff.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/tools/Point3DAlg_CircleFit.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/tools/Point3DAlg_Profile.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/tools/Point3DAlg_BumpReport.cpp
)

add_library(${PROJECT_NAME} SHARED ${SOURCES} ${HEADERS})

target_include_directories(${PROJECT_NAME}
    PRIVATE
        ${CMAKE_SOURCE_DIR}
        ${CMAKE_SOURCE_DIR}/Shapely3DCore/include  # 配准算法层复用 3D Core 门面
        ${CMAKE_CURRENT_SOURCE_DIR}/tools            # 配准算法层头文件（R2：不外传）
)

# 导出宏 + 可见性设置
setup_export_macro(${PROJECT_NAME})
setup_shared_library_props(${PROJECT_NAME})

# ABI 契约：error/消息字符串统一 UTF-8（MSVC 默认执行字符集是 GBK，需显式指定）
if(MSVC)
    target_compile_options(${PROJECT_NAME} PRIVATE /utf-8)
endif()

# 通用基础模块（JSON 封装 / 文件工具 / 日志）：R2 要求 DLL 间链接一律 PRIVATE。
#   跨 DLL 调用只走 CommonAlg 的 extern "C" 函数（E4/E8），不需 STL 头传递。
target_link_libraries(${PROJECT_NAME} PRIVATE CommonAlg)

# R4：Point3DAlg 只链接 Shapely3DCore（点云门面），不触碰任何 2D 模块。
# 配准算法层复用 3D Core 的 CloudProcessor 兼容别名（ICP 家族）——PCL 必选，无条件链接。
target_link_libraries(${PROJECT_NAME} PRIVATE Shapely3DCore)
# 通知 ComUI 适配层：本库含 PCL 依赖入口；下游 C++ 代码以 POINT3DALG_HAS_PCL 守卫，
# PCL 必选时该宏恒为 1（见适配层各守卫块）。
target_compile_definitions(${PROJECT_NAME} PRIVATE POINT3DALG_HAS_PCL=1)

# 链接第三方库（OpenCV：FOV 标注画框/文字；JSON：配置解析；PCL：配准 + 可视化）
# R2：全部 PRIVATE，不向宿主传递 OpenCV/PCL/nlohmann_json。
private_third_party_libs(${PROJECT_NAME} OPENCV JSON PCL)

# -----------------------------------------------------------------------------
# 配准交互工具（PCLVisualizer + 键盘，独立 exe，不属 ComUI 算子）
#   PCL 1.15.1 的 pcl_visualization 静态链接了 VTK，无需额外 VTK 运行时 DLL
# -----------------------------------------------------------------------------
add_executable(Point3DAlg_RegistTool tools/Point3DAlg_RegistTool.cpp)
target_link_libraries(Point3DAlg_RegistTool PRIVATE ${PROJECT_NAME})
target_include_directories(Point3DAlg_RegistTool PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/tools
    ${CMAKE_SOURCE_DIR}/Shapely3DCore       # BoostCompat.h（Boost iostreams 垫片）
)
if(MSVC)
    # PCL visualization 模板展开段数大，必须 /bigobj
    target_compile_options(Point3DAlg_RegistTool PRIVATE /bigobj)
endif()

# Release 也带完整调试信息（/Z7 + /DEBUG，与 Juxin6X3DAlg 的调试配置一致）
set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /Z7 /Od")
set_target_properties(${PROJECT_NAME} PROPERTIES
    LINK_FLAGS "/INCREMENTAL /DEBUG /OPT:REF"
)

# -----------------------------------------------------------------------------
# G4 拆分后配准交互工具的第三方 include / lib 目录补齐（编译级实测，2026-12-01）。
# 生产 DLL 经 private_third_party_libs(... PCL) / nlohmann_json_headers 以 PRIVATE
# 取得第三方 include，这些路径不向链接方传播；工具 exe 直接 include
# <pcl/*.h>、<boost/*.hpp>、<nlohmann/json.hpp>（经 tools 头与 3DCore 头传递），
# 故必须显式补齐，否则 MSVC 报 C1083。
# -----------------------------------------------------------------------------
set(POINT3D_TOOL_THIRD_PARTY_INCLUDES
    ${PCL_INCLUDE_DIRS}
    ${THIRD_PARTY_DIR}/PCL-1.15.1/3rdParty/Boost/include
    ${THIRD_PARTY_DIR}/nlohmann_json/single_include
)
target_include_directories(Point3DAlg_RegistTool PRIVATE ${POINT3D_TOOL_THIRD_PARTY_INCLUDES})
# PCL_LIBRARIES 中 boost/qhull/flann 以裸库名出现（无完整路径），需显式
# 提供 lib 搜索目录，否则链接期 LNK1104 找不到 libboost_*.lib。
target_link_directories(Point3DAlg_RegistTool PRIVATE
    ${THIRD_PARTY_DIR}/PCL-1.15.1/3rdParty/Boost/lib
    ${THIRD_PARTY_DIR}/PCL-1.15.1/3rdParty/Qhull/lib
    ${THIRD_PARTY_DIR}/PCL-1.15.1/3rdParty/FLANN/lib)
# 工具源直接 include tools/*.h（内含 pcl::PointCloud、CommonAlg C ABI），
# Point3DAlg.dll 对这些依赖是 PRIVATE，不向链接方传播，需显式补齐。
target_link_libraries(Point3DAlg_RegistTool PRIVATE CommonAlg ${PCL_LIBRARIES} ${VTK_LIBRARIES})

# -----------------------------------------------------------------------------
# 配准算法层控制台验证（无 UI）：内置演示数据 + 已知真值变换，跑 9 种策略。
#   与 RegistTool 同一套第三方 include/lib 补齐（直接 include <pcl/*.h>）；
#   输出到 output/ 与其余回归 exe 同目录，作为策略 8/9（1.11.0 稳健 ICP）
#   的自动化回归入口。
# -----------------------------------------------------------------------------
add_executable(Point3DAlg_RegistTest tools/Point3DAlg_RegistTest.cpp)
target_link_libraries(Point3DAlg_RegistTest PRIVATE ${PROJECT_NAME})
target_include_directories(Point3DAlg_RegistTest PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/tools
    ${CMAKE_SOURCE_DIR}/Shapely3DCore       # BoostCompat.h（Boost iostreams 垫片）
)
target_include_directories(Point3DAlg_RegistTest PRIVATE ${POINT3D_TOOL_THIRD_PARTY_INCLUDES})
target_link_directories(Point3DAlg_RegistTest PRIVATE
    ${THIRD_PARTY_DIR}/PCL-1.15.1/3rdParty/Boost/lib
    ${THIRD_PARTY_DIR}/PCL-1.15.1/3rdParty/Qhull/lib
    ${THIRD_PARTY_DIR}/PCL-1.15.1/3rdParty/FLANN/lib)
target_link_libraries(Point3DAlg_RegistTest PRIVATE CommonAlg ${PCL_LIBRARIES} ${VTK_LIBRARIES})
set_target_properties(Point3DAlg_RegistTest PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/../output
    RUNTIME_OUTPUT_DIRECTORY_RELEASE ${CMAKE_SOURCE_DIR}/../output
)
