cmake_minimum_required(VERSION 3.16)
project(BusinessAlg LANGUAGES CXX)

# 业务层：组合 Shapely2DCore / Shapely3DCore / Point3DAlg / Image2DAlg 完成业务流程。
# 原则：业务层不重复造轮子——几何/点云/图像的原子能力全部调基础模块，
#       本模块只做流程编排、参数适配与业务语义。
#
# 当前状态：ComUI 节点声明（区域缺陷率统计等）以对外 BusinessAlg_api.h 中的
# @comui-node 标注为唯一事实源。后续算子往 include/BusinessAlg_api.h 里加。

file(GLOB_RECURSE SOURCES "*.cpp" "*.cc" "*.cxx")
file(GLOB_RECURSE HEADERS "*.h" "*.hpp" "*.hxx")

# 测试入口含 main()，不应编进主 DLL（GLOB_RECURSE 会误收，排除规则与其他模块一致）
list(FILTER SOURCES EXCLUDE REGEX ".*_test\\.cpp$")

add_library(${PROJECT_NAME} SHARED ${SOURCES} ${HEADERS})

target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/Shapely2DCore/include   # Geom.h（2D 门面）
    ${CMAKE_SOURCE_DIR}/Shapely3DCore/include   # StereoCore.h（3D 门面）
    ${CMAKE_SOURCE_DIR}/Point3DAlg/tools        # Point3DAlg_DomeFit.h（bump 语义内核，tools 层私有）
)

# 导出宏 + 可见性设置
setup_export_macro(${PROJECT_NAME})
setup_shared_library_props(${PROJECT_NAME})

# ABI 契约：error/消息字符串统一 UTF-8（MSVC 默认执行字符集是 GBK，需显式指定）
if(MSVC)
    target_compile_options(${PROJECT_NAME} PRIVATE /utf-8)
endif()

# R4：BusinessAlg 是唯一同时链接两个 Core 的模块（R2：DLL 间链接一律 PRIVATE）。
target_link_libraries(${PROJECT_NAME} PRIVATE
    Shapely2DCore Shapely3DCore Point3DAlg Image2DAlg)

# PCL 在 3D 链必选（顶层 find_package(PCL REQUIRED)），保留既有守卫宏名，
# 与 Point3DAlg 侧工具层的 PCL 依赖口径一致。
target_compile_definitions(${PROJECT_NAME} PRIVATE SHAPELYALG_HAS_PCL=1)

# G2 / §3.4：BusinessAlg_Init 握手要通过 CommonAlg_LogWrite 写日志（REL4）。
target_link_libraries(${PROJECT_NAME} PRIVATE CommonAlg)

# 第三方头文件与库同样只在本模块内可见（基础模块的 include 是 PRIVATE，不传递）。
private_third_party_libs(${PROJECT_NAME} OPENCV GEOS PCL JSON)

# 第三方运行时 DLL 收集挂到本 DLL 的 POST_BUILD（函数定义在顶层 src/CMakeLists.txt）。
# 必须在本目录调用：add_custom_command(TARGET ...) 要求目标定义与调用在同一目录。
# 不创建 add_custom_target —— VS 解决方案只显示算法模块。
collect_third_party_runtime_dlls(${PROJECT_NAME})
