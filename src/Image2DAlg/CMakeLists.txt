cmake_minimum_required(VERSION 3.16)
project(Image2DAlg LANGUAGES CXX)

# 算法源文件（本目录，不含 ComUI 相关代码）
file(GLOB_RECURSE SOURCES "*.cpp" "*.cc" "*.cxx")
file(GLOB_RECURSE HEADERS "*.h" "*.hpp" "*.hxx")

# 测试入口含 main()，不应编进主 DLL（GLOB_RECURSE 会误收，排除规则与 Point3DAlg 一致）
list(FILTER SOURCES EXCLUDE REGEX ".*_test\\.cpp$")
list(FILTER SOURCES EXCLUDE REGEX ".*_CalibTest\\.cpp$")

add_library(${PROJECT_NAME} SHARED ${SOURCES} ${HEADERS})

target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/CommonAlg/include   # CommonAlg_FileUtil（持久化用）
    ${CMAKE_SOURCE_DIR}/src/Shapely2DCore/include  # ImageProcessor.h / Shapely2DCore.h
)

# 导出宏 + 可见性设置
setup_export_macro(${PROJECT_NAME})
setup_shared_library_props(${PROJECT_NAME})

# ABI 契约：error/消息字符串统一 UTF-8（MSVC 默认执行字符集是 GBK，需显式指定）
if(MSVC)
    target_compile_options(${PROJECT_NAME} PRIVATE /utf-8)
endif()

# Eigen（标定求解用，头文件随 PCL 3rdParty）
target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/third/PCL-1.9.1/3rdParty/Eigen/eigen3
)

# CommonAlg（标定持久化的文件读写）：R2 要求 DLL 间链接一律 PRIVATE，
#   本模块使用 CommonAlg 的 C ABI（CommonAlg_api.h / CommonAlg_FileUtil.h），
#   头文件目录在上面已显式加入，不依赖传递。
target_link_libraries(${PROJECT_NAME} PRIVATE CommonAlg)

# R4：Image2DAlg 只链接 Shapely2DCore（2D 几何 + 图像算子），不触碰任何 3D 模块。
# R2：DLL 间链接 PRIVATE；第三方头由本模块自己显式 include。
target_link_libraries(${PROJECT_NAME} PRIVATE Shapely2DCore)

# 链接第三方库（R2：PRIVATE）
private_third_party_libs(${PROJECT_NAME} OPENCV)
