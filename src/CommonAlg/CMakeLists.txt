cmake_minimum_required(VERSION 3.16)
project(CommonAlg LANGUAGES CXX)

# CommonAlg —— 通用基础模块（算法与 UI 共用，零业务语义）
#   Json       JSON 读取（nlohmann 封装 + GBK/UTF-8 编码自动检测）
#   FileUtil   文件/目录枚举、读写、路径操作（跨平台）
#   Log        分级日志（时间戳 + 可选文件输出，线程安全）
#   Yaml       预留，需在 third 引入 yaml-cpp 后实现（暂无计划，不写代码桩）

file(GLOB SOURCES "*.cpp")
# FileUtil_ForTest.cpp 是测试专用白盒 TU，不进入 DLL 构建。
list(FILTER SOURCES EXCLUDE REGEX ".*FileUtil_ForTest\\.cpp$")
file(GLOB HEADERS "include/*.h")

add_library(${PROJECT_NAME} SHARED ${SOURCES} ${HEADERS})

# include 目录（本目录 / include/ / src 根的 AlgExport.h）由 setup_export_macro 统一设置
setup_export_macro(${PROJECT_NAME})
setup_shared_library_props(${PROJECT_NAME})

# JSON 需要 nlohmann（R2：第三方库 PRIVATE，不外传）
target_include_directories(${PROJECT_NAME} PRIVATE ${THIRD_PARTY_DIR}/nlohmann_json/single_include)
target_link_libraries(${PROJECT_NAME} PRIVATE nlohmann_json_headers)
