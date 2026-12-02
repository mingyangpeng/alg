cmake_minimum_required(VERSION 3.16)
project(ShapelyAlg LANGUAGES CXX)

# 单文件夹布局：
#   ShapelyAlg.h        对外总入口（业务层只 include 它）
#   *.h/*.cpp           模块头与实现（业务层不直接引用）

file(GLOB SOURCES "*.cpp")
file(GLOB HEADERS "*.h")

# 无 PCL 构建（工单 002）：PCL 依赖 TU 从 GLOB 摘出，按 PCL_FOUND 条件编入
# （同 Point3DAlg 摘 Point3DAlg_CloudOps.cpp 的先例）：
#   CloudProcessor.cpp / CloudIO.cpp  顶部直接 include <pcl/*>；
#   CloudProcessorMesh.cpp            仅为 Mesh3d include CloudProcessor.h（间接引 PCL）；
# 无 PCL 时这三个 TU 不编入；Geom/ImageProcessor/Stereo 不依赖 PCL，库照常构建。
list(FILTER SOURCES EXCLUDE REGEX ".*CloudIO\.cpp$")
list(FILTER SOURCES EXCLUDE REGEX ".*CloudProcessor\.cpp$")
list(FILTER SOURCES EXCLUDE REGEX ".*CloudProcessorMesh\.cpp$")
if(PCL_FOUND)
    list(APPEND SOURCES
        ${CMAKE_CURRENT_SOURCE_DIR}/CloudIO.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/CloudProcessor.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/CloudProcessorMesh.cpp)
    # file(GLOB) 按字典序返回，SORT 复原有 PCL 时的原编译顺序（导出面/符号序不变）
    list(SORT SOURCES)
endif()

add_library(${PROJECT_NAME} SHARED ${SOURCES} ${HEADERS})

# 头文件搜索路径：模块根（全部头都在这一层）
target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)

# 导出宏 + 可见性设置
setup_export_macro(${PROJECT_NAME})
setup_shared_library_props(${PROJECT_NAME})

# 基准实测：点-网格距离家族为唯一热点（20k×12.8 万面 29/44s）→ OpenMP 按 point 并行；
# 其余热点 <60ms 实测无需并行。⚠️ /openmp:llvm 只用于 CloudProcessorMesh.cpp（纯 POD
# 数学 TU）——对含 Eigen/PCL 重型模板的 CloudProcessor.cpp 全量开 OpenMP 会访问冲突
#（实测 segfault，崩溃点漂移）；运行时 vcomp140.dll 随 VC++ Redist 分发
set_source_files_properties(CloudProcessorMesh.cpp PROPERTIES
    COMPILE_OPTIONS "/openmp:llvm")

# PCL 可用性宏（工单 002）：ShapelyAlg.h 的点云面以 SHAPELYALG_HAS_PCL 守卫
#（沿用 Point3DAlg 的 POINT3DALG_HAS_PCL 先例）。PUBLIC：Point3DAlg tools /
# BusinessAlg 等消费方 include ShapelyAlg.h 时需同样感知 PCL 是否可用，
# 经 target 链接关系自动传递，无需各自再定义。
if(PCL_FOUND)
    target_compile_definitions(${PROJECT_NAME} PUBLIC SHAPELYALG_HAS_PCL=1)
endif()

# 链接第三方库（OpenCV：cv::Mat/Point 数据结构；GEOS：二维几何；PCL：点云算子）
# R2：全部 PRIVATE，不向 Point3DAlg / Image2DAlg / BusinessAlg 传递第三方库。
private_third_party_libs(${PROJECT_NAME} OPENCV GEOS PCL)

# 部署配置：复制 JSON 到 output/
setup_deployment(${PROJECT_NAME})
