# Shapely2DCore

2D 几何与图像原子算子 DLL。只依赖 GEOS、OpenCV、MathCore、MathOptim、AlgoTypes；零 PCL、零 3DCore。

当前版本 **1.0.0**

## 分级

| 层 | 门面类 | 职责 |
|---|---|---|
| L1 | `GeomCVAdapter` | `cv::Point ↔ Point2d`、`cv::Mat` 轮廓 ↔ `Geom` |
| L2 | `Geom` / `PreparedGeom` | GEOS 几何构造、谓词、拓扑、度量、序列化 |
| L2 | `ImageProcessor` / `ImageFit` | OpenCV 滤波、变换、轮廓、统计、霍夫、拟合 |
| L3 | `ImageMatch` / `ImagePipeline` | 模板匹配、金字塔与瓦片组合 |
| L4 | `ImageAdapter` | `AlgoImageBuffer ↔ cv::Mat` 零拷贝包装 |

## 构建

由 `src/CMakeLists.txt` 统一配置。全部链接为 `PRIVATE`，第三方类型不外溢到宿主。

## 宿主可见接口

`Shapely2DCore_GetAbiVersion`、`Shapely2DCore_GetBuildInfo`、`Shapely2DCore_GetVersion`。宿主不直接加载本 DLL。
