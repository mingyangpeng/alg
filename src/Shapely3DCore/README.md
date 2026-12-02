# Shapely3DCore

3D 点云原子算子与组合 DLL。PCL 为必选依赖（无 `PCL_FOUND` 降级路径）；零 GEOS、零 2DCore。

当前版本 **1.0.0**

## 分级

| 层 | 门面类 | 职责 |
|---|---|---|
| L1 | `CloudIndex` / `StereoCore` | KdTree 与八叉树索引；点集容器与度量 |
| L2 | `CloudFilter` / `CloudExtract` / `CloudTransform` | 滤波、提取、变换 |
| L2 | `CloudFeature` / `CloudKeypoint` / `CloudFit` | 法线、特征、关键点、几何拟合 |
| L2 | `CloudSegment` / `CloudMeasure` / `CloudMesh` | 分割、量测、网格处理 |
| L3 | `CloudRegistration` / `CloudSurface` / `CloudBridge` | 配准、表面重建、跨维桥接 |
| L4 | `CloudIO` / `MeshIO` / `HeightMapIO` / `CloudAdapter` | 文件读写与点云跨度适配 |

## 构建

由 `src/CMakeLists.txt` 统一配置。PCL 必选；全部链接为 `PRIVATE`。

## 宿主可见接口

`Shapely3DCore_GetAbiVersion`、`Shapely3DCore_GetBuildInfo`、`Shapely3DCore_GetVersion`。宿主不直接加载本 DLL。
