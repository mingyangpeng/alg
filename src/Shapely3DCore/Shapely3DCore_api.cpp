// Shapely3DCore_api.cpp —— §3.4 同构建矩阵握手的 C 导出。
// 错误码全部使用 AlgoTypes.h 的枚举名，禁止字面量。

#include "include/Shapely3DCore.h"

uint32_t Shapely3DCore_GetAbiVersion(void)
{
    return ALGO_ABI_VERSION;
}

const char* Shapely3DCore_GetVersion(void)
{
    return "1.0.0";
}

const char* Shapely3DCore_GetBuildInfo(void)
{
#ifdef _DEBUG
    return "compiler=MSVC2019+;runtime=/MDd;cpp=17;OpenCV=4.4.0;PCL=1.15.1;GEOS=3.15.0;Boost=1.87;Eigen=3.4.0;ABI=1";
#else
    return "compiler=MSVC2019+;runtime=/MD;cpp=17;OpenCV=4.4.0;PCL=1.15.1;GEOS=3.15.0;Boost=1.87;Eigen=3.4.0;ABI=1";
#endif
}
