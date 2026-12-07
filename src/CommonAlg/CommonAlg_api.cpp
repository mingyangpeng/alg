// CommonAlg_api.cpp —— 模块级 C ABI 实现（接口见 CommonAlg_api.h）。
// G1：导出 GetAbiVersion / GetBuildInfo，供 Init 握手核对同构建矩阵（§3.4）。

#include "include/CommonAlg_api.h"

#include <stdlib.h>

void CommonAlg_FreeString(char* s)
{
    free(s);
}

uint32_t CommonAlg_GetAbiVersion(void)
{
    return ALGO_ABI_VERSION;
}

const char* CommonAlg_GetBuildInfo(void)
{
#ifdef _DEBUG
    return "compiler=MSVC2019+;runtime=/MDd;cpp=17;OpenCV=4.4.0;PCL=1.15.1;GEOS=3.15.0;Boost=1.87;Eigen=3.4.0;ABI=1";
#else
    return "compiler=MSVC2019+;runtime=/MD;cpp=17;OpenCV=4.4.0;PCL=1.15.1;GEOS=3.15.0;Boost=1.87;Eigen=3.4.0;ABI=1";
#endif
}
