// [P3 桥接] HeightMapAdapter.cpp：DLL 构建锚点 + 签名契约自检。
// toImage 实现为头文件内联函数（见 HeightMapAdapter.h），使 Shapely3DCore_test.exe
// 直接 include 同一份实现，无需反向链接 Point3DAlg.dll，也消除测试替身。
#include "HeightMapAdapter.h"

#if defined(POINT3DALG_HAS_PCL) || defined(SHAPELY3DCORE_TEST_HAS_PCL)

#include <type_traits>

namespace shapely {
namespace {

// 锁定签名与 ShapelyAlg 原版一致：cv::Mat(const HeightMap&, bool)。
using ToImageSignature = cv::Mat (*)(const HeightMap&, bool);
static_assert(std::is_same<decltype(&HeightMapAdapter::toImage),
                           ToImageSignature>::value,
              "HeightMapAdapter::toImage signature drifted from ShapelyAlg original");

} // namespace
} // namespace shapely

#endif // PCL 守卫
