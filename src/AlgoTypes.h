#ifndef ALGO_TYPES_H
#define ALGO_TYPES_H

/* ============================================================================
 * AlgoTypes.h —— 跨边界类型的唯一权威源（docs/架构设计.md §4）
 *
 * 收录范围（§4.2 一期）：ABI 常量、错误码、AlgoBackend 枚举、几何 POD、
 * 宿主 ABI 视图、能力层 ABI、内部跨度。只收有 ABI 绑定或一期有跨模块
 * 使用方的类型。
 *
 * 约束：
 *   1. C 兼容：可被 C 与 C++ 编译单元包含；只含 struct / enum / 常量 /
 *      static_assert，不含函数实现、 owning 容器、第三方头。
 *   2. 布局基线：x64（MSVC，默认对齐）。sizeof(void*) == 8 由首条断言锁定。
 *   3. 类型布局变更必须递增 ALGO_ABI_VERSION 并登记架构设计 §13。
 *
 * 已删除的 8 个类型（决策 12-9，禁止加回）：AlgoPixelFormat、
 * AlgoPointLayout、AlgoIndexType、AlgoMat4、AlgoPlane、AlgoMeshView、
 * AlgoHeightMapView、AlgoImageSpan。ALGO_TYPES_VERSION 与 ALGO_ABI_VERSION
 * 职责重复，只保留 ALGO_ABI_VERSION。
 * ==========================================================================*/

#include <stddef.h>   /* offsetof */
#include <stdint.h>   /* int32_t / uint32_t / uint8_t */

#ifdef __cplusplus
#define ALGO_STATIC_ASSERT(expr, msg) static_assert(expr, msg)
#else
#define ALGO_STATIC_ASSERT(expr, msg) _Static_assert(expr, msg)
#endif

/* ---------------------------------------------------------------------------
 * ABI 常量与错误码
 * ------------------------------------------------------------------------- */

/* §3.4 同构建矩阵握手的 ABI 版本；初始 1。 */
#define ALGO_ABI_VERSION 1

/* 错误码数值与现状一致（N4）；集中定义，禁止散落字面量。 */
enum {
    ALGO_OK           =   0,
    ALGO_ERR_NULL     =  -1,
    ALGO_ERR_EMPTY    =  -2,
    ALGO_ERR_PARAM    =  -3,
    ALGO_ERR_MEM      =  -4,
    ALGO_ERR_EXCEPTION = -99
};

/* MathOptim 后端选项；一期只实现 CPU，AUTO 在无 CUDA 时回落 CPU。 */
typedef enum AlgoBackend {
    ALGO_BACKEND_AUTO = 0,
    ALGO_BACKEND_CPU  = 1,
    ALGO_BACKEND_CUDA = 2
} AlgoBackend;

/* ---------------------------------------------------------------------------
 * 几何 POD（double）——两个 Core 的 Types.h 薄封装基类（§4.4）
 * 无默认成员初始化；默认值由薄封装的默认构造函数恢复。
 * ------------------------------------------------------------------------- */

typedef struct AlgoPoint2d {
    double x;
    double y;
} AlgoPoint2d;

typedef struct AlgoPoint3d {
    double x;
    double y;
    double z;
} AlgoPoint3d;

typedef struct AlgoAABB2 {
    double  min_x;
    double  min_y;
    double  max_x;
    double  max_y;
    int32_t valid;   /* 0 = 空盒；1 = 有效盒 */
} AlgoAABB2;

typedef struct AlgoAABB3 {
    double  min_x;
    double  min_y;
    double  min_z;
    double  max_x;
    double  max_y;
    double  max_z;
    int32_t valid;   /* 0 = 空盒；1 = 有效盒 */
} AlgoAABB3;

typedef struct AlgoOBB3 {
    AlgoPoint3d center;
    double      extents[3];   /* 三根主轴半长 */
    double      rotation[9];  /* 3x3 行主序旋转矩阵 */
    int32_t     valid;        /* 0 = 空盒；1 = 有效盒 */
} AlgoOBB3;

/* ---------------------------------------------------------------------------
 * 宿主 ABI 视图（§4.3）——与 comui_native_abi.h 的 AlgoC* 逐一绑定
 * 字段顺序、类型、数量与现有 C ABI 完全一致；禁止加字段。
 * ------------------------------------------------------------------------- */

typedef struct AlgoBgraView {
    int32_t         width;
    int32_t         height;
    const uint8_t*  bgra;    /* 宿主内存，节点只读；BGRA 紧排 */
} AlgoBgraView;

typedef struct AlgoBgraOut {
    int32_t   width;
    int32_t   height;
    uint8_t*  bgra;          /* 节点 malloc，宿主 algo_free */
} AlgoBgraOut;

typedef struct AlgoCloudView {
    int32_t        count;
    const float*   xyz;      /* 交错 [x0,y0,z0,x1,y1,z1,...] */
    const uint8_t* rgb;      /* 可为 NULL */
} AlgoCloudView;

typedef struct AlgoCloudOut {
    int32_t  count;
    float*   xyz;            /* 交错，节点 malloc */
    uint8_t* rgb;            /* 可为 NULL，节点 malloc */
} AlgoCloudOut;

/* 节点参数值。kind 唯一决定读取哪个字段，其余两个字段置 0 / NULL 且不得读取：
 *   kind == 0 → d（double 数值）
 *   kind == 1 → i（int32 整数）
 *   kind == 2 → s（UTF-8 文本，非空终止由调用方保证；所有权归宿主）
 *   kind == 3 → i != 0 为真（bool）
 * kind 取值集合大小 == 4；越界值由能力层拒绝并返回 ALGO_ERR_PARAM。 */
typedef struct AlgoParam {
    int32_t     kind;        /* 0=double 1=int32 2=text(UTF-8) 3=bool(i!=0) */
    double      d;
    int32_t     i;
    const char* s;
} AlgoParam;

/* ---------------------------------------------------------------------------
 * 能力层 ABI（§4.3）——与 Image2DAlg_Image 绑定
 * 语义中性：既作 const 输入又作 Read/Create 输出；所有权按函数契约。
 * data 长度恒为 width*height*channels；非连续 cv::Mat 由调用方 clone。
 * ------------------------------------------------------------------------- */

typedef struct AlgoImageBuffer {
    int       width;
    int       height;
    int       channels;      /* 1 = 灰度 / 3 = BGR / 4 = BGRA */
    uint8_t*  data;          /* 紧排，行步长 = width * channels */
} AlgoImageBuffer;

/* ---------------------------------------------------------------------------
 * 内部跨度（§4.5）——MathOptim 与 Core 非 PCL 算子的统一点云输入
 * strideBytes = 12（宿主交错缓冲）或 16（pcl::PointXYZ）；零拷贝。
 * count 与 AlgoCCloud.count / Point3DAlg_PointCloud.count 同宽。
 * ------------------------------------------------------------------------- */

typedef struct AlgoCloudSpan {
    const float* xyz;
    int32_t      count;
    int32_t      strideBytes;
} AlgoCloudSpan;

/* ---------------------------------------------------------------------------
 * 布局契约（N3）：逐结构 sizeof + offsetof
 * ------------------------------------------------------------------------- */

ALGO_STATIC_ASSERT(sizeof(void*) == 8, "AlgoTypes: x64 only (decision 12-8)");

ALGO_STATIC_ASSERT(sizeof(double) == 8, "AlgoTypes: double must be 8 bytes");
ALGO_STATIC_ASSERT(sizeof(float) == 4, "AlgoTypes: float must be 4 bytes");
ALGO_STATIC_ASSERT(sizeof(int32_t) == 4, "AlgoTypes: int32_t must be 4 bytes");

/* 几何 POD */
ALGO_STATIC_ASSERT(sizeof(AlgoPoint2d) == 16, "AlgoPoint2d must be 16B");
ALGO_STATIC_ASSERT(offsetof(AlgoPoint2d, x) == 0, "AlgoPoint2d.x offset");
ALGO_STATIC_ASSERT(offsetof(AlgoPoint2d, y) == 8, "AlgoPoint2d.y offset");

ALGO_STATIC_ASSERT(sizeof(AlgoPoint3d) == 24, "AlgoPoint3d must be 24B");
ALGO_STATIC_ASSERT(offsetof(AlgoPoint3d, x) == 0, "AlgoPoint3d.x offset");
ALGO_STATIC_ASSERT(offsetof(AlgoPoint3d, y) == 8, "AlgoPoint3d.y offset");
ALGO_STATIC_ASSERT(offsetof(AlgoPoint3d, z) == 16, "AlgoPoint3d.z offset");

ALGO_STATIC_ASSERT(sizeof(AlgoAABB2) == 40, "AlgoAABB2 must be 40B");
ALGO_STATIC_ASSERT(offsetof(AlgoAABB2, min_x) == 0, "AlgoAABB2.min_x offset");
ALGO_STATIC_ASSERT(offsetof(AlgoAABB2, min_y) == 8, "AlgoAABB2.min_y offset");
ALGO_STATIC_ASSERT(offsetof(AlgoAABB2, max_x) == 16, "AlgoAABB2.max_x offset");
ALGO_STATIC_ASSERT(offsetof(AlgoAABB2, max_y) == 24, "AlgoAABB2.max_y offset");
ALGO_STATIC_ASSERT(offsetof(AlgoAABB2, valid) == 32, "AlgoAABB2.valid offset");

ALGO_STATIC_ASSERT(sizeof(AlgoAABB3) == 56, "AlgoAABB3 must be 56B");
ALGO_STATIC_ASSERT(offsetof(AlgoAABB3, min_x) == 0, "AlgoAABB3.min_x offset");
ALGO_STATIC_ASSERT(offsetof(AlgoAABB3, min_y) == 8, "AlgoAABB3.min_y offset");
ALGO_STATIC_ASSERT(offsetof(AlgoAABB3, min_z) == 16, "AlgoAABB3.min_z offset");
ALGO_STATIC_ASSERT(offsetof(AlgoAABB3, max_x) == 24, "AlgoAABB3.max_x offset");
ALGO_STATIC_ASSERT(offsetof(AlgoAABB3, max_y) == 32, "AlgoAABB3.max_y offset");
ALGO_STATIC_ASSERT(offsetof(AlgoAABB3, max_z) == 40, "AlgoAABB3.max_z offset");
ALGO_STATIC_ASSERT(offsetof(AlgoAABB3, valid) == 48, "AlgoAABB3.valid offset");

ALGO_STATIC_ASSERT(sizeof(AlgoOBB3) == 128, "AlgoOBB3 must be 128B");
ALGO_STATIC_ASSERT(offsetof(AlgoOBB3, center) == 0, "AlgoOBB3.center offset");
ALGO_STATIC_ASSERT(offsetof(AlgoOBB3, extents) == 24, "AlgoOBB3.extents offset");
ALGO_STATIC_ASSERT(offsetof(AlgoOBB3, rotation) == 48, "AlgoOBB3.rotation offset");
ALGO_STATIC_ASSERT(offsetof(AlgoOBB3, valid) == 120, "AlgoOBB3.valid offset");

/* 宿主 ABI 视图 */
ALGO_STATIC_ASSERT(sizeof(AlgoBgraView) == 16, "AlgoBgraView must be 16B");
ALGO_STATIC_ASSERT(offsetof(AlgoBgraView, width) == 0, "AlgoBgraView.width offset");
ALGO_STATIC_ASSERT(offsetof(AlgoBgraView, height) == 4, "AlgoBgraView.height offset");
ALGO_STATIC_ASSERT(offsetof(AlgoBgraView, bgra) == 8, "AlgoBgraView.bgra offset");

ALGO_STATIC_ASSERT(sizeof(AlgoBgraOut) == 16, "AlgoBgraOut must be 16B");
ALGO_STATIC_ASSERT(offsetof(AlgoBgraOut, width) == 0, "AlgoBgraOut.width offset");
ALGO_STATIC_ASSERT(offsetof(AlgoBgraOut, height) == 4, "AlgoBgraOut.height offset");
ALGO_STATIC_ASSERT(offsetof(AlgoBgraOut, bgra) == 8, "AlgoBgraOut.bgra offset");

ALGO_STATIC_ASSERT(sizeof(AlgoCloudView) == 24, "AlgoCloudView must be 24B");
ALGO_STATIC_ASSERT(offsetof(AlgoCloudView, count) == 0, "AlgoCloudView.count offset");
ALGO_STATIC_ASSERT(offsetof(AlgoCloudView, xyz) == 8, "AlgoCloudView.xyz offset");
ALGO_STATIC_ASSERT(offsetof(AlgoCloudView, rgb) == 16, "AlgoCloudView.rgb offset");

ALGO_STATIC_ASSERT(sizeof(AlgoCloudOut) == 24, "AlgoCloudOut must be 24B");
ALGO_STATIC_ASSERT(offsetof(AlgoCloudOut, count) == 0, "AlgoCloudOut.count offset");
ALGO_STATIC_ASSERT(offsetof(AlgoCloudOut, xyz) == 8, "AlgoCloudOut.xyz offset");
ALGO_STATIC_ASSERT(offsetof(AlgoCloudOut, rgb) == 16, "AlgoCloudOut.rgb offset");

ALGO_STATIC_ASSERT(sizeof(AlgoParam) == 32, "AlgoParam must be 32B");
ALGO_STATIC_ASSERT(offsetof(AlgoParam, kind) == 0, "AlgoParam.kind offset");
ALGO_STATIC_ASSERT(offsetof(AlgoParam, d) == 8, "AlgoParam.d offset");
ALGO_STATIC_ASSERT(offsetof(AlgoParam, i) == 16, "AlgoParam.i offset");
ALGO_STATIC_ASSERT(offsetof(AlgoParam, s) == 24, "AlgoParam.s offset");

/* 能力层与内部跨度 */
ALGO_STATIC_ASSERT(sizeof(AlgoImageBuffer) == 24, "AlgoImageBuffer must be 24B");
ALGO_STATIC_ASSERT(offsetof(AlgoImageBuffer, width) == 0, "AlgoImageBuffer.width offset");
ALGO_STATIC_ASSERT(offsetof(AlgoImageBuffer, height) == 4, "AlgoImageBuffer.height offset");
ALGO_STATIC_ASSERT(offsetof(AlgoImageBuffer, channels) == 8, "AlgoImageBuffer.channels offset");
ALGO_STATIC_ASSERT(offsetof(AlgoImageBuffer, data) == 16, "AlgoImageBuffer.data offset");

ALGO_STATIC_ASSERT(sizeof(AlgoCloudSpan) == 16, "AlgoCloudSpan must be 16B");
ALGO_STATIC_ASSERT(offsetof(AlgoCloudSpan, xyz) == 0, "AlgoCloudSpan.xyz offset");
ALGO_STATIC_ASSERT(offsetof(AlgoCloudSpan, count) == 8, "AlgoCloudSpan.count offset");
ALGO_STATIC_ASSERT(offsetof(AlgoCloudSpan, strideBytes) == 12, "AlgoCloudSpan.strideBytes offset");

#endif /* ALGO_TYPES_H */
