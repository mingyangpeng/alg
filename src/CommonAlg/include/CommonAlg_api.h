#ifndef COMMONALG_API_H
#define COMMONALG_API_H

// CommonAlg 模块级 C ABI（G1 新增）。
// 只放同构建矩阵握手用的两个导出；编码/配置/文件/日志接口仍在各自头文件。
// CommonAlg 无 GetVersion（版本串多源门禁 M6 不纳入本模块）。

#include "AlgExport.h"
#include "AlgoTypes.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 功能：返回本 DLL 编译期锁定的 ABI 版本号，取值恒等于 ALGO_ABI_VERSION（当前 1）。
 *       仅返回整数版本号；不做宿主握手、不返回版本字符串、不修改任何状态。
 * 参数：无（== 0 个参数，void）。
 * 返回值：uint32_t，编译期常量 ALGO_ABI_VERSION；无错误码，不会失败。
 *         宿主/能力层在 Init 握手时逐项比对，不相等即拒绝加载该 DLL（REL4）。
 * 内存所有权：无输出缓冲，不涉及 malloc/free。 */
COMMONALG_EXPORT uint32_t CommonAlg_GetAbiVersion(void);

/* 功能：返回本 DLL 的构建信息静态字符串，内容含编译器版本、C 运行时库、C++ 标准、
 *       第三方库版本（OpenCV/PCL/GEOS/Boost/Eigen）与 ABI 版本；Debug/Release
 *       两版仅运行时库字段不同（/MDd 与 /MD）。仅返回只读快照；不解析、不比较。
 * 参数：无（== 0 个参数，void）。
 * 返回值：const char*，指向静态存储的以 NUL 结尾的 C 字符串，恒非 NULL；无错误码。
 *         同构建矩阵下 6 个 DLL 的该串逐项一致（§3.4）。
 * 内存所有权：指向静态只读存储，调用方不得释放、不得改写；无需调用 CommonAlg_FreeString。 */
COMMONALG_EXPORT const char* CommonAlg_GetBuildInfo(void);

/* 功能：释放由本模块以 malloc 分配的字符串或字节缓冲，包括 CommonAlg_ReadFileAlloc、
 *       CommonAlg_ExtensionAlloc、CommonAlg_JsonGetStringAlloc 的输出。仅释放本模块
 *       分配的缓冲；不得传入栈地址、静态存储或其他堆分配器的指针。
 * [in] s：char*，待释放缓冲首地址，取值 ∈ {NULL, 本模块 malloc 返回的指针}；
 *         s == NULL 时为空操作，直接返回。
 * 返回值：void，无返回值，无错误码。
 * 内存所有权：调用后 s 指向的内存立即失效，禁止再次读写；同一个非 NULL 指针
 *         只能释放一次，重复释放同一非 NULL 指针为未定义行为。 */
COMMONALG_EXPORT void CommonAlg_FreeString(char* s);

#ifdef __cplusplus
}
#endif

#endif // COMMONALG_API_H
