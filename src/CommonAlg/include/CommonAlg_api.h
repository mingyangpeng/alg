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

/* 返回本 DLL 编译时锁定的 ABI 版本（ALGO_ABI_VERSION，初始 1）。
 * 宿主/能力层 Init 握手逐项比对；不等即拒绝服务（REL4）。 */
COMMONALG_EXPORT uint32_t CommonAlg_GetAbiVersion(void);

/* 返回构建信息静态字符串：编译器版本、运行时库、C++ 标准、第三方版本、ABI 版本。
 * 无需释放；同构建矩阵下 6 个 DLL 的串逐项一致（§3.4）。 */
COMMONALG_EXPORT const char* CommonAlg_GetBuildInfo(void);

/* 释放本模块 C ABI 分配的字符串/字节缓冲（JsonGetStringAlloc、JsonGetArray、
 * ReadFileAlloc、ExtensionAlloc 等）。NULL 安全，可重复调用。 */
COMMONALG_EXPORT void CommonAlg_FreeString(char* s);

#ifdef __cplusplus
}
#endif

#endif // COMMONALG_API_H
