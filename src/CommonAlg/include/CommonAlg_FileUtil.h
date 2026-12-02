#ifndef COMMONALG_FILEUTIL_H
#define COMMONALG_FILEUTIL_H

// CommonAlg_FileUtil —— 文件与目录基础工具（跨平台，零第三方依赖）。
// 用途：扫描数据文件夹枚举、路径拼接/分解、目录创建与存在性判断。
// 全部函数失败时返回空/false，不抛异常。
// 编码注意：Windows 下 char 路径按 ANSI（936/GBK）码页解释（Win32 A 系列
//   API / fopen），非 UTF-8；中文路径请传 GBK 字节。
// 线程注意：全部函数无共享状态，可多线程并发调用。
//
// 边界口径（G2 / E8）：下方 C++ 函数不导出（COMMONALG_EXPORT 已移除），
// 仅供 CommonAlg 模块内部使用。跨 DLL 一律走 extern "C" 的
// ReadFileAlloc / WriteFileBytes / ExtensionAlloc；所有 out 缓冲用
// CommonAlg_FreeString 释放。

#include "AlgExport.h"
#include "CommonAlg_api.h"   /* AlgoTypes.h 错误码 + CommonAlg_FreeString */

#include <cstdint>
#include <string>
#include <vector>

#ifdef __cplusplus
extern "C" {
#endif

/* 功能：以二进制方式读取 path 指向的整个文件到新分配的缓冲，不做编码转换；
 *       成功时 *out 指向 len+1 字节缓冲，前 *out_len 字节为文件原始数据，末字节
 *       为结尾 NUL。不解析内容、不递归目录、不创建文件。
 * [in] path：const char*，以 NUL 结尾的 ANSI 文件路径（Windows 下按 936/GBK 码页解释）；
 *            path == NULL 或空串 → ALGO_ERR_PARAM。
 * [out] out：char**，接收 malloc 缓冲首地址；out == NULL → ALGO_ERR_NULL；
 *            函数入口即置 *out = NULL，仅成功时改为有效指针。
 * [out] out_len：int32_t*，接收文件有效字节数（单位：字节，不含结尾 NUL），
 *                取值 ∈ [0, INT32_MAX]；out_len == NULL → ALGO_ERR_NULL；
 *                函数入口即置 *out_len = 0；空文件的有效字节数 == 0 且返回 ALGO_OK。
 * 返回值：ALGO_OK：读取成功，*out 有效且 *out_len >= 0；
 *         ALGO_ERR_NULL：out == NULL 或 out_len == NULL；
 *         ALGO_ERR_PARAM：path == NULL 或 path 为空串；
 *         ALGO_ERR_EMPTY：fopen 失败（文件不存在、不可读或路径无效）；
 *         ALGO_ERR_MEM：malloc(data.size() + 1) 失败。
 *         失败时 *out == NULL 且 *out_len == 0。
 * 内存所有权：*out 由本模块 malloc 分配，调用方必须用 CommonAlg_FreeString(*out) 释放；
 *         ALGO_OK 且 *out_len == 0 时仍分配了 1 字节（仅含 NUL），同样需要释放。 */
COMMONALG_EXPORT int CommonAlg_ReadFileAlloc(const char* path, char** out, int32_t* out_len);

/* 功能：以二进制方式将 data 的前 len 字节写入 path 指向的文件，覆盖原有内容；
 *       不做编码转换、不追加、不创建父目录。len == 0 时创建或清空该文件。
 * [in] path：const char*，以 NUL 结尾的 ANSI 文件路径（Windows 下按 936/GBK 码页解释）；
 *            path == NULL 或空串 → ALGO_ERR_PARAM；父目录须已存在。
 * [in] data：const char*，待写入字节缓冲首地址，至少含 len 个可读字节；
 *            data == NULL → ALGO_ERR_PARAM；函数不修改 data 内容。
 * [in] len：int32_t，写入字节数，单位：字节，取值 ∈ [0, INT32_MAX]；
 *           len < 0 → ALGO_ERR_PARAM。
 * 返回值：ALGO_OK：len 字节全部写入成功；
 *         ALGO_ERR_PARAM：path == NULL、path 为空串、data == NULL 或 len < 0；
 *         ALGO_ERR_EMPTY：fopen 失败或 fwrite 实际写入字节数 != len（权限不足、磁盘满等）。
 * 内存所有权：不分配输出缓冲，不涉及 malloc/free；data 所有权归调用方。 */
COMMONALG_EXPORT int CommonAlg_WriteFileBytes(const char* path, const char* data, int32_t len);

/* 功能：取 path 最后一个路径分隔符之后的最后一个点号起始的扩展名（含前导点），
 *       复制到新分配的、以 NUL 结尾的缓冲；前导点（隐藏文件，如 ".gitignore"）与
 *       位于目录名中的点不算扩展名，无扩展名时返回空串副本 ""。仅返回扩展名副本，
 *       不修改 path、不解析文件内容。
 * [in] path：const char*，以 NUL 结尾的 ANSI 文件路径（Windows 下按 936/GBK 码页解释）；
 *            path == NULL 或空串 → ALGO_ERR_PARAM。
 * [out] out：char**，接收 malloc 缓冲首地址；out == NULL → ALGO_ERR_NULL；
 *            函数入口即置 *out = NULL，仅成功时改为有效指针。
 * 返回值：ALGO_OK：成功，*out 指向扩展名副本（无扩展名时内容为 ""）；
 *         ALGO_ERR_NULL：out == NULL；
 *         ALGO_ERR_PARAM：path == NULL 或 path 为空串；
 *         ALGO_ERR_MEM：malloc(ext.size() + 1) 失败。失败时 *out == NULL。
 * 内存所有权：*out 由本模块 malloc 分配，调用方必须用 CommonAlg_FreeString(*out) 释放；
 *         无扩展名时仍分配 1 字节（仅含 NUL），同样需要释放。 */
COMMONALG_EXPORT int CommonAlg_ExtensionAlloc(const char* path, char** out);

#ifdef __cplusplus
} /* extern "C" */
#endif

// ---------------- 文件枚举（模块内部） ----------------

/// 列出目录下指定后缀的文件（按文件名排序 = 自然扫描顺序）。
/// 只枚举当前层：不递归子目录、不含目录项。
/// [in] folder  目录路径（正斜杠或反斜杠均可，内部统一为 '/'）
/// [in] ext     后缀含点，如 ".dat" / ".json"；空串表示全部文件；区分大小写
/// 返回：完整路径列表（folder + "/" + 文件名，'/' 分隔）；目录不存在返回空。
std::vector<std::string> CommonAlg_ListFiles(const std::string& folder,
                                             const std::string& ext);

// ---------------- 文件读写（模块内部） ----------------

/// 读整个文件为字符串（二进制读，不做编码转换）。
bool CommonAlg_ReadFile(const std::string& path, std::string& out);

/// 写字符串到文件（覆盖，二进制写；父目录须已存在，不自动创建）。
bool CommonAlg_WriteFile(const std::string& path, const std::string& data);

/// 追加文本到文件（二进制写；文件不存在则创建，父目录须已存在）。
bool CommonAlg_AppendFile(const std::string& path, const std::string& data);

// ---------------- 路径操作（模块内部） ----------------

/// 文件是否存在（普通文件，不含目录）。
bool CommonAlg_FileExists(const std::string& path);

/// 目录是否存在。
bool CommonAlg_DirExists(const std::string& path);

/// 创建目录（含多级父目录）。已存在视为成功。
bool CommonAlg_MakeDir(const std::string& path);

/// 取文件名部分（含扩展名）："/a/b/c.dat" → "c.dat"
std::string CommonAlg_FileName(const std::string& path);

/// 取文件名主干（不含最后一个扩展名）："/a/b/c.dat" → "c"
std::string CommonAlg_FileStem(const std::string& path);

/// 取目录部分（不含末尾分隔符）："/a/b/c.dat" → "/a/b"
std::string CommonAlg_DirName(const std::string& path);

/// 取扩展名（含点）："/a/b/c.dat" → ".dat"；前导点（隐藏文件）不算扩展名。
std::string CommonAlg_Extension(const std::string& path);

/// 拼路径（自动补 "/" 分隔符，不处理 ".."，不规范化 dir 中的既有分隔符）。
std::string CommonAlg_JoinPath(const std::string& dir, const std::string& name);

/// 同名不同扩展名的路径："/a/b/c.dat" + ".xml" → "/a/b/c.xml"
std::string CommonAlg_ReplaceExtension(const std::string& path, const std::string& ext);

#endif // COMMONALG_FILEUTIL_H
