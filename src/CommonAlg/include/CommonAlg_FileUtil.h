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

/* 读整个文件为 malloc 副本（二进制读，不做编码转换）。
 * 成功：*out 指向 len+1 字节缓冲（末尾附加 NUL），*out_len = 有效字节数；
 * 失败：*out = NULL、*out_len = 0，返回 ALGO_ERR_EMPTY（不存在/读取失败）
 * 或 ALGO_ERR_PARAM（路径空）、ALGO_ERR_NULL（出参空）、ALGO_ERR_MEM。 */
COMMONALG_EXPORT int CommonAlg_ReadFileAlloc(const char* path, char** out, int32_t* out_len);

/* 写 len 字节到文件（覆盖，二进制写；父目录须已存在）。
 * 返回 ALGO_OK / ALGO_ERR_PARAM（参数空或 len<0）/ ALGO_ERR_EMPTY（写入失败）。 */
COMMONALG_EXPORT int CommonAlg_WriteFileBytes(const char* path, const char* data, int32_t len);

/* 取扩展名（含点）的 malloc 副本，无扩展名返回空串副本。
 * 返回 ALGO_OK / ALGO_ERR_NULL（out 空）/ ALGO_ERR_PARAM（path 空）/ ALGO_ERR_MEM。 */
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
