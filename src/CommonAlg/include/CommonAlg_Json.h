#ifndef COMMONALG_JSON_H
#define COMMONALG_JSON_H

// CommonAlg_Json —— JSON 读取封装（内部 nlohmann::json，见 third/nlohmann_json）。
//
// 边界口径（G2 / E4）：JsonDoc / JsonValue 是 CommonAlg 模块内部 C++ 实现，
// 不导出、不跨 DLL 使用。跨 DLL 一律走本头的 extern "C" 句柄族；
// 所有 out_* 缓冲由本模块 malloc，统一用 CommonAlg_FreeString 释放。
//
// GBK 容错：nlohmann 要求严格 UTF-8，而 Juxin 配置文件存在 GBK 编码
// （如 "LensRatio 镜头倍率 5x 10x" 中文注释键）。load 时先检测编码：
//   1. UTF-8 BOM → 去 BOM 直接 parse；
//   2. 合法 UTF-8 → 直接 parse；
//   3. 其他（GBK 等 ANSI）→ 按 Windows 936 码页转 UTF-8 再 parse。

#include "AlgExport.h"
#include "CommonAlg_api.h"   /* AlgoTypes.h 错误码 + CommonAlg_FreeString */

#include <nlohmann/json.hpp>

#include <cstddef>
#include <string>
#include <vector>

class JsonValue;   // 内部 C++ 视图，定义在 extern "C" 块之后

#ifdef __cplusplus
extern "C" {
#endif

/* 不透明文档句柄：内部持有 JsonDoc。JsonRelease 释放，NULL 安全。 */
typedef struct CommonAlg_JsonDocImpl* CommonAlg_JsonDocH;

/* 从文件加载 JSON 文档，成功时返回可供本头其余接口使用的不透明文档句柄。
 * [in] path      const char*，以 NUL 结尾的 JSON 文件路径；不得为 NULL 或空串。
 *                编码按 UTF-8 BOM、合法 UTF-8、GBK（Windows 936 码页）的顺序检测，
 *                命中后两种时统一转为 UTF-8 再解析。
 * [out] out_doc  CommonAlg_JsonDocH*，接收文档句柄；调用前须为非 NULL 指针。
 *                成功时写入有效句柄；除 out_doc 本身为 NULL 外，所有失败路径均写入 NULL。
 * 返回值：
 *   ALGO_OK             加载并解析成功，*out_doc 可交给本头其余接口使用。
 *   ALGO_ERR_NULL       out_doc 为 NULL。
 *   ALGO_ERR_PARAM      path 为 NULL 或指向空串。
 *   ALGO_ERR_EMPTY      文件读取失败、编码转换失败，或 JSON 文本解析失败（根被丢弃）。
 *   ALGO_ERR_MEM        创建文档对象时 new 抛出 std::bad_alloc。
 *   ALGO_ERR_EXCEPTION  加载过程中抛出其他 C++ 异常。
 * 内存所有权：*out_doc 由库内 new 分配，调用方必须用 CommonAlg_JsonRelease 释放；
 *             失败时 *out_doc 置 NULL，调用方无需释放。 */
COMMONALG_EXPORT int CommonAlg_JsonLoad(const char* path, CommonAlg_JsonDocH* out_doc);

/* 判断文档根对象的指定键是否存在且值不为 JSON null。
 * [in]  doc   CommonAlg_JsonDocH，由 CommonAlg_JsonLoad 成功返回且未释放的句柄；不得为 NULL。
 * [in]  key   const char*，以 NUL 结尾的键名，不得为 NULL；仅匹配根对象的直接键。
 * [out] out   int32_t*，接收判定结果，不得为 NULL。
 *             *out 为 1 表示键存在且值非 null；*out 为 0 表示键不存在、值为 null，
 *             或文档根不是对象。
 * 返回值：
 *   ALGO_OK         判定完成，*out 已写入 1 或 0。
 *   ALGO_ERR_NULL   doc、key、out 三者任一为 NULL；此时 *out 保持不变。
 * 内存所有权：不分配内存，无所有权转移；失败时 *out 保持不变。 */
COMMONALG_EXPORT int CommonAlg_JsonHas(CommonAlg_JsonDocH doc, const char* key, int32_t* out);

/* 读取文档根对象指定键的浮点数值。
 * [in]  doc   CommonAlg_JsonDocH，有效文档句柄，不得为 NULL。
 * [in]  key   const char*，以 NUL 结尾的键名，不得为 NULL；仅匹配根对象的直接键。
 * [out] out   double*，接收数值，不得为 NULL。键存在且值非 null 时写入数值：
 *             值为 JSON number 时写入其 double 值；值为其他非 null 类型时写入默认值 0.0。
 * 返回值：
 *   ALGO_OK         读取完成，*out 已写入数值。
 *   ALGO_ERR_NULL   doc、key、out 任一为 NULL；此时 *out 保持不变。
 *   ALGO_ERR_EMPTY  键不存在、值为 null，或文档根不是对象；此时 *out 保持不变。
 * 内存所有权：不分配内存；失败时 *out 保持不变。 */
COMMONALG_EXPORT int CommonAlg_JsonGetDouble(CommonAlg_JsonDocH doc, const char* key, double* out);

/* 读取文档根对象指定键的 32 位整数值。
 * [in]  doc   CommonAlg_JsonDocH，有效文档句柄，不得为 NULL。
 * [in]  key   const char*，以 NUL 结尾的键名，不得为 NULL；仅匹配根对象的直接键。
 * [out] out   int32_t*，接收整数值，不得为 NULL。数值由内部 double 值强制转换为 int32_t；
 *             值为其他非 null 类型时写入默认值 0；超出 int32_t 范围的数值按 C++ 规则截断。
 * 返回值：
 *   ALGO_OK         读取完成，*out 已写入整数值。
 *   ALGO_ERR_NULL   doc、key、out 任一为 NULL；此时 *out 保持不变。
 *   ALGO_ERR_EMPTY  键不存在、值为 null，或文档根不是对象；此时 *out 保持不变。
 * 内存所有权：不分配内存；失败时 *out 保持不变。 */
COMMONALG_EXPORT int CommonAlg_JsonGetInt(CommonAlg_JsonDocH doc, const char* key, int32_t* out);

/* 读取文档根对象指定键的字符串值，返回由库分配的字符串副本。
 * [in]  doc   CommonAlg_JsonDocH，有效文档句柄，不得为 NULL。
 * [in]  key   const char*，以 NUL 结尾的键名，不得为 NULL；仅匹配根对象的直接键。
 * [out] out   char**，接收字符串副本，不得为 NULL。成功时 *out 指向以 NUL 结尾的 C 字符串；
 *             值为非字符串的非 null 类型时写入空字符串（长度 0，仅含结尾 NUL 字节）。
 * 返回值：
 *   ALGO_OK             读取完成，*out 已指向有效字符串副本。
 *   ALGO_ERR_NULL       doc、key、out 任一为 NULL；若 out 本身有效而 doc 或 key 为 NULL，
 *                       *out 保持不变。
 *   ALGO_ERR_EMPTY      键不存在、值为 null，或文档根不是对象；此时 *out 置 NULL。
 *   ALGO_ERR_MEM        分配副本时 malloc 失败或抛出 std::bad_alloc；此时 *out 置 NULL。
 *   ALGO_ERR_EXCEPTION  读取过程中抛出其他 C++ 异常；此时 *out 置 NULL。
 * 内存所有权：*out 由库内 malloc 分配，调用方必须用 CommonAlg_FreeString 释放；
 *             除上述 ALGO_ERR_NULL 情形外，失败时 *out 置 NULL，调用方无需释放。 */
COMMONALG_EXPORT int CommonAlg_JsonGetStringAlloc(CommonAlg_JsonDocH doc, const char* key, char** out);

/* 读取文档根对象指定键的一维 JSON 数组，返回库分配的 double 副本数组。
 * [in]  doc   CommonAlg_JsonDocH，有效文档句柄，不得为 NULL。
 * [in]  key   const char*，以 NUL 结尾的键名，不得为 NULL；仅匹配根对象的直接键。
 * [out] out        double**，接收数组首地址，不得为 NULL。成功时指向含 *out_count 个
 *                  double 的连续内存；JSON 数组中的非数值元素被跳过，不参与计数。
 * [out] out_count  int32_t*，接收元素个数，不得为 NULL；仅统计数值元素。
 * 返回值：
 *   ALGO_OK             读取完成，*out 与 *out_count 均已写入。
 *   ALGO_ERR_NULL       doc、key、out、out_count 任一为 NULL；此时 *out 与 *out_count 保持不变。
 *   ALGO_ERR_EMPTY      键不存在、值为 null、值不是数组，或数值元素个数为 0。
 *   ALGO_ERR_MEM        分配 double 数组时 malloc 失败。
 *   ALGO_ERR_EXCEPTION  读取过程中抛出其他 C++ 异常。
 * 内存所有权：*out 由库内 malloc 分配，调用方必须用 CommonAlg_FreeString 释放。
 *             进入内部分配逻辑的失败路径将 *out 置 NULL、*out_count 置 0，调用方无需释放；
 *             参数求值阶段抛出异常时二者保持不变。 */
COMMONALG_EXPORT int CommonAlg_JsonGetArray(CommonAlg_JsonDocH doc, const char* key,
                                            double** out, int32_t* out_count);

/* 读取文档根对象指定键的二维数组，返回第 index 组的库分配 double 副本数组。
 * [in]  doc    CommonAlg_JsonDocH，有效文档句柄，不得为 NULL。
 * [in]  key    const char*，以 NUL 结尾的键名，不得为 NULL；仅匹配根对象的直接键。
 * [in]  index  int32_t，组下标，从 0 开始；负数返回 ALGO_ERR_PARAM，
 *              不小于数组长度时按空组处理并返回 ALGO_ERR_EMPTY。
 * [out] out         double**，接收组数据首地址，不得为 NULL。组内非数值元素填 0.0，
 *                  与 CommonAlg_JsonGetArray 的跳过语义不同。
 * [out] out_count   int32_t*，接收组内元素个数，不得为 NULL；个数等于该 JSON 子数组长度。
 * 返回值：
 *   ALGO_OK             读取完成，*out 与 *out_count 均已写入。
 *   ALGO_ERR_NULL       doc、key、out、out_count 任一为 NULL。
 *   ALGO_ERR_PARAM      index 小于 0。
 *   ALGO_ERR_EMPTY      键不存在、值为 null、值不是数组、index 不小于数组长度，
 *                       或该下标元素不是数组。
 *   ALGO_ERR_MEM        分配 double 数组时 malloc 失败。
 *   ALGO_ERR_EXCEPTION  读取过程中抛出其他 C++ 异常。
 * 内存所有权：*out 由库内 malloc 分配，调用方必须用 CommonAlg_FreeString 释放。
 *             进入内部分配逻辑的失败路径将 *out 置 NULL、*out_count 置 0，调用方无需释放；
 *             参数求值阶段抛出异常时二者保持不变。 */
COMMONALG_EXPORT int CommonAlg_JsonGetGroupAlloc(CommonAlg_JsonDocH doc, const char* key,
                                                 int32_t index, double** out, int32_t* out_count);

/* 读取文档根对象指定键的数组的第 index 个元素，返回该元素的一维 double 副本数组。
 * [in]  doc    CommonAlg_JsonDocH，有效文档句柄，不得为 NULL。
 * [in]  key    const char*，以 NUL 结尾的键名，不得为 NULL；仅匹配根对象的直接键。
 * [in]  index  int32_t，元素下标，从 0 开始；负数返回 ALGO_ERR_PARAM，
 *              不小于数组长度时按空数组处理并返回 ALGO_ERR_EMPTY。
 * [out] out         double**，接收一维数组首地址，不得为 NULL。元素不是数组时视为空数组；
 *                  数组中的非数值元素被跳过，不参与计数。
 * [out] out_count   int32_t*，接收元素个数，不得为 NULL；仅统计数值元素。
 * 返回值：
 *   ALGO_OK             读取完成，*out 与 *out_count 均已写入。
 *   ALGO_ERR_NULL       doc、key、out、out_count 任一为 NULL。
 *   ALGO_ERR_PARAM      index 小于 0。
 *   ALGO_ERR_EMPTY      键不存在、值为 null、值不是数组、index 越界、该下标元素不是数组，
 *                       或数值元素个数为 0。
 *   ALGO_ERR_MEM        分配 double 数组时 malloc 失败。
 *   ALGO_ERR_EXCEPTION  读取过程中抛出其他 C++ 异常。
 * 内存所有权：*out 由库内 malloc 分配，调用方必须用 CommonAlg_FreeString 释放。
 *             进入内部分配逻辑的失败路径将 *out 置 NULL、*out_count 置 0，调用方无需释放；
 *             参数求值阶段抛出异常时二者保持不变。 */
COMMONALG_EXPORT int CommonAlg_JsonGetArrayAtAlloc(CommonAlg_JsonDocH doc, const char* key,
                                                   int32_t index, double** out, int32_t* out_count);

/* 释放 CommonAlg_JsonLoad 返回的文档句柄及其持有的整棵 JSON 树。
 * [in]  doc  CommonAlg_JsonDocH，由 CommonAlg_JsonLoad 成功返回且尚未释放的句柄；
 *           传入 NULL 为空操作。调用后该句柄失效，由该文档派生的所有取值结果同时失效。
 * 返回值：无（void）。
 * 内存所有权：本函数释放库内 new 分配的文档对象；调用方不得再访问该句柄，
 *             对同一非 NULL 句柄重复调用属未定义行为。 */
COMMONALG_EXPORT void CommonAlg_JsonRelease(CommonAlg_JsonDocH doc);

#ifdef __cplusplus
} /* extern "C" */
#endif

/* ---------------- 以下为 CommonAlg 内部 C++ 实现，不导出 ---------------- */

// ---------------- 编码转换（模块内部实现，不导出 STL 签名） ----------------
/// 是否合法 UTF-8（含多字节序列校验；BOM 由调用方自行处理）。
bool CommonAlg_IsValidUtf8(const std::string& s);
/// GBK（Windows 936 码页）→ UTF-8；失败返回 false，utf8 保持原值。
bool CommonAlg_GbkToUtf8(const std::string& gbk, std::string& utf8);
/// 自动检测编码并统一转 UTF-8；BOM 剥离后不再检测剩余字节编码。
bool CommonAlg_ToUtf8(const std::string& bytes, std::string& utf8);

/// JSON 文档：load 一次，随后 operator[] 逐层取值；取值视图生命周期同文档。
class JsonDoc
{
public:
    bool load(const char* path);
    JsonValue operator[](const char* key) const;

private:
    friend class JsonValue;
    nlohmann::json root_ = nlohmann::json::value_t::discarded;
};

class JsonValue
{
public:
    bool has() const;
    double float_(double def = 0.0) const;
    std::string string_(const std::string& def = "") const;
    std::vector<double> array() const;
    /// 二维数值数组的第 idx 组（组内非数值元素填 0.0，与 array() 语义不同）。
    std::vector<double> group(int idx) const;
    JsonValue at(size_t i) const;
    size_t size() const;

private:
    friend class JsonDoc;
    explicit JsonValue(const nlohmann::json* j) : j_(j) {}
    const nlohmann::json* j_ = nullptr;
};

#endif // COMMONALG_JSON_H
