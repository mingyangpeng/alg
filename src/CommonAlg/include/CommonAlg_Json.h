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

/* 返回 ALGO_OK / ALGO_ERR_NULL / ALGO_ERR_PARAM / ALGO_ERR_EMPTY /
 * ALGO_ERR_EXCEPTION。out_doc 失败时置 NULL。 */
COMMONALG_EXPORT int CommonAlg_JsonLoad(const char* path, CommonAlg_JsonDocH* out_doc);

/* 键存在且非 null → *out = 1，否则 0。 */
COMMONALG_EXPORT int CommonAlg_JsonHas(CommonAlg_JsonDocH doc, const char* key, int32_t* out);

/* 缺键/非数值时返回 ALGO_ERR_EMPTY，*out 保持不变。 */
COMMONALG_EXPORT int CommonAlg_JsonGetDouble(CommonAlg_JsonDocH doc, const char* key, double* out);

/* 取 32 位整数值：键不存在或非数值时返回 ALGO_ERR_EMPTY，*out 保持不变；
 * doc 为 NULL 或 key 为 NULL 时返回 ALGO_ERR_NULL。 */
COMMONALG_EXPORT int CommonAlg_JsonGetInt(CommonAlg_JsonDocH doc, const char* key, int32_t* out);

/* 字符串副本：*out 由本模块 malloc（含结尾 NUL），用 CommonAlg_FreeString 释放。
 * 缺键/非字符串返回 ALGO_ERR_EMPTY，*out 置 NULL。 */
COMMONALG_EXPORT int CommonAlg_JsonGetStringAlloc(CommonAlg_JsonDocH doc, const char* key, char** out);

/* 一维数值数组（顶层）：非数值元素跳过，与内部 JsonValue::array() 同语义。
 * *out 由本模块 malloc，用 CommonAlg_FreeString 释放；空数组返回 ALGO_ERR_EMPTY。 */
COMMONALG_EXPORT int CommonAlg_JsonGetArray(CommonAlg_JsonDocH doc, const char* key,
                                            double** out, int32_t* out_count);

/* 二维数组第 index 组：组内非数值元素填 0.0（与 JsonValue::group 同语义）。 */
COMMONALG_EXPORT int CommonAlg_JsonGetGroupAlloc(CommonAlg_JsonDocH doc, const char* key,
                                                 int32_t index, double** out, int32_t* out_count);

/* 数组第 index 个元素的一维数组（与 JsonValue::at(index).array() 同语义）。 */
COMMONALG_EXPORT int CommonAlg_JsonGetArrayAtAlloc(CommonAlg_JsonDocH doc, const char* key,
                                                   int32_t index, double** out, int32_t* out_count);

/* 释放 JsonLoad/JsonParse 返回的文档句柄：内部释放整棵 JSON 树，
 * 调用后该 doc 及由它派生的所有指针失效。doc 为 NULL 时为空操作，可重复调用。 */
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
