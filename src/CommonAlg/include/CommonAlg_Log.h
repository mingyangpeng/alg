#ifndef COMMONALG_LOG_H
#define COMMONALG_LOG_H

// CommonAlg_Log —— 轻量日志（分级 + 时间戳 + 可选文件输出）。
// 设计：无第三方依赖；线程安全（内部互斥）；格式固定便于 grep/滚动。
//
// 用法：
//   CommonAlg_LogSetFile("D:/logs/app.log");     // 可选：同时写文件
//   CommonAlg_LogSetLevel(CommonAlg_LogLevel::Info);
//   LOG_INFO("加载完成，共 %d 个文件", n);        // printf 风格可变参
//   LOG_WARN("跳过早退：%s", reason.c_str());
//   LOG_ERROR("打开失败: %s", path);
//
// 说明：
//   - 低于当前级别的日志直接丢弃（零格式化开销，先判级再格式化的宏实现）
//   - 输出格式：[2026-11-05 14:03:22.123][INFO ][文件:行] 消息
//   - 未调用 SetFile 时只输出到 stderr
//   - 日志级别默认 Info

#include "AlgExport.h"

#include <string>

// 日志级别（数值越大越严重；SetLevel 之下的级别被丢弃）
enum class CommonAlg_LogLevel {
    Trace = 0,   // 最细粒度跟踪（循环内逐条调试）
    Debug = 1,   // 开发期诊断信息
    Info  = 2,   // 常规运行信息（默认级别）
    Warn  = 3,   // 可恢复异常 / 值得注意但不中断
    Error = 4,   // 操作失败（读取失败 / 打不开文件等）
    Off   = 5,   // 关闭全部日志
};

// ---------------- 配置 ----------------

/* 设置全局最低输出级别：整数值低于该级别的日志被丢弃。
 * [in]  level  CommonAlg_LogLevel，枚举值 Trace=0 至 Off=5；传入 Off 时丢弃全部日志。
 *              默认值为 Info=2。判级由 COMMONALG_LOG_AT 宏在读到此级别后完成，
 *              本函数只更新全局级别；内部以原子写实现，多线程可随时调用。
 * 返回值：无（void）。
 * 内存所有权：不涉及内存分配或所有权转移。 */
COMMONALG_EXPORT void CommonAlg_LogSetLevel(CommonAlg_LogLevel level);

/* 返回当前全局最低输出级别，即最近一次 CommonAlg_LogSetLevel 设置的值。
 * 参数：无。
 * 返回值：CommonAlg_LogLevel，未调用过 SetLevel 时返回 Info=2；
 *         内部以原子读实现，可在日志热路径无锁调用。
 * 内存所有权：不涉及内存分配或所有权转移。 */
COMMONALG_EXPORT CommonAlg_LogLevel CommonAlg_LogGetLevel();

/// 设置日志文件路径（追加写；目录须已存在，库不代建）。传空串关闭文件输出。
/// 调用即先关闭旧日志文件再打开新文件；返回 false = 新文件打不开
/// （此时旧文件输出也已关闭，之后仅 stderr；可随时调用，线程安全）。
/// Windows 下 path 按 ANSI（936/GBK）码页解释（非 UTF-8）。
/// G2 / E8：本函数仅 CommonAlg 内部使用，签名含 std::string，不导出。
bool CommonAlg_LogSetFile(const std::string& path);

/* 关闭当前日志文件输出并清空已记录的文件路径，之后仅向 stderr 输出日志。
 * 参数：无。未设置日志文件时为空操作。
 * 返回值：无（void）。
 * 内存所有权：关闭库内持有的 FILE*，调用方不得继续访问或释放该指针。 */
COMMONALG_EXPORT void CommonAlg_LogCloseFile();

// ---------------- 输出（一般用下面的宏，不直接调用） ----------------

/* 写一条日志：按固定格式拼接时间戳、级别标签、文件名与行号，再输出到 stderr
 * 与已打开的日志文件。
 * [in] level  CommonAlg_LogLevel，决定输出中的定宽级别标签；本函数不判级，
 *             低于当前全局级别的丢弃由 COMMONALG_LOG_AT 宏完成。直接调用本函数会无条件写出。
 * [in] file   const char*，源文件名，宏自动传 __FILE__；为 NULL 时输出字符 ?，
 *             否则只保留最后一个路径分隔符之后的成分。
 * [in] line   int，源行号，宏自动传 __LINE__。
 * [in] fmt    const char*，printf 风格格式串，以 NUL 结尾，不得为 NULL；
 *             可变参数的个数与类型须与格式串匹配，否则行为未定义。
 * [in] ...    可变参数，按 fmt 解释。
 * 返回值：无（void）。
 * 内存所有权：不涉及内存分配，调用方无需释放任何资源。
 * 其他约束：消息体经 vsnprintf 写入 2048 字节缓冲，最多保留 2047 字节，超出部分截断；
 *           整条日志经 snprintf 写入 2304 字节缓冲，最多保留 2303 字节，超出部分截断。
 *           内部互斥保证单条日志完整不交叉；写文件后立即 flush。
 *           stderr 为 NULL 时跳过标准错误输出，仅写日志文件。 */
COMMONALG_EXPORT void CommonAlg_LogWrite(CommonAlg_LogLevel level, const char* file, int line,
                        const char* fmt, ...);

// ---------------- 便捷宏（先判级，避免无谓格式化） ----------------

#define COMMONALG_LOG_AT(lvl, ...)                                            \
    do {                                                                       \
        if ((int)(lvl) >= (int)CommonAlg_LogGetLevel())                        \
            CommonAlg_LogWrite((lvl), __FILE__, __LINE__, __VA_ARGS__);        \
    } while (0)

#define LOG_TRACE(...) COMMONALG_LOG_AT(CommonAlg_LogLevel::Trace, __VA_ARGS__)
#define LOG_DEBUG(...) COMMONALG_LOG_AT(CommonAlg_LogLevel::Debug, __VA_ARGS__)
#define LOG_INFO(...)  COMMONALG_LOG_AT(CommonAlg_LogLevel::Info,  __VA_ARGS__)
#define LOG_WARN(...)  COMMONALG_LOG_AT(CommonAlg_LogLevel::Warn,  __VA_ARGS__)
#define LOG_ERROR(...) COMMONALG_LOG_AT(CommonAlg_LogLevel::Error, __VA_ARGS__)

// 带模块前缀的别名（推荐使用：LOG_INFO 这类短名容易与 glog/spdlog/Qt 冲突，
// 若项目已引入同类日志库，请改用下面这组）
#define CALG_LOG_TRACE(...) LOG_TRACE(__VA_ARGS__)
#define CALG_LOG_DEBUG(...) LOG_DEBUG(__VA_ARGS__)
#define CALG_LOG_INFO(...)  LOG_INFO(__VA_ARGS__)
#define CALG_LOG_WARN(...)  LOG_WARN(__VA_ARGS__)
#define CALG_LOG_ERROR(...) LOG_ERROR(__VA_ARGS__)

#endif // COMMONALG_LOG_H
