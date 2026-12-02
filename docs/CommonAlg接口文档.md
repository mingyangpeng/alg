# CommonAlg 完整接口文档

> 适用读者：C/C++ 宿主开发者、算法模块维护者。
> 权威来源：`src/CommonAlg/include/*.h`（头文件详细注释）与 `src/CommonAlg/*.cpp`（实现）。
> 设计源头：`docs/架构设计.md` §3.5 边界例外表、§3.4 同构建矩阵、§5.8 CommonAlg；接口总览见 `docs/接口文档.md` §4。
> 本文只描述 CommonAlg 模块自身接口，不替代上述两份文档。

---

## 1. 总览

### 1.1 在五层架构中的位置

项目五层架构为：数据层（`MathCore` / `MathOptim` / `AlgoTypes.h`）→ 通用层（`CommonAlg`）→ Core 层（`Shapely2DCore` / `Shapely3DCore`）→ 能力层（`Image2DAlg` / `Point3DAlg`）→ 业务层（`BusinessAlg`）。

`CommonAlg` 位于**通用层**，提供编码归一、配置读取、文件与目录基础操作、轻量日志四类公共能力。它被 `Image2DAlg` / `Point3DAlg` / `BusinessAlg` 各自以 `PRIVATE` 方式链接，在 DLL 内部使用（架构设计 §3.3 R8、§5.8）。

**关键点**：`CommonAlg` 不在宿主边界 R1 上。R1 仅约束宿主 ↔ `Image2DAlg` / `Point3DAlg` / `BusinessAlg` 三个 DLL 的边界。但 `CommonAlg` 的符号仍会被上层 DLL 跨 DLL 调用，因此其 C ABI 同样遵循「`extern "C"` + POD / 不透明句柄 + `ALGO_ERR_*` 错误码」口径，STL 签名一律收为模块内部实现（架构设计 §3.5 E4、E8）。

`CommonAlg` **无 `GetVersion`**：版本串多源门禁 M6 不纳入本模块；模块级握手只导出 `GetAbiVersion` 与 `GetBuildInfo`。

### 1.2 三个口径的统计

| 口径 | 数量 | 说明 |
|---|---|---|
| 头文件导出声明 | 19 个 | `COMMONALG_EXPORT` 标记的声明：`CommonAlg_api.h` 3 个、`CommonAlg_FileUtil.h` 3 个、`CommonAlg_Json.h` 9 个、`CommonAlg_Log.h` 4 个。 |
| DLL 实际导出 | 19 个 | 与声明一一对应。其中 **15 个纯 C 符号**（导出名与函数名完全一致）+ **4 个 C++ 修饰的日志函数**（导出名以 `?` 开头：`CommonAlg_LogSetLevel` / `LogGetLevel` / `LogCloseFile` / `LogWrite`，属架构设计 §3.5 E8 例外）。 |
| 实现函数 | 52 个（含内部辅助） | 19 个导出实现 + 33 个不导出函数。后者含匿名命名空间辅助函数（`EndsWith`、`NormalizeSeps`、`ToImpl`、`AllocDoubleArray`、`LevelName`、`NowStamp`、`ShortFile`）、内部 C++ 函数与类方法，逐项见 §3。 |

已用 PE 导出目录解析 `output/CommonAlg.dll` 核对：`Export Address Table` 项数 == 19，`Name Pointer Table` 项数 == 19，其中 `?` 开头符号 == 4，其余 == 15。

### 1.3 四个头文件

| 头文件 | 职责 | 导出接口数 |
|---|---|---|
| `src/CommonAlg/include/CommonAlg_api.h` | 模块级 C ABI：ABI 版本、构建信息、统一释放器 | 3 |
| `src/CommonAlg/include/CommonAlg_FileUtil.h` | 文件与目录基础工具：读文件、写文件、取扩展名（C ABI）；文件枚举、路径分解（内部 C++） | 3 |
| `src/CommonAlg/include/CommonAlg_Json.h` | JSON 读取：不透明文档句柄与取值族（C ABI）；编码转换、`JsonDoc` / `JsonValue`（内部 C++） | 9 |
| `src/CommonAlg/include/CommonAlg_Log.h` | 轻量分级日志：级别配置、关闭文件、写日志 + 便捷宏 | 4 |

`CommonAlg_api.h` 被另外三个头文件包含，提供 `AlgoTypes.h` 错误码与 `CommonAlg_FreeString` 声明。

### 1.4 通用约定

**错误码**（定义于 `src/AlgoTypes.h`，禁止散落字面量）：

| 常量 | 数值 | 含义 |
|---|---|---|
| `ALGO_OK` | 0 | 成功 |
| `ALGO_ERR_NULL` | -1 | 必需指针参数为 `NULL` |
| `ALGO_ERR_EMPTY` | -2 | 数据为空、读取/写入失败、解析失败或键不存在 |
| `ALGO_ERR_PARAM` | -3 | 参数取值非法（空串、负数、`NULL` 数据等） |
| `ALGO_ERR_MEM` | -4 | 内存分配失败（`malloc` 失败或 `std::bad_alloc`） |
| `ALGO_ERR_EXCEPTION` | -99 | 其他 C++ 异常 |

**内存所有权**：

- 凡由本模块以 `malloc` 分配的输出缓冲（字符串、字节缓冲、`double` 数组），调用方一律用 `CommonAlg_FreeString` 释放。该函数 `NULL` 安全；同一非 `NULL` 指针只能释放一次。
- `CommonAlg_JsonLoad` 返回的不透明文档句柄用 `CommonAlg_JsonRelease` 释放，不能用 `CommonAlg_FreeString`。
- `CommonAlg_GetBuildInfo` 返回静态只读字符串，调用方不得释放、不得改写。
- 禁止跨 DLL 使用宿主侧的 `free` / `delete`：分配与释放必须处于同一 CRT。

**输出状态**：带输出参数的接口在函数入口即置输出为 `NULL` / `0`（具体以各接口条目为准）；失败时不使用输出值，不释放未成功分配的输出。

**路径编码**：Windows 下 `char` 路径按 ANSI（936 / GBK）码页解释（`Win32 A` 系列 API / `fopen`），不是 UTF-8；中文路径请传 GBK 字节。

---

## 2. 对外接口详解（19 个）

按 4 个头文件分组。下列语义逐条取自头文件注释；注释与实现不一致时以头文件注释为准。

### 2.1 `CommonAlg_api.h`（3 个）

#### 2.1.1 `CommonAlg_GetAbiVersion` — 查询编译期 ABI 版本

**原型**

```c
uint32_t CommonAlg_GetAbiVersion(void);
```

**功能**

返回本 DLL 编译期锁定的 ABI 版本号，取值恒等于 `ALGO_ABI_VERSION`（当前 1）。仅返回整数版本号；不做宿主握手、不返回版本字符串、不修改任何状态。宿主 / 能力层在 `Init` 握手时逐项比对，不相等即拒绝加载该 DLL（架构设计 §3.4 / REL4）。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| 无 | — | `void` | 参数数量 == 0。 |

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `uint32_t` | `ALGO_ABI_VERSION`（== 1） | 恒返回，无错误码，不会失败。 |

**内存所有权**

无输出缓冲，不涉及 `malloc` / `free`。

**调用示例**

```c
#include "CommonAlg_api.h"
#include "AlgoTypes.h"

if (CommonAlg_GetAbiVersion() != ALGO_ABI_VERSION) {
    /* 拒绝加载该 DLL */
}
```

---

#### 2.1.2 `CommonAlg_GetBuildInfo` — 查询构建信息静态串

**原型**

```c
const char* CommonAlg_GetBuildInfo(void);
```

**功能**

返回本 DLL 的构建信息静态字符串，内容含编译器版本、C 运行时库、C++ 标准、第三方库版本（OpenCV / PCL / GEOS / Boost / Eigen）与 ABI 版本。`Debug` / `Release` 两版仅运行时库字段不同（`/MDd` 与 `/MD`）。仅返回只读快照；不解析、不比较。同构建矩阵下 6 个 DLL 的该串逐项一致（架构设计 §3.4）。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| 无 | — | `void` | 参数数量 == 0。 |

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `const char*` | 静态存储指针，恒非 `NULL` | 指向以 NUL 结尾的 C 字符串；无错误码。 |

**内存所有权**

指向静态只读存储，调用方不得释放、不得改写；无需调用 `CommonAlg_FreeString`。

**调用示例**

```c
#include "CommonAlg_api.h"

const char* info = CommonAlg_GetBuildInfo();
/* info 恒非 NULL；只读使用，禁止 free / 改写 */
```

---

#### 2.1.3 `CommonAlg_FreeString` — 释放本模块分配的缓冲

**原型**

```c
void CommonAlg_FreeString(char* s);
```

**功能**

释放由本模块以 `malloc` 分配的字符串或字节缓冲，包括 `CommonAlg_ReadFileAlloc`、`CommonAlg_ExtensionAlloc`、`CommonAlg_JsonGetStringAlloc`、`CommonAlg_JsonGetArray`、`CommonAlg_JsonGetGroupAlloc`、`CommonAlg_JsonGetArrayAtAlloc` 的输出。仅释放本模块分配的缓冲；不得传入栈地址、静态存储或其他堆分配器的指针。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| `s` | [in] | `char*` | 待释放缓冲首地址，取值 ∈ {`NULL`, 本模块 `malloc` 返回的指针}；`s == NULL` 时为空操作，直接返回。参数数量 == 1。 |

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `void` | — | 无返回值，无错误码。 |

**内存所有权**

调用后 `s` 指向的内存立即失效，禁止再次读写；同一个非 `NULL` 指针只能释放一次，重复释放同一非 `NULL` 指针为未定义行为。

**调用示例**

```c
#include "CommonAlg_api.h"

char* buf = NULL;   /* 假设由 ReadFileAlloc 等接口成功填充 */
CommonAlg_FreeString(buf);
buf = NULL;         /* 释放后置 NULL */
CommonAlg_FreeString(NULL);   /* 空操作 */
```

---

### 2.2 `CommonAlg_FileUtil.h`（3 个）

> 本组三个接口为 C ABI（架构设计 §3.5 E8 新增），内部复用同文件的 C++ 实现，不导出 STL 签名。Windows 下路径按 ANSI（936 / GBK）码页解释。

#### 2.2.1 `CommonAlg_ReadFileAlloc` — 读整个文件为 malloc 副本

**原型**

```c
int CommonAlg_ReadFileAlloc(const char* path, char** out, int32_t* out_len);
```

**功能**

以二进制方式读取 `path` 指向的整个文件到新分配的缓冲，不做编码转换。成功时 `*out` 指向 `len + 1` 字节缓冲，前 `*out_len` 字节为文件原始数据，末字节为结尾 NUL。不解析内容、不递归目录、不创建文件。空文件的有效字节数 == 0 且返回 `ALGO_OK`，仍分配 1 字节（仅含 NUL）。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| `path` | [in] | `const char*` | 以 NUL 结尾的 ANSI 文件路径（Windows 下按 936 / GBK 码页解释）；`path == NULL` 或空串 → `ALGO_ERR_PARAM`。 |
| `out` | [out] | `char**` | 接收 `malloc` 缓冲首地址；`out == NULL` → `ALGO_ERR_NULL`。函数入口即置 `*out = NULL`，仅成功时改为有效指针。 |
| `out_len` | [out] | `int32_t*` | 接收文件有效字节数（单位：字节，不含结尾 NUL），取值 ∈ [0, `INT32_MAX`]；`out_len == NULL` → `ALGO_ERR_NULL`。函数入口即置 `*out_len = 0`。 |

参数数量 == 3。

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `ALGO_OK` | 0 | 读取成功，`*out` 有效且 `*out_len >= 0`。 |
| `ALGO_ERR_NULL` | -1 | `out == NULL` 或 `out_len == NULL`。 |
| `ALGO_ERR_PARAM` | -3 | `path == NULL` 或 `path` 为空串。 |
| `ALGO_ERR_EMPTY` | -2 | `fopen` 失败（文件不存在、不可读或路径无效）。 |
| `ALGO_ERR_MEM` | -4 | `malloc(data.size() + 1)` 失败。 |

失败时 `*out == NULL` 且 `*out_len == 0`。

**内存所有权**

`*out` 由本模块 `malloc` 分配，调用方必须用 `CommonAlg_FreeString(*out)` 释放。`ALGO_OK` 且 `*out_len == 0` 时仍分配 1 字节（仅含 NUL），同样需要释放。内嵌 NUL 不截断数据，有效长度以 `*out_len` 为准。

**调用示例**

```c
#include "CommonAlg_api.h"
#include "CommonAlg_FileUtil.h"
#include "AlgoTypes.h"

char* buf = NULL;
int32_t len = 0;
int rc = CommonAlg_ReadFileAlloc("data.dat", &buf, &len);
if (rc == ALGO_OK) {
    /* buf[0 .. len-1] 为文件原始数据，buf[len] 为 NUL */
    CommonAlg_FreeString(buf);
    buf = NULL;
}
```

---

#### 2.2.2 `CommonAlg_WriteFileBytes` — 覆盖写 len 字节

**原型**

```c
int CommonAlg_WriteFileBytes(const char* path, const char* data, int32_t len);
```

**功能**

以二进制方式将 `data` 的前 `len` 字节写入 `path` 指向的文件，覆盖原有内容；不做编码转换、不追加、不创建父目录。`len == 0` 时创建或清空该文件。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| `path` | [in] | `const char*` | 以 NUL 结尾的 ANSI 文件路径（Windows 下按 936 / GBK 码页解释）；`path == NULL` 或空串 → `ALGO_ERR_PARAM`；父目录须已存在。 |
| `data` | [in] | `const char*` | 待写入字节缓冲首地址，至少含 `len` 个可读字节；`data == NULL` → `ALGO_ERR_PARAM`；函数不修改 `data` 内容。 |
| `len` | [in] | `int32_t` | 写入字节数，单位：字节，取值 ∈ [0, `INT32_MAX`]；`len < 0` → `ALGO_ERR_PARAM`。 |

参数数量 == 3。

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `ALGO_OK` | 0 | `len` 字节全部写入成功。 |
| `ALGO_ERR_PARAM` | -3 | `path == NULL`、path 为空串、`data == NULL` 或 `len < 0`。 |
| `ALGO_ERR_EMPTY` | -2 | `fopen` 失败或 `fwrite` 实际写入字节数 `!= len`（权限不足、磁盘满、父目录不存在等）。 |

**内存所有权**

不分配输出缓冲，不涉及 `malloc` / `free`；`data` 所有权归调用方。

**调用示例**

```c
#include "CommonAlg_FileUtil.h"
#include "AlgoTypes.h"

const char payload[] = { 'a', 'b', '\0', 'd' };
int rc = CommonAlg_WriteFileBytes("out.bin", payload, 4);
/* rc == ALGO_OK 时 out.bin 含 4 字节，内嵌 NUL 保留 */
```

---

#### 2.2.3 `CommonAlg_ExtensionAlloc` — 取扩展名 malloc 副本

**原型**

```c
int CommonAlg_ExtensionAlloc(const char* path, char** out);
```

**功能**

取 `path` 最后一个路径分隔符之后的最后一个点号起始的扩展名（含前导点），复制到新分配的、以 NUL 结尾的缓冲。前导点（隐藏文件，如 `.gitignore`）与位于目录名中的点不算扩展名；无扩展名时返回空串副本 `""`。仅返回扩展名副本，不修改 `path`、不解析文件内容。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| `path` | [in] | `const char*` | 以 NUL 结尾的 ANSI 文件路径（Windows 下按 936 / GBK 码页解释）；`path == NULL` 或空串 → `ALGO_ERR_PARAM`。 |
| `out` | [out] | `char**` | 接收 `malloc` 缓冲首地址；`out == NULL` → `ALGO_ERR_NULL`。函数入口即置 `*out = NULL`，仅成功时改为有效指针。 |

参数数量 == 2。

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `ALGO_OK` | 0 | 成功，`*out` 指向扩展名副本（无扩展名时内容为 `""`）。 |
| `ALGO_ERR_NULL` | -1 | `out == NULL`。 |
| `ALGO_ERR_PARAM` | -3 | `path == NULL` 或 path 为空串。 |
| `ALGO_ERR_MEM` | -4 | `malloc(ext.size() + 1)` 失败。失败时 `*out == NULL`。 |

**内存所有权**

`*out` 由本模块 `malloc` 分配，调用方必须用 `CommonAlg_FreeString(*out)` 释放；无扩展名时仍分配 1 字节（仅含 NUL），同样需要释放。

**调用示例**

```c
#include "CommonAlg_api.h"
#include "CommonAlg_FileUtil.h"
#include "AlgoTypes.h"

char* ext = NULL;
if (CommonAlg_ExtensionAlloc("/a/b/c.dat", &ext) == ALGO_OK) {
    /* ext == ".dat" */
    CommonAlg_FreeString(ext);
    ext = NULL;
}
```

---

### 2.3 `CommonAlg_Json.h`（9 个）

> 本组为 JSON 句柄族（架构设计 §3.5 E4 新增）。`CommonAlg_JsonDocH` 是不透明指针（`typedef struct CommonAlg_JsonDocImpl* CommonAlg_JsonDocH;`），调用方不得解引用。句柄由 `CommonAlg_JsonLoad` 创建、`CommonAlg_JsonRelease` 释放；字符串与数组副本由 `CommonAlg_FreeString` 释放。
>
> 编码容错：加载时先检测编码——① UTF-8 BOM → 去 BOM 直接 parse；② 合法 UTF-8 → 直接 parse；③ 其他（GBK 等 ANSI）→ 按 Windows 936 码页转 UTF-8 再 parse。

#### 2.3.1 `CommonAlg_JsonLoad` — 加载 JSON 文档句柄

**原型**

```c
int CommonAlg_JsonLoad(const char* path, CommonAlg_JsonDocH* out_doc);
```

**功能**

从文件加载 JSON 文档，成功时返回可供本头其余接口使用的不透明文档句柄。一个句柄对应一次解析结果。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| `path` | [in] | `const char*` | 以 NUL 结尾的 JSON 文件路径；不得为 `NULL` 或空串。编码按 UTF-8 BOM、合法 UTF-8、GBK（Windows 936 码页）顺序检测，命中后两种时统一转为 UTF-8 再解析。 |
| `out_doc` | [out] | `CommonAlg_JsonDocH*` | 接收文档句柄；调用前须为非 `NULL` 指针。成功时写入有效句柄；除 `out_doc` 本身为 `NULL` 外，所有失败路径均写入 `NULL`。 |

参数数量 == 2。

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `ALGO_OK` | 0 | 加载并解析成功，`*out_doc` 可交给本头其余接口使用。 |
| `ALGO_ERR_NULL` | -1 | `out_doc == NULL`。 |
| `ALGO_ERR_PARAM` | -3 | `path == NULL` 或指向空串。 |
| `ALGO_ERR_EMPTY` | -2 | 文件读取失败、编码转换失败，或 JSON 文本解析失败（根被丢弃）。 |
| `ALGO_ERR_MEM` | -4 | 创建文档对象时 `new` 抛出 `std::bad_alloc`。 |
| `ALGO_ERR_EXCEPTION` | -99 | 加载过程中抛出其他 C++ 异常。 |

**内存所有权**

`*out_doc` 由库内 `new` 分配，调用方必须用 `CommonAlg_JsonRelease` 释放；失败时 `*out_doc` 置 `NULL`，调用方无需释放。

**调用示例**

```c
#include "CommonAlg_Json.h"
#include "AlgoTypes.h"

CommonAlg_JsonDocH doc = NULL;
int rc = CommonAlg_JsonLoad("cfg.json", &doc);
if (rc == ALGO_OK) {
    /* 使用 doc 取值 */
    CommonAlg_JsonRelease(doc);
    doc = NULL;
}
```

---

#### 2.3.2 `CommonAlg_JsonHas` — 判断顶层键存在且非 null

**原型**

```c
int CommonAlg_JsonHas(CommonAlg_JsonDocH doc, const char* key, int32_t* out);
```

**功能**

判断文档根对象的指定键是否存在且值不为 JSON null。仅匹配根对象的直接键，不递归。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| `doc` | [in] | `CommonAlg_JsonDocH` | 由 `CommonAlg_JsonLoad` 成功返回且未释放的句柄；不得为 `NULL`。 |
| `key` | [in] | `const char*` | 以 NUL 结尾的键名，不得为 `NULL`；仅匹配根对象的直接键。 |
| `out` | [out] | `int32_t*` | 接收判定结果，不得为 `NULL`。`*out == 1` 表示键存在且值非 null；`*out == 0` 表示键不存在、值为 null，或文档根不是对象。 |

参数数量 == 3。

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `ALGO_OK` | 0 | 判定完成，`*out` 已写入 1 或 0。 |
| `ALGO_ERR_NULL` | -1 | `doc`、`key`、`out` 三者任一为 `NULL`；此时 `*out` 保持不变。 |

**内存所有权**

不分配内存，无所有权转移；失败时 `*out` 保持不变。

**调用示例**

```c
#include "CommonAlg_Json.h"
#include "AlgoTypes.h"

int32_t has = 0;
if (CommonAlg_JsonHas(doc, "LensRatio", &has) == ALGO_OK && has == 1) {
    /* 键存在且非 null */
}
```

---

#### 2.3.3 `CommonAlg_JsonGetDouble` — 取顶层浮点值

**原型**

```c
int CommonAlg_JsonGetDouble(CommonAlg_JsonDocH doc, const char* key, double* out);
```

**功能**

读取文档根对象指定键的浮点数值。仅匹配根对象的直接键。值为 JSON number 时写入其 `double` 值；值为其他非 null 类型时写入默认值 `0.0`。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| `doc` | [in] | `CommonAlg_JsonDocH` | 有效文档句柄，不得为 `NULL`。 |
| `key` | [in] | `const char*` | 以 NUL 结尾的键名，不得为 `NULL`；仅匹配根对象的直接键。 |
| `out` | [out] | `double*` | 接收数值，不得为 `NULL`。键存在且值非 null 时写入数值：number → `double` 值；其他非 null 类型 → `0.0`。 |

参数数量 == 3。

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `ALGO_OK` | 0 | 读取完成，`*out` 已写入数值。 |
| `ALGO_ERR_NULL` | -1 | `doc`、`key`、`out` 任一为 `NULL`；此时 `*out` 保持不变。 |
| `ALGO_ERR_EMPTY` | -2 | 键不存在、值为 null，或文档根不是对象；此时 `*out` 保持不变。 |

**内存所有权**

不分配内存；失败时 `*out` 保持不变。该接口把「配置缺失」与「配置值恰为 0」区分开：缺键 / null 返回 `ALGO_ERR_EMPTY`，类型不符但键存在返回 `ALGO_OK` 并写入 `0.0`。

**调用示例**

```c
#include "CommonAlg_Json.h"
#include "AlgoTypes.h"

double scale = 1.0;
if (CommonAlg_JsonGetDouble(doc, "scale", &scale) == ALGO_OK) {
    /* scale 有效：JSON number 时为实际数值，非数值类型时为 0.0 */
}
```

---

#### 2.3.4 `CommonAlg_JsonGetInt` — 取顶层 32 位整数值

**原型**

```c
int CommonAlg_JsonGetInt(CommonAlg_JsonDocH doc, const char* key, int32_t* out);
```

**功能**

读取文档根对象指定键的 32 位整数值。数值由内部 `double` 值强制转换为 `int32_t`（截断小数部分，非四舍五入）；值为其他非 null 类型时写入默认值 `0`；超出 `int32_t` 范围的数值按 C++ 规则截断。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| `doc` | [in] | `CommonAlg_JsonDocH` | 有效文档句柄，不得为 `NULL`。 |
| `key` | [in] | `const char*` | 以 NUL 结尾的键名，不得为 `NULL`；仅匹配根对象的直接键。 |
| `out` | [out] | `int32_t*` | 接收整数值，不得为 `NULL`。 |

参数数量 == 3。

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `ALGO_OK` | 0 | 读取完成，`*out` 已写入整数值。 |
| `ALGO_ERR_NULL` | -1 | `doc`、`key`、`out` 任一为 `NULL`；此时 `*out` 保持不变。 |
| `ALGO_ERR_EMPTY` | -2 | 键不存在、值为 null，或文档根不是对象；此时 `*out` 保持不变。 |

**内存所有权**

不分配内存；失败时 `*out` 保持不变。

**调用示例**

```c
#include "CommonAlg_Json.h"
#include "AlgoTypes.h"

int32_t pulses = 0;
if (CommonAlg_JsonGetInt(doc, "scanpulses", &pulses) == ALGO_OK) {
    /* pulses 有效 */
}
```

---

#### 2.3.5 `CommonAlg_JsonGetStringAlloc` — 取顶层字符串 malloc 副本

**原型**

```c
int CommonAlg_JsonGetStringAlloc(CommonAlg_JsonDocH doc, const char* key, char** out);
```

**功能**

读取文档根对象指定键的字符串值，返回由库分配的字符串副本。值为非字符串的非 null 类型时写入空字符串（长度 0，仅含结尾 NUL 字节）。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| `doc` | [in] | `CommonAlg_JsonDocH` | 有效文档句柄，不得为 `NULL`。 |
| `key` | [in] | `const char*` | 以 NUL 结尾的键名，不得为 `NULL`；仅匹配根对象的直接键。 |
| `out` | [out] | `char**` | 接收字符串副本，不得为 `NULL`。成功时 `*out` 指向以 NUL 结尾的 C 字符串；非字符串非 null 类型时写入空字符串。 |

参数数量 == 3。

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `ALGO_OK` | 0 | 读取完成，`*out` 已指向有效字符串副本。 |
| `ALGO_ERR_NULL` | -1 | `doc`、`key`、`out` 任一为 `NULL`；若 `out` 本身有效而 `doc` 或 `key` 为 `NULL`，`*out` 保持不变。 |
| `ALGO_ERR_EMPTY` | -2 | 键不存在、值为 null，或文档根不是对象；此时 `*out` 置 `NULL`。 |
| `ALGO_ERR_MEM` | -4 | 分配副本时 `malloc` 失败或抛出 `std::bad_alloc`；此时 `*out` 置 `NULL`。 |
| `ALGO_ERR_EXCEPTION` | -99 | 读取过程中抛出其他 C++ 异常；此时 `*out` 置 `NULL`。 |

**内存所有权**

`*out` 由库内 `malloc` 分配，调用方必须用 `CommonAlg_FreeString` 释放；除上述 `ALGO_ERR_NULL` 情形外，失败时 `*out` 置 `NULL`，调用方无需释放。

**调用示例**

```c
#include "CommonAlg_api.h"
#include "CommonAlg_Json.h"
#include "AlgoTypes.h"

char* s = NULL;
if (CommonAlg_JsonGetStringAlloc(doc, "LensRatio", &s) == ALGO_OK) {
    /* 使用 s（UTF-8 文本） */
    CommonAlg_FreeString(s);
    s = NULL;
}
```

---

#### 2.3.6 `CommonAlg_JsonGetArray` — 取顶层一维数值数组

**原型**

```c
int CommonAlg_JsonGetArray(CommonAlg_JsonDocH doc, const char* key,
                           double** out, int32_t* out_count);
```

**功能**

读取文档根对象指定键的一维 JSON 数组，返回库分配的 `double` 副本数组。JSON 数组中的非数值元素被跳过，不参与计数。仅匹配根对象的直接键。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| `doc` | [in] | `CommonAlg_JsonDocH` | 有效文档句柄，不得为 `NULL`。 |
| `key` | [in] | `const char*` | 以 NUL 结尾的键名，不得为 `NULL`；仅匹配根对象的直接键。 |
| `out` | [out] | `double**` | 接收数组首地址，不得为 `NULL`。成功时指向含 `*out_count` 个 `double` 的连续内存。 |
| `out_count` | [out] | `int32_t*` | 接收元素个数，不得为 `NULL`；仅统计数值元素。 |

参数数量 == 4。

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `ALGO_OK` | 0 | 读取完成，`*out` 与 `*out_count` 均已写入。 |
| `ALGO_ERR_NULL` | -1 | `doc`、`key`、`out`、`out_count` 任一为 `NULL`；此时 `*out` 与 `*out_count` 保持不变。 |
| `ALGO_ERR_EMPTY` | -2 | 键不存在、值为 null、值不是数组，或数值元素个数为 0。 |
| `ALGO_ERR_MEM` | -4 | 分配 `double` 数组时 `malloc` 失败。 |
| `ALGO_ERR_EXCEPTION` | -99 | 读取过程中抛出其他 C++ 异常。 |

**内存所有权**

`*out` 由库内 `malloc` 分配，调用方必须用 `CommonAlg_FreeString` 释放（实参需转为 `char*`）。进入内部分配逻辑的失败路径将 `*out` 置 `NULL`、`*out_count` 置 0，调用方无需释放；参数求值阶段抛出异常时二者保持不变。

**调用示例**

```c
#include "CommonAlg_api.h"
#include "CommonAlg_Json.h"
#include "AlgoTypes.h"

double* a = NULL;
int32_t n = 0;
if (CommonAlg_JsonGetArray(doc, "scaleXYZ", &a, &n) == ALGO_OK) {
    /* a[0 .. n-1] 为数值元素，非数值元素已跳过 */
    CommonAlg_FreeString((char*)a);
    a = NULL;
}
```

---

#### 2.3.7 `CommonAlg_JsonGetGroupAlloc` — 取二维数组第 index 组

**原型**

```c
int CommonAlg_JsonGetGroupAlloc(CommonAlg_JsonDocH doc, const char* key,
                                int32_t index, double** out, int32_t* out_count);
```

**功能**

读取文档根对象指定键的二维数组，返回第 `index` 组的库分配 `double` 副本数组。仅匹配根对象的直接键。**组内非数值元素填 `0.0`**，与 `CommonAlg_JsonGetArray` 的「跳过非数值」语义不同。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| `doc` | [in] | `CommonAlg_JsonDocH` | 有效文档句柄，不得为 `NULL`。 |
| `key` | [in] | `const char*` | 以 NUL 结尾的键名，不得为 `NULL`；仅匹配根对象的直接键。 |
| `index` | [in] | `int32_t` | 组下标，从 0 开始；负数返回 `ALGO_ERR_PARAM`，不小于数组长度时按空组处理并返回 `ALGO_ERR_EMPTY`。 |
| `out` | [out] | `double**` | 接收组数据首地址，不得为 `NULL`。组内非数值元素填 `0.0`。 |
| `out_count` | [out] | `int32_t*` | 接收组内元素个数，不得为 `NULL`；个数等于该 JSON 子数组长度。 |

参数数量 == 5。

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `ALGO_OK` | 0 | 读取完成，`*out` 与 `*out_count` 均已写入。 |
| `ALGO_ERR_NULL` | -1 | `doc`、`key`、`out`、`out_count` 任一为 `NULL`。 |
| `ALGO_ERR_PARAM` | -3 | `index < 0`。 |
| `ALGO_ERR_EMPTY` | -2 | 键不存在、值为 null、值不是数组、`index` 不小于数组长度，或该下标元素不是数组。 |
| `ALGO_ERR_MEM` | -4 | 分配 `double` 数组时 `malloc` 失败。 |
| `ALGO_ERR_EXCEPTION` | -99 | 读取过程中抛出其他 C++ 异常。 |

**内存所有权**

`*out` 由库内 `malloc` 分配，调用方必须用 `CommonAlg_FreeString` 释放。进入内部分配逻辑的失败路径将 `*out` 置 `NULL`、`*out_count` 置 0，调用方无需释放；参数求值阶段抛出异常时二者保持不变。

**调用示例**

```c
#include "CommonAlg_api.h"
#include "CommonAlg_Json.h"
#include "AlgoTypes.h"

double* row = NULL;
int32_t m = 0;
if (CommonAlg_JsonGetGroupAlloc(doc, "Coordinate 3D", 0, &row, &m) == ALGO_OK) {
    /* row[0 .. m-1]，组内非数值元素为 0.0 */
    CommonAlg_FreeString((char*)row);
    row = NULL;
}
```

---

#### 2.3.8 `CommonAlg_JsonGetArrayAtAlloc` — 取数组第 index 元素的一维数组

**原型**

```c
int CommonAlg_JsonGetArrayAtAlloc(CommonAlg_JsonDocH doc, const char* key,
                                  int32_t index, double** out, int32_t* out_count);
```

**功能**

读取文档根对象指定键的数组的第 `index` 个元素，返回该元素的一维 `double` 副本数组。仅匹配根对象的直接键。元素不是数组时视为空数组；数组中的非数值元素被跳过，不参与计数（与 `CommonAlg_JsonGetGroupAlloc` 的填 0 语义不同）。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| `doc` | [in] | `CommonAlg_JsonDocH` | 有效文档句柄，不得为 `NULL`。 |
| `key` | [in] | `const char*` | 以 NUL 结尾的键名，不得为 `NULL`；仅匹配根对象的直接键。 |
| `index` | [in] | `int32_t` | 元素下标，从 0 开始；负数返回 `ALGO_ERR_PARAM`，不小于数组长度时按空数组处理并返回 `ALGO_ERR_EMPTY`。 |
| `out` | [out] | `double**` | 接收一维数组首地址，不得为 `NULL`。 |
| `out_count` | [out] | `int32_t*` | 接收元素个数，不得为 `NULL`；仅统计数值元素。 |

参数数量 == 5。

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `ALGO_OK` | 0 | 读取完成，`*out` 与 `*out_count` 均已写入。 |
| `ALGO_ERR_NULL` | -1 | `doc`、`key`、`out`、`out_count` 任一为 `NULL`。 |
| `ALGO_ERR_PARAM` | -3 | `index < 0`。 |
| `ALGO_ERR_EMPTY` | -2 | 键不存在、值为 null、值不是数组、`index` 越界、该下标元素不是数组，或数值元素个数为 0。 |
| `ALGO_ERR_MEM` | -4 | 分配 `double` 数组时 `malloc` 失败。 |
| `ALGO_ERR_EXCEPTION` | -99 | 读取过程中抛出其他 C++ 异常。 |

**内存所有权**

`*out` 由库内 `malloc` 分配，调用方必须用 `CommonAlg_FreeString` 释放。进入内部分配逻辑的失败路径将 `*out` 置 `NULL`、`*out_count` 置 0，调用方无需释放；参数求值阶段抛出异常时二者保持不变。

**调用示例**

```c
#include "CommonAlg_api.h"
#include "CommonAlg_Json.h"
#include "AlgoTypes.h"

double* row = NULL;
int32_t m = 0;
if (CommonAlg_JsonGetArrayAtAlloc(doc, "rows", 3, &row, &m) == ALGO_OK) {
    /* row[0 .. m-1]，非数值元素已跳过 */
    CommonAlg_FreeString((char*)row);
    row = NULL;
}
```

---

#### 2.3.9 `CommonAlg_JsonRelease` — 释放 JSON 文档句柄

**原型**

```c
void CommonAlg_JsonRelease(CommonAlg_JsonDocH doc);
```

**功能**

释放 `CommonAlg_JsonLoad` 返回的文档句柄及其持有的整棵 JSON 树。传入 `NULL` 为空操作。调用后该句柄失效，由该文档派生的所有取值结果同时失效。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| `doc` | [in] | `CommonAlg_JsonDocH` | 由 `CommonAlg_JsonLoad` 成功返回且尚未释放的句柄；传入 `NULL` 为空操作。参数数量 == 1。 |

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `void` | — | 无返回值。 |

**内存所有权**

本函数释放库内 `new` 分配的文档对象；调用方不得再访问该句柄，对同一非 `NULL` 句柄重复调用属未定义行为。不得用 `CommonAlg_FreeString` 释放文档句柄。

**调用示例**

```c
#include "CommonAlg_Json.h"

CommonAlg_JsonDocH doc = NULL;
/* ... CommonAlg_JsonLoad 成功 ... */
CommonAlg_JsonRelease(doc);
doc = NULL;
CommonAlg_JsonRelease(NULL);   /* 空操作 */
```

---

### 2.4 `CommonAlg_Log.h`（4 个）

> 本组 4 个函数在 DLL 中导出为 **C++ 修饰符号**（以 `?` 开头），原因见 §5.1。供 C++ 模块（各算法 DLL 内部）使用；纯 C 宿主不可按未修饰名 `GetProcAddress`。`CommonAlg_LogSetFile` 签名含 `std::string`，已按 E8 去导出，属内部接口（见 §3.4）。

#### 2.4.1 `CommonAlg_LogSetLevel` — 设置全局最低输出级别

**原型**（C++ 声明，C++ 链接）

```cpp
void CommonAlg_LogSetLevel(CommonAlg_LogLevel level);
```

**功能**

设置全局最低输出级别：整数值低于该级别的日志被丢弃。枚举 `CommonAlg_LogLevel` 取值：`Trace = 0`、`Debug = 1`、`Info = 2`（默认）、`Warn = 3`、`Error = 4`、`Off = 5`（关闭全部）。判级由 `COMMONALG_LOG_AT` 宏在读到此级别后完成，本函数只更新全局级别。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| `level` | [in] | `CommonAlg_LogLevel` | 枚举值 `Trace = 0` 至 `Off = 5`；传入 `Off` 时丢弃全部日志。默认值 `Info = 2`。参数数量 == 1。 |

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `void` | — | 无返回值，无错误码。 |

**内存所有权**

不涉及内存分配或所有权转移。内部以原子写实现，多线程可随时调用。

**调用示例**

```cpp
#include "CommonAlg_Log.h"

CommonAlg_LogSetLevel(CommonAlg_LogLevel::Debug);
/* 量产可设为 Warn 降噪 */
```

---

#### 2.4.2 `CommonAlg_LogGetLevel` — 查询当前全局最低输出级别

**原型**（C++ 声明，C++ 链接）

```cpp
CommonAlg_LogLevel CommonAlg_LogGetLevel();
```

**功能**

返回当前全局最低输出级别，即最近一次 `CommonAlg_LogSetLevel` 设置的值。内部以原子读实现，可在日志热路径无锁调用。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| 无 | — | — | 参数数量 == 0。 |

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `CommonAlg_LogLevel` | `Trace = 0` 至 `Off = 5` | 未调用过 `SetLevel` 时返回 `Info = 2`；无错误码。 |

**内存所有权**

不涉及内存分配或所有权转移。

**调用示例**

```cpp
#include "CommonAlg_Log.h"

CommonAlg_LogLevel lv = CommonAlg_LogGetLevel();
if ((int)lv <= (int)CommonAlg_LogLevel::Debug) {
    /* 调试级日志处于开启状态 */
}
```

---

#### 2.4.3 `CommonAlg_LogCloseFile` — 关闭日志文件输出

**原型**（C++ 声明，C++ 链接）

```cpp
void CommonAlg_LogCloseFile();
```

**功能**

关闭当前日志文件输出并清空已记录的文件路径，之后仅向 `stderr` 输出日志。未设置日志文件时为空操作。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| 无 | — | — | 参数数量 == 0。 |

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `void` | — | 无返回值，无错误码。 |

**内存所有权**

关闭库内持有的 `FILE*`，调用方不得继续访问或释放该指针。内部由互斥量保护，可随时调用。

**调用示例**

```cpp
#include "CommonAlg_Log.h"

CommonAlg_LogCloseFile();
/* 之后日志只输出到 stderr */
```

---

#### 2.4.4 `CommonAlg_LogWrite` — 写一条日志

**原型**（C++ 声明，C++ 链接）

```cpp
void CommonAlg_LogWrite(CommonAlg_LogLevel level, const char* file, int line,
                        const char* fmt, ...);
```

**功能**

按固定格式拼接时间戳、级别标签、文件名与行号，再输出到 `stderr` 与已打开的日志文件。输出格式：`[2026-11-05 14:03:22.123][INFO ][文件:行] 消息`。本函数**不判级**，低于当前全局级别的丢弃由 `COMMONALG_LOG_AT` 宏完成；直接调用本函数会无条件写出。一般由 `LOG_INFO` 等宏转发，不直接调用。

**参数表**

| 参数 | 方向 | 类型 | 语义与约束 |
|---|---|---|---|
| `level` | [in] | `CommonAlg_LogLevel` | 决定输出中的定宽 5 字符级别标签。 |
| `file` | [in] | `const char*` | 源文件名，宏自动传 `__FILE__`；为 `NULL` 时输出字符 `?`，否则只保留最后一个路径分隔符之后的成分。 |
| `line` | [in] | `int` | 源行号，宏自动传 `__LINE__`。 |
| `fmt` | [in] | `const char*` | printf 风格格式串，以 NUL 结尾，不得为 `NULL`；可变参数的个数与类型须与格式串匹配，否则行为未定义。 |
| `...` | [in] | 可变参数 | 按 `fmt` 解释。 |

参数数量 ∈ [4, 可变]。

**返回值与错误码**

| 返回值 | 数值 | 触发条件 |
|---|---|---|
| `void` | — | 无返回值，无错误码。 |

**内存所有权**

不涉及内存分配，调用方无需释放任何资源。

**其他约束**：消息体经 `vsnprintf` 写入 2048 字节缓冲，最多保留 2047 字节，超出部分截断；整条日志经 `snprintf` 写入 2304 字节缓冲，最多保留 2303 字节，超出部分截断。内部互斥保证单条日志完整不交叉；写文件后立即 `fflush`。`stderr` 为 `NULL` 时跳过标准错误输出，仅写日志文件。

**调用示例**

```cpp
#include "CommonAlg_Log.h"

/* 推荐：用宏（先判级再格式化，零格式化开销） */
LOG_INFO("加载完成，共 %d 个文件", n);

/* 需要自定义级别包装时，可基于 COMMONALG_LOG_AT 实现 */
COMMONALG_LOG_AT(CommonAlg_LogLevel::Warn, "跳过早退：%s", reason);
```

---

## 3. 内部接口（不导出，33 个）

### 3.1 为什么不导出

内部函数不进入 DLL 导出表，原因由架构设计 §3.3 R1 与 §3.5 E4 / E8 决定：

- **R1（宿主边界）**：宿主 ↔ 能力层 DLL 边界只允许 `extern "C"` 函数 + `AlgoTypes.h` 中的 POD，禁止 C++ 修饰符号、禁止异常、禁止 STL / 第三方类型跨边界。
- **E4**：`JsonDoc` / `JsonValue` 持有 `nlohmann::json` 与 `std::string` / `std::vector`，签名含 STL，去导出并退为模块内部；跨 DLL 改走 `CommonAlg_Json*` 不透明句柄族 + `ALGO_ERR_*` 错误码。
- **E8**：`CommonAlg_FileUtil.h` 的 13 处 + `CommonAlg_Log.h` 的 `CommonAlg_LogSetFile` 1 处，签名含 `std::string` / `std::vector`，共 14 处全部去掉 `COMMONALG_EXPORT`（保留 C++ 签名供模块内部使用）。跨 DLL 实际用到的 3 个函数新增 `extern "C"` 版本：`ReadFileAlloc` / `WriteFileBytes` / `ExtensionAlloc`。

因此：内部函数只在 `CommonAlg.dll` 内部使用；上层 DLL 如需要相同能力，必须调用 §2 的 C ABI。

### 3.2 `FileUtil.cpp` 内部（15 个）

位于 `src/CommonAlg/CommonAlg_FileUtil.cpp`，声明见 `CommonAlg_FileUtil.h` 的 `extern "C"` 块之后。全部函数无共享状态，可多线程并发调用。

| 函数原型 | 功能 | 关键语义 |
|---|---|---|
| `bool EndsWith(const std::string& s, const std::string& suffix)` | 后缀匹配。 | 匿名命名空间；`s.size() >= suffix.size()` 且尾部 `compare` 为 0 时返回 true；区分大小写。 |
| `std::string NormalizeSeps(std::string p)` | 统一路径分隔符。 | 匿名命名空间；按值传入，把所有 `'\\'` 改为 `'/'`。 |
| `std::vector<std::string> CommonAlg_ListFiles(const std::string& folder, const std::string& ext)` | 列出目录下指定后缀的文件。 | 只枚举当前层，不递归子目录、不含目录项；`ext` 含点（如 `.dat`），空串 = 全部文件，区分大小写；`folder` 正斜杠 / 反斜杠均可，内部统一为 `'/'`；返回完整路径列表（`folder + "/" + 文件名`），按全路径排序；目录不存在返回空。 |
| `bool CommonAlg_ReadFile(const std::string& path, std::string& out)` | 读整个文件为字符串。 | 二进制读，不做编码转换；`fopen` 失败返回 false，`out` 保持调用前状态；成功时 `out` 被清空后追加全部字节。 |
| `bool CommonAlg_WriteFile(const std::string& path, const std::string& data)` | 覆盖写字符串到文件。 | 二进制写；父目录须已存在，不自动创建；`data` 为空时 `fwrite` 不调用，视为成功；返回 `fwrite` 字节数 == `data.size()`。 |
| `bool CommonAlg_AppendFile(const std::string& path, const std::string& data)` | 追加文本到文件。 | 二进制写（`fopen` 模式 `"ab"`）；文件不存在则创建，父目录须已存在。 |
| `bool CommonAlg_FileExists(const std::string& path)` | 判断普通文件是否存在。 | Windows 用 `GetFileAttributesA` 且排除目录位；其他平台用 `stat` + `S_ISREG`。 |
| `bool CommonAlg_DirExists(const std::string& path)` | 判断目录是否存在。 | Windows 用 `GetFileAttributesA` 且检查目录位；其他平台用 `stat` + `S_ISDIR`。 |
| `bool CommonAlg_MakeDir(const std::string& path)` | 创建目录（含多级父目录）。 | 递归创建父目录；已存在视为成功；空路径返回 false；Windows 用 `CreateDirectoryA`，其他平台用 `mkdir(path, 0755)`。 |
| `std::string CommonAlg_FileName(const std::string& path)` | 取文件名部分（含扩展名）。 | `"/a/b/c.dat"` → `"c.dat"`；先 `NormalizeSeps`，再取最后一个 `'/'` 之后的成分。 |
| `std::string CommonAlg_FileStem(const std::string& path)` | 取文件名主干。 | `"/a/b/c.dat"` → `"c"`；基于 `FileName`，取最后一个 `'.'` 之前的部分；前导点（`dot == 0`）不截断。 |
| `std::string CommonAlg_DirName(const std::string& path)` | 取目录部分。 | `"/a/b/c.dat"` → `"/a/b"`；不含末尾分隔符；无分隔符时返回空串。 |
| `std::string CommonAlg_Extension(const std::string& path)` | 取扩展名（含点）。 | `"/a/b/c.dat"` → `".dat"`；前导点（隐藏文件）不算扩展名；无扩展名返回空串。 |
| `std::string CommonAlg_JoinPath(const std::string& dir, const std::string& name)` | 拼接路径。 | 自动补 `'/'` 分隔符：`dir` 为空返回 `name`；`dir` 末字符为 `'/'` 或 `'\\'` 时直接拼接；不处理 `".."`，不规范化 `dir` 中既有分隔符。 |
| `std::string CommonAlg_ReplaceExtension(const std::string& path, const std::string& ext)` | 同名不同扩展名的路径。 | `"/a/b/c.dat" + ".xml"` → `"/a/b/c.xml"`；无扩展名或点在目录名里时直接追加 `ext`。 |

### 3.3 `Json.cpp` 内部（14 个）

位于 `src/CommonAlg/CommonAlg_Json.cpp`，编码转换与类声明见 `CommonAlg_Json.h` 的 `extern "C"` 块之后。

| 函数原型 | 功能 | 关键语义 |
|---|---|---|
| `bool CommonAlg_IsValidUtf8(const std::string& s)` | 判断字节串是否合法 UTF-8。 | 含多字节序列校验：`0xC2~0xDF` 后接 1 个续字节、`0xE0~0xEF` 后接 2 个、`0xF0~0xF4` 后接 3 个；`0xE0` 首续字节 ≥ `0xA0`、`0xF0` 首续字节 ≥ `0x90`；`0x80~0xC1` / `0xF5+` 非法；BOM 由调用方处理。 |
| `bool CommonAlg_GbkToUtf8(const std::string& gbk, std::string& utf8)` | GBK（Windows 936 码页）→ UTF-8。 | Windows 下用 `MultiByteToWideChar`(936) + `WideCharToMultiByte`(`CP_UTF8`) 两步转换；非 Windows 构建返回 false；失败时 `utf8` 保持原值。 |
| `bool CommonAlg_ToUtf8(const std::string& bytes, std::string& utf8)` | 自动检测编码并统一转 UTF-8。 | ① 前缀 `EF BB BF`（UTF-8 BOM）→ 去 BOM，剥离后不再检测剩余字节编码；② 合法 UTF-8 → 原样拷贝；③ 否则 → `GbkToUtf8`。 |
| `bool JsonDoc::load(const char* path)` | 加载并解析配置文件。 | 先 `CommonAlg_ReadFile` 读字节，再 `CommonAlg_ToUtf8` 归一，再 `nlohmann::json::parse`（异常关闭）；解析失败置 `root_` 为 `discarded`；返回 `!root_.is_discarded()`。 |
| `JsonValue JsonDoc::operator[](const char* key) const` | 取根对象的直接键对应的值视图。 | 根为 `discarded` 或非对象时返回空视图；`root_.find` 未命中返回空视图；命中返回指向节点的视图。 |
| `bool JsonValue::has() const` | 判断视图有效且值非 null。 | `j_ != nullptr && !j_->is_null()`。 |
| `double JsonValue::float_(double def = 0.0) const` | 取浮点值。 | 非视图或非 number 时返回 `def`（默认 `0.0`），否则 `get<double>()`。 |
| `std::string JsonValue::string_(const std::string& def = "") const` | 取字符串值。 | 非视图或类型不符返回 `def`（默认空串），否则 `get<std::string>()`。 |
| `std::vector<double> JsonValue::array() const` | 取一维数值数组。 | 非数组返回空；**跳过非数值元素**（不填 0，避免在几何 / 测量数据中把解析错误伪装成真实值）。 |
| `std::vector<double> JsonValue::group(int idx) const` | 取二维数组第 `idx` 组。 | `idx < 0` 或越界、元素非数组时返回空；组内非数值元素**填 `0.0`**（与 `array()` 语义不同，用于保持二维表列对齐）。 |
| `JsonValue JsonValue::at(size_t i) const` | 取数组第 `i` 个元素的值视图。 | 非数组或 `i >= size()` 返回空视图。 |
| `size_t JsonValue::size() const` | 取数组元素个数。 | 非数组返回 0。 |
| `CommonAlg_JsonDocImpl* ToImpl(CommonAlg_JsonDocH h)` | 句柄转内部实现指针。 | 匿名命名空间；`return h;`——`CommonAlg_JsonDocH` 即 `CommonAlg_JsonDocImpl*`（不透明指针直接转换）。 |
| `int AllocDoubleArray(const std::vector<double>& src, double** out, int32_t* out_count)` | 分配 `double` 副本数组。 | 匿名命名空间；`out` / `out_count` 为 `NULL` → `ALGO_ERR_NULL`；入口置 `*out = NULL`、`*out_count = 0`；`src` 空 → `ALGO_ERR_EMPTY`；`malloc` 失败 → `ALGO_ERR_MEM`；成功时 `memcpy` 并写入元素个数，返回 `ALGO_OK`。 |

### 3.4 `Log.cpp` 内部（4 个）

位于 `src/CommonAlg/CommonAlg_Log.cpp`，均在匿名命名空间内。

| 函数原型 | 功能 | 关键语义 |
|---|---|---|
| `const char* LevelName(CommonAlg_LogLevel lv)` | 级别转定宽 5 字符标签。 | `TRACE` / `DEBUG` / `INFO ` / `WARN ` / `ERROR`，`default` 返回 `OFF  `；定宽保证日志列对齐，便于 grep。 |
| `void NowStamp(char* buf, size_t cap)` | 生成当前本地时间戳。 | 格式 `"2026-11-05 14:03:22.123"`：`system_clock::now()` 取秒与毫秒，`localtime_s`（Windows）/ `localtime_r`（其他）转本地时间，`snprintf` 写入 `buf`。 |
| `const char* ShortFile(const char* path)` | 取源文件名（去目录）。 | `path == NULL` 返回 `"?"`；否则只保留最后一个 `'/'` 或 `'\\'` 之后的成分。 |
| `bool CommonAlg_LogSetFile(const std::string& path)` | 设置日志文件路径。 | 签名含 `std::string`，按 E8 去导出，仅模块内部使用；调用即先关闭旧文件再打开新文件（追加写 `"ab"`）；`path` 为空串时关闭文件输出并返回 true；新文件打不开返回 false（此时旧文件输出也已关闭，之后仅 `stderr`）；目录须已存在，库不代建；Windows 下 `path` 按 ANSI（936 / GBK）码页解释；内部互斥保护，线程安全。 |

### 3.5 调用链（内部函数如何被导出接口调用）

| 导出接口 | 内部调用链 |
|---|---|
| `CommonAlg_ReadFileAlloc` | → `CommonAlg_ReadFile` → `fopen` / `fread` → `malloc` + `memcpy` + 末尾 NUL |
| `CommonAlg_WriteFileBytes` | → `std::string(data, len)` → `CommonAlg_WriteFile` → `fopen` / `fwrite` |
| `CommonAlg_ExtensionAlloc` | → `CommonAlg_Extension` → `CommonAlg_FileName` → `NormalizeSeps` → `malloc` + `memcpy` |
| `CommonAlg_JsonLoad` | → `new CommonAlg_JsonDocImpl` → `JsonDoc::load` → `CommonAlg_ReadFile` + `CommonAlg_ToUtf8`（→ `CommonAlg_IsValidUtf8` / `CommonAlg_GbkToUtf8`）→ `nlohmann::json::parse` |
| `CommonAlg_JsonHas` | → `ToImpl` → `JsonDoc::operator[]` → `JsonValue::has` |
| `CommonAlg_JsonGetDouble` | → `ToImpl` → `JsonDoc::operator[]` → `JsonValue::has` + `JsonValue::float_` |
| `CommonAlg_JsonGetInt` | → `ToImpl` → `JsonDoc::operator[]` → `JsonValue::has` + `JsonValue::float_` → `(int32_t)` 截断 |
| `CommonAlg_JsonGetStringAlloc` | → `ToImpl` → `JsonDoc::operator[]` → `JsonValue::has` + `JsonValue::string_` → `malloc` + `memcpy` |
| `CommonAlg_JsonGetArray` | → `ToImpl` → `JsonDoc::operator[]` → `JsonValue::array` → `AllocDoubleArray` |
| `CommonAlg_JsonGetGroupAlloc` | → `ToImpl` → `JsonDoc::operator[]` → `JsonValue::group` → `AllocDoubleArray` |
| `CommonAlg_JsonGetArrayAtAlloc` | → `ToImpl` → `JsonDoc::operator[]` → `JsonValue::at` → `JsonValue::array` → `AllocDoubleArray` |
| `CommonAlg_JsonRelease` | → `ToImpl` → `delete`（`NULL` 安全） |
| `CommonAlg_LogWrite` | → `NowStamp` + `LevelName` + `ShortFile` → `vsnprintf` / `snprintf` → 互斥锁 → `fputs(stderr)` + `fputs(g_file)` + `fflush` |
| `COMMONALG_LOG_AT` 宏 | → `CommonAlg_LogGetLevel` 判级 → `CommonAlg_LogWrite`（自动填 `__FILE__` / `__LINE__`） |
| `CommonAlg_LogCloseFile` | → 互斥锁 → `fclose(g_file)` + 清空 `g_filePath` |

---

## 4. 使用说明（典型场景）

### 4.1 场景 A：读配置文件取数值 / 字符串 / 数组

典型流程：`CommonAlg_JsonLoad` → `CommonAlg_JsonGet*` → `CommonAlg_JsonRelease`。字符串与数组用 `CommonAlg_FreeString` 释放。

```c
#include "CommonAlg_api.h"
#include "CommonAlg_Json.h"
#include "AlgoTypes.h"

int ReadConfig(const char* path)
{
    CommonAlg_JsonDocH doc = NULL;
    int rc = CommonAlg_JsonLoad(path, &doc);
    if (rc != ALGO_OK) {
        return rc;              /* doc 为 NULL，无需释放 */
    }

    double scale = 1.0;
    rc = CommonAlg_JsonGetDouble(doc, "scale", &scale);
    if (rc != ALGO_OK) {
        CommonAlg_JsonRelease(doc);
        return rc;
    }

    int32_t pulses = 0;
    rc = CommonAlg_JsonGetInt(doc, "scanpulses", &pulses);
    if (rc != ALGO_OK) {
        CommonAlg_JsonRelease(doc);
        return rc;
    }

    char* lens = NULL;
    rc = CommonAlg_JsonGetStringAlloc(doc, "LensRatio", &lens);
    if (rc == ALGO_OK) {
        /* 使用 lens（UTF-8 文本） */
        CommonAlg_FreeString(lens);
        lens = NULL;
    }

    double* xyz = NULL;
    int32_t count = 0;
    rc = CommonAlg_JsonGetArray(doc, "scaleXYZ", &xyz, &count);
    if (rc == ALGO_OK) {
        for (int32_t i = 0; i < count; ++i) {
            (void)xyz[i];
        }
        CommonAlg_FreeString((char*)xyz);
        xyz = NULL;
    }

    CommonAlg_JsonRelease(doc); /* 句柄与所有派生结果同时失效 */
    doc = NULL;
    return ALGO_OK;
}
```

要点：文档句柄与字符串 / 数组副本是两套独立的释放路径，不能混用释放器；`CommonAlg_JsonRelease` 之后不得再使用该文档派生的任何取值结果。

### 4.2 场景 B：文件读写

典型流程：`CommonAlg_ReadFileAlloc` → 处理 → `CommonAlg_WriteFileBytes` → `CommonAlg_FreeString`。

```c
#include "CommonAlg_api.h"
#include "CommonAlg_FileUtil.h"
#include "AlgoTypes.h"

int CopyWithNulTrim(const char* src, const char* dst)
{
    char* buf = NULL;
    int32_t len = 0;
    int rc = CommonAlg_ReadFileAlloc(src, &buf, &len);
    if (rc != ALGO_OK) {
        return rc;              /* buf == NULL，len == 0 */
    }

    /* 处理：以有效长度 len 为准，内嵌 NUL 不截断 */
    int32_t out_len = len;
    while (out_len > 0 && buf[out_len - 1] == '\0') {
        --out_len;
    }

    rc = CommonAlg_WriteFileBytes(dst, buf, out_len);

    CommonAlg_FreeString(buf);  /* 无论写入成功与否都要释放 */
    buf = NULL;
    return rc;
}
```

要点：`*out_len` 是有效字节数，不以结尾 NUL 判定长度；空文件读入后仍分配 1 字节，必须释放；`WriteFileBytes` 不创建父目录，由调用方保证目录已存在。

### 4.3 场景 C：日志（C++ 模块）

日志接口为 C++ 链接，供各 C++ 算法 DLL 内部使用。典型流程：可选 `CommonAlg_LogSetFile` → `CommonAlg_LogSetLevel` → `LOG_INFO` 等宏 → `CommonAlg_LogCloseFile`。

```cpp
#include "CommonAlg_Log.h"

void RunJob()
{
    /* 可选：同时写文件；目录须已存在，空串表示关闭文件输出 */
    CommonAlg_LogSetFile("D:/logs/app.log");

    /* 设置全局最低输出级别（默认 Info=2） */
    CommonAlg_LogSetLevel(CommonAlg_LogLevel::Info);

    int n = 3;
    LOG_TRACE("逐帧跟踪：%d", n);        /* 低于 Info，被宏丢弃，零格式化开销 */
    LOG_INFO("加载完成，共 %d 个文件", n);
    LOG_WARN("跳过早退：%s", "no data");
    LOG_ERROR("打开失败：%s", "missing.dat");

    /* 若项目已引入 glog/spdlog/Qt，改用带模块前缀的别名避免宏名冲突 */
    CALG_LOG_INFO("hello");

    /* 结束时关闭文件输出，之后仅 stderr */
    CommonAlg_LogCloseFile();
}
```

要点：宏先判级再格式化，低于当前级别的日志不产生 `vsnprintf` 开销；`CommonAlg_LogWrite` 本身不判级，直接调用会无条件写出；`CommonAlg_LogSetFile` 未导出（内部接口），跨 DLL 无法调用。

### 4.4 错误处理惯例

1. **检查每个返回码**：所有返回 `int` 的接口只以 `rc == ALGO_OK` 为成功，分别处理 `ALGO_ERR_NULL` / `ALGO_ERR_PARAM` / `ALGO_ERR_EMPTY` / `ALGO_ERR_MEM` / `ALGO_ERR_EXCEPTION`。
2. **失败时不使用输出**：`ALGO_ERR_NULL` / `ALGO_ERR_PARAM` 时多数接口的输出保持入口前的原值；`ALGO_ERR_EMPTY` / `ALGO_ERR_MEM` / `ALGO_ERR_EXCEPTION` 时将输出置 `NULL` / `0`。不要在失败分支读取输出。
3. **不重复释放**：同一非 `NULL` 指针只释放一次；释放后立即把变量置 `NULL`。文档句柄用 `CommonAlg_JsonRelease`，`malloc` 缓冲用 `CommonAlg_FreeString`，两者不能互换。
4. **分配与释放在同一 CRT**：禁止跨 DLL 用宿主的 `free` / `delete` 释放本模块分配的缓冲。
5. **路径编码**：Windows 下传 GBK 字节路径；`CommonAlg_JsonLoad` 内部已集成编码归一，配置文件可为 UTF-8 BOM / UTF-8 / GBK。

---

## 5. ABI 与边界说明

### 5.1 4 个 C++ 修饰的日志函数

`output/CommonAlg.dll` 的导出表中有 4 个以 `?` 开头的 C++ 修饰符号：

| 导出名 | 对应函数 |
|---|---|
| `?CommonAlg_LogSetLevel@@YAXW4CommonAlg_LogLevel@@@Z` | `CommonAlg_LogSetLevel` |
| `?CommonAlg_LogGetLevel@@YA?AW4CommonAlg_LogLevel@@XZ` | `CommonAlg_LogGetLevel` |
| `?CommonAlg_LogCloseFile@@YAXXZ` | `CommonAlg_LogCloseFile` |
| `?CommonAlg_LogWrite@@YAXW4CommonAlg_LogLevel@@PEBDH1ZZ` | `CommonAlg_LogWrite` |

**为何 C 宿主不可直接 `GetProcAddress`**：`CommonAlg_Log.h` 未用 `extern "C"` 包裹，且参数 / 返回值含 C++ `enum class CommonAlg_LogLevel`。C 编译器无法包含该头文件，按未修饰名（`CommonAlg_LogSetLevel` 等）调用 `GetProcAddress` 会失败，必须用表中的完整修饰名，且调用方需自行匹配 C++ 调用约定与枚举布局。这 4 个函数属架构设计 §3.5 E8 例外登记范畴：E8 处置把含 `std::string` 的 `CommonAlg_LogSetFile` 去导出，其余日志函数保留导出，供 C++ 模块使用。

**供谁使用**：各 C++ 算法 DLL（`Image2DAlg` / `Point3DAlg` / `BusinessAlg`）在链接期通过导入库使用，或从 C++ 侧按修饰名动态获取。纯 C 宿主如需日志能力，应使用自身日志系统，不直接调用这 4 个函数。

其余 15 个导出为纯 C 符号，导出名与声明名完全一致，可由 C / C++ 宿主按未修饰名 `GetProcAddress` 或链接导入库使用。

### 5.2 线程安全口径

| 类别 | 口径 |
|---|---|
| 日志 | 级别用 `std::atomic<int>` 存储，`LogSetLevel` 原子写、`LogGetLevel` 无锁原子读（热路径不抢互斥量）；`g_file` / `g_filePath` 与写操作由 `std::mutex` 保护，单条日志完整不交叉；`CommonAlg_LogSetFile` / `CommonAlg_LogCloseFile` 均持锁，可随时多线程调用；写文件后立即 `fflush`。 |
| 其他导出函数 | 无共享可变状态，可多线程并发调用。`JsonDoc` / `JsonValue` 视图为只读，生命周期同文档；每个文档句柄独立，多线程使用不同句柄互不干扰。 |
| 路径 / 文件 C++ 内部函数 | 无共享状态，可多线程并发调用（头文件注释明确）。 |

### 5.3 与设计文档的关系

| 文档 | 定位 | 与本文的关系 |
|---|---|---|
| `docs/架构设计.md` | 设计源头。§3.3 R1 / R8 定义边界与依赖方向；§3.4 定义同构建矩阵与握手；§3.5 E4 / E8 登记 STL 导出去除与 C ABI 新增；§5.8 列出 CommonAlg 接口族与状态。 | 本文的边界口径、错误码来源、导出例外理由均以该文档为依据；架构设计变更时以该文档为准同步本文。 |
| `docs/接口文档.md` | 全项目接口总览。§4.1～§4.3 描述内部 C++ 接口族，§4.4 给出 C ABI 签名一览与逐项说明。 | 本文是 CommonAlg 模块的**详细接口说明**：对 §4.4 的 19 个导出接口逐条补全原型、参数表、错误码、内存所有权与完整示例，并覆盖 §4.1～§4.3 的内部实现接口与调用链。两者语义一致，不互相替代。 |
| `src/CommonAlg/include/*.h` | 接口权威声明与注释。 | 本文 §2 的语义逐条取自头文件注释；注释与实现不一致时以头文件注释为准。 |

---

## 附录：接口速查表

| # | 接口 | 头文件 | 返回类型 | 输出释放器 |
|---|---|---|---|---|
| 1 | `CommonAlg_GetAbiVersion` | api.h | `uint32_t` | — |
| 2 | `CommonAlg_GetBuildInfo` | api.h | `const char*` | 静态存储，不释放 |
| 3 | `CommonAlg_FreeString` | api.h | `void` | — |
| 4 | `CommonAlg_ReadFileAlloc` | FileUtil.h | `int` | `CommonAlg_FreeString` |
| 5 | `CommonAlg_WriteFileBytes` | FileUtil.h | `int` | — |
| 6 | `CommonAlg_ExtensionAlloc` | FileUtil.h | `int` | `CommonAlg_FreeString` |
| 7 | `CommonAlg_JsonLoad` | Json.h | `int` | `CommonAlg_JsonRelease` |
| 8 | `CommonAlg_JsonHas` | Json.h | `int` | — |
| 9 | `CommonAlg_JsonGetDouble` | Json.h | `int` | — |
| 10 | `CommonAlg_JsonGetInt` | Json.h | `int` | — |
| 11 | `CommonAlg_JsonGetStringAlloc` | Json.h | `int` | `CommonAlg_FreeString` |
| 12 | `CommonAlg_JsonGetArray` | Json.h | `int` | `CommonAlg_FreeString` |
| 13 | `CommonAlg_JsonGetGroupAlloc` | Json.h | `int` | `CommonAlg_FreeString` |
| 14 | `CommonAlg_JsonGetArrayAtAlloc` | Json.h | `int` | `CommonAlg_FreeString` |
| 15 | `CommonAlg_JsonRelease` | Json.h | `void` | — |
| 16 | `CommonAlg_LogSetLevel` | Log.h | `void` | — |
| 17 | `CommonAlg_LogGetLevel` | Log.h | `CommonAlg_LogLevel` | — |
| 18 | `CommonAlg_LogCloseFile` | Log.h | `void` | — |
| 19 | `CommonAlg_LogWrite` | Log.h | `void` | — |
