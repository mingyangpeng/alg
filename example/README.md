# 算子调用示例与接口自检（example）

本目录提供**可直接运行的示例程序**，用途有二：

1. **演示**：展示各层对外 C API 的调用方式（构造输入、调用算子、释放输出）。
2. **自检**：每个示例运行时逐算子打印 `[PASS]` / `[FAIL]`，末尾给出汇总，**退出码 0 = 全部通过**。这样不用调试器就能确认算子功能是否正常。

示例全部**自带数据**（内存构造或临时文件），不依赖任何外部图片/点云素材，运行后清理临时文件。

## 三个示例

| 可执行文件 | 覆盖 | 说明 |
|---|---|---|
| `example_core.exe` | 通用层 CommonAlg + 数据层 MathCore/MathOptim | 通用接口与数学底座纯函数 |
| `example_image2d.exe` | 能力层 Image2DAlg | 灰度/二值化/模糊/缩放/边缘等 2D 算子 |
| `example_point3d.exe` | 能力层 Point3DAlg | 加载/保存/滤波/变换/量测/拟合等 3D 算子 |

每个示例只依赖对外 `*_api.h` 与 `AlgoTypes.h`，与宿主接入方式无关。

## 构建

示例随主工程一起构建（顶层 `src/CMakeLists.txt` 的 `ALG_BUILD_EXAMPLES` 默认 `ON`）：

```bat
cmake -S src -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
```

也可以**单独构建**示例（会自动把主工程作为子目录构建出 6 个 DLL）：

```bat
cmake -S example -B build_example -G "Visual Studio 17 2022" -A x64
cmake --build build_example --config Release
```

不需要示例时，主工程配置加 `-DALG_BUILD_EXAMPLES=OFF` 即可。

## 运行

可执行文件输出到仓库根 `output/`（与主工程 DLL 同目录，运行时能直接找到依赖）：

```bat
cd output
example_core.exe
example_image2d.exe
example_point3d.exe
```

每个程序末尾打印形如 `[Point3DAlg] 28 checks, 0 failed`。看到 `0 failed` 即表示该层算子自检通过；若有 `[FAIL]` 行，行尾带源文件与行号，据此定位。

## 约定

- 示例调用的是**对外 C API**，不是内部 C++ Core；因此它们同时验证 ABI 契约、参数布局与算法结果。
- 断言检查稳定属性（尺寸、通道、点数、值域、已知解析解的残差），用容差比较浮点数，避免依赖具体实现的数值细节。
- 每个示例独立 `main`，可单独运行；失败返回非 0，便于脚本化批量执行。
