@echo off
rem ============================================================================
rem PCL 1.15.1 本地恢复脚本
rem
rem PCL 1.15.1 AllInOne 的二进制（2.3 GB，1029 个 LFS 对象）不入库，
rem 本脚本从已安装的 PCL 1.15.1 目录拷回 third/PCL-1.15.1，供本机编译使用。
rem
rem 前置条件：已用官方安装包 PCL-1.15.1-AllInOne-msvc2022-win64.exe
rem           静默安装到 D:\PCL-1.15.1（约 2.2 GB）。
rem           若安装在别处，修改下面的 PCL_SRC 变量。
rem ============================================================================
setlocal
set PCL_SRC=D:\PCL-1.15.1
set PCL_DST=%~dp0..\third\PCL-1.15.1

if not exist "%PCL_SRC%\cmake\PCLConfig.cmake" (
    echo [ERROR] 找不到 PCL 1.15.1 安装：%PCL_SRC%
    echo         请先安装官方 AllInOne 包，或修改本脚本的 PCL_SRC。
    exit /b 1
)

if exist "%PCL_DST%\cmake\PCLConfig.cmake" (
    echo [SKIP] third/PCL-1.15.1 已存在且完整，无需重复拷贝。
    exit /b 0
)

echo [INFO] 从 %PCL_SRC% 拷贝到 %PCL_DST% （约 2.3 GB，需几分钟）...
if not exist "%~dp0..\third" mkdir "%~dp0..\third"
xcopy "%PCL_SRC%\*" "%PCL_DST%\" /E /I /H /Q /Y
if errorlevel 1 (
    echo [ERROR] 拷贝失败。
    exit /b 1
)

echo [OK] PCL 1.15.1 已就位：%PCL_DST%
echo       该目录已被 .gitignore 忽略，不会进入 git。
endlocal
