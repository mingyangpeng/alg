@echo off
rem ============================================================================
rem PCL 1.15.1 本地恢复脚本
rem
rem PCL 1.15.1 以单个归档 third/PCL-1.15.1.tar.gz（449 MB，Git LFS）
rem 入库，解压后的散文件目录 third/PCL-1.15.1/ 不入库。
rem 本脚本优先从归档解压；归档缺失时回退到本机安装目录 D:\PCL-1.15.1。
rem ============================================================================
setlocal
set PCL_ROOT=%~dp0..
set PCL_ARCHIVE=%PCL_ROOT%\third\PCL-1.15.1.tar.gz
set PCL_DST=%PCL_ROOT%\third\PCL-1.15.1
set PCL_INSTALLED=D:\PCL-1.15.1

if exist "%PCL_DST%\cmake\PCLConfig.cmake" (
    echo [SKIP] third/PCL-1.15.1 已存在且完整，无需恢复。
    exit /b 0
)

if exist "%PCL_ARCHIVE%" (
    echo [INFO] 从归档解压到 %PCL_DST% （449 MB，需几十秒）...
    if not exist "%PCL_ROOT%\third" mkdir "%PCL_ROOT%\third"
    tar -xzf "%PCL_ARCHIVE%" -C "%PCL_ROOT%\third"
    if errorlevel 1 (
        echo [ERROR] 归档解压失败。
        exit /b 1
    )
    echo [OK] PCL 1.15.1 已从归档恢复：%PCL_DST%
    exit /b 0
)

if exist "%PCL_INSTALLED%\cmake\PCLConfig.cmake" (
    echo [INFO] 归档不存在，从本机安装目录拷贝 %PCL_INSTALLED% -^> %PCL_DST% ...
    xcopy "%PCL_INSTALLED%\*" "%PCL_DST%\" /E /I /H /Q /Y
    if errorlevel 1 (
        echo [ERROR] 拷贝失败。
        exit /b 1
    )
    echo [OK] PCL 1.15.1 已从安装目录恢复：%PCL_DST%
    exit /b 0
)

echo [ERROR] 找不到 PCL 1.15.1 归档或安装目录：
echo         归档: %PCL_ARCHIVE%
echo         安装: %PCL_INSTALLED%
echo         请先 git lfs pull 拉取归档，或安装官方 AllInOne 包。
exit /b 1
