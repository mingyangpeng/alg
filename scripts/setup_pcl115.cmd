@echo off
rem ============================================================================
rem PCL 1.15.1 完整性检查脚本
rem
rem PCL 1.15.1 现在以解压后的散文件目录 third/PCL-1.15.1/ 入库（Git LFS 承载
rem 其中的 .lib/.dll/.exe/.chm/.pcd/proj.db，其余头文件走普通 git）。clone 后
rem 先执行 git lfs pull 拉取二进制对象，再运行本脚本检查目录是否完整。
rem
rem 目录缺失时才回退到本机安装目录 D:\PCL-1.15.1 拷贝一份。
rem ============================================================================
setlocal
set PCL_ROOT=%~dp0..
set PCL_DST=%PCL_ROOT%\third\PCL-1.15.1
set PCL_INSTALLED=D:\PCL-1.15.1

if exist "%PCL_DST%\cmake\PCLConfig.cmake" (
    echo [OK] third/PCL-1.15.1 已就位：%PCL_DST%
    exit /b 0
)

if exist "%PCL_INSTALLED%\cmake\PCLConfig.cmake" (
    echo [INFO] 仓库内目录缺失，从本机安装目录拷贝 %PCL_INSTALLED% -^> %PCL_DST% ...
    xcopy "%PCL_INSTALLED%\*" "%PCL_DST%\" /E /I /H /Q /Y
    if errorlevel 1 (
        echo [ERROR] 拷贝失败。
        exit /b 1
    )
    echo [OK] PCL 1.15.1 已从安装目录恢复：%PCL_DST%
    exit /b 0
)

echo [ERROR] 找不到 PCL 1.15.1：
echo         仓库目录: %PCL_DST%
echo         安装目录: %PCL_INSTALLED%
echo         请在仓库内执行 git lfs pull 拉取 third/PCL-1.15.1 下的二进制，
echo         或安装官方 PCL-1.15.1-AllInOne-msvc2022-win64.exe 到 %PCL_INSTALLED%。
exit /b 1