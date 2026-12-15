@echo off
setlocal enabledelayedexpansion
rem ============================================================
rem  Point3DAlg one-shot verification (read-only).
rem  Usage:  scripts\verify_point3d.cmd [build_dir]   (default: build)
rem  Checks: artifacts / dumpbin exports / dumpbin dependents /
rem          delivery checklist / version sync
rem  Note: test targets are no longer built; test exe and ctest checks are SKIP.
rem  ASCII-only on purpose: cmd reads this file in the OEM codepage,
rem  non-ASCII bytes desync the parser (see verify_image2d.cmd notes).
rem  Rules learned the hard way (keep them):
rem    - no bare ')' inside echo text within ( ) blocks
rem    - never use plain `find` (MSYS GNU find shadows it under Git Bash)
rem    - no pipes inside for /f
rem    - %ProgramFiles(x86)% only via !...! at statement level
rem ============================================================

for %%I in ("%~dp0..") do set "ROOT=%%~fI"
cd /d "%ROOT%"
set "BUILDDIR=%~1"
if "%BUILDDIR%"=="" set "BUILDDIR=build"
rem Build artifacts land in <repo>\output: CMake sets RUNTIME_OUTPUT_DIRECTORY to
rem ${CMAKE_SOURCE_DIR}/../output (repo root) for every config, so Debug AND Release
rem both write there -- do not append output\Release.
set "OUT=%ROOT%\output"
set "TMPD=%TEMP%\verify_point3d"
if not exist "%TMPD%" mkdir "%TMPD%" >nul 2>&1

set "FAILED=0"
echo.
echo ============================================================
echo  ROOT = %ROOT%
echo  OUT  = %OUT%
echo  TMP  = %TMPD%
echo ============================================================

echo.
echo [0] artifacts
if exist "%OUT%\Point3DAlg.dll" (echo     OK   Point3DAlg.dll) else (echo     MISS Point3DAlg.dll & set "FAILED=1")
if exist "%OUT%\Shapely3DCore.dll" (echo     OK   Shapely3DCore.dll) else (echo     MISS Shapely3DCore.dll & set "FAILED=1")
if exist "%OUT%\CommonAlg.dll" (echo     OK   CommonAlg.dll) else (echo     MISS CommonAlg.dll & set "FAILED=1")
if exist "%OUT%\opencv_world440.dll" (echo     OK   opencv_world440.dll) else (echo     MISS opencv_world440.dll & set "FAILED=1")

rem ------------------------------------------------------------
echo.
echo [1] test exe
echo     SKIP - Point3DAlg_test.exe is no longer built (tests removed from build)

rem ------------------------------------------------------------
:exports
echo.
echo [2] dumpbin /exports
set "DUMPBIN="
where dumpbin >nul 2>&1 && for /f "delims=" %%i in ('where dumpbin') do if not defined DUMPBIN set "DUMPBIN=%%i"
if not defined DUMPBIN set "VSWHERE=!ProgramFiles(x86)!\Microsoft Visual Studio\Installer\vswhere.exe"
if not defined DUMPBIN if exist "!VSWHERE!" for /f "usebackq delims=" %%i in (`"!VSWHERE!" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath 2^>nul`) do set "VSPATH=%%i"
if not defined DUMPBIN if defined VSPATH for /d %%d in ("!VSPATH!\VC\Tools\MSVC\*") do if exist "%%d\bin\Hostx64\x64\dumpbin.exe" set "DUMPBIN=%%d\bin\Hostx64\x64\dumpbin.exe"
if not defined DUMPBIN (
    echo     SKIP - dumpbin not found
    set "FAILED=1"
    goto :dependents
)
echo     dumpbin = !DUMPBIN!
rem dumpbin output can come back truncated under this environment (observed
rem twice: exact same byte cut, missing the tail of the export table). Detect
rem the Summary trailer and retry; a full dump always ends with a Summary.
set "TRY=0"
:dump_exports
set /a TRY+=1
"!DUMPBIN!" /nologo /exports "%OUT%\Point3DAlg.dll" > "%TMPD%\exports.txt" 2>&1
findstr /c:" Summary" "%TMPD%\exports.txt" >nul 2>&1
if errorlevel 1 if !TRY! LSS 3 (
    ping -n 2 127.0.0.1 >nul
    goto :dump_exports
)
set "MISSING="
for %%s in (Point3DAlg_Cleanup Point3DAlg_CloudToHeightMap Point3DAlg_ComputeFeature Point3DAlg_CreateSickReader Point3DAlg_DepthImageToCloud Point3DAlg_DepthToCloud Point3DAlg_DetectKeypoints Point3DAlg_DrawFovBoxes Point3DAlg_EstimateNormals Point3DAlg_ExtractCloud Point3DAlg_FilterCloud Point3DAlg_FitModel Point3DAlg_FreeBuffer Point3DAlg_FreeCloud Point3DAlg_FreeClouds Point3DAlg_FreeDepthImage Point3DAlg_FreeHeightMap Point3DAlg_FreeMesh Point3DAlg_FreeSearchResult Point3DAlg_FreeSickReader Point3DAlg_GetAbiVersion Point3DAlg_GetBuildInfo Point3DAlg_GetFovBoxes Point3DAlg_GetSickInfo Point3DAlg_GetSickIntensity Point3DAlg_GetSickRaw Point3DAlg_GetSickRowY Point3DAlg_GetVersion Point3DAlg_HeightMapToCloud Point3DAlg_Init Point3DAlg_KnnSearch Point3DAlg_LoadCloud Point3DAlg_LoadDepthImage Point3DAlg_LoadRawInto Point3DAlg_LoadSickConfig Point3DAlg_MeasureCircleRoundness Point3DAlg_MeasureCloud Point3DAlg_MeasureCylinderForm Point3DAlg_MeasurePointToMeshSignedDistance Point3DAlg_MeasurePositionDeviation Point3DAlg_MeshOp Point3DAlg_OctreeBoxSearch Point3DAlg_OctreeChangeDetection Point3DAlg_OctreeVoxelSearch Point3DAlg_PlaneResiduals Point3DAlg_RadiusSearch Point3DAlg_ReadSickCloud Point3DAlg_ReconstructSurface Point3DAlg_RegistApplyTransform Point3DAlg_RegistEstimateSpacing Point3DAlg_RegistFormatFlat Point3DAlg_RegistIsIdentity Point3DAlg_RegistLoadTransform Point3DAlg_RegistParamsInit Point3DAlg_RegistParseTransformText Point3DAlg_RegistReset Point3DAlg_RegistRotate Point3DAlg_RegistRotateAround Point3DAlg_RegistRun Point3DAlg_RegistSaveTransform Point3DAlg_RegistSaveTransformFlat Point3DAlg_RegistSessionInit Point3DAlg_RegistSetStrategy Point3DAlg_RegistStrategyName Point3DAlg_RegistTranslate Point3DAlg_SaveCloud Point3DAlg_SaveCloudEx Point3DAlg_SaveDepth Point3DAlg_SaveDepthView Point3DAlg_SegmentCloud Point3DAlg_StitchQuality Point3DAlg_ThicknessMap Point3DAlg_TransformCloud) do (
    findstr /c:"%%s" "%TMPD%\exports.txt" >nul 2>&1
    if errorlevel 1 (set "MISSING=!MISSING! %%s") else (echo     OK   %%s)
)
if defined MISSING (
    echo     MISSING:!MISSING!
    set "FAILED=1"
)

rem ------------------------------------------------------------
:dependents
echo.
echo [3] dumpbin /dependents
if not defined DUMPBIN (
    echo     SKIP - dumpbin not found
    goto :ctest
)
rem /dependents has produced a 0-byte file before: retry while empty (max 3).
set "TRY=0"
:dump_dependents
set /a TRY+=1
"!DUMPBIN!" /nologo /dependents "%OUT%\Point3DAlg.dll" > "%TMPD%\dependents.txt" 2>&1
for %%A in ("%TMPD%\dependents.txt") do set "DSZ=%%~zA"
if "!DSZ!"=="0" if !TRY! LSS 3 (ping -n 2 127.0.0.1 >nul & goto :dump_dependents)
for %%d in (CommonAlg.dll Shapely3DCore.dll opencv_world440.dll pcl_common.dll) do (
    findstr /i /c:"%%d" "%TMPD%\dependents.txt" >nul 2>&1
    if errorlevel 1 (echo     MISS %%d & set "FAILED=1") else (echo     OK   %%d)
)

rem ------------------------------------------------------------
:ctest
echo.
echo [4] ctest
echo     SKIP - no test targets registered (enable_testing/add_subdirectory(tests) removed)

rem ------------------------------------------------------------
echo.
echo [5] delivery checklist
python -I "%ROOT%\scripts\make_delivery_checklist.py" "%OUT%" > "%TMPD%\check.txt" 2>&1
set "PEXIT=%ERRORLEVEL%"
echo     exit = !PEXIT!
if not "!PEXIT!"=="0" set "FAILED=1"
powershell -NoProfile -Command "Get-Content -LiteralPath '%TMPD%\check.txt' -Tail 12"

rem ------------------------------------------------------------
echo.
echo [6] version sync
python -I "%ROOT%\scripts\check_version_sync.py" Point3DAlg > "%TMPD%\ver.log" 2>&1
set "VEXIT=%ERRORLEVEL%"
echo     exit = !VEXIT!
findstr /c:"PASS" "%TMPD%\ver.log"
findstr /c:"[MISS]" "%TMPD%\ver.log"
if not "!VEXIT!"=="0" set "FAILED=1"

rem ------------------------------------------------------------
echo.
echo ============================================================
if "!FAILED!"=="0" (echo  RESULT: ALL CHECKS PASSED) else (echo  RESULT: SOMETHING FAILED - see above)
echo  logs: %TMPD%
echo ============================================================
endlocal & if "%FAILED%"=="0" (exit /b 0) else (exit /b 1)
