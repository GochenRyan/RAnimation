@echo off
setlocal EnableExtensions

rem ============================================================
rem One-click zero-Blender Maya FBX2USD + 73-bone IK Asset Pipeline
rem   1) Maya FBX2USD: publish 15 ContactLab clips from UAL_ContactLab.fbx
rem   2) Maya FBX2USD: publish 10 selected _RM clips from UAL1_RM.fbx + UAL2_RM.fbx
rem   3) Pure OpenUSD (pxr): build 73-bone Twist skeleton + smooth skin weights
rem   4) Pure OpenUSD (pxr): build 278-clip manifest + calibrate UAL_Mannequin.ik.json
rem   5) TrsTextureBaker: bake 73-bone UAL_Mannequin.trstex (with 8 Twist drivers)
rem ============================================================

set "SCRIPT_DIR=%~dp0"
set "REPO_ROOT=%SCRIPT_DIR%..\..\.."

if not defined USD_PYTHON (
    python -c "import pxr" >nul 2>&1
    if not errorlevel 1 (
        set "USD_PYTHON=python"
    ) else if exist "D:\Autodesk\Maya2026\bin\mayapy.exe" (
        set "USD_PYTHON=D:\Autodesk\Maya2026\bin\mayapy.exe"
    ) else (
        echo [ERROR] No Python with OpenUSD (pxr) found. Install usd-core or set USD_PYTHON.
        exit /b 1
    )
)

set "BAKER_EXE=%REPO_ROOT%\_Bin\Release\TrsTextureBaker.exe"
if not exist "%BAKER_EXE%" set "BAKER_EXE=%REPO_ROOT%\_Bin\Debug\TrsTextureBaker.exe"

echo [1/5] Maya FBX2USD: ContactLab clips...
call "%SCRIPT_DIR%publish_fbx_to_usd.bat" "%SCRIPT_DIR%ual_mannequin_ik_contactlab.ini"
if errorlevel 1 exit /b 1

echo [2/5] Maya FBX2USD: Selected _RM clips...
call "%SCRIPT_DIR%publish_fbx_to_usd.bat" "%SCRIPT_DIR%ual_mannequin_ik_rm.ini"
if errorlevel 1 exit /b 1

echo [3/5] OpenUSD (pxr): Inject 8 bypass Twist bones + weights...
"%USD_PYTHON%" "%REPO_ROOT%\Tools\IK\build_ual_ik_asset.py"
if errorlevel 1 exit /b 1

echo [4/5] OpenUSD (pxr): Build 278-clip manifest + calibrate .ik.json...
"%USD_PYTHON%" "%REPO_ROOT%\Tools\IK\calibrate_ik_json_from_usd.py"
if errorlevel 1 exit /b 1

echo [5/5] TrsTextureBaker: Bake 73-bone .trstex...
if not exist "%BAKER_EXE%" (
    echo [ERROR] TrsTextureBaker.exe not found under _Bin\Release or _Bin\Debug. Build TrsTextureBaker first.
    exit /b 1
)
"%BAKER_EXE%" "%REPO_ROOT%\Assets\SkeletalAnimIK\characters\ual_mannequin\UAL_Mannequin.asset.usda" --force
if errorlevel 1 exit /b 1

echo.
echo [OK] Maya FBX2USD + 73-bone IK asset pipeline finished cleanly (0 Blender dependency).
exit /b 0
