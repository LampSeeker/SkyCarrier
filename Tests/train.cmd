@echo off
rem Trains the commander on screenless raids and prints the policy. First argument: rounds.
setlocal
for /f "usebackq delims=" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VS=%%i"
set "PATH=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer;%PATH%"
call "%VS%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
set "OUT=%~dp0..\Intermediate\Training"
if not exist "%OUT%" mkdir "%OUT%"
if not defined UE_ROOT set "UE_ROOT=C:\Program Files\Epic Games\UE_5.8"
set "SRC=%~dp0..\Source\SkyCarrier"
set "CL=/nologo /MP /external:I"%~dp0..\Source\ThirdParty\entt" /std:c++20 /O2 /EHsc /W4 /utf-8 /external:W0 /external:I"%UE_ROOT%\Engine\Source\ThirdParty\Eigen" /I"%~dp0..\Source\ThirdParty\guidance""
cl "%~dp0Train.cpp" "%SRC%\Battle.cpp" "%SRC%\Radar.cpp" "%SRC%\Rocket.cpp" "%SRC%\Team.cpp" "%SRC%\Commander.cpp" "%SRC%\Tactics.cpp" "%SRC%\TargetTracker.cpp" "%SRC%\FlightModel.cpp" /Fo"%OUT%\\" /Fe"%OUT%\train.exe" || exit /b 1
"%OUT%\train.exe" %*
