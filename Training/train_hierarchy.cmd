@echo off
rem train_hierarchy.cmd [rounds] [episodes] [seconds] [--warm or --scratch or input path] [first-stage 1..8] [seed] [--reward-only]
rem train_hierarchy.cmd --benchmark games seconds compares four modes of latest.txt under paired seeds.
rem train_hierarchy.cmd --resume [additional-rounds] restores the entire last completed round.
rem --build compiles the standalone trainer without starting a run.
rem Default: single carrier. Prefix any run, resume or benchmark with --duel for two carriers.
setlocal
for /f "usebackq delims=" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VS=%%i"
if not defined VS exit /b 1
set "PATH=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer;%PATH%"
call "%VS%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
if not defined UE_ROOT set "UE_ROOT=C:\Program Files\Epic Games\UE_5.8"
set "OUT=%~dp0..\Intermediate\TrainingHierarchy"
set "SRC=%~dp0..\Source\SkyCarrier"
if not exist "%OUT%" mkdir "%OUT%"
cl /nologo /MP /std:c++20 /O2 /EHsc /W4 /utf-8 /external:W0 /external:I"%~dp0..\Source\ThirdParty\entt" /external:I"%UE_ROOT%\Engine\Source\ThirdParty\Eigen" /I"%~dp0..\..\..\src\cpp" "%~dp0Hierarchy\TrainHierarchy.cpp" "%SRC%\Battle.cpp" "%SRC%\Radar.cpp" "%SRC%\Rocket.cpp" "%SRC%\Team.cpp" "%SRC%\Commander.cpp" "%SRC%\Tactics.cpp" "%SRC%\TargetTracker.cpp" "%SRC%\FlightModel.cpp" /Fo"%OUT%\\" /Fe"%OUT%\hierarchy.exe" || exit /b 1
if /i "%~1"=="--build" exit /b 0
if not defined SKY_HIERARCHY_RUN if "%~1"=="--duel" set "SKY_HIERARCHY_RUN=%OUT%\run"
if not defined SKY_HIERARCHY_RUN set "SKY_HIERARCHY_RUN=%OUT%\defense"
"%OUT%\hierarchy.exe" "%SKY_HIERARCHY_RUN%" %*
exit /b %errorlevel%
