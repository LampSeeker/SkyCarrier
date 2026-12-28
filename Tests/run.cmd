@echo off
rem Builds and runs the tests that need no running Unreal, with the installed Visual Studio. The tracker uses the Eigen that ships with Unreal.
setlocal
for /f "usebackq delims=" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VS=%%i"
set "PATH=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer;%PATH%"
call "%VS%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
set "OUT=%~dp0..\Intermediate\FlightModelTest"
if not exist "%OUT%" mkdir "%OUT%"
if not defined UE_ROOT set "UE_ROOT=C:\Program Files\Epic Games\UE_5.8"
set "SRC=%~dp0..\Source\SkyCarrier"
set "CL=/nologo /MP /external:I"%~dp0..\Source\ThirdParty\entt" /std:c++20 /O2 /EHsc /W4 /utf-8 /external:W0 /external:I"%UE_ROOT%\Engine\Source\ThirdParty\Eigen" /I"%~dp0..\Source\ThirdParty\guidance""
cl "%~dp0FlightModelTest.cpp" "%SRC%\FlightModel.cpp" /Fo"%OUT%\\" /Fe"%OUT%\test.exe" || exit /b 1
cl "%~dp0TrackerTest.cpp" "%SRC%\TargetTracker.cpp" /Fo"%OUT%\\" /Fe"%OUT%\tracker.exe" || exit /b 1
cl "%~dp0TacticsTest.cpp" "%SRC%\Tactics.cpp" /Fo"%OUT%\\" /Fe"%OUT%\tactics.exe" || exit /b 1
cl "%~dp0CommanderTest.cpp" "%SRC%\Battle.cpp" "%SRC%\Radar.cpp" "%SRC%\Rocket.cpp" "%SRC%\Team.cpp" "%SRC%\Commander.cpp" "%SRC%\Tactics.cpp" "%SRC%\TargetTracker.cpp" "%SRC%\FlightModel.cpp" /Fo"%OUT%\\" /Fe"%OUT%\commander.exe" || exit /b 1
cl "%~dp0DuelTest.cpp" "%OUT%\Battle.obj" "%OUT%\Radar.obj" "%OUT%\Rocket.obj" "%OUT%\Team.obj" "%OUT%\Commander.obj" "%OUT%\Tactics.obj" "%OUT%\TargetTracker.obj" "%OUT%\FlightModel.obj" /Fo"%OUT%\\" /Fe"%OUT%\duel.exe" || exit /b 1
cl "%~dp0FormationTest.cpp" "%OUT%\Tactics.obj" /Fo"%OUT%\\" /Fe"%OUT%\formation-test.exe" || exit /b 1
cl "%~dp0AuditMotion.cpp" "%OUT%\Tactics.obj" "%OUT%\FlightModel.obj" /Fo"%OUT%\\" /Fe"%OUT%\audit-motion.exe" || exit /b 1
"%OUT%\audit-motion.exe" || exit /b 1
"%OUT%\formation-test.exe" || exit /b 1
"%OUT%\test.exe" %* || exit /b 1
"%OUT%\tracker.exe" || exit /b 1
"%OUT%\tactics.exe" || exit /b 1
"%OUT%\commander.exe" || exit /b 1
"%OUT%\duel.exe"
