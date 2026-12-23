@echo off
rem Fit the game pilot and write a candidate to Intermediate.
setlocal
for /f "usebackq delims=" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VS=%%i"
set "PATH=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer;%PATH%"
call "%VS%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
set "OUT=%~dp0..\Intermediate\TrainingPilot"
if not exist "%OUT%" mkdir "%OUT%"
if not defined UE_ROOT set "UE_ROOT=C:\Program Files\Epic Games\UE_5.8"
set "SRC=%~dp0..\Source\SkyCarrier"
cl /nologo /std:c++20 /O2 /EHsc /W4 /utf-8 "%~dp0TrainPilot.cpp" "%SRC%\Tactics.cpp" /Fo"%OUT%\\" /Fe"%OUT%\pilot.exe" || exit /b 1
"%OUT%\pilot.exe" "%OUT%\pilot.txt"
