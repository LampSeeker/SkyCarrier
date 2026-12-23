@echo off
rem Train the isolated V-formation course and evaluate on held-out seeds.
setlocal
for /f "usebackq delims=" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VS=%%i"
set "PATH=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer;%PATH%"
call "%VS%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
set "OUT=%~dp0..\Intermediate\TrainingFormation"
if not exist "%OUT%" mkdir "%OUT%"
set "SRC=%~dp0..\Source\SkyCarrier"
cl /nologo /std:c++20 /O2 /EHsc /W4 /utf-8 "%~dp0TrainFormation.cpp" "%SRC%\Tactics.cpp" /Fo"%OUT%\\" /Fe"%OUT%\formation.exe" || exit /b 1
"%OUT%\formation.exe" "%OUT%\run" %* || exit /b 1
python "%~dp0formation_report.py" "%OUT%\run" || exit /b 1
echo Replay: "%OUT%\run\replay.html"

