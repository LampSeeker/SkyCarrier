@echo off
rem Asks whether the four drone task needs cooperation. First argument: episodes (4000).
setlocal
for /f "usebackq delims=" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VS=%%i"
set "PATH=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer;%PATH%"
call "%VS%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
set "OUT=%~dp0..\Intermediate\Coop"
if not exist "%OUT%" mkdir "%OUT%"
cl /nologo /std:c++20 /O2 /EHsc /W4 /utf-8 "%~dp0CoopTest.cpp" /Fo"%OUT%\\" /Fe"%OUT%\coop.exe" || exit /b 1
"%OUT%\coop.exe" %*
