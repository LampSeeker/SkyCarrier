@echo off
rem Flies the carrier through turbulence with noisy, late instruments and prints how well it holds its attitude.
setlocal
set "PATH=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer;%PATH%"
for /f "usebackq delims=" %%i in (`vswhere.exe -latest -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VS=%%i"
call "%VS%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
set "OUT=%~dp0..\Intermediate\Disturb"
if not exist "%OUT%" mkdir "%OUT%"
cl /nologo /std:c++20 /O2 /EHsc /W4 /utf-8 "%~dp0Disturb.cpp" "%~dp0..\Source\SkyCarrier\FlightModel.cpp" /Fo"%OUT%\\" /Fe"%OUT%\disturb.exe" || exit /b 1
"%OUT%\disturb.exe" %*
