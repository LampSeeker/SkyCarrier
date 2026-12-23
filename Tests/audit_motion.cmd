@echo off
rem Check actual velocity at every physics substep.
setlocal
for /f "usebackq delims=" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VS=%%i"
set "PATH=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer;%PATH%"
call "%VS%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
set "OUT=%~dp0..\Intermediate\MotionAudit"
if not exist "%OUT%" mkdir "%OUT%"
set "SRC=%~dp0..\Source\SkyCarrier"
cl /nologo /std:c++20 /O2 /EHsc /W4 /utf-8 "%~dp0AuditMotion.cpp" "%SRC%\Tactics.cpp" "%SRC%\FlightModel.cpp" /Fo"%OUT%\\" /Fe"%OUT%\audit.exe" || exit /b 1
"%OUT%\audit.exe" > "%OUT%\motion.csv"
set "RESULT=%ERRORLEVEL%"
type "%OUT%\motion.csv"
exit /b %RESULT%
