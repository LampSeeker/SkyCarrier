@echo off
setlocal
if not defined UE_ROOT set "UE_ROOT=C:\Program Files\Epic Games\UE_5.8"
set "PROJECT=%~dp0SkyCarrier.uproject"
call "%UE_ROOT%\Engine\Build\BatchFiles\Build.bat" SkyCarrierEditor Win64 Development "-Project=%PROJECT%" -WaitMutex
if errorlevel 1 goto fail
start "" "%UE_ROOT%\Engine\Binaries\Win64\UnrealEditor.exe" "%PROJECT%" -game -windowed -ResX=1600 -ResY=900 %*
exit /b 0
:fail
echo Build failed. Close the Unreal editor if it is open, then try again.
pause
exit /b 1
