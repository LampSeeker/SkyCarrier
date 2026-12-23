@echo off
rem Rebuilds Content/Effects headless: Tests\build_effects.cmd
setlocal
if not defined UE_ROOT set "UE_ROOT=C:\Program Files\Epic Games\UE_5.8"
"%UE_ROOT%\Engine\Binaries\Win64\UnrealEditor-Cmd.exe" "%~dp0..\SkyCarrier.uproject" -run=pythonscript "-script=%~dp0..\Content\Python\build_effects.py" -unattended -nosplash -nullrhi "-EnablePlugins=NiagaraToolsets,ToolsetRegistry" "-abslog=%~dp0..\Saved\Logs\build_effects.log" >nul
findstr /C:"EFFECTS_ASSETS_OK" /C:"NIAGARA" /C:"LogPython: Error" "%~dp0..\Saved\Logs\build_effects.log"
findstr /C:"EFFECTS_ASSETS_OK" "%~dp0..\Saved\Logs\build_effects.log" >nul
