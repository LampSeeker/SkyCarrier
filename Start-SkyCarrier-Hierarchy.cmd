@echo off
rem Use the exported hierarchy, or preview the initial policy until a model exists.
call "%~dp0Start-SkyCarrier.cmd" -JointStack -Hierarchy %*
exit /b %errorlevel%
