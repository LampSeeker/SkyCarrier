@echo off
call "%~dp0Start-SkyCarrier.cmd" -Duel -JointStack %*
exit /b %errorlevel%
