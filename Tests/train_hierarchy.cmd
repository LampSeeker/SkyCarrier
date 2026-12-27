@echo off
rem Compatibility entry point for older scripts and study instructions.
call "%~dp0..\Training\train_hierarchy.cmd" %*
exit /b %errorlevel%
