@echo off
setlocal
rem Supply a default only when the caller omitted the output path.
set "first=%~1"
if not defined first set "first=-"
set "output="
if "%first:~0,1%"=="-" set output="%~dp0..\output\sah_bvh.png"
if "%first%"=="--check" set "output="
"%~dp0..\x64\Release\RayTracer.exe" "%~dp0..\assets\scenes\sah_bvh.scene" %output% %*
exit /b %errorlevel%
