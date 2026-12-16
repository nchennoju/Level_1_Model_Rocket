@echo off
setlocal
cd /d "%~dp0"
if not defined OPENROCKET_HOME if exist ".runtime\test-24\jar\OpenRocket-24.12.jar" (
  set "OPENROCKET_HOME=%CD%\.runtime\test-24"
  if not defined JAVA_HOME if exist "C:\Program Files\OpenRocket\jre\bin\server\jvm.dll" set "JAVA_HOME=C:\Program Files\OpenRocket\jre"
)
call "Launch V3 Weather.cmd" %*
