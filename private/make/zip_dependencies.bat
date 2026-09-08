echo off
pushd %~dp0
echo ---- zip dependencies ----

cd ..\..
7z u ./private/generated/dependencies.zip ./private/dependencies/

popd

if %errorlevel% neq 0 exit /b %errorlevel%
