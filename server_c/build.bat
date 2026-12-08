@echo off
setlocal EnableDelayedExpansion
set "CC="

where gcc >nul 2>nul && set "CC=gcc"
if not defined CC where clang >nul 2>nul && set "CC=clang"

if not defined CC (
  for /d %%D in ("%LOCALAPPDATA%\Microsoft\WinGet\Packages\BrechtSanders.WinLibs*") do (
    if exist "%%D\mingw64\bin\gcc.exe" set "PATH=%%D\mingw64\bin;!PATH!" & set "CC=gcc"
  )
)
if not defined CC (
  for /d %%D in ("%LOCALAPPDATA%\Microsoft\WinGet\Packages\MartinStorsjo.LLVM-MinGW*") do (
    for /d %%S in ("%%D\llvm-mingw*") do (
      if exist "%%S\bin\clang.exe" set "PATH=%%S\bin;!PATH!" & set "CC=clang"
    )
  )
)
if not defined CC (
  for %%P in ("C:\msys64\ucrt64\bin" "C:\msys64\mingw64\bin" "C:\mingw64\bin" "C:\w64devkit\bin") do (
    if exist "%%~P\gcc.exe" set "PATH=%%~P;!PATH!" & set "CC=gcc"
  )
)

if defined CC (
  "%CC%" -O2 -static -o detect_server.exe detect_server.c -lws2_32 -lm
  if errorlevel 1 goto fail
  goto done
)

where cl >nul 2>nul
if %errorlevel%==0 (
  cl /O2 /nologo detect_server.c ws2_32.lib
  if errorlevel 1 goto fail
  goto done
)

echo No C compiler found.
echo Install WinLibs first: winget install --id=BrechtSanders.WinLibs.POSIX.UCRT -e
exit /b 1

:fail
echo Build failed!
exit /b 1

:done
if exist detect_server.exe (
  echo Build OK: detect_server.exe
) else (
  echo Build failed!
  exit /b 1
)
