@echo off
rem Builds vphys_smoke.exe into tests\bin with the engine's MSVC x64 flags
rem (from build\compile_commands.json) and links the waf-built tier libs.
rem Usage: build_smoke.bat            then copy a vphysics.dll into tests\bin
rem        and run tests\bin\vphys_smoke.exe
setlocal
set "HERE=%~dp0"
for %%I in ("%HERE%..\..") do set "SE=%%~fI"
set "BLD=%SE%\build"
set "OUT=%HERE%bin"

if not defined VCToolsInstallDir (
	call "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
)
if not exist "%OUT%" mkdir "%OUT%"
if not exist "%OUT%\obj" mkdir "%OUT%\obj"

set CFLAGS=/nologo /Zi /O2 /MT /Gw /GF /Gy /fp:fast /Zc:forScope /Zc:wchar_t /GR /TP /EHsc /arch:AVX /W3 /wd4005
set DEFS=/D_USING_V110_SDK71_ /DPLATFORM_64BITS=1 /DWIN32=1 /D_WIN32=1 /D_WINDOWS /D_DLL_EXT=.dll /D_CRT_SECURE_NO_DEPRECATE /D_CRT_NONSTDC_NO_DEPRECATE /D_ALLOW_RUNTIME_LIBRARY_MISMATCH /D_ALLOW_ITERATOR_DEBUG_LEVEL_MISMATCH /D_ALLOW_MSC_VER_MISMATCH /DNO_X360_XDK /DNDEBUG /DCOMPILER_MSVC=1 /DMSVC=1 /DCOMPILER_MSVC64=1
set INCS=/I"%SE%\public" /I"%SE%\public\tier0" /I"%SE%\public\tier1" /I"%SE%\common"
set LIBS="%BLD%\tier0\tier0.lib" "%BLD%\tier1\tier1.lib" "%BLD%\vstdlib\vstdlib.lib" "%BLD%\mathlib\mathlib.lib" user32.lib advapi32.lib ws2_32.lib rpcrt4.lib winmm.lib

cl %CFLAGS% %DEFS% %INCS% "%HERE%vphys_smoke.cpp" /Fo"%OUT%\obj\\" /Fd"%OUT%\obj\vphys_smoke.pdb" /Fe"%OUT%\vphys_smoke.exe" /link /SUBSYSTEM:CONSOLE /DEBUG /INCREMENTAL:NO /IGNORE:4099 %LIBS%
if errorlevel 1 exit /b 1

copy /y "%BLD%\tier0\tier0.dll" "%OUT%\" >nul
copy /y "%BLD%\vstdlib\vstdlib.dll" "%OUT%\" >nul
echo Built %OUT%\vphys_smoke.exe  (put vphysics.dll next to it and run)
endlocal
