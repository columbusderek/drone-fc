@echo off
call "C:\Program Files (x86)\Microsoft Visual Studio\18\BuildTools\VC\Auxiliary\Build\vcvars64.bat" >nul
cd /d "%~dp0"
cl /nologo /O2 /GL /arch:AVX2 /fp:fast /EHsc /std:c++17 ripup.cpp /Fe:..\route\ripup.exe /Fo:..\route\ripup.obj
