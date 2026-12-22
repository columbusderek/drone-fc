@echo off
rem Renders vision\cad\stereo_head.scad (OpenSCAD): the STL (printed part) plus
rem PNG previews from the front, back, top and side, of the printed part and of
rem the assembly (ghost boards, Jetson and cable runs).  Clearance checks print
rem as ECHO lines; any "<<< CLASH" needs fixing before printing.
rem Extra arguments go to OpenSCAD, e.g.  make_stereo_head.bat -D baseline=140
rem Set NOPAUSE=1 to skip the pause at the end.
setlocal
cd /d "%~dp0vision\cad"
set "OSC=C:\Program Files\OpenSCAD\openscad.com"
if not exist "%OSC%" set "OSC=C:\Program Files\OpenSCAD (Nightly)\openscad.com"
if not exist "%OSC%" set "OSC=openscad"
set "COMMON=--backend=manifold --imgsize=1200,800 --viewall --autocenter --colorscheme=Tomorrow"

rem Printable STL goes to the project's cad folder (parol6-generic\docs\REORG_PLAN.md layout),
rem not into git: C:\Projects\parol6\cad\vision\stereo_head.stl
for %%D in ("%~dp0..\..\cad\vision") do set "OUT=%%~fD"
if not exist "%OUT%" mkdir "%OUT%"

"%OSC%" --backend=manifold -o "%OUT%\stereo_head.stl" stereo_head.scad %*
for %%P in (print assembly) do (
  if "%%P"=="print" (set "SFX=") else (set "SFX=_asm")
  call :views %%P %*
)
echo.
echo Wrote %OUT%\stereo_head.stl
echo   and vision\cad\stereo_head[_asm]_{front,back,top,side}.png
if not "%NOPAUSE%"=="1" pause
exit /b

:views
set "P=%1"
shift
"%OSC%" %COMMON% -D part=\"%P%\" -o stereo_head%SFX%_front.png --camera=-250,-450,250,0,60,40 stereo_head.scad %1 %2 %3 %4 %5 %6 %7 %8 %9 >nul 2>&1
"%OSC%" %COMMON% -D part=\"%P%\" -o stereo_head%SFX%_back.png  --camera=250,550,300,0,60,40  stereo_head.scad %1 %2 %3 %4 %5 %6 %7 %8 %9 >nul 2>&1
"%OSC%" %COMMON% -D part=\"%P%\" -o stereo_head%SFX%_top.png   --camera=0,60,600,0,60,0 --projection=o stereo_head.scad %1 %2 %3 %4 %5 %6 %7 %8 %9 >nul 2>&1
"%OSC%" %COMMON% -D part=\"%P%\" -o stereo_head%SFX%_side.png  --camera=600,60,40,0,60,40 --projection=o stereo_head.scad %1 %2 %3 %4 %5 %6 %7 %8 %9 >nul 2>&1
exit /b
