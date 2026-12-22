@echo off
cd /d "%~dp0vision\cad"
rem Exports the marker-cube mount parts to STL with OpenSCAD.
set SCAD=openscad
if exist "C:\Program Files\OpenSCAD\openscad.exe" set SCAD="C:\Program Files\OpenSCAD\openscad.exe"
if exist "C:\Program Files\OpenSCAD (Nightly)\openscad.exe" set SCAD="C:\Program Files\OpenSCAD (Nightly)\openscad.exe"
%SCAD% -o marker_cube_cap.stl -D "part=\"cap\"" marker_cube_mount.scad
%SCAD% -o marker_cube_cube.stl -D "part=\"cube\"" marker_cube_mount.scad
rem Binary STLs in metres for the PyBullet simulator (run_sim.bat --with-cube).
C:\Users\colum\miniforge3\envs\parol6-vision\python.exe ..\tools\stl_for_sim.py marker_cube_cap.stl "C:\Projects\parol6\code\parol6-sim\urdf\meshes\parts\marker_cube_cap.stl" marker_cube_cube.stl "C:\Projects\parol6\code\parol6-sim\urdf\meshes\parts\marker_cube_cube.stl"
rem The same, for the arm viewer (parol6-generic\host\arm_viewer.py --tool marker_cube).
C:\Users\colum\miniforge3\envs\parol6-vision\python.exe ..\tools\stl_for_sim.py marker_cube_cap.stl "%~dp0..\parol6-generic\model\tool_meshes\marker_cube_cap.stl" marker_cube_cube.stl "%~dp0..\parol6-generic\model\tool_meshes\marker_cube_cube.stl"
dir *.stl
pause
