@echo off
rem One-time: conda environment for vision\ (Python 3.11 + numpy + OpenCV with ArUco), made the same way
rem as the sim env (Miniforge, conda-forge). Also adds pyserial to the sim env for the arm repo's run_arm_session.bat.
rem BLAS is pinned to OpenBLAS: conda-forge mkl 2026.2.1 with llvm-openmp crashed every numpy matrix
rem product (exit 127, 0xc06d007f in libiomp5md.dll), found 2026-12-05.
set MAMBA=C:\Users\colum\miniforge3\Library\bin\mamba.exe
if not exist C:\Users\colum\miniforge3\envs\parol6-vision ( "%MAMBA%" create -y -p C:\Users\colum\miniforge3\envs\parol6-vision -c conda-forge python=3.11 numpy opencv pyserial "libblas=*=*openblas" ) else ( "%MAMBA%" install -y -p C:\Users\colum\miniforge3\envs\parol6-vision -c conda-forge numpy opencv pyserial "libblas=*=*openblas" )
"%MAMBA%" install -y -p C:\Users\colum\miniforge3\envs\parol6-sim -c conda-forge pyserial
C:\Users\colum\miniforge3\envs\parol6-vision\python.exe -c "import cv2; print(\"OpenCV\", cv2.__version__, \"CharucoDetector:\", hasattr(cv2.aruco, \"CharucoDetector\"))"
C:\Users\colum\miniforge3\envs\parol6-vision\python.exe -c "import numpy as np; a=np.ones((3,3)); print(\"numpy\", np.__version__, \"matmul\", (a@a)[0,0])"
C:\Users\colum\miniforge3\envs\parol6-sim\python.exe -c "import serial; print(\"pyserial\", serial.__version__)"
pause
