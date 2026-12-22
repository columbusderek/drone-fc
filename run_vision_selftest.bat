@echo off
cd /d "%~dp0vision"
rem Synthetic stereo set -> calibration -> REQ-A4 report and truth check, then the unit tests.
C:\Users\colum\miniforge3\envs\parol6-vision\python.exe tools\synth_dataset.py data\synth_selftest --views 30 --seed 1
C:\Users\colum\miniforge3\envs\parol6-vision\python.exe tools\stereo_calibrate.py data\synth_selftest
C:\Users\colum\miniforge3\envs\parol6-vision\python.exe -m unittest discover -s tests -t .
pause
