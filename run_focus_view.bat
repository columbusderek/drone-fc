@echo off
rem Live view of both stereo eyes with a focus score, for setting the M12 lenses.
rem Starts vision\tools\focus_view.py on the Jetson over ssh and opens it in the PC's browser.
rem Close this window (or Ctrl+C) to stop the viewer on the Jetson.
rem Extra arguments go to focus_view.py, e.g.  run_focus_view.bat --exposure 300   or   --swap
set JETSON=derek@192.168.1.98
set URL=http://192.168.1.98:8080
start "" cmd /c "timeout /t 5 >nul & start %URL%"
ssh -t %JETSON% "cd ~/parol6/drone-fc && git pull -q --ff-only; cd vision && python3 tools/focus_view.py %*"
pause
