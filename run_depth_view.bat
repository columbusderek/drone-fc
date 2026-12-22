@echo off
rem Live stereo depth and its check against a flat board (plan Step 7).
rem Starts run_depth_view.sh on the Jetson over ssh and opens its page in the PC browser.
rem Close this window (or Ctrl+C) to stop. Nothing else may use the camera meanwhile.
rem For the printed long-distance target:  run_depth_view.bat --board configs/depth_target_letter.json
set JETSON=derek@192.168.1.98
set URL=http://192.168.1.98:8080
start "" cmd /c "timeout /t 15 >nul & start %URL%"
ssh -t %JETSON% "sh ~/parol6/drone-fc/run_depth_view.sh %*"
pause
