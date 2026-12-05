@echo off
rem Stereo calibration of one side camera against the D455.  run_calib.bat D435   then   run_calib.bat D435IF
rem Checkerboard: 10x7 inner corners, 25 mm squares. Keys: C = compute, S = save, U = undo last, R = clear, Q = quit
cd /d "%~dp0"
"C:\Users\NREL_Synergy\anaconda3\envs\glove_live\python.exe" step3_stereo_calib.py --other %*
pause
