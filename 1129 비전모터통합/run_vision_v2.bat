@echo off
rem Vision v2 (test): per-hand back marker colors + anatomy-aware marker ordering. Original run_vision.bat is unchanged.
rem Two hands:  run_vision_v2.bat --hands 2 --back-colors red green      (H1 = red back marker, H2 = green)
cd /d "%~dp0"
"C:\Users\NREL_Synergy\anaconda3\envs\glove_live\python.exe" step4_finger_bend_3d_v2.py --back-color red %*
pause
