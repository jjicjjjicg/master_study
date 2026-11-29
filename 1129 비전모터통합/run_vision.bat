@echo off
rem Vision (anaconda env glove_live): 3 cameras -> finger bend angles -> sends to the motor program
cd /d "%~dp0"
"C:\Users\NREL_Synergy\anaconda3\envs\glove_live\python.exe" step4_finger_bend_3d.py --back-color red %*
pause
