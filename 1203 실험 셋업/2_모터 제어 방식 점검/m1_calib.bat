@echo off
rem M1: build the tendon length map for each finger (motor flexes/extends 3 times) + analysis.  m1_calib.bat --glove G2 --hand H1 --fingers T I M
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" motor_check.py calib %*
pause
