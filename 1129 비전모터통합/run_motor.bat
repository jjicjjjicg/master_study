@echo off
rem Motor control (Python 3.10 with nidaqmx): logs encoders + vision angles to run_logs
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" motor_glove_cal.py %*
pause
