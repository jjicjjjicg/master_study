@echo off
rem Load cell calibration with known weights.  lc_calib.bat --port COM4 --weights 0 50 100 200 500
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" contact_force.py calib %*
pause
