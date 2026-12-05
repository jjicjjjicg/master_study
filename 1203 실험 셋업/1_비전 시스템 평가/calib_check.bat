@echo off
rem Check that the three cameras agree (uses the latest recording, first 10 s).  calib_check.bat [recording] [--seconds 10]
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" calib_check.py %*
pause
