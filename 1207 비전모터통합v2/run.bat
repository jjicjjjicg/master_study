@echo off
rem Tendon glove v2: calibration + free motion. Starts the vision program too if it is not running.
rem   run.bat                 (thumb, index, middle)
rem   run.bat --fingers I     (index only)
rem   run.bat --sim           (no hardware)
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" glove_v2.py %*
pause
