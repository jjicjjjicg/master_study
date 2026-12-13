@echo off
rem 1213 integrated program: vision + motor control in one window. A start dialog picks gloves / fingers / vision.
rem   run.bat --sim        practice without motors and cameras
rem   run.bat --no-motor   vision check only (motors are not opened)
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" glove_app.py %*
pause
