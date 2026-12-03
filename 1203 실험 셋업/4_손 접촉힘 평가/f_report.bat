@echo off
rem Re-analyse the latest press run.  f_report.bat [folder] [--loadcell file.csv]
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" contact_force.py report %*
pause
