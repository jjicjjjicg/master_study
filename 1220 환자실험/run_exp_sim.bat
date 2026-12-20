@echo off
rem Patient experiment program with virtual fingers (practice the screen flow)
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" patient_exp.py --sim %*
pause
