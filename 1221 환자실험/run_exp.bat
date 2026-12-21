@echo off
rem Patient experiment program: same tabs, maps saved to maps_exp, link tab has two-glove mode only
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" patient_exp.py %*
pause
