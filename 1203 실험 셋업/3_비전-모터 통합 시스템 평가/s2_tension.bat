@echo off
rem S2: auto-tensioning (spring off, follow the target).  s2_tension.bat --fingers T I M
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" integrated_eval.py tension %*
pause
