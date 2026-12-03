@echo off
rem Re-analyse a recording (default: latest).  v_report.bat [name]
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" vision_eval.py report %*
pause
