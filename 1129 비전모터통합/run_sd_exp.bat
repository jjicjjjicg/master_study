@echo off
rem Validation experiments for the new spring-damper. Examples:  run_sd_exp.bat e1    run_sd_exp.bat e2 --K 3 6 10    run_sd_exp.bat e4 --K 8
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" sd_validate.py %*
pause
