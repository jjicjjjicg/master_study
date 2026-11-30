@echo off
rem Pilot: two people, pick-and-place with thumb/index/middle coupled. Examples:  run_sd_task.bat --K 6     run_sd_task.bat --fingers I M --K 6
rem First of --pair = patient role, second = therapist role. Default: --pair G1:H1 G2:H2. Every finger of both gloves needs run_sd_calib first.
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" sd_task.py %*
pause
