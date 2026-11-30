@echo off
rem Two-person validation experiments (P1-P6). Example:  run_sd_pair_exp.bat p1     run_sd_pair_exp.bat p3 --K 10
rem First of --pair = patient role, second = therapist role. Default: --pair G1:H1 G2:H2
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" sd_validate_pair.py %*
pause
