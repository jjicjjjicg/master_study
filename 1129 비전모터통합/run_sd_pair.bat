@echo off
rem New bilateral spring-damper between two real gloves (both need run_sd_calib first, vision started with --hands 2)
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" bilateral_sd.py run --pair G1:H1 G2:H2 --finger I --K 5 --B 0.3 %*
pause
