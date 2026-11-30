@echo off
rem Same controller and experiments with another bend definition (see sd_bend.py, bend_defs.json).
rem Examples:  run_sd_bend.bat list     run_sd_bend.bat tendon_w calib --glove G2 --finger I --hand H1     run_sd_bend.bat tendon_w exp e2
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" sd_bend.py %*
pause
