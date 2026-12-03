@echo off
rem M2: virtual partner drives the relaxed finger(s).  m2_drive.bat --glove G2 --hand H1 --fingers T I M --K 8   (add --ctrl-v2 to compare)
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" motor_check.py drive %*
pause
