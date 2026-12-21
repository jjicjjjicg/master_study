@echo off
rem Control check program (alone): vision / motors / calibration / free motion / link (virtual or two gloves)
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" control_check.py %*
pause
