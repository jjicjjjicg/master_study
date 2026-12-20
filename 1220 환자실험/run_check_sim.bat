@echo off
rem Control check program with virtual fingers: no motors, no cameras. Maps and logs go to sim_out
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" control_check.py --sim %*
pause
