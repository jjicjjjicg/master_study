@echo off
rem Practice with a virtual finger: no motors, no cameras. Maps and logs go to sim_out\ (real ones are not touched).
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" glove_app.py --sim %*
pause
