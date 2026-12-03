@echo off
rem Load cell live value + save.  lc_monitor.bat --port COM4
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" contact_force.py monitor %*
pause
