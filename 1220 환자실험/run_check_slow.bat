@echo off
rem Slow-hand version of the same program: direction is judged by how far the spool turned, not how fast (see README)
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" control_check.py --slow %*
pause
