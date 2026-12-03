@echo off
rem S4: K vs commanded force against a virtual wall.  s4_kforce.bat --fingers I --Ks 3 6 10 15
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" integrated_eval.py kforce %*
pause
