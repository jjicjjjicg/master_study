@echo off
rem Re-analyse.  s_report.bat report [folder]  |  s_report.bat compare folderA folderB
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" integrated_eval.py %*
pause
