@echo off
rem Re-analyse.  m_report.bat report [folder]  |  m_report.bat calib-report  |  m_report.bat compare folderA folderB
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" motor_check.py %*
pause
