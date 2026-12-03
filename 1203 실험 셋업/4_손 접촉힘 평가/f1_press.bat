@echo off
rem F1: fingertip force on the load cell.  f1_press.bat --port COM4 --glove G2 --hand H1 --finger I
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" contact_force.py press %*
pause
