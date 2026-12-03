@echo off
rem Start vision v2 in a new window. One hand: start_vision.bat    Two hands: start_vision.bat --hands 2 --back-colors red green
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" evalkit.py vision %*
pause
