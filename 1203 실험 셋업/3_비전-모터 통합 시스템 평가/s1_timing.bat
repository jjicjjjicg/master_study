@echo off
rem S1: control period.  s1_timing.bat --fingers T I M   |   s1_timing.bat --fingers T I M --also-open G1
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" integrated_eval.py timing %*
pause
