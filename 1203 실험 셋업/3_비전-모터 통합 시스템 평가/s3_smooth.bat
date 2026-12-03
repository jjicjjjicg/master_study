@echo off
rem S3: bilateral smoothness with a yielding virtual partner.  s3_smooth.bat --fingers I --K 8 --ab
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" integrated_eval.py smooth %*
pause
