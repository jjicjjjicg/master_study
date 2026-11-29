@echo off
rem New bilateral spring-damper: build the tendon length map (once per finger, again after re-wearing the glove)
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" bilateral_sd.py calib --glove G2 --finger I --hand H1 %*
pause
