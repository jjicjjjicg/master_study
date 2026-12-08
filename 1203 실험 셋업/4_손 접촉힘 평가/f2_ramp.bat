@echo off
rem F2: tension at which each finger starts to move (slow FLEX / EXT ramps, hand relaxed).  f2_ramp.bat --glove G2 --hand H1 --fingers T I M
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" contact_force.py ramp %*
pause
