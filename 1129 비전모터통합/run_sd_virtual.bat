@echo off
rem New bilateral spring-damper with a virtual partner (one glove). Example: run_sd_virtual.bat --partner spring:5:0 --K 8
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" bilateral_sd.py run --glove G2 --finger I --hand H1 --partner clamp:0.3 --K 5 --B 0.3 %*
pause
