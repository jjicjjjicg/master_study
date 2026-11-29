@echo off
rem Re-sample marker colours (step1). Saved samples are kept; press a colour number then R to redo only that colour.
cd /d "%~dp0"
"C:\Users\NREL_Synergy\anaconda3\envs\glove_live\python.exe" step1_color_sample.py --res 1280x720 %*
pause
