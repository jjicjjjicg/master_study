@echo off
rem Color sampling for the new PIP marker colors (1 orange = thumb IP, 2 lime = index PIP, 3 violet = middle PIP).
rem Samples are kept in this folder (color_select); the old five colors are copied from the 1129 folder on first run.
rem   run_color_sample.bat           use the cameras
rem   run_color_sample.bat --check   no camera, only re-evaluate the saved samples
for /d %%D in ("%~dp0..\1129*") do cd /d "%%D"
"C:\Users\NREL_Synergy\anaconda3\envs\glove_live\python.exe" "%~dp0color_sample_1216.py" %*
pause
