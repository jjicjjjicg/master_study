@echo off
rem Color sampling (1 orange = middle PIP, 2 lime = thumb MCP, 3 violet = not used now, 4-8 = pink yellow blue red green).
rem A newly added camera needs all seven colors in use (1 2 4 5 6 7 8).
rem Samples are kept in this folder (color_select); the old five colors are copied from the 1129 folder on first run.
rem   run_color_sample.bat           use the cameras
rem   run_color_sample.bat --check   no camera, only re-evaluate the saved samples
for /d %%D in ("%~dp0..\1129*") do cd /d "%%D"
"C:\Users\NREL_Synergy\anaconda3\envs\glove_live\python.exe" "%~dp0color_sample_1216.py" %*
pause
