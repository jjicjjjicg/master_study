@echo off
rem Marker check on the camera images, including the new PIP colors (orange / lime / violet). W = edit the workspace polygon.
for /d %%D in ("%~dp0..\1129*") do cd /d "%%D"
"C:\Users\NREL_Synergy\anaconda3\envs\glove_live\python.exe" "%~dp0marker_check_1216.py" %*
pause
