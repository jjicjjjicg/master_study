@echo off
rem Vision program only (marker status per hand, up to two hands: H1 = red back marker, H2 = green back marker).
rem It uses the cameras, color samples and calibration of the 1129 folder, so it must start inside that folder.
for /d %%D in ("%~dp0..\1129*") do cd /d "%%D"
"C:\Users\NREL_Synergy\anaconda3\envs\glove_live\python.exe" "%~dp0vision_1213.py" --hands 2 --back-colors red green --band %*
pause
