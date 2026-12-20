@echo off
rem Stereo calibration of one camera against the overhead D455 (serial 213622301272 = reference camera).
rem Two D455 are connected now, so the reference is given by serial number (the model name alone is ambiguous).
rem Checkerboard: 10x7 inner corners, 25 mm squares. Keys: C = compute, S = save, U = undo last, R = clear, Q = quit
rem   run_calib.bat            asks which camera
rem   run_calib.bat <serial>   that camera directly
for /d %%D in ("%~dp0..\1129*") do cd /d "%%D"
set OTH=%~1
if not "%OTH%"=="" goto go
echo.
echo   1 = D435        (745412070763)
echo   2 = D435IF      (332522075938)
echo   3 = new D455    (213622301081)
echo.
choice /c 123 /n /m "Which camera do you calibrate against the overhead D455? [1/2/3] "
if errorlevel 3 set OTH=213622301081
if errorlevel 3 goto go
if errorlevel 2 set OTH=332522075938
if errorlevel 2 goto go
set OTH=745412070763
:go
"C:\Users\NREL_Synergy\anaconda3\envs\glove_live\python.exe" step3_stereo_calib.py --other %OTH% --ref 213622301272
pause
