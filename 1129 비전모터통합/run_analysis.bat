@echo off
rem Compare vision bend angles with motor encoders for the latest record (or: run_analysis.bat run_YYYYmmdd_HHMMSS)
cd /d "%~dp0"
"C:\Users\NREL_Synergy\anaconda3\envs\glove_live\python.exe" analyze_vision_vs_encoder.py %*
pause
