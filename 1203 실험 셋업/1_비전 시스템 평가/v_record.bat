@echo off
rem Guided vision recording + analysis.  v_record.bat static | rotate | dynamic | twohand | repeat | angle --joint index_PIP --angles 0 30 60 90
cd /d "%~dp0"
"C:\Users\NREL_Synergy\AppData\Local\Programs\Python\Python310\python.exe" vision_eval.py record %*
pause
