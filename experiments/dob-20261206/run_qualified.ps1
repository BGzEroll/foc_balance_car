Set-Location 'C:\Users\Administrator\foc_dob'
& 'C:\Program Files\MATLAB\R2025b\bin\matlab.exe' -batch "analyze_dob(pwd,'qualified'); replay_adaptive(pwd,[440 440],'qualified');"
exit $LASTEXITCODE
