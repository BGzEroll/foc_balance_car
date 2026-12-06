Set-Location 'C:\Users\Administrator\foc_dob'
& 'C:\Program Files\MATLAB\R2025b\bin\matlab.exe' -batch "replay_adaptive(pwd,[480 480]); replay_adaptive(pwd,[520 480]);"
exit $LASTEXITCODE
