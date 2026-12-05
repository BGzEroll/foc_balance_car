Set-Location 'C:\Users\Administrator\foc_dynamic'
& 'C:\Program Files\MATLAB\R2025b\bin\matlab.exe' -batch "current_metrics(pwd); current_scale(pwd);"
exit $LASTEXITCODE
