Set-Location 'C:\Users\Administrator\foc_lqi_tune'
& 'C:\Program Files\MATLAB\R2025b\bin\matlab.exe' -batch "export_tuned(pwd);"
exit $LASTEXITCODE
