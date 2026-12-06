Set-Location 'C:\Users\Administrator\foc_lqi'
& 'C:\Program Files\MATLAB\R2025b\bin\matlab.exe' -batch "ground_summary(pwd); analyze(pwd); plot_ground(pwd);"
exit $LASTEXITCODE
