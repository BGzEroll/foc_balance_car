Set-Location 'C:\Users\Administrator\foc_dynamic'
& 'C:\Program Files\MATLAB\R2025b\bin\matlab.exe' -batch "analyze(pwd); current_metrics(pwd); plot_results(pwd);"
exit $LASTEXITCODE
