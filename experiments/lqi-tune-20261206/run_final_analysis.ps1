Set-Location 'C:\Users\Administrator\foc_lqi_tune'
& 'C:\Program Files\MATLAB\R2025b\bin\matlab.exe' -batch "analyze(pwd); summarize(pwd); plot_results(pwd); plot_frequency(pwd);"
exit $LASTEXITCODE
