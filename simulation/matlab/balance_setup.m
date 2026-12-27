function paths=balance_setup
% 工程路径初始化；可从任意工作目录调用，不切换当前目录。
paths.matlab=fileparts(mfilename('fullpath'));
paths.root=fileparts(fileparts(paths.matlab));
paths.calculation=fullfile(paths.root,'control','lqr');
paths.simulation=fullfile(paths.matlab,'balance');
paths.results=fullfile(paths.matlab,'results');
paths.foc=fullfile(paths.matlab,'foc');
addpath(paths.matlab,paths.calculation,paths.simulation,paths.foc);
configure_balance_cache;
end
