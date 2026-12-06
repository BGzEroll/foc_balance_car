function plot_frequency(root)
a=jsondecode(fileread(fullfile(root,'metrics.json')));
f=figure('Visible','off','Position',[100 100 1500 850]);tiledlayout(2,2);
for test={'sine05','sine1'}
 nexttile;hold on;
 for prefix={'baseline2','final'}
  T=readtable(fullfile(root,[prefix{1} '-' test{1} '.csv']));plot(T.ms/1000,T.speed,'DisplayName',prefix{1});
 end
 plot(T.ms/1000,T.ref_speed,'k--','DisplayName','command');grid on;legend;title(test{1});xlabel('s');ylabel('m/s');xlim([2 7]);
end
for index=[2 3]
 nexttile;hold on;
 for prefix={'baseline2','final'}
  values=[];
  for test={'sine025','sine05','sine1','sine2'}
   r=a(strcmp({a.name},[prefix{1} '-' test{1} '.csv']));values=[values;r.frequencies(:)'];
  end
  semilogx(values(:,1),values(:,index),'-o','DisplayName',prefix{1});
 end
 if index==2,yline(1,'k--');ylabel('gain');else,yline(0,'k--');ylabel('phase (deg)');end
 set(gca,'XScale','log');grid on;legend;xticks([.25 .5 1 2]);xlabel('Hz');
end
exportgraphics(f,fullfile(root,'frequency-comparison.png'));close(f);
end
