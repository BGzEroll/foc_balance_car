function plot_results(root)
fig=figure('Visible','off','Position',[100 100 1500 1000]);tiledlayout(3,2);
pairs={'step16','manual16','yaw08','static'};
for k=1:3
 nexttile;hold on;colors=lines(2);
 for j=1:2
  prefix={'baseline2','final'};T=readtable(fullfile(root,[prefix{j} '-' pairs{k} '.csv']));
  if k==3,y=T.yaw_rate;r=T.ref_yaw_rate;else,y=T.speed;r=T.ref_speed;end
  plot(T.ms/1000,y,'Color',colors(j,:),'DisplayName',prefix{j});
 end
 plot(T.ms/1000,r,'k--','DisplayName','command');xlim([1.5 8]);grid on;legend;title(pairs{k});xlabel('s');
end
nexttile;hold on;
for j=1:2
 prefix={'baseline2','final'};T=readtable(fullfile(root,[prefix{j} '-static.csv']));q=T.ms>=10000;
 plot(T.ms(q)/1000,1000*(T.distance(q)-T.distance(find(q,1))),'DisplayName',prefix{j});
end
grid on;legend;title('Static odometry displacement');xlabel('s');ylabel('mm');
nexttile;hold on;
for j=1:2
 prefix={'baseline2','final'};T=readtable(fullfile(root,[prefix{j} '-step16.csv']));
 plot(T.ms/1000,T.cmd_l+T.cmd_r,'DisplayName',prefix{j});
end
xlim([1.5 8]);grid on;legend;title('Common current command');xlabel('s');ylabel('A');
nexttile;hold on;
for j=1:2
 prefix={'baseline2','final'};T=readtable(fullfile(root,[prefix{j} '-step16.csv']));
 plot(T.ms/1000,T.pitch*180/pi,'DisplayName',prefix{j});
end
xlim([1.5 8]);grid on;legend;title('Pitch');xlabel('s');ylabel('deg');
exportgraphics(fig,fullfile(root,'comparison.png'));close(fig);
end
