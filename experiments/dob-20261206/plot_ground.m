function plot_ground(root)
f=figure('Visible','off','Position',[100 100 1200 780]);
names={'static','manual16','yaw08','sine05'};
for k=1:4
 old=readtable(fullfile(root,['reference-' names{k} '.csv']));
 now=readtable(fullfile(root,['floor-' names{k} '.csv']));
 subplot(2,2,k);hold on;grid on;
 if k==1
  plot(old.ms/1000,old.speed*1000,'Color',[.7 .7 .7]);
  plot(now.ms/1000,now.speed*1000,'Color',[0 .4 .7]);
  xlim([10 125]);ylabel('Encoder-derived speed (mm/s)');
 elseif k==3
  plot(old.ms/1000,old.yaw_rate,'Color',[.7 .7 .7]);
  plot(now.ms/1000,now.yaw_rate,'Color',[0 .4 .7]);
  plot(now.ms/1000,now.ref_yaw_rate,'k--');ylabel('Yaw rate (rad/s)');
 else
  plot(old.ms/1000,old.speed,'Color',[.7 .7 .7]);
  plot(now.ms/1000,now.speed,'Color',[0 .4 .7]);
  plot(now.ms/1000,now.ref_speed,'k--');ylabel('Speed (m/s)');
 end
 title(names{k},'Interpreter','none');xlabel('Time (s)');
 if k==1,legend('Previous run','Scheduled DOB');else,legend('Previous run','Scheduled DOB','Reference');end
end
sgtitle('Ground verification: separate runs, same PID and DOB compensation gain');
exportgraphics(f,fullfile(root,'ground-response.png'),'Resolution',150);close(f);
end
