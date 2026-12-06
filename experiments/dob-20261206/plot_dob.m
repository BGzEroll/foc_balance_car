function plot_dob(root)
set(groot,'DefaultFigureVisible','off');A=jsondecode(fileread(fullfile(root,'adaptive.json')));
fig=figure('Position',[100 100 1200 750]);tiledlayout(2,2);
names={'original-l-static.csv','original-r-static.csv','original-l-pulse20.csv','original-r-pulse20.csv'};
for k=1:4
 nexttile;hold on;
 for j=1:numel(A)
  if strcmp(A(j).name,names{k}) && (isequal(A(j).config(:)',[55 55 1]) || isequal(A(j).config(:)',[35 55 .5]))
   if A(j).config(1)==55,label='Fixed 55 Hz';else,label='Scheduled 35-55 Hz';end
   plot(A(j).time,A(j).speed,'DisplayName',label);
  end
 end
 grid on;legend('Location','best');xlabel('Time (s)');ylabel('Estimated wheel speed (rad/s)');title(strrep(names{k},'_',' '));
end
sgtitle('MATLAB replay of the same measured angle/current samples');exportgraphics(fig,fullfile(root,'observer-replay.png'),'Resolution',150);
end
