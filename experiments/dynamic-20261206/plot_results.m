function plot_results(root)
set(groot,'DefaultFigureVisible','off');
B=readtable(fullfile(root,'baseline-step16.csv'));F=readtable(fullfile(root,'final-step16.csv'));
fig=figure('Position',[100 100 1100 780]);tiledlayout(3,1);
nexttile;plot(B.ms/1000,B.ref_speed,'k--');hold on;plot(B.ms/1000,B.speed,'Color',[.75 .35 .25]);plot(F.ms/1000,F.speed,'Color',[.05 .45 .7]);grid on;xlim([1.5 8]);ylabel('Speed (m/s)');legend('Command','Baseline','Final');title('Measured bidirectional 0.16 m/s pulses');
nexttile;plot(B.ms/1000,B.pitch*180/pi,'Color',[.75 .35 .25]);hold on;plot(F.ms/1000,F.pitch*180/pi,'Color',[.05 .45 .7]);grid on;xlim([1.5 8]);ylabel('Pitch (deg)');
nexttile;plot(B.ms/1000,B.cmd_l+B.cmd_r,'Color',[.75 .35 .25]);hold on;plot(F.ms/1000,F.cmd_l+F.cmd_r,'Color',[.05 .45 .7]);grid on;xlim([1.5 8]);ylabel('Sum of current commands (A)');xlabel('Time (s)');
exportgraphics(fig,fullfile(root,'step-comparison.png'),'Resolution',150);
S=readtable(fullfile(root,'final-static.csv'));use=S.ms>=10000;t=S.ms(use)/1000;
fig=figure('Position',[100 100 1100 700]);tiledlayout(3,1);
nexttile;plot(t,1000*S.speed(use));grid on;ylabel('Speed (mm/s)');title('Measured hold after dynamic tests');
nexttile;plot(t,1000*(S.distance(use)-mean(S.distance(use))));grid on;ylabel('Relative odometry (mm)');
nexttile;plot(t,180/pi*(S.yaw(use)-mean(S.yaw(use))));grid on;ylabel('Relative yaw (deg)');xlabel('Time (s)');
exportgraphics(fig,fullfile(root,'static.png'),'Resolution',150);
summary.seconds=t(end)-t(1);summary.speed_rms_mm_s=1000*rms(S.speed(use));summary.position_pp_mm=1000*range(S.distance(use));summary.yaw_pp_deg=180/pi*range(S.yaw(use));summary.saturated=sum(S.saturated(use));
fid=fopen(fullfile(root,'static-summary.json'),'w');fwrite(fid,jsonencode(summary,PrettyPrint=true));fclose(fid);
M=jsondecode(fileread(fullfile(root,'metrics.json')));B=[];F=[];
for k=1:numel(M)
 if startsWith(M(k).name,'baseline-sine'),B=[B;reshape(M(k).frequencies,1,[])];end
 if startsWith(M(k).name,'final-sine'),F=[F;reshape(M(k).frequencies,1,[])];end
end
B=sortrows(B,1);F=sortrows(F,1);
fig=figure('Position',[100 100 1000 650]);tiledlayout(2,1);
nexttile;semilogx(B(:,1),B(:,2),'o-',F(:,1),F(:,2),'o-');yline(1,'k--');grid on;ylabel('Speed amplitude / command');legend('Baseline','Final');title('Measured speed tracking: discrete sine tests');
nexttile;semilogx(B(:,1),B(:,3),'o-',F(:,1),F(:,3),'o-');grid on;ylabel('Phase (deg)');xlabel('Frequency (Hz)');
exportgraphics(fig,fullfile(root,'speed-frequency.png'),'Resolution',150);
C=jsondecode(fileread(fullfile(root,'current-metrics.json')));
fig=figure('Position',[100 100 1000 650]);tiledlayout(2,1);
for ax=0:1
 nexttile;hold on;
 rows=find([C.axis]==ax);rows=rows(end-3:end);
 sides={'Left','Right'};
 for k=rows
  mode='Standing';if k>rows(2),mode='Moving';end
  semilogx(C(k).frequency_hz,C(k).relative_db,'o-','DisplayName',sprintf('%s %s: %.0f Hz',mode,sides{C(k).motor+1},C(k).bandwidth));
 end
 yline(-3,'k--','DisplayName','-3 dB');xline(400,'k:','DisplayName','400 Hz target');set(gca,'XScale','log');grid on;ylabel('Relative gain (dB)');legend('Location','southwest');title(sprintf('Measured current loop, axis %d (0=d, 1=q)',ax));
end
xlabel('Frequency (Hz)');exportgraphics(fig,fullfile(root,'current-frequency.png'),'Resolution',150);
end
