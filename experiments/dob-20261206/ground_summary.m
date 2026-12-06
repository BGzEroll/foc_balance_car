function ground_summary(root)
files=[dir(fullfile(root,'floor-*.csv'));dir(fullfile(root,'reference-*.csv'))];out=struct([]);
for k=1:numel(files)
 if contains(files(k).name,'-dob'),continue;end
 T=readtable(fullfile(root,files(k).name));if ~ismember('ms',T.Properties.VariableNames),continue;end
 r.name=files(k).name;r.seconds=(T.ms(end)-T.ms(1))/1000;r.samples=height(T);
 r.speed_rms=rms(T.speed);r.speed_peak=max(abs(T.speed));r.speed_error_rms=rms(T.speed-T.ref_speed);
 r.pitch_peak_deg=max(abs(T.pitch))*180/pi;r.yaw_error_rms=rms(T.yaw_rate-T.ref_yaw_rate);r.saturated=sum(T.saturated);
 use=T.ms>=10000;r.late_speed_rms=rms(T.speed(use));r.late_position_pp=range(T.distance(use));r.late_yaw_pp_deg=range(T.yaw(use))*180/pi;out=[out;r];
end
fid=fopen(fullfile(root,'ground-summary.json'),'w');fwrite(fid,jsonencode(out,PrettyPrint=true));fclose(fid);
end
