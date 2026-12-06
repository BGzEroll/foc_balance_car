function summarize(root)
a=jsondecode(fileread(fullfile(root,'metrics.json')));names={a.name};summary=struct([]);
for name={'step16','manual16','yaw08','long12','position06','sine025','sine05','sine1','sine2','static'}
 for prefix={'baseline','baseline2','final'}
  idx=find(strcmp(names,[prefix{1} '-' name{1} '.csv']));if isempty(idx),continue;end
  r=a(idx);o.name=r.name;o.seconds=r.seconds;o.speed_rmse=r.speed_rmse;o.yaw_rmse=r.yaw_rmse;
  o.position_rmse=r.position_rmse;o.pitch_peak_deg=r.pitch_peak_deg;o.static=r.static;o.static_matched=r.static_matched;
  o.t50=NaN;o.t90=NaN;o.brake=NaN;o.brakes_valid=0;o.pulse_count=0;o.peak=NaN;o.frequency=r.frequencies;
  if ~isempty(r.step)
   o.pulse_count=size(r.step,1);o.t50=median(r.step(:,2),'omitnan');o.t90=median(r.step(:,3),'omitnan');
   o.peak=max(r.step(:,4));o.brake=median(r.step(:,5),'omitnan');o.brakes_valid=sum(isfinite(r.step(:,5)));
  end
  summary=[summary;o];
 end
end
fid=fopen(fullfile(root,'comparison.json'),'w');fwrite(fid,jsonencode(summary,PrettyPrint=true));fclose(fid);
disp(struct2table(rmfield(summary,{'static','static_matched','frequency'})));
end
