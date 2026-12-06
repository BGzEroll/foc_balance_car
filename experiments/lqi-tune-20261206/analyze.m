function analyze(root)
files=dir(fullfile(root,'*.csv')); result=struct([]);
for k=1:numel(files)
 f=fullfile(root,files(k).name);T=readtable(f);if height(T)<30||~ismember('ms',T.Properties.VariableNames),continue;end
 t=T.ms/1000; dt=median(diff(t));
 out.name=files(k).name;out.samples=height(T);out.seconds=t(end);out.voltage=[min(T.voltage),max(T.voltage)];
 out.speed_rmse=sqrt(mean((T.speed-T.ref_speed).^2));out.yaw_rmse=sqrt(mean((T.yaw_rate-T.ref_yaw_rate).^2));
 out.position_rmse=sqrt(mean((T.distance-T.ref_position).^2));out.yaw_angle_rmse=sqrt(mean(wrap(T.yaw-T.ref_yaw).^2));
 out.pitch_peak_deg=max(abs(T.pitch))*180/pi;out.saturated_fraction=mean(T.saturated);out.dt_us=[median(T.dt_us),prctile(T.dt_us,99),max(T.dt_us)];
 out.static=[];out.static_matched=[];
 if contains(files(k).name,'static')
  q=t>=10;out.static=struct('speed_rms_mm_s',1000*rms(T.speed(q)), ...
   'position_pp_mm',1000*range(T.distance(q)),'yaw_pp_deg',range(T.yaw(q))*180/pi, ...
   'current_rms_A',sqrt(mean([T.cmd_l(q);T.cmd_r(q)].^2)), ...
   'pitch_pp_deg',range(T.pitch(q))*180/pi);
  q=t>=10 & t<=65;out.static_matched=struct('speed_rms_mm_s',1000*rms(T.speed(q)), ...
   'position_pp_mm',1000*range(T.distance(q)),'yaw_pp_deg',range(T.yaw(q))*180/pi);
 end
 out.step=[];
 isyaw=any(abs(T.ref_yaw_rate)>.01)&&~any(abs(T.ref_speed)>.01);
 if isyaw,ref=T.ref_yaw_rate;response=T.yaw_rate;threshold=.10;else,ref=T.ref_speed;response=T.speed;threshold=.02;end
 edges=find(abs(ref(2:end))>.01 & abs(ref(1:end-1))<.001)+1;
 for j=1:numel(edges)
  i=edges(j);last=find(abs(ref(i:end))<.001,1)+i-1;if isempty(last),continue;end
  % Classify pulses, not sine starts.
  if max(abs(diff(ref(i:last-1))))>.001,continue;end
  stop=min(height(T),last+round(2/dt));segment=sign(ref(i))*response(i:stop);
  a=find(segment>=abs(ref(i))*.5,1);b=find(segment>=abs(ref(i))*.9,1);
  delay50=NaN;delay90=NaN;if ~isempty(a),delay50=t(i+a-1)-t(i);end;if ~isempty(b),delay90=t(i+b-1)-t(i);end
  settle=NaN;for n=last:stop-round(.3/dt),if all(abs(response(n:n+round(.3/dt)))<threshold),settle=t(n)-t(last);break;end,end
  out.step=[out.step;ref(i),delay50,delay90,max(segment),settle];
 end
 out.frequencies=[];
 if contains(files(k).name,'sine')||contains(files(k).name,'combo')
  m=T.phase==1;t1=t(m);a=ref(m);b=response(m);
  [~,idx]=max(abs(fft(a-mean(a))));n=numel(a);freq=(idx-1)/(n*dt);if freq>1/(2*dt),freq=1/dt-freq;end
  X=[sin(2*pi*freq*t1),cos(2*pi*freq*t1),ones(size(t1))];ca=X\a;cb=X\b;
  out.frequencies=[freq,norm(cb(1:2))/norm(ca(1:2)),wrap(atan2(cb(2),cb(1))-atan2(ca(2),ca(1)))*180/pi];
 end
 if isempty(result),result=out;else,result(end+1)=out;end
end
fid=fopen(fullfile(root,'metrics.json'),'w');fwrite(fid,jsonencode(result,PrettyPrint=true));fclose(fid);
disp(struct2table(rmfield(result,{'step','frequencies','voltage','dt_us','static','static_matched'})));
end
function x=wrap(x),x=atan2(sin(x),cos(x));end
