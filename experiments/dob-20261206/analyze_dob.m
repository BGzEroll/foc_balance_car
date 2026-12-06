function analyze_dob(root,prefix)
if nargin<2,prefix='original';end
set(groot,'DefaultFigureVisible','off');
files=dir(fullfile(root,[prefix '-*.csv'])); reports=struct([]); traces={cell(0,1);cell(0,1)}; X=cell(2,1);Y=cell(2,1);
for k=1:numel(files)
 name=files(k).name; motor=1+contains(name,'-r-');T=readtable(fullfile(root,name));
 if height(T)<200,continue;end
 t=T.us*1e-6;t=t-t(1);angle=unwrap(T.angle);dt=median(diff(t));
 tu=(0:.001:t(end))';theta=interp1(t,angle,tu,'linear');iq=interp1(t,T.iq,tu,'linear');
 theta=smoothdata(theta,'sgolay',11);v=gradient(theta,.001);v=smoothdata(v,'sgolay',11);a=gradient(v,.001);
 iqf=smoothdata(iq,'sgolay',11);use=tu>.025 & tu<tu(end)-.025;
 r.name=name;r.samples=height(T);r.seconds=t(end);r.dt_us=1e6*[mean(diff(t)),prctile(diff(t),99),max(diff(t))];
 r.speed_rms=rms(T.speed);r.speed_peak=max(abs(T.speed));r.angle_pp=range(T.angle);r.current_rms=rms(T.iq);
 r.disturbance_rms_A=rms(T.disturbance);r.compensation_rms_A=rms(max(-.35,min(.35,-.25*T.disturbance)));
 r.compensation_clip_fraction=mean(abs(T.disturbance*.25)>=.35);reports=[reports;r];
 traces{motor}{end+1}=struct('name',name,'t',t,'theta',angle,'iq',T.iq,'observed_speed',T.speed,'observed_d',T.disturbance,'tu',tu,'v',v,'a',a,'use',use);
 if contains(name,'pulse')||contains(name,'multi')
  X{motor}=[X{motor};iqf(use),v(use),tanh(v(use)/.25),ones(sum(use),1)];Y{motor}=[Y{motor};a(use)];
 end
end
models=struct([]);replays=struct([]);
for m=1:2
 if isempty(X{m}),continue;end
 coef=X{m}\Y{m};pred=X{m}*coef;model.motor=m-1;model.coefficients=coef;model.R2=1-sum((Y{m}-pred).^2)/sum((Y{m}-mean(Y{m})).^2);models=[models;model];
 % Replay the unmodified three-state observer at the captured encoder timestamps.
 for j=1:numel(traces{m})
  d=traces{m}{j};
  for b=[400 440 480 520]
   for hz=[25 35 45 55 70 90]
   for dhz=unique([10 15 25 35 hz])
    n=numel(d.t);speed=zeros(n,1);dist=zeros(n,1);e=0;speed(1)=d.observed_speed(1);dist(1)=d.observed_d(1)*b;
    for i=2:n
     dt=d.t(i)-d.t(i-1);acc=b*d.iq(i)+dist(i-1);res=e+d.theta(i)-d.theta(i-1)-(speed(i-1)+.5*dt*acc)*dt;
     pole=1/(1+2*pi*hz*dt);pd=1/(1+2*pi*dhz*dt);q=1-pole;qd=1-pd;gamma=q*q*qd;beta=q*q+2*q*qd-1.5*gamma;
     e=pole*pole*pd*res;
     speed(i)=speed(i-1)+acc*dt+beta/dt*res;
     dist(i)=dist(i-1)+gamma/(dt*dt)*res;
    end
    vu=interp1(d.t,speed,d.tu);du=interp1(d.t,dist/b,d.tu);refv=d.v;use=d.use & d.tu>.08;
    rr.name=d.name;rr.b=b;rr.hz=hz;rr.dhz=dhz;rr.speed_rmse=rms(vu(use)-refv(use));rr.disturbance_rms_A=rms(du(use));
    rr.compensation_rms_A=rms(max(-.35,min(.35,-.25*du(use))));rr.clip_fraction=mean(abs(du(use)*.25)>=.35);
    rr.original_speed_replay_rmse=rms(speed(d.t>.08)-d.observed_speed(d.t>.08));replays=[replays;rr];
   end
   end
  end
 end
end
result.reports=reports;result.models=models;result.replay=replays;
fid=fopen(fullfile(root,[prefix '-analysis.json']),'w');fwrite(fid,jsonencode(result,PrettyPrint=true));fclose(fid);
disp(models); for k=1:numel(models), fprintf('MOTOR %d b=%.4f viscous=%.4f coulomb=%.4f bias=%.4f R2=%.4f\n', models(k).motor,models(k).coefficients,models(k).R2);end
end
