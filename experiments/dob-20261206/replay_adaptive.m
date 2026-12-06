function replay_adaptive(root,bvalues,prefix)
if nargin<3,prefix='original';end
if nargin<2,bvalues=[440 440];end
files=dir(fullfile(root,[prefix '-*.csv']));out=struct([]);
% Compare pole scheduling, not DOB on/off. All candidates retain compensation.
configs=[55 55 1;45 45 1;35 55 .5;35 55 1;30 55 .5;35 70 .5;40 60 .5];
for k=1:numel(files)
 T=readtable(fullfile(root,files(k).name));t=T.us*1e-6;motor=1+contains(files(k).name,'-r-');b=bvalues(motor);
 for c=1:size(configs,1)
  config=configs(c,:);e=0;v=T.speed(1);d=T.disturbance(1)*440;vs=zeros(height(T),1);ds=vs;vs(1)=v;ds(1)=d;
  for i=2:height(T)
   dt=t(i)-t(i-1);f=config(1)+(config(2)-config(1))*min(abs(v)/config(3),1);p=1/(1+2*pi*f*dt);q=1-p;
   acc=b*T.iq(i)+d;r=e+T.angle(i)-T.angle(i-1)-(v+.5*dt*acc)*dt;e=p^3*r;
   v=v+acc*dt+1.5*q*q*(1+p)/dt*r;d=d+q^3/dt^2*r;vs(i)=v;ds(i)=d;
  end
  use=t>.08;rr.name=files(k).name;rr.motor=motor-1;rr.config=config;rr.b=b;rr.speed_rms=rms(vs(use));rr.firmware_speed_rmse=rms(vs(use)-T.speed(use));rr.d_rms_A=rms(ds(use)/b);
  tu=(.08:.001:.42)';theta=interp1(t,T.angle,tu);theta=smoothdata(theta,'sgolay',11);vref=gradient(theta,.001);vv=interp1(t,vs,tu);rr.speed_rmse=rms(vv(10:end-10)-vref(10:end-10));
  rr.time=tu;rr.speed=vv;out=[out;rr];
 end
end
fid=fopen(fullfile(root,sprintf('%s-adaptive-%.0f-%.0f.json',prefix,bvalues)),'w');fwrite(fid,jsonencode(out,PrettyPrint=true));fclose(fid);
end
