function frequency_identify(root)
F=dir(fullfile(root,'*.csv'));out=struct([]);
for k=1:numel(F)
 name=F(k).name;
 if contains(name,'tone25'),freq=25;elseif contains(name,'tone40'),freq=40;elseif contains(name,'multi'),freq=[10 25 55 100];else,continue;end
 T=readtable(fullfile(root,name));t=T.us*1e-6;use=t>.10 & t<.44;t=t(use);y=[T.angle(use),T.iq(use),T.speed(use),T.disturbance(use)];
 X=[ones(size(t)),t,t.^2];
 for f=freq,X=[X,sin(2*pi*f*t),cos(2*pi*f*t)];end
 c=X\y;res=y-X*c;
 for j=1:numel(freq)
  f=freq(j);z=c(2+2*j,:)+1i*c(3+2*j,:);B=-(2*pi*f)^2*z(1)/z(2);
  r.name=name;r.motor=double(contains(name,'-r-'));r.hz=f;r.theta_amplitude=abs(z(1));r.iq_amplitude=abs(z(2));r.acceleration_gain=abs(B);r.acceleration_phase=angle(B)*180/pi;r.B_real=real(B);r.B_imag=imag(B);
  H=z(3)/(1i*2*pi*f*z(1));r.speed_gain=abs(H);r.speed_phase=angle(H)*180/pi;r.angle_residual_rms=rms(res(:,1));r.speed_residual_rms=rms(res(:,3));out=[out;r];
 end
end
fid=fopen(fullfile(root,'frequency.json'),'w');fwrite(fid,jsonencode(out,PrettyPrint=true));fclose(fid);
for m=0:1
 rows=find([out.motor]==m & [out.hz]>=25 & [out.hz]<=40);w=2*pi*[out(rows).hz]';B=[out(rows).B_real]'+1i*[out(rows).B_imag]';
 if numel(rows)<2,continue;end
 % Fit b/(1-k/w^2-j*c/w), with a small encoder/current relative delay.
 fun=@(z)sum(abs((z(1)./(1-z(2)./w.^2-1i*z(3)./w)).*exp(-1i*w*z(4))-B).^2);
 z=fminsearch(fun,[440 1500 10 .0003],optimset('Display','off','MaxFunEvals',5000));
 fprintf('MOTOR %d inertia_gain=%.5f restoring=%.5f damping=%.5f delay_us=%.3f complex_rmse=%.3f\n',m,z(1),z(2),z(3),1e6*z(4),sqrt(fun(z)/numel(w)));
end
end
