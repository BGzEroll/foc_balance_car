function identify_tune(root)
files=dir(fullfile(root,'baseline-*.csv')); X=[];Y=[];
for k=1:numel(files)
 if contains(files(k).name,'yaw'),continue;end
 T=readtable(fullfile(root,files(k).name));if height(T)<200,continue;end
 t=T.ms/1000;dt=median(diff(t));v=T.speed;theta=T.pitch;q=T.pitch_rate;u=T.cmd_l+T.cmd_r;
 % Use commanded common current: 400 Hz inner loop is much faster than body dynamics.
 Z=smoothdata([theta,q,v,u],1,'sgolay',5);
 d=[gradient(Z(:,3),dt),gradient(Z(:,2),dt)];
 use=find(t>2.1 & t<t(end)-1);X=[X;Z(use,:),ones(numel(use),1)];Y=[Y;d(use,:)];
end
coef=X\Y;prediction=X*coef;rsq=1-sum((Y-prediction).^2)./sum((Y-mean(Y)).^2);
A=[0 1 0 0;0 coef(3,1) coef(1,1) coef(2,1);0 0 0 1;0 coef(3,2) coef(1,2) coef(2,2)];
B=[0;coef(4,1);0;coef(4,2)];
baseline=[.82,20,2.1,2.2];opts=optimset('MaxIter',180,'MaxFunEvals',400,'Display','off','TolX',1e-3);
[g,cost]=fminsearch(@(z)objective(exp(z),A,B),log(baseline),opts);g=exp(g);
report.coefficients=coef;report.derivative_R2=rsq;report.A=A;report.B=B;
report.baseline=baseline;report.baseline_cost=objective(baseline,A,B);report.proposed=g;report.cost=cost;
report.candidates = [baseline;g;.65,26,2.1,1.2;.65,30,2.0,1.0;.8,30,2.0,1.2;.6,24,2.4,1.0];
report.candidate_costs = arrayfun(@(i)objective(report.candidates(i,:),A,B),1:size(report.candidates,1));
report.description='Continuous local grey-box least squares; closed-loop correlated data, validate candidate on hardware; no claim of unbiased plant identification.';
fid=fopen(fullfile(root,'tuning.json'),'w');fwrite(fid,jsonencode(report,PrettyPrint=true));fclose(fid);disp(report);
end
function cost=objective(g,A,B)
if any(g<[.25,14,1.3,.4])||any(g>[1.2,35,4.5,3]),cost=1e3+sum(g.^2);return;end
kv=g(1);kp=g(2);kd=g(3);pos=g(4);
K=[kp*kv*pos,kp*kv,kp,kd];Ac=A+B*K;
if any(real(eig(Ac))>-.05),cost=500+sum(max(real(eig(Ac)),0).^2);return;end
% Linear model follows the position ramp and speed pulse used on hardware.
t=(0:.01:4)';vref=.16*(t>=.2 & t<.85);pref=cumsum(vref)*.01;
u=-kp*kv*(vref+pos*pref);sys=ss(Ac,B,eye(4),zeros(4,1));z=lsim(sys,u,t);
speed=z(:,2);theta=z(:,3);current=z*K'+u;
cost=mean((speed-vref).^2)+.025*mean(theta.^2)+.00005*mean(current.^2)+.15*max(0,max(speed)-.18)^2;
end
