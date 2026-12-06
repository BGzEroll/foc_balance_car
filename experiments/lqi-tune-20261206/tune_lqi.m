function tune_lqi(root)
d=jsondecode(fileread(fullfile(root,'baseline-design.json')));
K=d.K(1,[1:4 7]);A=d.A(1:4,1:4);B=d.B(1:4,1);Ts=.005;
names={'step08','step16','manual16','position06','sine05'};data=cell(size(names));
for k=1:numel(names)
 T=readtable(fullfile(root,['prior-' names{k} '.csv']));t=(0:.02:T.ms(end)/1000)';
 pr=interp1(T.ms/1000,T.ref_position,t,'previous','extrap');vr=interp1(T.ms/1000,T.ref_speed,t,'previous','extrap');
 y=interp1(T.ms/1000,[T.speed T.pitch],t,'linear','extrap');
 pr=pr-mean(pr(t<.5));y=y-mean(y(t<.5,:),1);
 data{k}=struct('t',t,'r',[pr vr],'y',y);
end
% Fit bounded physical-model corrections by closed-loop prediction error.
% No acceleration differentiation, which is ill-conditioned on these 50 Hz logs.
lo=[.5 .5 .5 0 0];hi=[1.5 1.8 1.8 8 30];p0=[1 1 1 .05 .05];q0=atanh(2*(p0-lo)./(hi-lo)-1);
fun=@(q) residual(q,A,B,K,data(1:4),lo,hi);
[q,cost]=fminsearch(fun,q0,optimset('MaxIter',220,'MaxFunEvals',400,'Display','off','TolX',1e-4));
p=lo+(hi-lo).*(1+tanh(q))/2;[Af,Bf]=model(A,B,p);
fit.parameters=p;fit.parameter_names={'gravity_scale','translation_current_scale','pitch_current_scale','velocity_damping','pitch_damping'};
fit.cost=cost;fit.original_A=A;fit.original_B=B;fit.fitted_A=Af;fit.fitted_B=Bf;
fit.files=struct([]);
for k=1:numel(data)
 row.name=names{k};row.nominal_rmse=sqrt(mean((simulate(A,B,K,data{k}.r)-data{k}.y).^2));
 row.fitted_rmse=sqrt(mean((simulate(Af,Bf,K,data{k}.r)-data{k}.y).^2));fit.files=[fit.files;row];
end
write_json(root,'model-fit.json',fit);disp(fit.files);
% Each row is [position,velocity,pitch,pitch_rate,position_integral,R_common].
weights=[100 4 50 .25 25 .5;100 64 50 .25 25 .5;100 160 50 .25 25 .5; ...
 100 64 50 .6 25 .5;225 64 50 .6 25 .5;100 64 50 .25 100 .5; ...
 100 64 50 .6 25 .3;64 160 20 .6 25 .5;225 160 50 .6 100 .5];
candidates=struct([]);
for i=1:size(weights,1)
 w=weights(i,:);plant=c2d(ss(A,B,[1 0 0 0],0),Ts);
 kl=lqi(plant,diag(w(1:5)),w(6));
 yaw=c2d(ss([0 1;0 0],d.B(5:6,2),[1 0],0),Ts);
 ky=lqi(yaw,diag([80 2 1]),.5);
 row=struct('id',i-1,'weights',w,'common',kl,'differential',ky,'nominal_radius',radius(A,B,kl),'fitted_radius',radius(Af,Bf,kl));
 row.command=sprintf('LQI %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g',kl,ky);
 row.runtime_command=sprintf('LQI %.5g %.5g %.5g %.5g %.5g %.5g %.5g %.5g',kl,ky);
 % Small, matched position/velocity pulse for checking model predictions.
 t=(0:.02:8)';v=.16*(t>=1&t<1.65)-.16*(t>=4&t<4.65);r=[cumtrapz(t,v) v];
 yn=simulate(A,B,kl,r);yf=simulate(Af,Bf,kl,r);
 row.nominal_speed_rmse=rms(yn(:,1)-v);row.fitted_speed_rmse=rms(yf(:,1)-v);
 row.nominal_pitch_peak=max(abs(yn(:,2)));row.fitted_pitch_peak=max(abs(yf(:,2)));
 candidates=[candidates;row];disp(row.command);
end
write_json(root,'candidates.json',candidates);
end
function [A,B]=model(A,B,p)
A(2,3)=A(2,3)*p(1);A(4,3)=A(4,3)*p(1);
B(2)=B(2)*p(2);B(4)=B(4)*p(3);A(2,2)=-p(4);A(4,4)=-p(5);
end
function value=residual(q,A,B,K,data,lo,hi)
p=lo+(hi-lo).*(1+tanh(q))/2;[A,B]=model(A,B,p);
if radius(A,B,K)>=1,value=1e4;return;end
value=0;
for k=1:numel(data)
 e=simulate(A,B,K,data{k}.r)-data{k}.y;
 value=value+mean((e(:,1)/.10).^2)+.5*mean((e(:,2)/.08).^2);
end
end
function [Acl,Br]=closed(A,B,K)
Ts=.005;E=expm([A B;zeros(1,5)]*Ts);Ad=E(1:4,1:4);Bd=E(1:4,5);
Acl=[Ad-Bd*K(1:4) -Bd*K(5);-Ts 0 0 0 1];Br=[Bd*K(1) Bd*K(2);Ts 0];
end
function r=radius(A,B,K)
[Ac,~]=closed(A,B,K);r=max(abs(eig(Ac)));
end
function y=simulate(A,B,K,input)
[Ac,Br]=closed(A,B,K);Ad=Ac^4;Bd=(eye(5)+Ac+Ac^2+Ac^3)*Br;
C=zeros(2,5);C(1,2)=1;C(2,3)=1;
y=zeros(size(input));
for j=1:2
 [num,den]=ss2tf(Ad,Bd,C,zeros(2),j);
 for o=1:2,y(:,o)=y(:,o)+filter(num(o,:),den,input(:,j));end
end
end
function write_json(root,name,value)
fid=fopen(fullfile(root,name),'w');fwrite(fid,jsonencode(value,PrettyPrint=true));fclose(fid);
end
