function refine_lqi(root)
f=jsondecode(fileread(fullfile(root,'model-fit.json')));d=jsondecode(fileread(fullfile(root,'baseline-design.json')));
A=f.fitted_A;B=f.fitted_B;Ts=.005;E=expm([A B;zeros(1,5)]*Ts);Ad=E(1:4,1:4);Bd=E(1:4,5);
plant=c2d(ss(A,B,[1 0 0 0],0),Ts);
t=(0:Ts:9)';v=.16*(t>=1&t<1.65)-.16*(t>=4&t<4.65);p=cumtrapz(t,v);out=struct([]);
for qv=[40 80 160 250]
for qr=[.25 .6 1.2]
for tau=[0 .025 .05 .075]
K=lqi(plant,diag([100 qv 50 qr 25]),.5);x=zeros(5,1);vf=0;response=zeros(numel(t),4);u=zeros(size(t));
for i=1:numel(t)
 if tau==0,vf=v(i);else,vf=vf+(v(i)-vf)*(Ts/(tau+Ts));end
 u(i)=-K*[x(1)-p(i);x(2)-vf;x(3:5)];
 response(i,:)=x(1:4)';x=[Ad*x(1:4)+Bd*u(i);x(5)+Ts*(p(i)-x(1))];
end
r.weights=[100 qv 50 qr 25 .5];r.tau=tau;r.K=K;r.rmse=rms(response(:,2)-v);r.peak=max(abs(response(:,2)));r.current=max(abs(u))/2;
r.t50=t(find(t>=1 & response(:,2)>=.08,1))-1;
r.score=r.rmse+ .15*max(0,r.peak-.23)+.01*max(0,r.current-2);out=[out;r];
end
end
end
[~,order]=sort([out.score]);out=out(order);disp(struct2table(out(1:12)));fid=fopen(fullfile(root,'refined-candidates.json'),'w');fwrite(fid,jsonencode(out,PrettyPrint=true));fclose(fid);
end
