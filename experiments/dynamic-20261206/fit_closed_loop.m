function fit_closed_loop(root)
names={'baseline-step08.csv','baseline-step16.csv','baseline-step24.csv','baseline-sine05.csv','baseline-sine10.csv'};
for k=1:numel(names)
 T=readtable(fullfile(root,names{k})); t=(0:.02:T.ms(end)/1000)';
 v=interp1(T.ms/1000,T.speed,t,'linear','extrap');r=interp1(T.ms/1000,T.ref_speed,t,'previous','extrap');
 d=iddata(v,r,.02);d.InputName='speed command';d.OutputName='speed';
 if k==1,data=d;else,data=merge(data,d);end
end
opts=tfestOptions('EnforceStability',true,'Display','off');
sys=tfest(data,4,3,0,opts);[~,fit]=compare(data,sys);disp(sys);disp(fit);
s=tf('s');T0=tf(sys); C0=.82*(1+2.2/s); rows=[];
for kv=[.35 .5 .65 .82 1.0]
 for pos=[.4 .6 1 1.5 2.2]
  ratio=kv*(1+pos/s)/C0;
  tc=minreal(ratio*T0/(1+(ratio-1)*T0),1e-5);
  if ~isstable(tc),continue;end
  t=(0:.01:4)';r=.16*(t>=.2&t<.85);v=lsim(tc,r,t);
  score=mean((v-r).^2)+.2*max(0,max(v)-.19)^2;
  rows=[rows;kv,pos,score,max(v)];
 end
end
rows=sortrows(rows,3);out.fit=fit;out.numerator=sys.Numerator;out.denominator=sys.Denominator;out.candidates=rows;
fid=fopen(fullfile(root,'closed-loop-fit.json'),'w');fwrite(fid,jsonencode(out,PrettyPrint=true));fclose(fid);disp(rows);
end
