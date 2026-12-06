function tune_reference(root)
m=jsondecode(fileread(fullfile(root,'interim-metrics.json')));d=jsondecode(fileread(fullfile(root,'selected-design.json')));K=d.common;w=[];G=[];
for name={'final-sine025.csv','final-sine05.csv','final-sine1.csv','final-sine2.csv'}
 r=m(strcmp({m.name},name{1}));a=r.frequencies;w(end+1)=2*pi*a(1);G(end+1)=a(2)*exp(1i*a(3)*pi/180);
end
s=1i*w;position=K(1)./s-K(5)./s.^2;base=position+K(2)./(1+.025*s);out=struct([]);r=struct;
for beta=.35:.05:1
 for lead=0:.025:.25
  for tau=[.05 .075 .1 .125]
   H=(beta+lead*s)./(1+tau*s);prediction=G.*(position+K(2)*H)./base;
   score=sum([1 1 .7 .2].*abs(prediction-1).^2)+.05*(lead/tau)^2;
   r.beta=beta;r.lead_s=lead;r.tau_s=tau;r.score=score;r.gain=abs(prediction);r.phase_deg=angle(prediction)*180/pi;r.initial_gain=lead/tau;out=[out;r];
  end
 end
end
[~,idx]=sort([out.score]);out=out(idx);disp(struct2table(out(1:12)));fid=fopen(fullfile(root,'reference-candidates.json'),'w');fwrite(fid,jsonencode(out,PrettyPrint=true));fclose(fid);
end
