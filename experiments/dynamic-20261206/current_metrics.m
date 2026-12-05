function current_metrics(root)
lines=readlines(fullfile(root,'final.log'));all=[];run=0;
for i=1:numel(lines)
 line=char(lines(i));j=strfind(line,'CURRENT_BEGIN');if ~isempty(j),run=run+1;end
 j=strfind(line,' CURRENT ');if isempty(j),continue;end
 a=sscanf(line(j+9:end),'%f');if ~ismember(numel(a),[12,15]),continue;end
 n=a(4);sn=a(5);cs=a(6);ss=a(7);cc=a(8);sc=a(9);y=a(10);ys=a(11);yc=a(12);
 X=[ss,sc,sn;sc,cc,cs;sn,cs,n];b=X\[ys;yc;y];u=[.22;0;0];actual=numel(a)==15;
 if actual,u=X\[a(14);a(15);a(13)];end
 phase=angle(complex(b(1),b(2))/complex(u(1),u(2)))*180/pi;
 all=[all;run,a(1:4)',hypot(b(1),b(2))/hypot(u(1),u(2)),phase,actual];
end
report=struct([]);
for k=unique(all(:,1))'
 for motor=0:1
  x=all(all(:,1)==k & all(:,3)==motor,:);if size(x,1)<8,continue;end
  f=x(:,4);gain=x(:,6);db=20*log10(gain/gain(1));j=find(db(2:end)<=-3,1)+1;bw=NaN;
  if ~isempty(j),bw=exp(interp1(db(j-1:j),log(f(j-1:j)),-3));end
  r.run=k;r.axis=x(1,2);r.motor=motor;r.bandwidth=bw;r.frequency_hz=f';r.gain=gain';r.relative_db=db';r.phase_deg=x(:,7)';r.actual_pi_reference=logical(x(1,8));
  if isempty(report),report=r;else,report(end+1)=r;end
 end
end
fid=fopen(fullfile(root,'current-metrics.json'),'w');fwrite(fid,jsonencode(report,PrettyPrint=true));fclose(fid);
disp(struct2table(rmfield(report,{'frequency_hz','gain','relative_db','phase_deg'})));
end
