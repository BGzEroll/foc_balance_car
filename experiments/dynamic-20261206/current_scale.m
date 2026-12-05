function current_scale(root)
r=jsondecode(fileread(fullfile(root,'current-metrics.json')));out=[];
for i=1:numel(r)
 f=r(i).frequency_hz;z=r(i).gain.*exp(1i*r(i).phase_deg*pi/180);j=find(f==400);
 objective=@(k)abs(20*log10(abs(k*z(j)/(1+(k-1)*z(j)))/abs(k*z(1)/(1+(k-1)*z(1))))+3);
 k=fminbnd(objective,.4,1.2);out=[out;r(i).axis,r(i).motor,k];
end
disp(out);writematrix(out,fullfile(root,'current-scale.csv'));
end
