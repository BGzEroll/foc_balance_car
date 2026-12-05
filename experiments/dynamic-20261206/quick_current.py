import pathlib,sys,math
import numpy as np
rows=[];run=0
for line in pathlib.Path(sys.argv[1]).read_text().splitlines():
 if ' CURRENT_BEGIN' in line:run+=1
 if ' CURRENT ' not in line or 'HOST' in line:continue
 x=[float(v)for v in line.split(' CURRENT ')[1].split()]
 if len(x)not in [12,15]:continue
 axis,motor,freq,n,s,c,ss,cc,sc,y,ys,yc=x[:12]
 X=[[ss,sc,s],[sc,cc,c],[s,c,n]];b=np.linalg.solve(X,[ys,yc,y])
 u=np.linalg.solve(X,[x[13],x[14],x[12]]) if len(x)==15 else [.22,0,0]
 rows.append([run,axis,motor,freq,np.hypot(*b[:2])/np.hypot(*u[:2]),np.angle(complex(*b[:2])/complex(*u[:2]))*180/np.pi])
a=np.array(rows)
for run in sorted(set(a[:,0]))[-4:]:
 for motor in [0,1]:
  r=a[(a[:,0]==run)&(a[:,2]==motor)];db=20*np.log10(r[:,4]/r[0,4]);cross=np.flatnonzero(db<=-3);bw=None
  if len(cross)and cross[0]>0:
   j=cross[0];bw=np.exp(np.interp(-3,db[j-1:j+1][::-1],np.log(r[j-1:j+1,3][::-1])))
  print('run',int(run),'axis',int(r[0,1]),'motor',motor,'bandwidth',None if bw is None else round(bw,1),'400dB',round(db[r[:,3]==400][0],2)if sum(r[:,3]==400)else None)
