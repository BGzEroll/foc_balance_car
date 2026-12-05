import csv, pathlib, time
import cv2, numpy as np
cv2.setNumThreads(2)
root=pathlib.Path(__file__).resolve().parent/'raw'/'camera';root.mkdir(exist_ok=True)
cap=cv2.VideoCapture('http://develop.home.arpa:18086/api/stream.mp4',cv2.CAP_FFMPEG,[cv2.CAP_PROP_OPEN_TIMEOUT_MSEC,6000,cv2.CAP_PROP_READ_TIMEOUT_MSEC,4000])
prev=0
with (root/'frames.csv').open('a',buffering=1) as f:
 w=csv.writer(f)
 while True:
  ok,im=cap.read()
  if not ok:raise RuntimeError('camera stopped')
  now=time.time()
  if now-prev<.5:continue
  prev=now;im=cv2.resize(im,(1280,720));b,g,r=np.moveaxis(im.astype('int16'),-1,0)
  mask=((b-g>22)&(r-g>30)&(r>80)&(b>75)&(abs(r-b)<82)).astype('uint8')
  mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),'uint8'))
  _,_,st,cent=cv2.connectedComponentsWithStats(mask);keep=(st[:,4]>=60)&(st[:,4]<9000)
  xy=np.average(cent[keep],axis=0,weights=st[keep,4]) if keep.any() else [float('nan')]*2
  w.writerow([now,*xy]);(root/'position.txt').write_text(f'{now:.3f} {xy[0]:.1f} {xy[1]:.1f}\n')
  cv2.imwrite(str(root/f'{now:.3f}.jpg'),im,[cv2.IMWRITE_JPEG_QUALITY,75]);cv2.imwrite(str(root/'latest.tmp.jpg'),im);(root/'latest.tmp.jpg').replace(root/'latest.jpg')
