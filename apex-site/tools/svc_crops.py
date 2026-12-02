"""Crop three service-card photos from the source M2 photo.
Usage: python3 -I tools/svc_crops.py source/m2-alpine-white-elise240sx.jpg site/img"""
import sys,numpy as np
from PIL import Image,ImageDraw
src,out=sys.argv[1],sys.argv[2]
im=np.asarray(Image.open(src).convert('RGB')).astype(np.float32)/255
def save(a,box,name,w=640,h=360):
    x0,y0,x1,y1=box
    c=Image.fromarray((np.clip(a,0,1)*255).astype(np.uint8)).crop(box)
    # cover-crop to w:h
    r=w/h;cw,ch=c.size
    if cw/ch>r:nw=int(ch*r);c=c.crop(((cw-nw)//2,0,(cw-nw)//2+nw,ch))
    else:nh=int(cw/r);c=c.crop((0,(ch-nh)//2,cw,(ch-nh)//2+nh))
    c.resize((w,h),Image.LANCZOS).save(f'{out}/{name}.webp',quality=82,method=6)
L=im@np.array([.299,.587,.114]);sat=(im.max(2)-im.min(2))/(im.max(2)+1e-4)
def ss(a,b,x):t=np.clip((x-a)/(b-a),0,1);return t*t*(3-2*t)
# 1 detailing: hood, headlight and front wing, untouched
save(im,(470,330,1130,700),'svc-detail')
# 2 wraps: door and rear wing recoloured satin kerb red (car outline traced in tools/prep.py)
CAR=[(48,600),(60,560),(100,505),(106,470),(150,430),(230,395),(330,370),(450,345),(575,328),(640,290),(720,235),(810,186),(850,165),(1000,150),(1150,148),(1250,153),(1340,163),(1450,183),(1560,215),(1625,255),(1650,300),(1700,305),(1780,322),(1830,360),(1848,392),(1862,440),(1882,490),(1888,560),(1880,612),(1866,642),(1830,668),(1816,700),(1800,750),(1762,786),(1700,797),(1640,787),(1600,762),(1560,742),(1400,756),(1200,780),(1020,796),(1002,822),(962,870),(900,892),(840,887),(792,852),(772,814),(620,812),(450,802),(300,792),(170,782),(110,752),(58,742),(46,700)]
m=Image.new('L',(im.shape[1],im.shape[0]),0);ImageDraw.Draw(m).polygon(CAR,fill=255)
inside=np.asarray(m).astype(np.float32)/255
yy0,xx0=np.mgrid[:im.shape[0],:im.shape[1]]
im[((xx0-1700)**2+(yy0-640)**2)<=13**2]=np.array([.15,.15,.16])
paint=ss(.22,.38,L)*(1-ss(.1,.24,sat))*inside
s=np.clip(1+(L-.8)*2.6,.2,1.3);s2=1+(s-1)*.8
c=np.array([.784,.063,.18])
r=np.clip(s2-.72,0,None)/.4;r=r*r*.2
v=c*s2[...,None]+(1-c)*r[...,None]
h=(ss(.86,.985,L)*.35)[...,None];v=v+(1-v)*h
wrap=im*(1-paint[...,None])+v*paint[...,None]
save(wrap,(1100,300,1840,716),'svc-wrap')
# 3 tint: side glass darkened to a deep tint
box=(1160,190,1640,460)
glass=(1-ss(.35,.6,L))*(1-ss(.15,.3,sat))
yy,xx=np.mgrid[:im.shape[0],:im.shape[1]]
inwin=((yy>200)&(yy<375)&(xx>1190)&(xx<1640)).astype(np.float32)
k=1-.6*glass*inwin
save(im*k[...,None],box,'svc-tint')
