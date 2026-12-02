import sys,numpy as np
from PIL import Image,ImageDraw,ImageFilter
src,out=sys.argv[1],sys.argv[2]
im=Image.open(src).convert('RGB');W,H=im.size
car=[(48,600),(60,560),(100,505),(106,470),(150,430),(230,395),(330,370),(450,345),(575,328),(640,290),(720,235),(810,186),(850,165),(1000,150),(1150,148),(1250,153),(1340,163),(1450,183),(1560,215),(1625,255),(1650,300),(1700,305),(1780,322),(1830,360),(1848,392),(1862,440),(1882,490),(1888,560),(1880,612),(1866,642),(1830,668),(1816,700),(1800,750),(1762,786),(1700,797),(1640,787),(1600,762),(1560,742),(1400,756),(1200,780),(1020,796),(1002,822),(962,870),(900,892),(840,887),(792,852),(772,814),(620,812),(450,802),(300,792),(170,782),(110,752),(58,742),(46,700)]
glass=[[(600,332),(640,300),(720,240),(812,190),(1000,180),(1172,207),(1130,300),(1096,372),(890,366),(640,342)],[(1215,212),(1300,203),(1450,200),(1575,230),(1636,296),(1626,340),(1450,358),(1290,372),(1300,345),(1290,315),(1205,318),(1170,350),(1160,372),(1192,290)]]
head=[(492,528),(560,496),(740,478),(770,500),(742,552),(660,570),(498,566)]
roof=[(800,192),(850,160),(1000,145),(1150,143),(1340,158),(1460,180),(1570,214),(1640,265),(1656,302),(1636,298),(1575,232),(1450,200),(1300,203),(1196,207),(1000,182),(812,193)]
hood=[(106,470),(150,430),(230,395),(330,370),(450,345),(575,328),(640,342),(890,366),(1112,374),(1100,400),(1062,420),(980,440),(800,472),(700,486),(600,498),(450,490),(300,472),(150,458)]
mirror=[(1178,330),(1200,314),(1290,312),(1302,345),(1292,378),(1210,388),(1178,378)]
stripes=[[(222,447),(262,451),(862,360),(838,356)],[(282,453),(322,457),(904,364),(880,361)]]
# hide badges
a=np.asarray(im).astype(np.float32)
def fill_circle(cx,cy,r,col):
    yy,xx=np.ogrid[:H,:W];m=(xx-cx)**2+(yy-cy)**2<=r*r;a[m]=col
patch=a[478:500,240:262].mean(axis=(0,1))
yy,xx=np.ogrid[:H,:W];m=(xx-283)**2+(yy-481)**2<=19**2
a[m]=a[m]*0+patch
# blend roundel area with a soft gradient copy from the left
fill_circle(880,718,15,np.array([38,38,40]));fill_circle(1700,640,12,np.array([38,38,40]))
a[530:552,372:416]=np.array([22,22,24])
im=Image.fromarray(a.clip(0,255).astype(np.uint8))
def mask(polys,blur=1.5,erode=0):
    m=Image.new('L',(W,H),0);d=ImageDraw.Draw(m)
    for p in polys:d.polygon(p,fill=255)
    if erode:m=m.filter(ImageFilter.MinFilter(erode))
    return np.asarray(m.filter(ImageFilter.GaussianBlur(blur))).astype(np.float32)/255
A=mask([car],1.4,7);G=mask(glass,2);Hd=mask([head],2)
rgb=np.asarray(im).astype(np.float32)/255
L=rgb@np.array([.299,.587,.114]);mx=rgb.max(2);mn=rgb.min(2);sat=(mx-mn)/(mx+1e-4)
def ss(e0,e1,x):t=np.clip((x-e0)/(e1-e0),0,1);return t*t*(3-2*t)
paint=ss(.22,.38,L)*(1-ss(.1,.24,sat))*A*(1-G)*(1-Hd)
# region ids
reg=np.zeros((H,W),np.uint8)
for v,p in [(1,[roof]),(2,[hood]),(3,[mirror]),(4,stripes)]:
    m=Image.new('L',(W,H),0);ImageDraw.Draw(m).polygon if False else None
    d=ImageDraw.Draw(m)
    for q in p:d.polygon(q,fill=255)
    reg[np.asarray(m)>127]=v
gl=G*A*(1-ss(.55,.75,L))
# crop and scale
x0,y0,x1,y1=30,130,1900,905
sc=1400/(x1-x0);nw,nh=1400,round((y1-y0)*sc)
def crop(arr,mode,res=Image.LANCZOS):
    return Image.fromarray(arr,mode).crop((x0,y0,x1,y1)).resize((nw,nh),res)
photo=np.dstack([np.asarray(im),(A*255).astype(np.uint8)])
crop(photo,'RGBA').save(out+'/car.webp',quality=86,method=6)
maps=np.dstack([(paint*255).astype(np.uint8),reg*40,(gl*255).astype(np.uint8)])
crop(maps,'RGB',Image.NEAREST).save(out+'/maps.png',optimize=True)
print(nw,nh)
