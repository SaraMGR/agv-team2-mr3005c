import numpy as np, json, math
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, FancyArrowPatch, Polygon, Circle, FancyBboxPatch
from PIL import Image
from astar import build, TAGS, ST, EXITS
import sys
THEME=sys.argv[1] if len(sys.argv)>1 else 'dark'
D = dict(bg='#0B1622', grid='#16283A', corr='#1E3A57', corr_e='#3E7CB1', isl='#0F1E2E', isl_h='#24445f',
         lidar='#5FD3F3', txt='#E6EEF6', sub='#8FA9C2', dim='#F2C14E', tag='#FF6B6B', st='#3DDC97', ex='#C792EA', route='#FFB454', rfid='#F2C14E', wall='#2C4A66')
L = dict(bg='#FFFFFF', grid='#EEF2F6', corr='#DCE8F4', corr_e='#2E75B6', isl='#F4F6F8', isl_h='#C9D6E2',
         lidar='#1F4E79', txt='#14263A', sub='#5B6F84', dim='#C0392B', tag='#D64545', st='#1E9E6A', ex='#8E44AD', route='#E67E22', rfid='#C98A00', wall='#9DB4CC')
C = D if THEME=='dark' else L
WITH_ROUTE = len(sys.argv)>2 and sys.argv[2]=='route'

fig,ax=plt.subplots(figsize=(12,11),dpi=250)
fig.patch.set_facecolor(C['bg']); ax.set_facecolor(C['bg'])
X0,X1,Y0,Y1=-2.3,8.4,-2.6,7.3
# grid
for x in np.arange(-2,6.01,0.5): ax.plot([x,x],[Y0,Y1],color=C['grid'],lw=0.5,zorder=0)
for y in np.arange(-2.5,7.01,0.5): ax.plot([X0,X1],[y,y],color=C['grid'],lw=0.5,zorder=0)

# LiDAR SLAM underlay (aligned)
im=np.array(Image.open('lab_alineado.pgm')); h,w=im.shape
ys,xs=np.nonzero(im<50)
px=-4.0+(xs+0.5)*0.05; py=-4.0+(h-1-ys+0.5)*0.05
sel=(px>X0)&(px<X1)&(py>Y0)&(py<Y1)
ax.scatter(px[sel],py[sel],s=2.2,c=C['lidar'],alpha=0.55,lw=0,zorder=1,label='LiDAR SLAM map (slam_toolbox + rf2o)')

# corridors (free cells of planning map)
m=build(); RES=0.05; OX,OY=-2.0,-2.5
free=np.ma.masked_where(m!=0, np.ones_like(m,float))
cm=matplotlib.colors.ListedColormap([C['corr']])
ax.imshow(free,origin='lower',extent=[OX-RES/2,OX+150*RES-RES/2,OY-RES/2,OY+190*RES-RES/2],cmap=cm,alpha=0.85,zorder=2,interpolation='nearest')
# enclosure outline
ax.add_patch(Rectangle((0,0),5.0,5.3,fill=False,ec=C['corr_e'],lw=1.6,zorder=3))
# island
isl=Polygon([(0.5,0.5),(4.5,0.5),(4.5,3.6),(3.3,3.6),(3.3,4.8),(0.5,4.8)],closed=True,fc=C['isl'],ec=C['corr_e'],lw=1.2,hatch='////',zorder=3)
isl.set_edgecolor(C['isl_h']); ax.add_patch(isl)
ax.add_patch(Polygon([(0.5,0.5),(4.5,0.5),(4.5,3.6),(3.3,3.6),(3.3,4.8),(0.5,4.8)],closed=True,fill=False,ec=C['corr_e'],lw=1.2,zorder=4))
ax.text(1.9,2.55,'CENTRAL ISLAND\n(Festo MPS cell)',color=C['sub'],ha='center',va='center',fontsize=11,fontweight='bold',zorder=5)

# dimensions
def dimh(x0,x1,y,label,off=0.12):
    ax.annotate('',xy=(x0,y),xytext=(x1,y),arrowprops=dict(arrowstyle='<->',color=C['dim'],lw=1),zorder=6)
    ax.plot([x0,x0],[y-0.08,y+0.08],color=C['dim'],lw=1,zorder=6); ax.plot([x1,x1],[y-0.08,y+0.08],color=C['dim'],lw=1,zorder=6)
    ax.text((x0+x1)/2,y+off,label,color=C['dim'],ha='center',va='bottom',fontsize=9,zorder=6,fontweight='bold')
def dimv(y0,y1,x,label,off=0.12):
    ax.annotate('',xy=(x,y0),xytext=(x,y1),arrowprops=dict(arrowstyle='<->',color=C['dim'],lw=1),zorder=6)
    ax.plot([x-0.08,x+0.08],[y0,y0],color=C['dim'],lw=1,zorder=6); ax.plot([x-0.08,x+0.08],[y1,y1],color=C['dim'],lw=1,zorder=6)
    ax.text(x+off,(y0+y1)/2,label,color=C['dim'],ha='left',va='center',fontsize=9,rotation=90,zorder=6,fontweight='bold')
dimh(0,5.0,-0.35,'5.00 m',off=-0.30)
dimv(0,5.3,5.35,'5.30 m')
dimh(0.5,4.5,0.75,'4.00 m',off=0.04)
dimv(0.5,4.8,0.75,'4.30 m',off=0.06)
ax.text(2.25,5.12,'corridor 0.50 m',color=C['sub'],fontsize=8,ha='center',va='center',zorder=6)

# exits
for k,(x,y) in EXITS.items():
    ax.add_patch(Circle((x,y),0.16,fc=C['ex'],ec='white' if THEME=='dark' else 'k',lw=0.6,zorder=8))
    ax.text(x,y,f'E{k}',color='white',ha='center',va='center',fontsize=8,fontweight='bold',zorder=9)
lab={1:(4.85,-1.9,'left'),2:(4.6,5.95,'center'),3:(0.95,6.85,'center'),4:(-1.5,2.95,'center')}
for k,(x,y,ha) in lab.items():
    ax.text(x if k!=1 else 4.75,y,f'Exit {k}',color=C['ex'],fontsize=9,ha=ha,va='center',fontweight='bold',zorder=9)

# start tags (robot pose facing the tag)
for k,(x,y,a) in TAGS.items():
    r=math.radians(a)
    ax.add_patch(FancyArrowPatch((x,y),(x+0.42*math.cos(r),y+0.42*math.sin(r)),arrowstyle='-|>',mutation_scale=14,color=C['tag'],lw=2,zorder=9))
    ax.add_patch(Rectangle((x-0.11,y-0.11),0.22,0.22,fc=C['tag'],ec='white' if THEME=='dark' else 'k',lw=0.6,zorder=10))
    ax.text(x,y,str(k),color='white',ha='center',va='center',fontsize=8,fontweight='bold',zorder=11)
tl={1:(4.0,0.28,'right','Start ID 1'),2:(4.98,3.05,'left','Start ID 2'),3:(0.72,4.05,'left','Start ID 3'),4:(0.12,2.05,'right','Start ID 4')}
for k,(x,y,ha,t) in tl.items(): ax.text(x,y,t,color=C['tag'],fontsize=9,ha=ha,va='center',fontweight='bold',zorder=11)

# stations
for k,(x,y,a) in ST.items():
    ax.add_patch(Circle((x,y),0.17,fc='none',ec=C['st'],lw=2,zorder=9))
    ax.add_patch(Circle((x,y),0.07,fc=C['st'],ec='none',zorder=9))
sl={1:(4.55,-0.05,'left','Station 1'),2:(5.10,4.25,'left','Station 2\nRFID dock'),3:(0.15,4.55,'right','Station 3'),4:(0.10,1.05,'right','Station 4')}
for k,(x,y,ha,t) in sl.items(): ax.text(x,y,t,color=C['st'],fontsize=9,ha=ha,va='center',fontweight='bold',zorder=11)
# RFID tag 200
ax.add_patch(Rectangle((3.32,3.78),0.10,0.22,fc=C['rfid'],ec='none',zorder=9))
ax.text(3.45,4.32,'AprilTag 200\n+ RFID card',color=C['rfid'],fontsize=8,ha='left',va='center',zorder=11)
ax.annotate('',xy=(4.45,3.9),xytext=(4.80,3.9),arrowprops=dict(arrowstyle='-|>',color=C['st'],lw=1.4,ls='--'),zorder=9)

if WITH_ROUTE:
    R=json.load(open('routes.json'))['1-2']
    xs,ys=zip(*R)
    ax.plot(xs,ys,color=C['route'],lw=3.2,alpha=0.95,zorder=7,solid_capstyle='round',label='A* route: ID 1 → Station 2')
    for (x,y) in R[1:-1]: ax.add_patch(Circle((x,y),0.06,fc=C['route'],ec='none',zorder=8))

# compass / origin
ax.annotate('',xy=(-1.6,-1.6),xytext=(-2.0,-1.6),arrowprops=dict(arrowstyle='-|>',color=C['txt'],lw=1.5))
ax.annotate('',xy=(-2.0,-1.2),xytext=(-2.0,-1.6),arrowprops=dict(arrowstyle='-|>',color=C['txt'],lw=1.5))
ax.text(-1.55,-1.6,'x',color=C['txt'],fontsize=10,va='center'); ax.text(-2.0,-1.12,'y',color=C['txt'],fontsize=10,ha='center')
ax.add_patch(Circle((0,0),0.05,fc=C['txt'],zorder=9)); ax.text(-0.08,-0.12,'(0,0)',color=C['txt'],fontsize=8,ha='right',va='top',zorder=9)
# scale bar
ax.add_patch(Rectangle((3.6,-2.35),1.0,0.06,fc=C['txt'],zorder=9)); ax.add_patch(Rectangle((3.6,-2.35),0.5,0.06,fc=C['bg'],ec=C['txt'],lw=0.8,zorder=9))
ax.text(4.1,-2.18,'1 m',color=C['txt'],fontsize=8,ha='center')

ax.set_xlim(X0,X1); ax.set_ylim(Y0,Y1); ax.set_aspect('equal'); ax.axis('off')
fig.text(0.06,0.955,'AGV ARENA MAP',color=C['txt'],fontsize=22,fontweight='bold')
fig.text(0.06,0.93,'Planning grid (0.05 m cells) overlaid on the LiDAR SLAM map · Team 2 · MR3005C.602',color=C['sub'],fontsize=11)
# legend
from matplotlib.lines import Line2D
h=[Line2D([0],[0],marker='o',color='none',markerfacecolor=C['lidar'],markersize=5,label='LiDAR SLAM walls'),
   Rectangle((0,0),1,1,fc=C['corr'],ec=C['corr_e'],label='Driveable corridors (A* grid)'),
   Rectangle((0,0),1,1,fc=C['tag'],label='Start pose + AprilTag ID'),
   Line2D([0],[0],marker='o',color=C['st'],markerfacecolor=C['st'],ls='none',markersize=8,label='Station'),
   Line2D([0],[0],marker='o',color='none',markerfacecolor=C['ex'],markersize=9,label='Exit')]
if WITH_ROUTE: h.append(Line2D([0],[0],color=C['route'],lw=3,label='A* route ID 1 → Station 2'))
lg=ax.legend(handles=h,loc='center left',bbox_to_anchor=(0.775,0.5),fontsize=9,frameon=True,facecolor=C['bg'],edgecolor=C['wall'],labelcolor=C['txt'])
plt.subplots_adjust(left=0.03,right=0.97,top=0.92,bottom=0.02)
name=f"arena_map_{THEME}{'_route' if WITH_ROUTE else ''}"
plt.savefig(name+'.png',facecolor=C['bg']); plt.savefig(name+'.svg',facecolor=C['bg'])
print(name)
