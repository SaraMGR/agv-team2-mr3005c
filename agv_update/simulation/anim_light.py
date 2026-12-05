import sys, json, math
sys.argv=['x','light']
src=open('mapa.py').read().split("name=f")[0].replace("L = dict(bg='#FFFFFF'","L = dict(bg='#F7F9FC'")
exec(src)
from matplotlib.patches import Polygon as Poly
import matplotlib.animation as animation
R=json.load(open('routes.json'))
routes=[(t,R[f'{t}-2']) for t in (1,2,3,4)]
V=1.0; WDEG=180.0; FPS=25
frames=[]  # (route_idx, x, y, yaw, trail_upto_point(list))
for ri,(t,pts) in enumerate(routes):
    yaw=TAGS[t][2]; x,y=pts[0]; trail=[(x,y)]
    for _ in range(int(0.6*FPS)): frames.append((ri,x,y,yaw,list(trail),'IDENTIFIED'))
    for (nx,ny) in pts[1:]:
        tgt=math.degrees(math.atan2(ny-y,nx-x)); d=(tgt-yaw+180)%360-180
        n=max(1,int(abs(d)/WDEG*FPS))
        for k in range(1,n+1): frames.append((ri,x,y,yaw+d*k/n,list(trail),'TURNING'))
        yaw=tgt; L=math.hypot(nx-x,ny-y); n=max(1,int(L/V*FPS))
        for k in range(1,n+1):
            px,py=x+(nx-x)*k/n,y+(ny-y)*k/n; frames.append((ri,px,py,yaw,trail+[(px,py)],'DRIVING'))
        x,y=nx,ny; trail.append((x,y))
    d=(180-yaw+180)%360-180; n=max(1,int(abs(d)/WDEG*FPS))
    for k in range(1,n+1): frames.append((ri,x,y,yaw+d*k/n,list(trail),'DOCKING'))
    for _ in range(int(1.0*FPS)): frames.append((ri,x,y,180,list(trail),'AT STATION 2'))
cols=['#2563EB','#0E8A9A','#7C3AED','#C2410C']
trail_line,=ax.plot([],[],lw=3.2,color=cols[0],zorder=12,solid_capstyle='round')
ghost=[ax.plot([],[],lw=2,alpha=0.45,color=c,zorder=11)[0] for c in cols]
robot=Poly([[0,0]],closed=True,fc='#FFFFFF',ec='#0F172A',lw=1.6,zorder=13); ax.add_patch(robot)
ax.set_xlim(-2.3,6.3)
hud=fig.text(0.06,0.895,'',color=C['txt'],fontsize=13,fontweight='bold',family='monospace')
sub=fig.text(0.70,0.955,'A* routes · time-lapse',color=C['sub'],fontsize=10)
lg.remove()
def body(x,y,yaw):
    a=math.radians(yaw); L,Wd=0.36,0.26
    pts=[(L/2,0),(L/2-0.10,Wd/2),(-L/2,Wd/2),(-L/2,-Wd/2),(L/2-0.10,-Wd/2)]
    return [(x+px*math.cos(a)-py*math.sin(a), y+px*math.sin(a)+py*math.cos(a)) for px,py in pts]
def upd(i):
    ri,x,y,yaw,tr,st=frames[i]
    for j in range(len(routes)):
        if j<ri: xs,ys=zip(*routes[j][1]); ghost[j].set_data(xs,ys)
        else: ghost[j].set_data([],[])
    xs,ys=zip(*tr); trail_line.set_data(xs,ys); trail_line.set_color(cols[ri])
    robot.set_xy(body(x,y,yaw))
    hud.set_text(f'START ID {routes[ri][0]}  →  STATION 2   |   {st:<12}|  x={x:5.2f} m  y={y:5.2f} m  ψ={((yaw+180)%360)-180:6.1f}°')
    return trail_line,robot,hud,*ghost
ani=animation.FuncAnimation(fig,upd,frames=len(frames),interval=1000/FPS,blit=False)
fig.set_dpi(110); fig.set_size_inches(12,11)
ani.save('agv_routes_light.mp4',writer=animation.FFMpegWriter(fps=FPS,bitrate=4000),dpi=110,savefig_kwargs={'facecolor':C['bg']})
print(len(frames))
