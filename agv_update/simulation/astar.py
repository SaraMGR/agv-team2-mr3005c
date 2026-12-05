import numpy as np, heapq, math, json
RES=0.05; OX,OY=-2.0,-2.5; W,H=150,190
def col(x): return int(round((x-OX)/RES))
def row(y): return int(round((y-OY)/RES))
def build():
    m=np.full((H,W),100,np.int8)
    def free(x0,x1,y0,y1,v=0): m[row(y0):row(y1)+1, col(x0):col(x1)+1]=v
    free(0,5.0,0,5.3); free(0.5,4.5,0.5,4.8,100); free(3.30,4.75,3.60,5.05)
    free(4.25,4.75,-2.20,0.25); free(4.10,4.60,5.05,5.85); free(0.45,0.95,5.05,6.80); free(-1.80,0.25,2.25,2.75)
    return m
def inflate(m,n=4):
    occ=(m!=0); out=occ.copy()
    ys,xs=np.nonzero(occ)
    for dy in range(-n,n+1):
        for dx in range(-n,n+1):
            if dx*dx+dy*dy>n*n: continue
            yy=np.clip(ys+dy,0,H-1); xx=np.clip(xs+dx,0,W-1); out[yy,xx]=True
    return out
def astar(blk,s,g,pen=5.0):
    vec=[(-1,0),(1,0),(0,-1),(0,1)]
    start=(s,None); openl=[(0,0,s,None)]; best={(s,None):0}; parent={}
    while openl:
        f,gc,n,d=heapq.heappop(openl)
        if n==g:
            path=[n]; k=(n,d)
            while k in parent: k=parent[k]; path.append(k[0])
            return path[::-1]
        if gc>best.get((n,d),1e18): continue
        for dd in vec:
            nr,nc=n[0]+dd[0],n[1]+dd[1]
            if not(0<=nr<H and 0<=nc<W) or blk[nr,nc]: continue
            c=gc+1+(pen if d is not None and dd!=d else 0)
            if c<best.get(((nr,nc),dd),1e18):
                best[((nr,nc),dd)]=c; parent[((nr,nc),dd)]=(n,d)
                heapq.heappush(openl,(c+abs(nr-g[0])+abs(nc-g[1]),c,(nr,nc),dd))
    return None
def simplify(path):
    pts=[path[0]]
    for i in range(1,len(path)-1):
        a,b,c=path[i-1],path[i],path[i+1]
        if (b[0]-a[0],b[1]-a[1])!=(c[0]-b[0],c[1]-b[1]): pts.append(b)
    pts.append(path[-1]); return [(OX+c*RES, OY+r*RES) for r,c in pts]
TAGS={1:(4.30,0.30,90),2:(4.75,3.30,-90),3:(0.45,4.00,-90),4:(0.15,2.40,0)}
ST={1:(4.30,0.10,90),2:(4.80,3.90,180),3:(0.45,4.20,-90),4:(0.25,1.35,0)}
EXITS={1:(4.50,-1.90),2:(4.35,5.60),3:(0.70,6.50),4:(-1.50,2.50)}
if __name__=='__main__':
    m=build(); blk=inflate(m)
    out={}
    for t,(tx,ty,_) in TAGS.items():
        for s,(sx,sy,_) in ST.items():
            if t==s: continue
            b=blk.copy()
            for (x,y) in [(tx,ty),(sx,sy)]:
                r,c=row(y),col(x); b[max(0,r-4):r+5,max(0,c-4):c+5]&=(m[max(0,r-4):r+5,max(0,c-4):c+5]!=0)
            p=astar(b,(row(ty),col(tx)),(row(sy),col(sx)))
            out[f'{t}-{s}']=simplify(p) if p else None
            print(t,s, None if p is None else len(simplify(p)))
    json.dump(out,open('routes.json','w'))
    np.save('grid.npy',m)
