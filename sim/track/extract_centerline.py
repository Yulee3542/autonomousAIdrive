#!/usr/bin/env python3
"""Extract the road centerline (metres, track-centered) from the rulebook CAD
raster by tracing the cyan dashed center-line, ordering it into a loop, and
fitting a periodic cubic spline. Writes centerline.npy (Nx2)."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.interpolate import splprep, splev

IMG='track_hi-10.png'
def main():
    from PIL import Image
    im=np.asarray(Image.open(IMG).convert('RGB')).astype(int)
    r,g,b=im[...,0],im[...,1],im[...,2]; sat=im.max(2)-im.min(2)
    colored=((r<235)|(g<235)|(b<235))&(sat>25)
    ys,xs=np.where(colored); rr,gg,bb=im[ys,xs,0],im[ys,xs,1],im[ys,xs,2]
    red=(rr>gg+15)&(rr>bb+15); cyan=(bb>rr+10)&(gg>rr+10)
    rX,rY=xs[red],ys[red]
    x0,x1,y0,y1=rX.min(),rX.max(),rY.min(),rY.max()
    SCALE=14500.0/(y1-y0); cxpx=(x0+x1)/2; cypx=(y0+y1)/2
    def tw(px,py): return (px-cxpx)*SCALE/1000.0, -(py-cypx)*SCALE/1000.0
    Xw,Yw=tw(xs[cyan],ys[cyan]); pts=np.column_stack([Xw,Yw])
    # grid-cluster to ~0.06 m
    cell=0.06; d={}
    for k,p in zip(map(tuple,np.floor(pts/cell).astype(int)),pts): d.setdefault(k,[]).append(p)
    nodes=np.array([np.mean(v,0) for v in d.values()])
    # largest connected component (link <= 0.7 m)
    tree=cKDTree(nodes); par=list(range(len(nodes)))
    def find(a):
        while par[a]!=a: par[a]=par[par[a]]; a=par[a]
        return a
    for a,b in tree.query_pairs(0.7):
        ra,rb=find(a),find(b)
        if ra!=rb: par[ra]=rb
    comp={}
    for i in range(len(nodes)): comp.setdefault(find(i),[]).append(i)
    sub=nodes[max(comp.values(),key=len)]
    # drop contamination: top-center (crosswalk/start/IN) + the y~4.2 dimension row
    x,y=sub[:,0],sub[:,1]
    drop=((x>=-1.5)&(x<=1.5)&(y>=5.25)) | ((x>=2.8)&(x<=4.6)&(y>=4.05)&(y<=4.35))
    sub=sub[~drop]
    # farthest-point sample to even spacing, angle-sort, 2-opt
    K=150; P=sub.copy(); idx=[int(np.argmin(P[:,1]))]; dd=np.full(len(P),1e18)
    for _ in range(K-1):
        dd=np.minimum(dd,np.sum((P-P[idx[-1]])**2,1)); idx.append(int(np.argmax(dd)))
    fps=P[idx]; c=fps.mean(0)
    loop=fps[np.argsort(np.arctan2(fps[:,1]-c[1],fps[:,0]-c[0]))]
    n=len(loop); improved=True; it=0
    while improved and it<60:
        improved=False; it+=1
        for i in range(n-1):
            for k in range(i+2, n if i>0 else n-1):
                a,bb2=loop[i],loop[i+1]; cc,dd2=loop[k],loop[(k+1)%n]
                if (np.hypot(*(a-bb2))+np.hypot(*(cc-dd2))) > (np.hypot(*(a-cc))+np.hypot(*(bb2-dd2)))+1e-9:
                    loop[i+1:k+1]=loop[i+1:k+1][::-1]; improved=True
    # periodic spline, arc-length uniform resample to 1 cm
    tck,_=splprep([loop[:,0],loop[:,1]],s=0.5,per=1,k=3)
    uu=np.linspace(0,1,8000,endpoint=False); cx,cy=splev(uu,tck)
    s=np.concatenate([[0],np.cumsum(np.hypot(np.diff(cx),np.diff(cy)))])
    total=s[-1]+np.hypot(cx[0]-cx[-1],cy[0]-cy[-1])
    N=int(round(total/0.01)); su=np.linspace(0,total,N,endpoint=False)
    cl=np.column_stack([np.interp(su,s,cx,period=total),np.interp(su,s,cy,period=total)])
    # ensure CCW
    area=np.sum(cl[:,0]*np.roll(cl[:,1],-1)-np.roll(cl[:,0],-1)*cl[:,1])
    if area<0: cl=cl[::-1]
    np.save('centerline.npy',cl)
    np.save('scale_meta.npy',np.array([SCALE,cxpx,cypx]))
    print(f"centerline: {len(cl)} pts, perimeter {total:.2f} m, "
          f"bbox x[{cl[:,0].min():.2f},{cl[:,0].max():.2f}] y[{cl[:,1].min():.2f},{cl[:,1].max():.2f}] CCW={area>0}")
if __name__=='__main__': main()
