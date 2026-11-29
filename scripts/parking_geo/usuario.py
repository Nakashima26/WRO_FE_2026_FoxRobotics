# Secuencia del usuario: R-EXT a th1, R-recta hasta ToF trasero cs, ADELANTE EXT hasta thf o ToF frontal 20,
# R-INT hasta 0 o ToF trasero 15; si falta, zigzag corto.
import parkgeo as g, math, itertools, json
from multiprocessing import Pool
g.STEP=3.0; g.R_INT=200.0
def mv(st,dirn,curv,stop,maxmm=700): return g.move(st,dirn,curv,stop,8.0,maxmm)
def man(args, out=False):
    s,th1,cs,thf,e=args
    st=(284+e,s+g.W/2,0.0); t=math.radians(th1); n=0
    st,_,m=mv(st,-1,-1/g.R_REV,lambda x,y,p:p>=t)
    if g.clearance(*st)<9: return None
    st,_,m=mv(st,-1,0,lambda x,y,p:g.ray(x,y,p)<=cs)
    for k in range(6):
        if abs(math.degrees(st[2]))<=2: break
        if k%2==0: st,_,m=mv(st,1,-1/g.R_FWD,lambda x,y,p:p<=math.radians(thf if k==0 else 0.5) or g.ray(x,y,p,False)<=20)
        else: st,_,m=mv(st,-1,1/g.R_INT,lambda x,y,p:p<=math.radians(0.5) or g.ray(x,y,p)<=15)
        n+=1
        if out: print(' ',k,[round(v) for v in st[:2]],round(math.degrees(st[2]),1),'tB',round(g.ray(*st)),'tF',round(g.ray(*st,back=False)))
    x,y,p=st
    if g.inside(x,y,p) and abs(math.degrees(p))<=4: return (s,th1,cs,thf,e,n,round(y-g.W/2),round(math.degrees(p),1))
    return None
if __name__=="__main__":
    jobs=list(itertools.product((230,260,290),range(40,71,5),(15,30,50,80),(10,15,20),range(-60,201,10)))
    with Pool(8) as pool: r=[x for x in pool.map(man,jobs,chunksize=50) if x]
    json.dump(r,open('usuario.json','w')); print(len(jobs),len(r))
