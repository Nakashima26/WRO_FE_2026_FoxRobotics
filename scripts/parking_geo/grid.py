import parkgeo as g, math, itertools, json, sys
from multiprocessing import Pool
g.STEP=3.0; g.R_INT=200.0
def mv(st,dirn,curv,stop,maxmm=700): return g.move(st,dirn,curv,stop,8.0,maxmm)
def man(args):
    s,th1,cs,e=args
    st=(284+e,s+g.W/2,0.0); t=math.radians(th1); mins=[]
    st,_,m=mv(st,-1,-1/g.R_REV,lambda x,y,p:p>=t); mins.append(m)
    if g.clearance(*st)<9: return None          # el arco ciego toco algo
    st,_,m=mv(st,-1,0,lambda x,y,p:g.ray(x,y,p)<=cs); mins.append(m)
    st,_,m=mv(st,-1,1/g.R_INT,lambda x,y,p:p<=math.radians(14) or g.ray(x,y,p)<=15); mins.append(m)
    n=3
    for k in range(6):
        if abs(math.degrees(st[2]))<=2: break
        if k%2==0: st,_,m=mv(st,1,-1/g.R_FWD,lambda x,y,p:p<=math.radians(0.5) or g.ray(x,y,p,False)<=15)
        else: st,_,m=mv(st,-1,1/g.R_INT,lambda x,y,p:p<=math.radians(0.5) or g.ray(x,y,p)<=15)
        n+=1
    x,y,p=st
    if g.inside(x,y,p) and abs(math.degrees(p))<=4: return (s,th1,cs,e,n,round(y-g.W/2),round(math.degrees(p),1))
    return None
if __name__=="__main__":
    jobs=list(itertools.product((200,230,260,290),range(20,66,5),range(40,300,30),range(-100,301,10)))
    with Pool(8) as pool: r=[x for x in pool.map(man,jobs,chunksize=50) if x]
    json.dump(r,open('grid.json','w')); print(len(jobs),len(r))
