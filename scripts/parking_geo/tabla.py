import grid, itertools
from multiprocessing import Pool
S=(220,230,245,260,275,290,305); T=(55,); CS=range(40,241,20); E=range(-60,121,5)
if __name__=="__main__":
    jobs=list(itertools.product(S,T,CS,E))
    with Pool(8) as p: r=p.map(grid.man,jobs,chunksize=40)
    ok={j for j,x in zip(jobs,r) if x}
    for s in S:
      for t in T:
        print(s,t,' '.join(f"{cs}:{(min(es),max(es)) if (es:=[e for e in E if (s,t,cs,e) in ok]) else '-'}" for cs in CS))
