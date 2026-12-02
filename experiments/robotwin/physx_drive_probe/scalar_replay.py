"""Diagnostic scalar transcription of PhysX 5.3.1 TGS no-contact single-axis path.
Not an independent physics implementation or production replacement.
"""
import json

def simulate(offset,dt=.004,npos=4,nvel=1,track=False):
 m=.01; response=1/m; recip=1/(response+2.5);h=dt/npos;k=7.4/offset;d=2.8
 a=h*(h*k+d);x=1/(1+a*response);B=k*x*h;M=-x*a
 q=0.;v=0.;onset=None;streak=0;events=[]
 for frame in range(round(1/dt)+round(6/dt)+1):
  force=0 if frame<round(1/dt) else 12*(frame-round(1/dt))/round(6/dt)
  v+=force*dt/m; qstart=q; drive=lo=hi=0.
  for it in range(npos+nvel):
   dp=q-qstart
   newdrive=max(-10.4*dt,min(10.4*dt,drive if it>=npos else drive+v*M+(-offset-qstart)*B-dp*B))
   dd=newdrive-drive;v+=dd*response
   future=dp+v*h; el=qstart;eh=.0004-qstart
   dl=0.;limited=False
   if el+dp<0 or el+future<0:
    limited=True;nv=v
    if el+dp<0:
     if it<npos:nv=-(el+dp)/h*.7
    else:nv=-(el+dp)/h
    dl=max(lo+(nv-v)*recip,0)-lo;lo+=dl
   elif eh-dp<0 or eh-future<0:
    limited=True;nv=v
    if eh-dp<0:
     if it<npos:nv=(eh-dp)/h*.7
    else:nv=(eh-dp)/h
    dl=min(hi+(nv-v)*recip,0)-hi;hi+=dl
   if not limited:
    if v>0:dl=max(-v*recip,-lo);lo+=dl
    else:dl=min(-v*recip,-hi);hi+=dl
   v+=dl*response
   if dl+dd!=0:drive=newdrive
   if it<npos:q=max(0,min(.0004,q+v*h))
   if track and frame==round(1/dt)+round(6/dt):events.append([it,q,v,drive,lo,hi,dd,dl])
  if frame>=round(1/dt):
   streak=streak+1 if q>1e-7 else 0
   if streak==5 and onset is None:onset=force-4*12/round(6/dt)
 return {'offset_mm':offset*1000,'onset_N':onset,'final_q_m':q,'events_final_frame':events}
if __name__=='__main__':
 for x in [.0002,.0004,.0008,.0016,.0032,.0074]:print(json.dumps(simulate(x,track=True)))
