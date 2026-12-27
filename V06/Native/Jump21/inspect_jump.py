import sys, numpy as np
from pathlib import Path
from scipy.spatial import cKDTree
sys.path.insert(0,'../../stock/tools/CustomModel')
import bem_v1
def setup(folder):
 global m,p,o,xyz,w,ids,names,idx,fi,ix,rest,wt
 m,p=bem_v1.read_package(Path('../'+folder+'/models/Cheyanne.bem'))
 o=m['meshes'][0];s=o['streams']
 xyz=np.frombuffer(p[s[0]['payload']],'<f').reshape(-1,4)[:,:3].astype(float)
 a=np.frombuffer(p[s[2]['payload']],'u1').reshape(-1,12)
 w=a[:,:8].copy().view('<u2')/65535;ids=a[:,8:]
 paths=next(iter(m['target']['components'][0]['bone_paths'].values()))
 names=[x.rsplit('/',1)[-1] for x in paths]
 def slot(x):
  if '/C05_' in x:return int(x.split('_')[-1])-143
  if 'L_Thigh' in x:return 308
  if 'R_Thigh' in x:return 309
  if 'Spine2' in x:return 307
  if 'Spine' in x:return 306
  return 310
 idx=np.array([slot(x) for x in paths])[ids]
 fi=[np.frombuffer(p[o['draws'][i]['indices']],'<u2').reshape(-1,3) for i in [4,6]]
 ix=np.unique(np.concatenate(fi));rest=np.fromfile('../../../rest04.bin','f').reshape(-1,3).astype(float)
 wt=w[ix]
def rot(a):
 c,s=np.cos(a),np.sin(a)
 return np.array([[1,0,0],[0,c,s],[0,-s,c]])
def pose(frame):
 t=frame[0];f=frame[1:].reshape(-1,3).astype(float)
 delta=f[306]-rest[306];f=f-delta
 angle=np.arctan2(f[0,2]-f[108,2],f[0,1]-f[108,1])-np.arctan2(rest[0,2]-rest[108,2],rest[0,1]-rest[108,1])
 r0,r1=rot(angle),rot(angle/.7)
 off=np.vstack([f[312:]-f[:306],np.zeros((5,3))])
 mat=np.stack([r0]*126+[r1]*180+[r0,r1]+[np.eye(3)]*3)
 origin=np.array([0,1.0318724,.028279])
 off[:308]+=origin-origin@mat[:308]
 for k in (0,1):
  d=f[308+k]-f[306+k]
  mat[308+k]=rot(-np.arctan2(d[2],-d[1]))
  off[308+k]=f[306+k]-rest[306+k]@mat[308+k]
 v=xyz.copy()
 v[ix]=np.einsum('ni,nkij,nk->nj',xyz[ix],mat[idx[ix]],wt)+np.einsum('nki,nk->ni',off[idx[ix]],wt)
 return v,f
def hits(a,b):
 def dot(x,y):return np.einsum('...i,...i->...',x,y)
 o=b[:,0,None,:];e=b[:,1,None,:]-o;g=b[:,2,None,:]-o;d=np.roll(a,-1,1)-a
 p=np.cross(d,g);det=dot(e,p);inv=1/np.where(abs(det)>1e-13,det,1)
 s=a-o;u=dot(s,p)*inv;q=np.cross(s,e);v=dot(d,q)*inv;t=dot(g,q)*inv
 return ((abs(det)>1e-13)&(u>0)&(v>0)&(u+v<1)&(t>0)&(t<1)).any(1)
def intersect(v):
 A,B=[v[t] for t in fi];L,H=A.min(1),A.max(1);l,h=B.min(1),B.max(1)
 x=(L+H)/2;y=(l+h)/2
 ind=cKDTree(y).query_ball_point(x,np.linalg.norm(H-x,axis=1)+np.linalg.norm(h-y,axis=1).max())
 ii=np.repeat(np.arange(len(x)),[len(q) for q in ind]);jj=np.concatenate(ind).astype(int)
 sel=((L[ii]<=h[jj])&(l[jj]<=H[ii])).all(1)
 ia,ib=ii[sel],jj[sel]
 hit=hits(A[ia],B[ib])|hits(B[ib],A[ia])
 return np.unique(ia[hit]),np.unique(ib[hit])
def frames(path):return np.fromfile(path,'f').reshape(-1,1855)
if __name__=='__main__':
 setup(sys.argv[1])
 for file in sys.argv[2:]:
  frameset=frames(file);bad=[]
  for k,fr in enumerate(frameset):
   v,f=pose(fr);a,b=intersect(v)
   if len(a):
    z=xyz[fi[0][a]].mean(1)*1000
    bad.append((len(a),k,z.min(0).round(),z.max(0).round()))
  print(file,len(bad),'of',len(frameset),'peak',max(bad,default=None),'first',bad[:1],flush=True)

