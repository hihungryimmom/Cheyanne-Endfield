from pathlib import Path
import os,sys,copy,zipfile,itertools,subprocess,csv
import numpy as np
from PIL import Image
from scipy.ndimage import map_coordinates,distance_transform_edt
os.chdir(Path(__file__).resolve().parent)
sys.path.insert(0,'../stock/tools/CustomModel')
import bem_v1 as bem,bem_v11
src=Path('Cheyanne-1.3.1')
out=Path('Cheyanne-1.4-rc1')
files=['models/Cheyanne.bem','modules/Cheyanne.Physics.dll','modules/zz.cheyanne.physics.module.ini']
base,data=bem.read_package(src/files[0])
m=copy.deepcopy(base)
hair=m['meshes'][3]
os.chdir('../..')
sys.path.insert(0,os.getcwd())
from base import a
uv=np.array([v.uv for v in a.vertices],'<f4')
uv2=np.array([v.additional_uvs[0][:2] for v in a.vertices],'<f4')
uv[:,1]=1-uv[:,1];uv2[:,1]=1-uv2[:,1]
tri=np.array(a.faces)[:,::-1]
parts=np.split(tri,np.cumsum([x.vertex_count//3 for x in a.materials]))[29:31]
ids=np.unique(np.concatenate(parts))
assert np.allclose(uv[ids],np.frombuffer(data[48],'<f4').reshape(-1,3)[:,:2])
for part,d in zip(parts,hair['draws']):
 assert np.array_equal(np.searchsorted(ids,part).ravel(),np.frombuffer(data[d['indices']],'<u2'))
assert np.array_equal(uv2,np.fromfile('RenderStudy/cheyanne_uv2.bin','<f4').reshape(-1,2))
study=list(csv.DictReader(open('RenderStudy/Hair/study.csv')))
assert all(int(r['changed'])==0 for r in study if r['condition']=='control')
def linear(x):
 return np.where(x<=.04045,x/12.92,((x+.055)/1.055)**2.4)
def encode(x):
 return np.rint(255*np.where(x<=.0031308,12.92*x,1.055*x**(1/2.4)-.055)).clip(0,255).astype('u1')
spec=linear(np.array(Image.open(next(Path('src').rglob('*hair_spc.png'))),np.float32)[::-1]/255)
os.chdir('V06/Native')
N=2048
original=np.frombuffer(data[51],'u1',count=N*N*4).reshape(N,N,4)
assert np.all(original[:,:,3]==255)
def bake(faces):
 # Map each covered texel centre through the PMX triangle, separately per hair section.
 dst=np.zeros((N,N,3),np.float32)
 weight=np.zeros((N,N),np.float32)
 for f in faces:
  pos=uv[f].astype(float)*N-.5
  x0,y0=np.ceil(pos.min(0)).astype(int)
  x1,y1=np.floor(pos.max(0)).astype(int)
  if x1<x0 or y1<y0: continue
  mat=(pos[1:]-pos[0]).T
  if abs(np.linalg.det(mat))<1e-8:continue
  yy,xx=np.ogrid[y0:y1+1,x0:x1+1]
  inv=np.linalg.inv(mat)
  r,s=[i*(xx-pos[0,0])+j*(yy-pos[0,1]) for i,j in inv]
  good=(r>=0)&(s>=0)&(r+s<=1)
  if not good.any():continue
  y,x=np.nonzero(good)
  bary=np.stack((1-r[good]-s[good],r[good],s[good]),1)
  loc=(bary@uv2[f])*N-.5
  rgb=np.stack([map_coordinates(spec[:,:,k],loc[:,::-1].T,order=1,mode='nearest') for k in range(3)],1)
  dst[y+y0,x+x0]+=rgb
  weight[y+y0,x+x0]+=1
 dst/=np.maximum(weight[:,:,None],1)
 dist,nearest=distance_transform_edt(weight==0,return_indices=True)
 pad=(dist<=8)&(weight==0)
 dst[pad]=dst[tuple(nearest[:,pad])]
 print('coverage/overlap/highlight',np.count_nonzero(weight),np.count_nonzero(weight>1),np.count_nonzero((weight>0)&(dst[:,:,0]>.05)),flush=True)
 return dst
if __name__=='__main__':
 for i,f in enumerate(parts):np.save('../../RenderStudy/Hair/mask%d.npy'%i,bake(f))
