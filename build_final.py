from pathlib import Path
import sys,numpy as np,cv2,shutil,zipfile,subprocess
root=Path(__file__).resolve().parent
tools=root/'V06/stock/tools/CustomModel'
sys.path.insert(0,str(tools))
import bem_v1 as bem
base=root/'inputs'
files=['models/Cheyanne.bem','modules/Cheyanne.Physics.dll','modules/zz.cheyanne.physics.module.ini']
m,p=bem.read_package(base/files[0])
eye=m['meshes'][5]
assert np.array_equal(np.frombuffer(p[72],'<u2')+98,np.frombuffer(p[103],'<u2'))
uv=np.frombuffer(p[70],'<f').reshape(196,3)[:,:2].astype(float)
src=np.c_[uv[:98],np.ones(98)]
M=np.linalg.lstsq(src,uv[98:],rcond=None)[0]
assert np.max(abs(src@M-uv[98:]))*256<.01
def linear(x):
 x=x/255.
 return np.where(x<=.04045,x/12.92,((x+.055)/1.055)**2.4)
def encode(x):
 return np.rint(255*np.where(x<=.0031308,x*12.92,1.055*x**(1/2.4)-.055)).astype('u1')
def rgba(i,n):return np.frombuffer(p[i],np.uint8,count=n*n*4).reshape(n,n,4)
gloss=linear(rgba(104,256)[:,:,:3])
baseRGB=linear(rgba(73,512)[:,:,:3])
y,x=np.indices((512,512))
st=np.stack([(x+.5)/512,(y+.5)/512,np.ones_like(y)],2)@M*256-.5
i,j=np.floor(st).astype(int).transpose(2,0,1)
dx,dy=(st%1).transpose(2,0,1)[:,:,:,None]
g=(1-dy)*((1-dx)*gloss[j,i]+dx*gloss[j,i+1])+dy*((1-dx)*gloss[j+1,i]+dx*gloss[j+1,i+1])
mask=np.zeros((512,512),np.uint8)
for tri in np.frombuffer(p[72],'<u2').reshape(-1,3):
 cv2.fillConvexPoly(mask,np.rint(uv[tri]*512-.5).astype('i'),1)
rgb=np.minimum(1,baseRGB+2*g*mask[:,:,None])
print('white core pixels',np.sum(rgb.min(2)==1),'coverage',np.sum((rgb-baseRGB).max(2)>.05))
assert 0<np.sum(rgb.min(2)==1)<5000
raw=bytearray(p[73]);offset=0
for k in range(10):
 n=len(rgb);buf=np.frombuffer(raw,np.uint8,count=n*n*4,offset=offset).reshape(n,n,4)
 buf[:,:,:3]=encode(rgb)
 offset+=4*n*n
 if n>1:rgb=rgb.reshape(n//2,2,n//2,2,3).mean((1,3))
assert offset==len(raw)
p[73]=bytes(raw)
for s in eye['streams']:
 idx=s['payload'];p[idx]=p[idx][:98*s['stride']]
eye['vertex_count']=98
eye['draws']=eye['draws'][:1]
assert m['textures'][-1]['payload']==104
m['textures'].pop();p=p[:103]
m['version']='One true final'
out=root/'out'
for f in files:(out/f).parent.mkdir(exist_ok=True,parents=True)
bem.write_package(out/files[0],m,p)
for f in files[1:]:
 src=root/'build/Release/Cheyanne.Physics.dll' if f.endswith('.dll') and '--compiled' in sys.argv else base/f
 if f.endswith('.dll') and '--compiled' in sys.argv and not src.exists():
  src=root/'build/Cheyanne.Physics.dll'
 shutil.copy2(src,out/f)
subprocess.run([sys.executable,'-B','-X','utf8',tools/'bem_tool.py','validate',out/files[0]],check=True,stdout=subprocess.DEVNULL)
with zipfile.ZipFile(root/'out/Cheyanne-One true final.zip','w',zipfile.ZIP_DEFLATED,compresslevel=1) as z:
 for f in files:z.write(out/f,f)
print('validated')
