from pathlib import Path
import sys,os,itertools,zipfile,subprocess
here=Path(__file__).resolve().parent
os.chdir(here.parents[1])
sys.path.insert(0,str(Path.cwd()))
from parts import *
sys.path.insert(0,'V06/stock/tools/CustomModel')
import bem_v1 as bem
src=Path('V06/Native/Cheyanne-1.4-rc1')
m,p=bem.read_package(src/'models/Cheyanne.bem')
f=m['meshes'][4]; pos,_,skin=[s['payload'] for s in f['streams']]
ids=np.unique(np.concatenate([faces[i].ravel() for i in [0,1,2,3,4,5,7,8]]))
xyz=np.frombuffer(p[pos],'<f').reshape(-1,4)[:,:3]*1000
print('diff',np.max(abs(xyz-v[ids])),a.morphs[12].name)
delta=np.zeros_like(v)
for o in a.morphs[12].offsets:delta[o.index]=np.array(o.offset)*[-95,95,-95]
D=delta[ids]
buf=np.frombuffer(p[skin],'u1').reshape(-1,12).copy()
w=buf[:,:8].copy().view('<u2')/65535
names=np.array([i['name'] for i in f['bones']])
pal=names[buf[:,8:]]

out=here/'Cheyanne-1.4-rc2'
model=out/'models/Cheyanne.bem'
model.parent.mkdir(exist_ok=True,parents=True)
(out/'modules').mkdir(exist_ok=True)
ini='modules/zz.cheyanne.physics.module.ini'
(out/ini).write_bytes((src/ini).read_bytes())
assert np.max(abs(xyz-v[ids]))<.001 and a.morphs[12].name=='まばたき'
mask=np.any(D!=0,axis=1)
assert mask.sum()==538 and not np.any(np.char.startswith(pal[~mask],'eye')&(w[~mask]>0))
assert np.all((np.char.startswith(pal[mask],'eye')|(pal[mask]=='Bip001_Head')|(w[mask]==0)))
head=names.tolist().index('Bip001_Head')
c=m['target']['components'][5]
slots=[[names.tolist().index(f'eye{side}0{i}Joint') for i in (1,2,4,5,6,8)] for side in ['Lf','Rt']]
basis=np.repeat(np.eye(3),2,axis=0)*np.array([32,-32]*3)[:,None]
gaps=[]
for key,s in m['target']['skeletons'].items():
 paths=c['bone_paths'][key]
 h=paths[head]
 r=s['rest_poses']
 rest=np.frombuffer(p[r['target_payload']],'<f').reshape(-1,10)
 positions={n['path']:q[:3] for n,q in zip(s['nodes'],rest,strict=True)}
 gap=[float(positions[h+'/eye'+side+'07Joint'][0]-positions[h+'/eye'+side+'03Joint'][0]) for side in ['Lf','Rt']]
 assert min(gap)>0
 gaps.append(gap)
 bp=c['bind_space'][key]['poses']
 binds=np.frombuffer(p[bp],'<f').reshape(-1,4,4).copy()
 rot=binds[head,:3,:3].astype(float)
 assert np.allclose(rot@rot.T,np.eye(3),atol=1e-5)
 if key==m['target']['world_resource']: local=D@rot
 else: assert np.max(abs(local-D@rot))<.001
 for j,idx in enumerate(sum(slots,[])):
  paths[idx]=h+'/CYBlink_'+str(j)
  binds[idx]=binds[head]
  s['nodes'].append(dict(path=paths[idx],parent=h,source_path=None,driver=dict(mode='identity')))
 p[bp]=binds.tobytes()
 p[r['target_payload']]+=np.tile(np.array([0,0,0,0,0,0,1,1,1,1],'<f'),(12,1)).tobytes()
 r['target_count']+=12
assert np.allclose(*gaps)
(here/'blink_gap.inc').write_text(','.join(f'{g:.10f}f' for g in gaps[0]))
for i in np.where(mask)[0]:
 side=int(xyz[i,0]>0)
 weights=np.rint(abs(local[i])*65535/32).astype(int)
 assert weights.sum()<=65535
 buf[i,:8].view('<u2')[:]=[*weights,65535-weights.sum()]
 buf[i,8:]=[slots[side][2*j+int(d<0)] for j,d in enumerate(local[i])]+[head]
p[skin]=buf.tobytes()
m['version']='1.4-rc2'
bem.write_package(model,m,p)
check,blocks=bem.read_package(model)
assert check==m and p==blocks
print('gaps',gaps)
