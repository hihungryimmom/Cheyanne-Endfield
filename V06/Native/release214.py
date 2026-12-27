"""Build the C11-based iris stencil correction without changing installed files."""
from pathlib import Path
from copy import deepcopy
import hashlib, itertools, shutil, subprocess, sys, zipfile
root=Path(__file__).resolve().parent
sys.path.insert(0,str(root.parent/'stock/tools/CustomModel'))
import bem_v1 as bem, bem_v11
src=root/'EyeStudy/Cheyanne-2.0.2-c11'
out=root/'Cheyanne-2.1.4'
archive=root/(out.name+'.zip')
files=['models/Cheyanne.bem','modules/Cheyanne.Physics.dll','modules/zz.cheyanne.physics.module.ini']
assert not archive.exists() and not out.exists()
source_zip=src.parent/(src.name+'.zip')
assert hashlib.sha256(source_zip.read_bytes()).hexdigest()=='01d4cd5f7f82dd3320ca952d93404824d1991791812e8759717a52ec66fbf032'
with zipfile.ZipFile(source_zip) as z:
    assert sorted(z.namelist())==sorted(files)
    assert all(z.read(f)==(src/f).read_bytes() for f in files)
base,p=bem.read_package(src/files[0])
assert base['version']=='2.0.2-c11'
m=deepcopy(base)
m['version']='2.1.4'
iris,fx=m['meshes'][5]['draws']
assert iris['material_name']=='M_actor_endminf_iris_01' and iris['textures']==[9]
assert fx['textures']==[27]
key='_PreZStencilRefOption'
floats=iris['material_overrides']['floats']
assert key not in floats and floats['_ZTest']==4 and floats['_ZWrite']==1
# The Endministrator iris donor uses 52. Keep the opaque bits used by hair
# and cloth (36), without the extra eye/brow bit. Preserve both shadow routes.
floats[key]=52 & ~0x10
assert [d['material_overrides']['floats']['_ShadowOverIris'] for d in m['meshes'][4]['draws'][8:]]==[4,20]
args=[]
for combo in itertools.product(*(g['choices'] for g in m['option_groups'])):
    sel={g['id']:v['id'] for g,v in zip(m['option_groups'],combo)}
    plan=bem_v11.selection_plan(m,sel)
    cs={c['target']:c for c in plan['components']}
    assert cs[4]['mesh']==(7 if sel['hair_style']=='gf2' else 3)
    assert cs[6]['mesh']==5 and len(cs[6]['draws'])==2 and {9,26,27}<=set(plan['textures'])
    assert cs[6]['draws'][0]['material_overrides']['floats'][key]==36
    args.extend(['--options','&'.join(k+':'+v for k,v in sel.items())])
assert len(args)==64
model=out/files[0]
model.parent.mkdir(parents=True)
bem.write_package(model,m,p)
after,q=bem.read_package(model)
assert after==m and p==q
after['version']=base['version']
del after['meshes'][5]['draws'][0]['material_overrides']['floats'][key]
assert after==base
print('C11 diff verified, identical payloads:',len(p),flush=True)
log=root/'validate214.log'
with log.open('wb') as f:
    subprocess.run([root.parent/'be-build/modules/custom_model/BetterEndfieldNext.BemValidate.exe',model,*args],stdout=f,stderr=subprocess.STDOUT,check=True)
assert log.read_bytes().count(b'components=12')==32
(out/'modules').mkdir()
for f in files[1:]:shutil.copyfile(src/f,out/f)
with zipfile.ZipFile(archive,'x',zipfile.ZIP_DEFLATED) as z:
    for f in files:z.write(out/f,f)
with zipfile.ZipFile(archive) as z:
    assert z.namelist()==files and all(z.read(f)==(out/f).read_bytes() for f in files)
print('PASS 32',archive)
