from pathlib import Path
import sys,hashlib,shutil,zipfile,subprocess
root=Path(__file__).resolve().parent
tools=root.parent/'stock/tools/CustomModel'
sys.path.insert(0,str(tools))
import bem_v1
src=root/'EyeStudy/install22-20261226-215050/Cheyanne.bem'
assert hashlib.sha256(src.read_bytes()).hexdigest()=='0e0a0dacd5840590a7158ae02a6678e6f2c69b0ac5d573941bac8c6076df1d36'
m,p=bem_v1.read_package(src)
eye=m['meshes'][5]
assert eye['draws'][0]['material_overrides']['floats']['_PreZStencilRefOption']==36
glint=eye['draws'][1]
assert glint['material_name']=='M_fx_endminf_toppotential_01'
o=glint['material_overrides']
assert set(o['disable_keywords'])>={'_USE_MASK','_USE_BLEND'}
assert o['colors']['_TintColor']==[1,1,1,1] and o['floats']['_TintColorIntensity']==2
# Linear additive approximation at screenshot peaks. Do not tint the shared atlas.
gain=[1.55,1.2,1.0]
o['colors']['_TintColor']=[*gain,1.0]
for bg,peak in [([137,105,121.5],[211,223,237]),([151,120,144.5],[211,228,244])]:
 def lin(x):return ((x/255+.055)/1.055)**2.4
 pred=[round(255*(1.055*min(1,lin(b)+g*(lin(x)-lin(b)))**(1/2.4)-.055)) for b,x,g in zip(bg,peak,gain)]
 print('linear estimate',peak,pred)
 assert max(pred)-min(pred)<10
m['version']='2.4.1'
out=root/'Cheyanne-2.4.1'
archive=root/'Cheyanne-2.4.1.zip'
assert not archive.exists()
files=['models/Cheyanne.bem','modules/Cheyanne.Physics.dll','modules/zz.cheyanne.physics.module.ini']
for f in files:(out/f).parent.mkdir(exist_ok=True,parents=True)
bem_v1.write_package(out/files[0],m,p)
for f in files[1:]:shutil.copy2(root/'Cheyanne-2.2'/f,out/f)
subprocess.run([sys.executable,'-B','-X','utf8',tools/'bem_tool.py','validate',out/files[0],'--report',root/'EyeStudy/validate241.json'],check=True,stdout=subprocess.DEVNULL)
with zipfile.ZipFile(archive,'x',zipfile.ZIP_DEFLATED) as z:
 for f in files:z.write(out/f,f)
with zipfile.ZipFile(archive) as z:
 assert z.testzip() is None
print(archive,archive.stat().st_size)
