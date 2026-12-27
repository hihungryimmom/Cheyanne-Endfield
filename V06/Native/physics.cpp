#include <windows.h>

#include <BetterEndfieldNext/CustomModelGeometry.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>
#include "solver.inc"
namespace {
constexpr char id[]="local.cheyanne.physics";
const BE_HostApiV1* g_host{};
using Retire=BE_Result(BE_CALL*)(void*,const char*);
Retire retire{};
using Pump=void(__fastcall*)(void*);
using Skin=void(__fastcall*)();
Pump nextPump{};
Skin nextSkin{};
std::atomic_bool enabled{},stopping{},cleaned{};
std::mutex lock;
std::atomic<DWORD> owner{};
void Log(const char* s){if(g_host)g_host->log(g_host->context,id,s);}
struct Method{
 const char* name;BE_MethodDescriptorV1 desc;BE_ResolvedMethodV1 fn{};bool resolved=false;
} methods[]={
#include "methods.inc"
 {"hair.rotation",{"UnityEngine.CoreModule.dll","UnityEngine","Transform","set_localRotation","UnityEngine.Quaternion","System.Void",1}},
 {"blink.position",{"UnityEngine.CoreModule.dll","UnityEngine","Transform","get_localPosition",nullptr,"UnityEngine.Vector3",0}},
 {"type",{"mscorlib.dll","System","Object","GetType",nullptr,"System.Type",0}},
 {"indices",{"UnityEngine.CoreModule.dll","UnityEngine","Mesh","SetIndicesNativeArrayImpl","System.Int32|UnityEngine.MeshTopology|UnityEngine.Rendering.IndexFormat|System.IntPtr|System.Int32|System.Int32|System.Boolean|System.Int32","System.Void",8}}
};
Method* Contract(std::string_view key){
 for(auto& m:methods)if(key==m.name)return &m;
 return nullptr;
}
void* Invoke(Method* m,void* o,void** args,bool* ok=nullptr){
 if(!m||!m->resolved)return nullptr;
 void* ex=nullptr;void* r=g_host->runtime_invoke(g_host->context,m->fn.method_info,o,args,&ex);
 if(ok)*ok=!ex;return ex?nullptr:r;
}
template<class T> bool Unbox(void* b,T& v){
 void* p=b?g_host->object_unbox(g_host->context,b):nullptr;
 if(!p)return false;std::memcpy(&v,p,sizeof v);return true;
}
template<class T> bool InvokeValue(Method* m,void* p,void** a,T& v){return Unbox(Invoke(m,p,a),v);}
bool InvokeVoid(Method* m,void* p,void** a){bool ok=false;Invoke(m,p,a,&ok);return ok;}
int ArrayLength(void* o){int i=0,n=0;void* a[]{&i};return o&&InvokeValue(Contract("array.get_length"),o,a,n)?n:0;}
void* ArrayValue(void* o,int i){void* a[]{&i};return Invoke(Contract("array.get_value"),o,a);}
struct Ref{
 void* p{};uint32_t h{};
 Ref()=default;explicit Ref(void* obj){set(obj);}
 Ref(const Ref&)=delete;
 Ref(Ref&& b) noexcept:p(b.p),h(b.h){b.h=0;b.p=nullptr;}
 ~Ref(){if(h&&g_host)g_host->gchandle_free(g_host->context,h);}
 void* Get()const{return p;}
 void set(void* obj){
  if(h)g_host->gchandle_free(g_host->context,h);
  h=obj?g_host->gchandle_new(g_host->context,obj,0):0;p=h?obj:nullptr;
 }
};
bool alive(void* o){uint8_t r=0;void* a[]{o};return o&&InvokeValue(Contract("object.is_alive"),nullptr,a,r)&&r;}
std::string name(void* o){
 if(!o)return {};
 auto s=Invoke(Contract("object.get_name"),o,nullptr);char buf[320]{};
 if(!s||g_host->copy_managed_string(g_host->context,s,buf,sizeof buf)<=0)return {};
 return buf;
}
void* parent(void* p){return p?Invoke(Contract("transform.get_parent"),p,nullptr):nullptr;}
void* gameObject(void* p){return p?Invoke(Contract("component.get_game_object"),p,nullptr):nullptr;}
BE_ResolvedClassV1 smr{},tr{};
void* children(void* o,void* type){uint8_t inactive=1;void* a[]{type,&inactive};return Invoke(Contract("game_object.renderers"),o,a);}
#include "playerloop.inc"
struct Matrix4x4Raw{float m[16];};
struct Float3{float x,y,z;};
struct Node{std::string path,parent,source_path,driver;float target_rest[3];};
struct Desc{std::vector<Node> nodes;};
const Desc world{{
#include "rest0.inc"
}},ui{{
#include "rest1.inc"
}};
auto SkeletonNodeName(std::string_view path){return path.substr(path.rfind('/')+1);}
struct AnimatedSkeleton{const Desc* description{};std::vector<Ref> node_transforms;};
#include "cloth.inc"
#include "shadow.inc"
#include "blink.inc"
#include "hairrig.inc"
struct Live {
 BlinkRig blink;
 HairRig hair;
 Ref root,renderer,mesh;
 AnimatedSkeleton s;
 std::shared_ptr<CyClothRig> cloth;
 std::vector<std::unique_ptr<Shadow>> shadows;
 bool asleep=false,activated=false;
 ULONGLONG invisible=0;
 void discard(){
  for(auto& sh:shadows)destroyMesh(sh->generated.p);
  shadows.clear();
 }
 void restoreOnShutdown(){
  if(!valid()){discard();return;}
  for(auto& sh:shadows)sh->restore();
  shadows.clear();
  hair.restore();
  if(blink.bound){blink.write(0,0);blink.write(1,0);}
  if(!cloth)return;
  for(size_t k=0;k<s.node_transforms.size();k++){
   auto& n=s.description->nodes[k];
   if(!SkeletonNodeName(n.path).starts_with("C05_"))continue;
   auto t=s.node_transforms[k].p;
   if(alive(t)){void* a[]{const_cast<float*>(n.target_rest)};InvokeVoid(Contract("transform.set_local_position"),t,a);}
  }
 }
 bool bind(void* go,void* r,void* m){
  root.set(go);renderer.set(r);mesh.set(m);
  if(!root.p||!renderer.p||!mesh.p)return false;
  Ref all(children(go,tr.type_object));int len=ArrayLength(all.p);
  if(len<314||len>12000)return false;
  std::unordered_map<std::string,void*> nodes;
  for(int i=0;i<len;i++){
   auto p=ArrayValue(all.p,i);auto leaf=name(p);
   if(leaf.starts_with("CYHair_")||leaf.starts_with("CYBlink_")||leaf.starts_with("eyeLf")||leaf.starts_with("eyeRt")||leaf.starts_with("C05_")||leaf.starts_with("Bip001")){
    if(!nodes.emplace(leaf,p).second)nodes[leaf]=nullptr;
   }
  }
  if(!nodes["C05_143"]||!nodes["C05_448"])return false;
  s.description=name(go).find("uimodel")!=std::string::npos?&ui:&world;
  for(auto& n:s.description->nodes){
   auto t=nodes[std::string(SkeletonNodeName(n.path))];
   if(!t)return false;
   if(SkeletonNodeName(n.path).starts_with("C05_")&&parent(t)!=nodes[std::string(SkeletonNodeName(n.parent))])return false;
   s.node_transforms.emplace_back(t);
   if(!s.node_transforms.back().p)return false;
  }
  blink.bind(nodes);
  hair.bind(nodes);
  cloth=CyClothRig::Bind(s);if(!cloth)return false;

  return true;
 }
 bool valid(){
  return alive(root.p)&&alive(renderer.p)&&Invoke(Contract("skinned.get_shared_mesh"),renderer.p,nullptr)==mesh.p&&
    alive(s.node_transforms[cloth->index[0]].p)&&alive(s.node_transforms[cloth->index[305]].p);
 }
};
std::vector<std::unique_ptr<Live>> rigs;
#include "events.inc"
int pumps=0,lastFrame=-1;
void step(){
 int frame=-1;
 if(InvokeValue(Contract("time.frame_count"),nullptr,nullptr,frame)){
  if(frame==lastFrame)return;
  lastFrame=frame;
 }
 auto now=GetTickCount64();
 dispatch();
 bool peer=false;
 if(rigs.size()>1)for(auto& p:rigs){
  uint8_t visible=0;
  if(alive(p->renderer.p)&&InvokeValue(Contract("renderer.is_visible"),p->renderer.p,nullptr,visible)&&visible){peer=true;break;}
 }
 for(auto& p:rigs){
  uint8_t active=0,vis=1;
  if(!InvokeValue(Contract("audit.active_hierarchy"),p->root.p,nullptr,active)||!active){
   p->asleep=true;continue;
  }
  if(peer&&InvokeValue(Contract("renderer.is_visible"),p->renderer.p,nullptr,vis)&&!vis){
   if(!p->invisible)p->invisible=now;
   if(now-p->invisible>400){p->asleep=true;continue;}
  }else p->invisible=0;
  if(!p->activated){p->activated=true;if(p->s.description==&world)attachShadows(p->root.p,p->shadows);}
  p->hair.update(p->asleep);
  if(p->asleep){p->asleep=false;p->cloth->solver.ready=false;p->cloth->last={};}
  p->blink.update();
  if(!p->cloth->Update(p->s))p->cloth->solver.ready=false;
 }
}
void clean(){
 for(auto& p:rigs)p->restoreOnShutdown();
 rigs.clear();pending.clear();cleaned=true;
}
void __fastcall skin(){
 try{if(owner==GetCurrentThreadId()){
   std::lock_guard guard(lock);
   if(stopping&&!cleaned)clean();
   else if(enabled)step();
 }}
 catch(...){Log("Invalid physics frame");}
 nextSkin();
}
void __fastcall pump(void* method){
 nextPump(method);
 if(!enabled)return;
 try{
  std::lock_guard guard(lock);
  if(!enabled||nextSkin||++pumps!=3)return;
  void *early=nullptr,*late=nullptr;
  if(!ResolveSkeletonLoop(early,late)){Log("skinning stage unavailable");return;}
  owner=GetCurrentThreadId();
  if(g_host->create_hook(g_host->context,id,late,(void*)skin,(void**)&nextSkin)!=BE_Result_Ok)
    Log("skinning stage registration failed");
 }catch(...){Log("Stage registration failed");}
}
BE_Result BE_CALL init(const BE_HostApiV1* host){
 if(!host||host->abi_version!=1||!host->runtime_invoke||!host->gchandle_new||!host->gchandle_free||!host->resolve_class||
    !host->create_hook||!host->resolve_method||!host->object_unbox||!host->log||!host->copy_managed_string)return BE_Result_ContractMismatch;
 nextSkin=nullptr;nextPump=nullptr;g_host=host;
 HMODULE mod{};
 GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS|GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,(LPCWSTR)host->create_hook,&mod);
 retire=(Retire)GetProcAddress(mod,"BetterEndfieldNext_RetireModuleHooksV1");
 if(!retire)return BE_Result_ContractMismatch;
 for(auto& m:methods){
  m.resolved=host->resolve_method(host->context,&m.desc,&m.fn)==BE_Result_Ok&&m.fn.method_info;

 }
 for(auto type: {std::pair{"SkinnedMeshRenderer",&smr},std::pair{"Transform",&tr},std::pair{"GameObject",&gameType}})
  if(host->resolve_class(host->context,"UnityEngine.CoreModule.dll","UnityEngine",type.first,type.second)!=BE_Result_Ok||!type.second->type_object)return BE_Result_ContractMismatch;
 auto& entry=*Contract("pump.canvas_will_render");
 if(!entry.resolved||!entry.fn.method_pointer)return BE_Result_ContractMismatch;
 HMODULE pinned{};
 if(!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS|GET_MODULE_HANDLE_EX_FLAG_PIN,(LPCWSTR)init,&pinned))return BE_Result_Failed;
 if(!Contract("type")->resolved||!installEvents()){
  retire(host->context,id);return BE_Result_ContractMismatch;
 }
 auto result=host->create_hook(host->context,id,entry.fn.method_pointer,(void*)pump,(void**)&nextPump);
 if(result!=BE_Result_Ok){retire(host->context,id);return result;}
 stopping=false;cleaned=false;enabled=true;Log("Ready");return BE_Result_Ok;
}
void BE_CALL shutdown(){
 enabled=false;stopping=true;
 if(owner&&owner!=GetCurrentThreadId()){
  for(int i=0;i<60&&!cleaned;i++)Sleep(5);
 }
 if(retire&&g_host)retire(g_host->context,id);
 std::lock_guard guard(lock);
 if(GetCurrentThreadId()==owner&&!cleaned)clean();
 rigs.clear();pending.clear();g_host=nullptr;pumps=0;bootstrap=true;owner=0;lastFrame=-1;
}
const BE_ModuleApiV1 api{{id,"Cheyanne Physics","1.0",1},init,nullptr,shutdown};
}
BE_EXPORT const BE_ModuleApiV1* BE_CALL BetterEndfieldNext_GetModuleApiV1(){return &api;}

BOOL WINAPI DllMain(HINSTANCE,DWORD reason,LPVOID exit){
 if(reason==DLL_PROCESS_DETACH&&exit)g_host=nullptr;
 return TRUE;
}



