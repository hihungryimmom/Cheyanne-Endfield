struct Pending {Ref object;bool renderer;};
std::vector<Pending> pending;
bool bootstrap=true;
BE_ResolvedClassV1 gameType{};
void enqueue(void* obj,bool renderer){
 if(!obj)return;
 for(auto& e:pending)if(e.object.p==obj)return;
 Ref hold(obj);if(hold.p)pending.push_back({std::move(hold),renderer});
}
bool candidate(void* renderer){
 return renderer && name(renderer).starts_with("S_actor_endminf_cloth_01_lod0");
}
void notice(void* obj,bool renderer=false) noexcept {
 if(!obj||!enabled||owner!=GetCurrentThreadId())return;
 try{
  if(renderer){
   if(!candidate(obj))return;
  }else{
   if(!gameType.type_object||Invoke(Contract("type"),obj,nullptr)!=gameType.type_object)return;
   auto key=name(obj);
   if(!key.starts_with("chr_0003_endminf_postmodel")&&!key.starts_with("chr_0003_endminf_uimodel"))return;
  }
  enqueue(obj,renderer);
 }catch(...){}
}
using Setter=void(__fastcall*)(void*,void*,void*);
Setter setMesh{},finish{};
void __fastcall assigned(void* r,void* m,void* method){
 setMesh(r,m,method);notice(r,true);
}
void __fastcall delivered(void* proxy,void* asset,void* method){
 finish(proxy,asset,method);
 notice(asset);
}
struct Quat{float x,y,z,w;};
template<int K,class... Args>struct Clone {
 using Fn=void*(__fastcall*)(void*,Args...,void*);
 inline static Fn original{};
 static void* __fastcall callback(void* src,Args... a,void* method){
  auto result=original(src,a...,method);
  notice(result);return result;
 }
};
template<class T>bool observe(const char* key,T cb,T& prev){
 auto m=Contract(key);
 return m&&m->resolved&&m->fn.method_pointer&&
  g_host->create_hook(g_host->context,id,m->fn.method_pointer,(void*)cb,(void**)&prev)==BE_Result_Ok;
}
template<class T>bool watchClone(const char* key){return observe(key,T::callback,T::original);}
bool installEvents(){
 const bool meshEvent=observe("skinned.set_shared_mesh",assigned,setMesh);
 const bool delivery=observe("resource.finish",delivered,finish);
 const bool single=watchClone<Clone<0>>("clone.single");
 const bool parented=watchClone<Clone<1,void*,bool>>("clone.with_parent");
 watchClone<Clone<2,Float3,Quat>>("clone.instantiate");
 watchClone<Clone<3,void*,Float3,Quat>>("clone.instantiate_with_parent");
 watchClone<Clone<4,Float3,Quat>>("clone.public_instantiate");
 watchClone<Clone<5,Float3,Quat,void*>>("clone.public_instantiate_with_parent");
 return meshEvent&&delivery&&single&&parented;
}
void accept(void* r){
 if(!candidate(r))return;
 auto t=Invoke(Contract("component.get_transform"),r,nullptr);
 for(int k=0;t&&k<5&&name(t)!="Mesh_all";k++)t=parent(t);
 if(!t||name(t)!="Mesh_all")return;
 auto go=gameObject(parent(t));
 if(!go)return;
 auto m=Invoke(Contract("skinned.get_shared_mesh"),r,nullptr);int vertices=0;
 if(!m||!InvokeValue(Contract("mesh.get_vertex_count"),m,nullptr,vertices)||vertices!=17890)return;
 for(auto& p:rigs)if(p->root.p==go)return;
 auto p=std::make_unique<Live>();
 if(p->bind(go,r,m))rigs.push_back(std::move(p));
}
void dispatch(){
 std::erase_if(rigs,[](auto& p){
  if(p->valid())return false;
  if(alive(p->root.p)&&alive(p->renderer.p)&&Invoke(Contract("skinned.get_shared_mesh"),p->renderer.p,nullptr)!=p->mesh.p)
   enqueue(p->renderer.p,true);
  p->discard();return true;
 });
 if(bootstrap){
  bootstrap=false;
  void* a[]{smr.type_object};
  Ref list(Invoke(Contract("resources.find_all"),nullptr,a));
  int n=ArrayLength(list.p);
  for(int i=0;i<n;i++)accept(ArrayValue(list.p,i));
 }
 std::vector<Pending> batch;batch.swap(pending);
 for(auto& e:batch){
  if(!alive(e.object.p))continue;
  if(e.renderer){accept(e.object.p);continue;}
  Ref list(children(e.object.p,smr.type_object));
  int n=ArrayLength(list.p);
  for(int i=0;i<n;i++)accept(ArrayValue(list.p,i));
 }
}
