#include "cy_shadow_data.inc"
BE_Result BE_CALL reduce(void* ctx,const BE_CustomModelGeometryV1* v){
 if(!v||v->version!=1||!v->indices||!v->draws||!v->draw_count||v->draw_count>64)return BE_Result_NotFound;
 auto& out=*static_cast<std::vector<uint16_t>*>(ctx);
 for(unsigned i=0;i<v->draw_count;i++){
  auto d=v->draws[i];
  if(d.first_index>v->index_count||d.index_count>v->index_count-d.first_index)return BE_Result_NotFound;
  uint32_t h=2166136261u;
  for(unsigned k=0;k<d.index_count;k++)h=(h^v->indices[d.first_index+k])*16777619u;
  auto match=std::find_if(std::begin(cyRanges),std::end(cyRanges),[&](auto& r){
   return r.hash==h&&r.count==d.index_count&&r.vertices==v->vertex_count;
  });
  if(match==std::end(cyRanges))return BE_Result_NotFound;
  out.insert(out.end(),cyIndices+match->offset,cyIndices+match->offset+match->size);
 }
 return out.empty()?BE_Result_NotFound:BE_Result_Ok;
}
void destroyMesh(void* m){if(alive(m)){void* a[]{m};InvokeVoid(Contract("object.destroy"),nullptr,a);}}
bool mode(void* r,int n){void* a[]{&n};return InvokeVoid(Contract("android.shadow_set"),r,a);}
bool proxy(void* r,void* m){void* a[]{m};return InvokeVoid(Contract("android.shadow_mesh_set"),r,a);}
struct Shadow{
 Ref renderer,original,generated,source;
 int prior{},installed{};
 bool dedicated=false;
 void restore(){
  auto r=renderer.p;
  if(alive(r)&&Invoke(Contract("skinned.get_shared_mesh"),r,nullptr)==source.p){
   int now=-1;
   if(InvokeValue(Contract("android.shadow_get"),r,nullptr,now)&&now==installed){
    if(dedicated)mode(r,prior);
    else if(Invoke(Contract("android.shadow_mesh_get"),r,nullptr)==generated.p){
     proxy(r,original.p);mode(r,prior);
    }
   }
  }
  destroyMesh(generated.p);
 }
};
void attachShadows(void* root,std::vector<std::unique_ptr<Shadow>>& output){
 auto be=GetModuleHandleW(L"BetterEndfieldNext.CustomModel.dll");
 auto query=be?(BE_QueryCustomModelGeometryV1)GetProcAddress(be,"BetterEndfieldNext_QueryCustomModelGeometryV1"):nullptr;
 if(!query||!Contract("android.shadow_mesh_set")->resolved||!Contract("android.shadow_mesh_get")->resolved)return;
 Ref list(children(root,smr.type_object));
 int len=ArrayLength(list.p);
 std::vector<std::string> matched;
 for(int pass=0;pass<2;pass++)for(int i=0;i<len;i++){
  auto r=ArrayValue(list.p,i);auto key=name(r);
  if(!key.starts_with("S_actor_endminf_"))continue;
  auto m=Invoke(Contract("skinned.get_shared_mesh"),r,nullptr);if(!m)continue;
  auto sh=std::make_unique<Shadow>();
  if(!InvokeValue(Contract("android.shadow_get"),r,nullptr,sh->prior))continue;
  sh->renderer.set(r);sh->source.set(m);if(!sh->renderer.p||!sh->source.p)continue;
  if(pass){
   if(!key.ends_with("_shadowProxyDesktop")||!sh->prior)continue;
   auto t=Invoke(Contract("component.get_transform"),r,nullptr);
   if(name(parent(t))!="SP_Desktop"||std::find(matched.begin(),matched.end(),key)==matched.end())continue;
   sh->dedicated=true;
   if(!mode(r,0))continue;
  }else{
   if(!key.ends_with("_lod0"))continue;
   uint8_t on=0;if(!InvokeValue(Contract("renderer.get_enabled"),r,nullptr,on)||!on)continue;
   std::vector<uint16_t> ix;
   if(query(m,reduce,&ix)!=BE_Result_Ok)continue;
   bool ok=false;auto old=Invoke(Contract("android.shadow_mesh_get"),r,nullptr,&ok);
   if(!ok)continue;
   sh->original.set(old);if(old&&!sh->original.p)continue;
   if(Contract("indices")->resolved){
    void* args[]{m};Ref copied(Invoke(Contract("clone.single"),nullptr,args));
    if(copied.p&&copied.p!=m){
     int one=1,zero=0,size=int(ix.size());uint8_t bounds=0;auto ptr=ix.data();
     void* count[]{&one};void* set[]{&zero,&zero,&zero,&ptr,&zero,&size,&bounds,&zero};void* sub[]{&zero};
     uint32_t actual=0;
     if(InvokeVoid(Contract("mesh.set_sub_mesh_count"),copied.p,count)&&
        InvokeVoid(Contract("indices"),copied.p,set)&&InvokeValue(Contract("mesh.get_index_count"),copied.p,sub,actual)&&actual==ix.size())
       sh->generated.set(copied.p);
     if(!sh->generated.p)destroyMesh(copied.p);
    }
   }
   sh->installed=sh->prior==2?2:1;
   if(!proxy(r,sh->generated.p)||!mode(r,sh->installed)){
    proxy(r,old);mode(r,sh->prior);destroyMesh(sh->generated.p);continue;
   }
   int check=0;
   if(!InvokeValue(Contract("android.shadow_get"),r,nullptr,check)||check!=sh->installed||
       Invoke(Contract("android.shadow_mesh_get"),r,nullptr)!=sh->generated.p){
    proxy(r,old);mode(r,sh->prior);destroyMesh(sh->generated.p);continue;
   }
   matched.push_back(key.substr(0,key.size()-5)+"_shadowProxyDesktop");
  }
  output.push_back(std::move(sh));
 }
}