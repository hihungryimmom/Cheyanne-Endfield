struct BlinkRig {
 std::array<Ref,4> lids;
 std::array<Ref,12> axes;
 bool bound=false;
 void bind(const std::unordered_map<std::string,void*>& nodes){
  auto get=[&](const std::string& key){
   auto it=nodes.find(key);return it==nodes.end()?nullptr:it->second;
  };
  auto head=get("Bip001_Head");
  if(!head||!get("CYBlink_0")||!Contract("blink.position")->resolved)return;
  auto capture=[&](Ref& ref,const std::string& key){
   auto t=get(key);if(!t||parent(t)!=head)return false;
   ref.set(t);return ref.p!=nullptr;
  };
  const char* keys[]={"eyeLf03Joint","eyeLf07Joint","eyeRt03Joint","eyeRt07Joint"};
  for(int i=0;i<4;i++)if(!capture(lids[i],keys[i]))return;
  for(int i=0;i<12;i++)if(!capture(axes[i],"CYBlink_"+std::to_string(i)))return;
  bound=true;
 }
 void write(int side,float amount){
  for(int i=0;i<6;i++){
   float val[3]{};val[i/2]=(i%2?-.032f:.032f)*amount;
   void* args[]{val};
   InvokeVoid(Contract("transform.set_local_position"),axes[6*side+i].p,args);
  }
 }
 void update(){
  if(!bound)return;
  static constexpr float restGap[]={
#include "blink_gap.inc"
  };
  for(int side=0;side<2;side++){
   Float3 upper{},lower{};
   auto pos=Contract("blink.position");
   if(!InvokeValue(pos,lids[side*2].p,nullptr,upper)||
      !InvokeValue(pos,lids[side*2+1].p,nullptr,lower))continue;
   float amount=1.f-(lower.x-upper.x)/restGap[side];
   if(std::isfinite(amount))write(side,std::clamp(amount,0.f,1.f));
  }
 }
};
