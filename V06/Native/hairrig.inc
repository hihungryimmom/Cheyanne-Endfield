namespace cyhair {
struct Link{int bone,parent;float limit[3];};
#include "hairdata.inc"
using Pose=std::array<btTransform,3>;
using Rotations=std::array<btQuaternion,std::size(links)>;
struct Dynamics {
 pmx05::Simulation sim{packet};
 std::array<float,139*12> input{},output{};
 Pose last;
 std::array<btVector3,std::size(links)> smooth{},display{};
 btVector3 origin{0,0,0};
 bool ready=false;
 static btVector3 rest(int i){
  float v[3];std::memcpy(v,packet+16+i*16,sizeof v);return pmx05::vec(v);
 }
 static btMatrix3x3 flip(){return btMatrix3x3(-1,0,0,0,1,0,0,0,-1);}
 static btMatrix3x3 localBasis(){return pmx05::readPose(bind[2]).getBasis()*flip();}
 void step(const Pose& pose,float dt,Rotations& rotations){
  bool reset=!ready||dt<=0||dt>.1f||
    (pose[2].getOrigin()-last[2].getOrigin()).length()>std::max(.65f,dt*16)||
    pose[2].getRotation().angleShortestPath(last[2].getRotation())>SIMD_HALF_PI;
  if(reset){origin=pose[2].getOrigin();last=pose;}
  int steps=reset?1:std::max(1,int(std::ceil(dt*120.f-1e-5f)));
  btTransform frames[3];
  for(int j=1;j<=steps;j++){
   for(int k=0;k<3;k++){
    float t=float(j)/steps;
    btTransform now(last[k].getRotation().slerp(pose[k].getRotation(),t),
                    last[k].getOrigin().lerp(pose[k].getOrigin(),t)-origin);
    auto model=now*pmx05::readPose(bind[k]);
    frames[k]=btTransform(flip()*model.getBasis()*flip(),flip()*model.getOrigin()/.095f);
   }
   for(int i=7;i<=138;i++){
    if(i>9&&i<112)continue;
    const auto& f=frames[std::min(i,9)-7];
    pmx05::writePose(btTransform(f.getBasis(),f*rest(i)),input.data()+i*12);
   }
   sim.step(reset?0.f:dt/steps,input.data(),output.data(),reset,btVector3(0,0,0));
   if(!solve(reset?0.f:dt/steps,rotations)){ready=false;rotations.fill(btQuaternion::getIdentity());return;}
  }
  last=pose;ready=true;
 }
 bool solve(float dt,Rotations& rotations){
  auto basis=localBasis();
  // Smooth only the displayed local angles, never feed filtered poses back into Bullet.
  const float blend=1.f-std::exp(-30.f*dt);
  for(size_t j=0;j<rotations.size();j++){
   auto& b=links[j];
   auto rotation=[&](int i){return pmx05::readPose(output.data()+12*i).getRotation().normalized();};
   btQuaternion relative=rotation(b.parent).inverse()*rotation(b.bone);
   btScalar x,y,z;btMatrix3x3(relative).getEulerZYX(z,y,x);
   for(int axis=0;axis<3;axis++){
    auto& r=axis==0?x:(axis==1?y:z);
    r=std::clamp(r,-b.limit[axis],b.limit[axis]);
   }
   if(!std::isfinite(x+y+z))return false;
   if(dt==0){smooth[j].setZero();display[j].setZero();}
   else{
    smooth[j]=smooth[j].lerp(btVector3(x,y,z),blend);
    display[j]=display[j].lerp(smooth[j],blend);
   }
   btMatrix3x3 local;local.setEulerZYX(display[j].x(),display[j].y(),display[j].z());
   (basis*local*basis.transpose()).getRotation(rotations[j]);
   rotations[j].normalize();
   if(!std::isfinite(rotations[j].length2()))return false;
  }
  if(!dt)rotations.fill(btQuaternion::getIdentity());
  return true;
 }
};
}
#ifndef CY_HAIR_TEST
struct HairRig {
 std::array<Ref,3> roots;
 std::array<Ref,std::size(cyhair::links)> joints;
 std::unique_ptr<cyhair::Dynamics> solver;
 std::chrono::steady_clock::time_point last{};
 void bind(const std::unordered_map<std::string,void*>& nodes){
  auto get=[&](const std::string& key){
   auto i=nodes.find(key);return i==nodes.end()?nullptr:i->second;
  };
  if(!get("CYHair_112")||!Contract("hair.rotation")->resolved)return;
  int i=0;
  for(auto key:{"Bip001_Spine2","Bip001_Neck","Bip001_Head"}){
   auto& r=roots[i++];r.set(get(key));if(!r.p)return;
  }
  auto node=[&](int id){return id==9?roots[2].p:get("CYHair_"+std::to_string(id));};
  i=0;
  for(auto& b:cyhair::links){
   auto& r=joints[i++];r.set(node(b.bone));
   if(!r.p||!node(b.parent)||parent(r.p)!=node(b.parent))return;
  }
  solver=std::make_unique<cyhair::Dynamics>();
 }
 void write(const cyhair::Rotations& rotations){
  for(size_t i=0;i<joints.size();i++){
   auto& q=rotations[i];float xyzw[]{q.x(),q.y(),q.z(),q.w()};void* args[]{xyzw};
   if(!InvokeVoid(Contract("hair.rotation"),joints[i].p,args)){solver->ready=false;break;}
  }
 }
 void restore(){
  if(!solver)return;
  cyhair::Rotations r;r.fill(btQuaternion::getIdentity());write(r);
 }
 void update(bool wake){
  if(!solver)return;
  cyhair::Pose pose;float scale=1;
  for(int i=2;i>=0;i--){
   Matrix4x4Raw m{};
   if(!InvokeValue(Contract("transform.local_to_world"),roots[i].p,nullptr,m)){solver->ready=false;return;}
   for(float v:m.m)if(!std::isfinite(v)){solver->ready=false;return;}
   btTransform tr;tr.setFromOpenGLMatrix(m.m);
   auto& r=tr.getBasis();
   if(i==2)scale=r.getColumn(0).length();
   if(!(scale>.001f&&scale<1000&&r.determinant()>0)){solver->ready=false;return;}
   for(int j=0;j<3;j++)r[j]/=scale;
   tr.setRotation(tr.getRotation().normalized());
   tr.setOrigin(tr.getOrigin()/scale);pose[i]=tr;
  }
  auto now=std::chrono::steady_clock::now();
  float dt=std::chrono::duration<float>(now-last).count();last=now;
  cyhair::Rotations r;solver->step(pose,wake?0:dt,r);write(r);
 }
};
#endif
