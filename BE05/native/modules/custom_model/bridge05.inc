struct BulletCloth {
 pmx05::Simulation sim{pmx05::packet};
 std::array<float,pmx05::boneCount*12> input{},output{};
 float time=0;
 btVector3 rest(int i) const {
  float a[3];std::memcpy(a,pmx05::packet+16+i*16,12);return pmx05::vec(a);
 }
 BulletCloth(){
  for(int i=0;i<pmx05::boneCount;i++)
   pmx05::writePose(btTransform(btQuaternion::getIdentity(),rest(i)),input.data()+12*i);
 }
 void advance(const Frame& f,float dt,bool reset,Points& result){
  auto unit=[](V a){return a*(1.f/std::max(.00001f,a.len()));};
  auto cross=[](V a,V b){return V{a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};};
  V z=unit(f.goal[9]-f.goal[0]);
  V x=unit(cross(f.goal[0]+f.goal[9]-f.goal[108]-f.goal[117],z));
  V y=cross(z,x);
  auto local=[&](V a){return btVector3(a.dot(x),a.dot(y),a.dot(z))/.095f;};
  auto world=[&](btVector3 a){return (x*a.x()+y*a.y()+z*a.z())*.095f;};
  auto at=[&](V a){return rest(143)+local(a-f.goal[0]);};
  auto set=[&](int i,btQuaternion q,btVector3 p){pmx05::writePose(btTransform(q,p),input.data()+12*i);};
  for(int k=0;k<2;k++){
   int b=k?449:453;
   auto d=local(f.knee[k]-f.hip[k]);
   if(d.length2()<.01f)continue;
   auto q=shortestArcQuat((rest(b+1)-rest(b)).normalized(),d.normalized());
   set(b,q,at(f.hip[k]));
   auto calf=local(f.ankle[k]-f.knee[k]);
   if(calf.length2()>1 && calf.length2()<50)
    q=shortestArcQuat((rest(b+2)-rest(b+1)).normalized(),calf.normalized());
   set(b+1,q,at(f.knee[k]));
  }
  set(7,btQuaternion::getIdentity(),rest(7)+at(f.goal[S])-rest(269));
  if(reset){time=0;sim.step(0,input.data(),output.data(),true,btVector3(0,0,0));}
  constexpr float step=1.f/120;
  time+=dt;
  while(time>=step-1e-7f){
   sim.step(step,input.data(),output.data(),false,btVector3(0,0,0));
   time-=step;
  }
  for(int i=0;i<N;i++){
   int b=i+143,base=(i>=108&&i<S)||i>=288?b-18:b;
   auto tr=pmx05::readPose(output.data()+12*base);
   V delta=world(tr*(rest(b)-rest(base))+(-rest(b)));
   result[i]=std::isfinite(delta.len())?delta.bounded(.32f):V{};
  }
 }
};
