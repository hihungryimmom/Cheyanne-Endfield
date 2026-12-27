// Layer contact, after leg constraints and before the coat follows the skirt.
// Recover the pelvis frame independently of spine pitch. Hip-to-spine in
// the package bind pose is 85.945 mm up and 26.121 mm forward.
{
 auto cross=[](V a,V b){return V{a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};};
 const V spine=bind[0]+down*.050718f-forward*.066055f;
 const V axis=unit(spine-pelvis-side*side.dot(spine-pelvis));
 const V facing=unit(cross(side,axis)*.95678f+axis*.2908f);
 const V up=unit(cross(facing,side));
 V hipSide[2],hipUp[2],hipFront[2];
 for(int k=0;k<2;k++){
  hipUp[k]=unit(g.hip[k]-g.knee[k]);
  hipFront[k]=unit(cross(side,hipUp[k]));
  hipSide[k]=unit(cross(hipUp[k],hipFront[k]));
 }
 // A raised thigh can catch the pleat above the capsule end. Blend in
 // before contact and release continuously as the legs straighten.
 float lift=std::max(-hipUp[0].dot(facing),-hipUp[1].dot(facing));
 float active=std::clamp((lift-.025f)/.165f,0.f,1.f);
 active=active*active*(3.f-2.f*active);
 {
 struct Sample{short x,y,z;unsigned char spine,left,right;};
 static constexpr Sample samples[]={
#include "shorts_points.inc"
 };
 V inner[sizeof(samples)/sizeof(samples[0])];
 int countInner=0;
 for(auto s:samples){
  V p=side*(s.x*.001f)+up*(s.y*.001f)+facing*(s.z*.001f);
  V q=p;
  if(s.spine){
   V d=spine-pelvis+side*(s.x*.001f)-down*(s.y*.001f-.085945f)+forward*(s.z*.001f-.026121f);
   q=q+(d-p)*(s.spine/255.f);
  }
  for(int k=0;k<2;k++){
   int weight=k?s.right:s.left;if(!weight)continue;
   float offset=k?.0758f:-.0758f;
   V d=g.hip[k]-pelvis+hipSide[k]*(s.x*.001f-offset)+hipUp[k]*(s.y*.001f)+hipFront[k]*(s.z*.001f);
   q=q+(d-p)*(weight/255.f);
  }
  inner[countInner++]=q;
 }
 std::array<V,S> push{};
 for(int i=C;i<6*C;i++){
  V rel=bind[i]-pelvis;
  float lateral=rel.dot(side),z=rel.dot(forward);
  V normal=unit(side*(lateral*.64f)+facing*z);
  V center=x[i]-pelvis;
  // Leave slack at the waist. The recessed rear folds and lower front
  // pleats can touch even after landing, so retain their contact margin.
  float margin=z<0?.005f:(row(i)>=4?.011f:0.f);
  margin+=(.013f-margin)*active;
  float gap=0;
  for(int j=0;j<countInner;j++){
   V diff=inner[j]-center;
   float height=diff.dot(up);
   if(std::abs(height)>.067f)continue;
   float along=diff.dot(normal);
   float across=std::max(0.f,diff.dot(diff)-along*along);
   if(across>.0064f)continue;
   gap=std::max(gap,along+margin-12.f*across);
  }
  push[i]=normal*std::min(.061f,gap);
 }
 // Carry neighbouring contacts into the valleys of the pleats.
 for(int i=C;i<6*C;i++){
  int c=i%C;
  V d=push[i];
  for(int j:{i+(c==0?C-1:-1),i+(c==C-1?1-C:1),i-C,i+C}){
   V n=unit(push[j]);
   d=d+n*std::max(0.f,push[j].len()*.50f-d.dot(n));
  }
  x[i]=x[i]+d.bounded(.065f);
 }
}
}


