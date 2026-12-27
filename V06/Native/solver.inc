#include <cstdio>
#pragma once
#include "pmx05.h"
#include "packet05.h"
#include <algorithm>
#include <array>
#include <cmath>
namespace cy04 {
struct V {
 float x{},y{},z{};
 V operator+(V b)const{return{x+b.x,y+b.y,z+b.z};}
 V operator-(V b)const{return{x-b.x,y-b.y,z-b.z};}
 V operator*(float s)const{return{x*s,y*s,z*s};}
 float dot(V b)const{return x*b.x+y*b.y+z*b.z;}
 float len()const{return std::sqrt(dot(*this));}
 V bounded(float r)const{float l=len();return l>r?*this*(r/l):*this;}
};
constexpr int S=126,N=306,C=18;
using Points=std::array<V,N>;
struct Frame{Points goal;V hip[2],knee[2],ankle[2];};
inline bool anchor(int i){return i<C||(i>=S&&i<S+C);}
inline int row(int i){return (i<S?i:i-S)/C;}
inline V segment(V p,V a,V b){
 V d=b-a;return a+d*std::clamp((p-a).dot(d)/std::max(1e-9f,d.dot(d)),0.f,1.f);
}
inline float radius(int i){return i<S?.093f:.113f;}
#include "bridge05.inc"
struct PanelContact {
 V normal{},origin{};
 float minimum=0,weight=0;
 bool project(V& v)const{
  if(minimum<=0)return false;
  float gap=normal.dot(v-origin);
  if(gap>=minimum)return false;
  v=v+normal*((minimum-gap)*weight);
  return true;
 }
};
inline PanelContact panelContact(V bind,V hip,V knee,V forward,V down,V side,
                                  float z,float depth,float radius){
 V leg=knee-hip;
 float face=z>0?1.f:-1.f;
 float flex=face*leg.dot(forward);
 if(flex<.035f||depth<-.01f||std::abs(z)<.027f)return {};
 float lateral=std::abs((bind-segment(bind,hip,knee)).dot(side));
 if(lateral>=radius)return {};
 V n=forward*(face*leg.dot(down))-down*flex;
 n=n*(1.f/std::max(.00001f,n.len()));
 float edge=std::clamp((std::abs(z)-.027f)/.035f,0.f,1.f);
 float active=std::clamp((flex-.035f)*8.f,0.f,1.f)*std::clamp((depth+.01f)*13.f,0.f,1.f);
 float extent=std::sqrt(std::max(0.f,radius*radius-lateral*lateral));
 return {n,hip,extent,active*edge*std::clamp((radius-lateral)*48.f,0.f,1.f)};
}
struct Solver{
 std::array<V,C> seamOffset{}; Points unfiltered{};bool resetTail=true;Points cloth{},velocity{}; V lastSpeed{};
 
 BulletCloth bullet;bool fresh=true;Points pm{};
 Points x{};float still=0;std::array<float,N> follow{};Frame old{};bool ready=false;
 std::array<int,N> buddy{};
 void reset(const Frame& f){
  fresh=true;resetTail=true;follow={};still=0;old=f;x=f.goal;ready=true;
  for(int i=S;i<N;i++){
   float best=1e6f;
   for(int j=0;j<S;j++){V d=x[i]-x[j];if(d.dot(d)<best){best=d.dot(d);buddy[i]=j;}}
  }
 }
 void step(const Frame& f,float dt){
  
  if(!ready||dt>.10f||dt<=0||(f.goal[0]-old.goal[0]).len()>std::max(.65f,dt*16.f)){reset(f);dt=1.f/120;}
  float motion=0;
  for(int k=0;k<2;k++)motion+= (f.knee[k]-old.knee[k]).len()+(f.hip[k]-old.hip[k]).len()+(f.ankle[k]-old.ankle[k]).len();
  for(int i:{0,9,108,S,S+9,N-1})motion+=(f.goal[i]-old.goal[i]).len();
  still=motion<.0001f?still+dt:0.f;
  if(still>.7f)return;
  float sweep=0;
  for(int k=0;k<2;k++)sweep=std::max(sweep,(f.knee[k]-old.knee[k]-(f.hip[k]-old.hip[k])).len());
  int count=std::clamp(int(std::ceil(std::max(dt*119.f,sweep/.055f))),1,12);float h=dt/count;
  Frame g{};
  for(int sub=1;sub<=count;sub++){
   float a=float(sub)/count;auto mix=[&](V u,V v){return u+(v-u)*a;};
   for(int k=0;k<2;k++){g.hip[k]=mix(old.hip[k],f.hip[k]);g.ankle[k]=mix(old.ankle[k],f.ankle[k]);g.knee[k]=mix(old.knee[k],f.knee[k]);}
   auto prev=resetTail?x:unfiltered;
   for(int i=0;i<N;i++){
    V t=g.goal[i]=mix(old.goal[i],f.goal[i]);
    if(anchor(i)){x[i]=t;continue;}
   }
   bullet.advance(g,h,fresh,pm);fresh=false;
   auto unit=[](V v){return v*(1.f/std::max(.00001f,v.len()));};
   V forward=unit(g.goal[0]-g.goal[9]);
   V down=unit(g.goal[108]+g.goal[117]-g.goal[0]-g.goal[9]);
   down=unit(down-forward*forward.dot(down));
   V pelvis=(g.hip[0]+g.hip[1])*.5f;
   V side=unit(g.hip[1]-g.hip[0]);
   V next[2];
   for(int k=0;k<2;k++){
    V d=f.knee[k]-f.hip[k]-(old.knee[k]-old.hip[k]);
    next[k]=g.knee[k]-g.hip[k]+(d*(.019f/dt)).bounded(.092f);
   }
   float release=std::exp(-h*13.f);
   Points bind=g.goal;
   std::array<std::array<PanelContact,2>,N> guards{};
   std::array<float,N> clearance{};
   std::array<float,N> freedom{};
   for(int i=0;i<N;i++)if(!anchor(i)){
    V rel=bind[i]-pelvis;
    float z=rel.dot(forward),depth=rel.dot(down);
    float sign=z>=0?1.f:-1.f;
    float bend=0;
    for(int k=0;k<2;k++){
     V leg=g.knee[k]-g.hip[k];
     float phi=std::atan2(sign*leg.dot(forward),leg.dot(down));
     float ahead=std::atan2(sign*next[k].dot(forward),next[k].dot(down));
     phi=std::max(phi,ahead);
     float across=std::max(0.f,(bind[i]-g.hip[k]).dot(side)*(k? -1.f:1.f)-.065f);
     bend=std::max(bend,phi*std::clamp(1.f-4.f*across,.25f,1.f));
    }
    bend=follow[i]=std::max(bend,follow[i]*release);
    float restGap=1.f;
    for(int k=0;k<2;k++)
     restGap=std::min(restGap,(bind[i]-segment(bind[i],g.hip[k],g.hip[k]+down*.4f)).len());
    float stride=std::abs((g.knee[0]-g.hip[0]-g.knee[1]+g.hip[1]).dot(forward));
    float drive=std::clamp(std::max(bend*1.8f,stride*2.3f),0.f,1.f)*std::clamp((depth+.017f)*13.f,0.f,1.f);
    float neutral=std::min(radius(i),std::max(.03f,restGap-.003f));
    clearance[i]=neutral+(radius(i)-neutral)*drive;
    if(i<S&&row(i)>=4)clearance[i]=std::max(clearance[i],.079f+.020f*std::clamp(stride*4.f,0.f,1.f));
    for(int k=0;k<2;k++)
      guards[i][k]=panelContact(bind[i],g.hip[k],g.knee[k],forward,down,side,z,depth,clearance[i]);
    freedom[i]=std::clamp((depth+.034f)*10.f,0.f,1.f);
    float factor=std::clamp(std::abs(z)/.071f,0.f,1.f);
    float theta=std::clamp(bend,0.f,1.55f)*factor*std::clamp((depth+.085f)*8.f,0.f,1.f);
    float shift=(std::max(0.f,depth)+.045f)*std::sin(theta);
    float lift=std::max(0.f,depth)*(1.f-std::cos(theta));
    float fold=std::clamp((theta-.5f)*1.2f,0.f,1.f);
    lift+=fold*fold*(3.f-2.f*fold)*std::min(std::abs(z),radius(i))*.84f;
    shift-=fold*std::min(std::abs(z),radius(i))*.6f;
    float extra=std::clamp((depth+.09f)*10.f,0.f,1.f)*std::min(1.f,bend*2.f)*factor;
    V guide=forward*(sign*(shift+extra*(i<S?.014f:.023f)))-down*lift;
    float front=std::clamp(z/.08f,0.f,1.f);
    g.goal[i]=bind[i]+guide+forward*((i<S?.004f:0.f)*front*(1-freedom[i]));
    V residual=pm[i]-guide;
    float amp=freedom[i]*(i<S?.043f:.071f);
    V target=g.goal[i]+residual.bounded(amp);
    V carried=prev[i]+(f.goal[i]-old.goal[i])*(1.f/count);
    x[i]=target+(carried-target).bounded(.068f)*std::exp(-26.f*h);
   }

   auto link=[&](int i,int j,float k){
    V d=x[j]-x[i];float l=d.len();if(l<1e-6f)return;
    V corr=d*((l-(g.goal[j]-g.goal[i]).len())*k/l);
    if(!anchor(i))x[i]=x[i]+corr*(anchor(j)?1.f:.5f);
    if(!anchor(j))x[j]=x[j]-corr*(anchor(i)?1.f:.5f);
   };
   for(int it=0;it<5;it++){
    for(int i=0;i<N;i++)if(!anchor(i)){
     link(i,i-C,.85f);
     if(i%C)link(i,i-1,.72f);else if(i<S)link(i,i+C-1,.72f);
     if(row(i)>1)link(i,i-2*C,.25f);
    }
    for(int i=0;i<N;i++)if(!anchor(i)){
     if(it>0 && !anchor(i-C)){
      V d=x[i]-x[i-C];float maxLen=i<S?.067f:.059f;
      V excess=d-d.bounded(maxLen);
      x[i]=x[i]-excess*.55f;
      x[i-C]=x[i-C]+excess*.25f;
     }
     V t=g.goal[i];float reach=std::min(i<S?.061f:.095f,.011f*row(i));
     x[i]=t+(x[i]-t).bounded(reach);
     x[i]=t+(x[i]-t)*(.52f+.48f*freedom[i]);
     if(i>=S&&row(i)>1){
      int j=buddy[i];V d=bind[i]-bind[j];float l=d.len();
      if(l>.001f){
       V radial=bind[i]-pelvis;radial=unit(radial-down*radial.dot(down));
       V n=radial.dot(d)>.001f?radial:d*(1.f/l);
       float gap=(x[i]-x[j]).dot(n);
       V corr=n*std::max(0.f,std::min(.032f,n.dot(d)+.006f)-gap);
       float share=it<4&&!anchor(j)?.18f:0.f;
       x[j]=x[j]-corr*share;
       x[i]=x[i]+corr*(1.f-share);
       V seam=d*(1.f/l);
       x[i]=x[i]+seam*std::max(0.f,.012f-(x[i]-x[j]).dot(seam));
      }
     }
     for(int k=0;k<2;k++){
      guards[i][k].project(x[i]);
      V d=x[i]-segment(x[i],g.hip[k],g.knee[k]);float l=d.len();
      if(l<clearance[i]&&l>1e-6f)x[i]=x[i]+d*((clearance[i]-l)/l);
     }
    }
   }

#include "Jump21/shorts_contact.inc"
   Points shift{};
   auto check=[&](int i,int other){
    V p=(x[i]+x[other])*.5f;
    V rad=(bind[i]+bind[other])*.5f-pelvis;
    V n=unit(rad-down*rad.dot(down));
    int col=buddy[i]%C;
    float needed=0;
    auto sample=[&](V skirt){
     V dif=p-skirt;float gap=dif.dot(n);
     if(gap>=.029f||gap<-.085f)return;
     float across=std::max(0.f,dif.dot(dif)-gap*gap);
     if(across<.0025f)needed=std::max(needed,.029f-gap-12.f*across);
    };
    for(int c=-2;c<=2;c++){
     int j=(col+c+C)%C;
     for(int k=j+C;k<S;k+=C){
      sample(x[k]);sample((x[k]+x[k-C])*.5f);
      int r=k+(k%C==C-1?1-C:1);
      sample((x[k]+x[r])*.5f);
     }
    }
    if(needed>0){
     V q=n*std::min(needed,.032f);
     if(q.dot(q)>shift[i].dot(shift[i]))shift[i]=q;
     if(q.dot(q)>shift[other].dot(shift[other]))shift[other]=q;
    }
   };
   for(int i=S+2*C;i<N;i++){
    check(i,i);
    if(i%C)check(i,i-1);
   }
   for(int i=S+2*C;i<N;i++){
    V q=shift[i];
    if(i%C)q=q+shift[i-1]*.18f;
    if(i%C!=C-1)q=q+shift[i+1]*.18f;
    x[i]=x[i]+q.bounded(.032f);
   }
   unfiltered=x;
#include "drape055.inc"
  }
  old=f;
 }
};
}






