   // Integrate relative to pelvis translation, never to spine rotation.
   V gravity{0,-1,0};
   V across=unit(bind[S+17]-bind[S]);
   V frontAxis=unit(bind[S]+bind[S+17]-bind[S+8]-bind[S+9]);
   V rear=unit(V{across.z,0,-across.x});
   // Keep the panel side continuous even when the torso pitches past vertical.
   V right{-rear.z,0,rear.x};
   V delta=(f.hip[0]+f.hip[1]-old.hip[0]-old.hip[1])*(.5f/count);
   V speed=delta*(1.f/h);
   V kick=resetTail?V{}:(lastSpeed-speed).bounded(3.f)*.22f;
   lastSpeed=speed;
   Points start=cloth;
   V center=(bind[S+3]+bind[S+14])*.5f;
   // Continue the tangent of the back across the seam. Fade the bending
   // moment down the panel, leaving the lower rows free for contact and swing.
   V back=unit(bind[S+9*C+8]+bind[S+9*C+9]-bind[S+8]-bind[S+9]);
   float pitch=std::clamp(std::atan2(back.dot(rear),back.dot(gravity))-.11f,0.f,1.48f);
   float lean=std::clamp((pitch-.32f)*2.45f,0.f,1.f);
   lean=lean*lean*(3.f-2.f*lean);
   V tangent[6];float stiffness[6];
   for(int r=0;r<6;r++){
    float weight=1.f-.146f*r;
    float angle=pitch*(.89f-.114f*r)+.11f;
    tangent[r]=rear*std::sin(angle)+gravity*std::cos(angle);
    stiffness[r]=lean*weight*weight*.27f;
   }
   V normals[C];
   for(int c=0;c<C;c++){
    V offset=bind[S+c]-center;
    normals[c]=unit(right*offset.dot(across)-rear*(offset.dot(frontAxis)*1.55f));
   }
   // Resolve both waist twist and contact with raised skirt rows.
   V waist=(x[0]+x[9])*.5f;
   V correction[C]{};
   for(int c=0;c<C;c++){
    V radial=bind[S+c]-waist;float radialHeight=radial.y;radial.y=0;
    V n=unit(normals[c]*.60f+radial*(.40f/std::max(.065f,radial.len())));
    float push=0;
    for(int j=0;j<S;j++){
     V d=bind[S+c]-x[j];
     float gap=d.dot(n),lateral=d.dot(d)-gap*gap;
     float weight=j<3*C?1.f:std::clamp((-radialHeight-.018f)*36.f,0.f,1.f)*std::clamp((.008f-lateral)*275.f,0.f,1.f);
     push=std::max(push,(.039f-gap-12.f*lateral)*weight);
    }
    correction[c]=n*std::min(push,.095f);
   }
   // Limit seam strain, spreading each contact across adjacent strips.
   for(int iter=0;iter<4;iter++)for(int k=1;k<C;k++){
    int c=iter%2?C-1-k:k,adjacent=iter%2?c+1:c-1;
    V diff=correction[c]-correction[adjacent];
    V excess=diff-diff.bounded(.014f);
    float share=std::clamp(.5f+(correction[adjacent].len()-correction[c].len())*32.f,.02f,.98f);
    correction[c]=correction[c]-excess*share;
    correction[adjacent]=correction[adjacent]+excess*(1-share);
   }
   for(int c=0;c<C;c++){
    V& saved=seamOffset[c];
    float rate=correction[c].dot(correction[c])>saved.dot(saved)?180.f:42.f;
    saved=resetTail?correction[c]:saved+((correction[c]-saved)*(1-std::exp(-rate*h))).bounded(4.f*h);
    x[S+c]=cloth[S+c]=bind[S+c]+saved;





   }
   for(int i=S+C;i<N;i++){
    int top=S+i%C;
    V span=bind[i]-bind[top];
    V target=bind[top]+gravity*span.len()+right*span.dot(across)-rear*span.dot(frontAxis);
    float drift=std::clamp((row(i)-2)*.25f,0.f,1.f);
    target=target+rear*(lean*drift*.122f*std::clamp((8.5f-std::abs(i%C-8.5f))*.19f,0.f,1.f));
    if(resetTail)start[i]=target;
    else start[i]=start[i]+delta;
    V vel=resetTail?V{}:velocity[i]+kick;
    cloth[i]=start[i]+vel*(h*std::exp(-6.f*h))+(gravity*9.81f+(target-start[i])*58.f+pm[i].bounded(.05f)*28.f)*(h*h);
   }
   // Structural links and soft bending links. Use undeformed lengths.
   auto constrain=[&](int i,int j,float strength){
    V d=cloth[i]-cloth[j];
    V corr=d*((1.f-(bind[i]-bind[j]).len()/std::max(.00001f,d.len()))*strength);
    if(anchor(j))cloth[i]=cloth[i]-corr;
    else{cloth[i]=cloth[i]-corr*.5f;cloth[j]=cloth[j]+corr*.5f;}
   };
   for(int iter=0;iter<6;iter++){
    for(int i=S+C;i<N;i++){
     int r=row(i)-1;
     if(r<6 && lean>0){
      float panel=std::clamp((8.5f-std::abs(i%C-8.5f))*.19f,0.f,1.f);
      V d=bind[i]-bind[i-C];
      V along=right*d.dot(across);
      V goal=cloth[i-C]+along+tangent[r]*(d-across*d.dot(across)).len();
      cloth[i]=cloth[i]+(goal-cloth[i])*(panel*stiffness[r]);
     }
     constrain(i,i-C,1.f);
     if(i%C)constrain(i,i-1,.65f);
     if(row(i)>1)constrain(i,i-2*C,.35f);
    }
    if(iter%2==0)continue;
    for(int i=S+C;i<N;i++){
     V n=normals[i%C],p=cloth[i];
     float push=0;
     for(int j=0;j<S;j++){
      V d=p-x[j];float gap=d.dot(n);
      float transverse=d.dot(d)-gap*gap;
      if(transverse<.008f)push=std::max(push,.039f-gap-12.f*transverse);
     }
     p=p+n*std::min(push,.054f);
     for(int k=0;k<2;k++){
      V d=p-segment(p,g.hip[k],g.knee[k]);
      if(d.len()<.113f)p=p+unit(d)*(.113f-d.len());
     }
     cloth[i]=cloth[i-C]+(p-cloth[i-C]).bounded(.055f);
    }
   }
   for(int i=S+C;i<N;i++){
    velocity[i]=resetTail?V{}:((cloth[i]-start[i])*(1.f/h)).bounded(3.5f);
    x[i]=cloth[i];
   }
   resetTail=false;

