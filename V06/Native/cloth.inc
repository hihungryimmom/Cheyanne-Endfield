struct CyClothRig {
    cy04::Solver solver;
    std::array<size_t,cy04::N> index{};
    std::array<size_t,8> refs{};
    std::array<cy04::V,cy04::N> local{};
    std::chrono::steady_clock::time_point last{};
    static std::shared_ptr<CyClothRig> Bind(const AnimatedSkeleton& s) {
        const auto& nodes=s.description->nodes;
        auto find=[&](std::string_view leaf){
            for(size_t i=0;i<nodes.size();++i)if(SkeletonNodeName(nodes[i].path)==leaf)return i;
            return nodes.size();
        };
        if(find("C05_143")==nodes.size())return {};
        auto r=std::make_shared<CyClothRig>();
        const char* keys[]={"Bip001_Spine","Bip001_Spine2","Bip001_L_Thigh","Bip001_L_Calf","Bip001_R_Thigh","Bip001_R_Calf","Bip001_L_Foot","Bip001_R_Foot"};
        for(int k=0;k<8;++k)if((r->refs[k]=find(keys[k]))==nodes.size())return {};
        for(int i=0;i<cy04::N;++i){
            size_t idx=r->index[i]=find("C05_"+std::to_string(i+143));
            if(idx==nodes.size())return {};
            const auto& b=nodes[idx];
            const auto& parent=nodes[cy04::anchor(i)?r->refs[i<cy04::S?0:1]:r->index[i-cy04::C]];
            if(b.parent!=parent.path||!b.source_path.empty()||b.driver!="identity")return {};
            const auto& v=b.target_rest;
            r->local[i]=cy04::V{v[0],v[1],v[2]}+(cy04::anchor(i)?cy04::V{}:r->local[i-cy04::C]);
        }

        return r;
    }
    bool Update(AnimatedSkeleton& s){
        using namespace cy04;
        Matrix4x4Raw w[8]{},inv[2]{};
        auto world=Contract("transform.local_to_world");
        auto inverse=Contract("transform.world_to_local");
        auto setter=Contract("transform.set_local_position");
        for(int k=0;k<8;k++){
            void* t=s.node_transforms[refs[k]].Get();
            if(!t||!InvokeValue(world,t,nullptr,w[k])||(k<2&&!InvokeValue(inverse,t,nullptr,inv[k])))return false;
        }
        auto mul=[](const Matrix4x4Raw& m,V v){
            auto p=m.m;
            return V{p[0]*v.x+p[4]*v.y+p[8]*v.z,p[1]*v.x+p[5]*v.y+p[9]*v.z,p[2]*v.x+p[6]*v.y+p[10]*v.z};
        };
        auto pos=[&](int k){auto p=w[k].m;return V{p[12],p[13],p[14]};};
        float scale=mul(w[0],V{1,0,0}).len();
        if(!(scale>.001f&&scale<1000.f))return false;
        Frame f;
        for(int i=0;i<N;i++){
            int k=i<S?0:1;
            f.goal[i]=(pos(k)+mul(w[k],local[i]))*(1.f/scale);
        }
        for(int i=0;i<2;i++){f.ankle[i]=pos(6+i)*(1.f/scale);f.hip[i]=pos(2+2*i)*(1.f/scale);f.knee[i]=pos(3+2*i)*(1.f/scale);}
        auto now=std::chrono::steady_clock::now();
        float dt=std::chrono::duration<float>(now-last).count();last=now;
        solver.step(f,dt);
        std::array<Float3,N> offsets{};
        for(int i=C;i<N;i++){
            // Coat seam offsets are relative to Spine2, unlike the chain segments.
            V v=anchor(i)?local[i]+mul(inv[1],(solver.x[i]-f.goal[i])*scale):
                mul(inv[i<S?0:1],(solver.x[i]-solver.x[i-C])*scale);
            if(!(v.len()<.32f)){solver.ready=false;return false;}
            offsets[i]={v.x,v.y,v.z};
        }
        for(int i=C;i<N;i++){
            void* tr=s.node_transforms[index[i]].Get();void* args[]{&offsets[i]};
            if(!tr)return false;
            if(!InvokeVoid(setter,tr,args))return false;
        }
        return true;
    }
};
