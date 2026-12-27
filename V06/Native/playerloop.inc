void* NativeSkeletonLoopEntry(void* pointer,HMODULE player) {
#if defined(__ANDROID__)
    if (!player) return nullptr;
    if (IsUnityLoopAddress(pointer,1,PF_X)) return pointer;
    void* indirect=nullptr;
    if (!IsUnityLoopAddress(pointer,sizeof(indirect),PF_R) ||
        !AndroidReadMemory(reinterpret_cast<uintptr_t>(pointer),&indirect,sizeof(indirect))) return nullptr;
    return IsUnityLoopAddress(indirect,1,PF_X)?indirect:nullptr;
#else
    MEMORY_BASIC_INFORMATION page{};
    if (!pointer || !VirtualQuery(pointer,&page,sizeof(page)) ||
        page.State!=MEM_COMMIT || page.AllocationBase!=player ||
        (page.Protect&(PAGE_GUARD|PAGE_NOACCESS))) return nullptr;
    const auto executable=[](DWORD protection) {
        return (protection&(PAGE_EXECUTE|PAGE_EXECUTE_READ|PAGE_EXECUTE_READWRITE|PAGE_EXECUTE_WRITECOPY))!=0;
    };
    if (executable(page.Protect)) return pointer;
    // Unity can export the native update slot as a pointer to the callback.
    const auto address=reinterpret_cast<uintptr_t>(pointer);
    const auto end=reinterpret_cast<uintptr_t>(page.BaseAddress)+page.RegionSize;
    if (end-address<sizeof(void*)) return nullptr;
    void* indirect=nullptr;
    std::memcpy(&indirect,pointer,sizeof(indirect));
    if (!indirect || !VirtualQuery(indirect,&page,sizeof(page)) || page.State!=MEM_COMMIT ||
        page.AllocationBase!=player || (page.Protect&(PAGE_GUARD|PAGE_NOACCESS)) ||
        !executable(page.Protect)) return nullptr;
    return indirect;
#endif
}

bool ResolveSkeletonLoop(void*& early,void*& skinning) {
    constexpr char module[]="UnityEngine.CoreModule.dll";
    const auto player=GetModuleHandleW(L"UnityPlayer.dll");
#if defined(__ANDROID__)
    // The compatibility lookup acquires a reference even with RTLD_NOLOAD.
    const std::unique_ptr<void,decltype(&dlclose)> player_reference(player,&dlclose);
#endif
    if (!player || !g_host->resolve_class || !g_host->resolve_field || !g_host->field_get_value_object ||
        !Contract("skeleton.current_player_loop")->resolved) return false;
    BE_ResolvedFieldV1 typeField{},functionField{};
    const BE_FieldDescriptorV1 typeDescriptor{module,"UnityEngine.LowLevel","PlayerLoopSystemInternal","type","System.Type"};
    const BE_FieldDescriptorV1 functionDescriptor{module,"UnityEngine.LowLevel","PlayerLoopSystemInternal","updateFunction","System.IntPtr"};
    if (g_host->resolve_field(g_host->context,&typeDescriptor,&typeField)!=BE_Result_Ok ||
        g_host->resolve_field(g_host->context,&functionDescriptor,&functionField)!=BE_Result_Ok) return false;
    const std::array markers{
        "Update+ScriptRunBehaviourUpdate", "PreLateUpdate+DirectorUpdateAnimationEnd",
        "PreLateUpdate+ScriptRunBehaviourLateUpdate", "PostLateUpdate+UpdateAllSkinnedMeshes"
    };
    std::array<BE_ResolvedClassV1,markers.size()> classes{};
    for (size_t i=0;i<classes.size();++i)
        if (g_host->resolve_class(g_host->context,module,"UnityEngine.PlayerLoop",markers[i],&classes[i])!=BE_Result_Ok ||
            !classes[i].type_object) return false;

    void* loop=Invoke(Contract("skeleton.current_player_loop"),nullptr,nullptr);
    // Unity flattens the PlayerLoop tree into a depth-first array of these
    // internal value types. Array position is the execution order.
    const int count=ArrayLength(loop);
    if (count<1 || count>2048) return false;
    std::array<int,markers.size()> indices{-1,-1,-1,-1};
    for (int i=0;i<count;++i) {
        void* element=ArrayValue(loop,i);
        if (!element) return false;
        void* type=g_host->field_get_value_object(g_host->context,typeField.field_info,element);
        for (size_t j=0;j<classes.size();++j) {
            if (type!=classes[j].type_object) continue;
            if (indices[j]!=-1) return false;
            indices[j]=i;
            if (j==0 || j==3) {
                void* pointer=nullptr;
                void* boxed=g_host->field_get_value_object(g_host->context,functionField.field_info,element);
                if (!Unbox(boxed,pointer)) return false;
                (j==0?early:skinning)=NativeSkeletonLoopEntry(pointer,player);
            }
        }
    }
    return early && skinning && early!=skinning && indices[0]>=0 && indices[0]<indices[1] &&
        indices[1]<indices[2] && indices[2]<indices[3];
}

