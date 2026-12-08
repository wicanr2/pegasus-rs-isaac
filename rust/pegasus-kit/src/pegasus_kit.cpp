// pegasus-kit：pegasus-rs 第 2 級的 C++ 薄殼。
//
// 在 Isaac Sim 6.2 的程序內（Python 以 ctypes 載入本 .so 後呼叫 pegasus_kit_attach）：
// 1. 取得已在執行的 carb Framework（dlopen 已載入的 libcarb.so，呼叫 acquireFramework，回傳同一個單例）。
// 2. 以 omni::physics::tensors::TensorApi 建 simulation view、機身與 4 個旋翼各一個 rigid body view、
//    旋翼動畫用的 articulation view。
// 3. 以 omni::physics::IPhysicsSimulation::subscribePhysicsOnStepEvents(pre_step, order) 訂閱每個物理步，
//    與 Python 的 SimulationContext.add_physics_callback（pre_step=True, order=0）用同一個介面。
// 4. 回呼內：讀機身位姿與速度 → pegasus_core_step（Rust：狀態、推力、阻力、感測器、MAVLink、lockstep）
//    → 5 個剛體施力 → 讀寫旋翼 DOF 速度與速度目標。
//
// 每一步要做的 tensor 呼叫與 Python 第 1 級（drone/sitl/fly.py 的 RsMultirotor._physics_step）對應：
//   RigidPrim("/body").get_world_poses()、get_velocities()          → 機身 view 的 getTransforms、getVelocities
//   RigidPrim([body, rotor0..3]).apply_forces_and_torques_at_pos(f, t, local_frame=True)
//                                                                   → 5 個 view 各 applyForcesAndTorquesAtPosition(isGlobal=false)
//   Articulation.set_dof_velocities(anim, dof_indices)              → getDofVelocities、改 4 個 DOF、setDofVelocities、setDofVelocityTargets
// 數值轉換也照 Python：tensor 是 float32，讀進來轉 double 交給 Rust，力與 DOF 速度由 double 捨入成 float32。
//
// 不使用 ISimulationView 以 std::vector<std::string> 為參數的多載，以免依賴 Kit 編譯時的 libstdc++ 字串 ABI；
// 每個剛體各用一個以 const char* 路徑建立的 view。

#include "pegasus_kit.h"

#include <carb/Framework.h>
#include <omni/physics/simulation/IPhysicsSimulation.h>
#include <omni/physics/tensors/IArticulationMetatype.h>
#include <omni/physics/tensors/IArticulationView.h>
#include <omni/physics/tensors/IRigidBodyView.h>
#include <omni/physics/tensors/ISimulationView.h>
#include <omni/physics/tensors/TensorApi.h>
#include <omni/physics/tensors/TensorDesc.h>

#include <dlfcn.h>
#include <link.h>

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

// carb 的 g_carbClientName、g_carbFramework 等本模組的全域變數。
CARB_FRAMEWORK_GLOBALS("pegasus.kit")

namespace
{

namespace pt = omni::physics::tensors;
using Clock = std::chrono::steady_clock;

constexpr int kBodies = PEGASUS_KIT_NUM_BODIES;
constexpr int kRotors = PEGASUS_NUM_ROTORS;

void logf(const char* fmt, ...)
{
    std::fprintf(stderr, "[pegasus-kit] ");
    va_list ap;
    va_start(ap, fmt);
    std::vfprintf(stderr, fmt, ap);
    va_end(ap);
    std::fprintf(stderr, "\n");
    std::fflush(stderr);
}

std::string fmt(const char* f, ...)
{
    char buf[1024];
    va_list ap;
    va_start(ap, f);
    std::vsnprintf(buf, sizeof(buf), f, ap);
    va_end(ap);
    return buf;
}

void writeErr(char* err, size_t len, const std::string& msg)
{
    if (!err || len == 0)
        return;
    size_t n = msg.size() < len - 1 ? msg.size() : len - 1;
    std::memcpy(err, msg.data(), n);
    err[n] = 0;
}

pt::TensorDesc makeDesc(void* data, pt::TensorDataType dtype, std::initializer_list<int> dims)
{
    pt::TensorDesc d;
    d.device = -1;
    d.dtype = dtype;
    d.numDims = static_cast<int>(dims.size());
    int i = 0;
    for (int v : dims)
        d.dims[i++] = v;
    d.data = data;
    d.ownData = false;
    return d;
}

inline uint64_t ns(Clock::time_point a, Clock::time_point b)
{
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(b - a).count());
}

inline void lap(PegasusPhaseStat& s, bool profile, Clock::time_point a, Clock::time_point b)
{
    s.calls++;
    if (profile)
        s.ns += ns(a, b);
}

// 取得已在本程序執行的 carb Framework。libcarb.so 由 Kit 載入；RTLD_NOLOAD 只取已載入者，不會載入新的一份。
carb::Framework* acquireRunningFramework(std::string& why)
{
    if (g_carbFramework)
        return g_carbFramework;
    void* h = dlopen("libcarb.so", RTLD_NOW | RTLD_NOLOAD);
    if (!h)
    {
        // 以 soname 找不到時，從已載入的物件清單找路徑結尾是 /libcarb.so 者
        std::string path;
        dl_iterate_phdr(
            [](dl_phdr_info* info, size_t, void* data) -> int {
                const char* n = info->dlpi_name;
                size_t len = n ? std::strlen(n) : 0;
                if (len >= 11 && std::strcmp(n + len - 11, "/libcarb.so") == 0)
                {
                    *static_cast<std::string*>(data) = n;
                    return 1;
                }
                return 0;
            },
            &path);
        if (!path.empty())
            h = dlopen(path.c_str(), RTLD_NOW | RTLD_NOLOAD);
    }
    if (!h)
    {
        why = "libcarb.so 尚未載入本程序（要在 Isaac Sim／Kit 內執行）";
        return nullptr;
    }
    using AcquireFn = carb::Framework* (*)(const char*, carb::Version);
    using ValidFn = bool (*)();
    auto valid = reinterpret_cast<ValidFn>(dlsym(h, "isFrameworkValid"));
    auto acquire = reinterpret_cast<AcquireFn>(dlsym(h, "acquireFramework"));
    if (!valid || !acquire)
    {
        why = "libcarb.so 沒有匯出 isFrameworkValid／acquireFramework";
        dlclose(h);
        return nullptr;
    }
    if (!valid())
    {
        why = "carb Framework 尚未建立";
        dlclose(h);
        return nullptr;
    }
    // Framework 已存在時 acquireFramework 回傳同一個單例（carb/Framework.h 的說明）；不呼叫 releaseFramework。
    carb::Framework* f = acquire(g_carbClientName.c_str(), carb::kFrameworkVersion);
    // 保留 dlopen 的參考計數，確保 libcarb.so 在本模組存活期間不被卸載
    if (!f)
    {
        why = "acquireFramework 回傳 NULL（Framework 版本不符？）";
        return nullptr;
    }
    g_carbFramework = f;
    return f;
}

} // namespace

struct PegasusKit
{
    PegasusCore* core = nullptr;
    pt::ISimulationView* sim = nullptr;
    pt::IRigidBodyView* rb[kBodies] = {};
    pt::IArticulationView* art = nullptr;
    omni::physics::IPhysicsSimulation* physicsSim = nullptr;
    omni::physics::SubscriptionId sub = omni::physics::kInvalidSubscriptionId;
    bool profile = false;

    // 每步重複使用的緩衝區與 tensor 描述
    float tf[7] = {};
    float vel[6] = {};
    float force[kBodies][3] = {};
    float torque[kBodies][3] = {};
    int32_t rbIndex[1] = { 0 };
    int32_t artIndex[1] = { 0 };
    std::vector<float> dofVel;
    int32_t dofIdx[kRotors] = {};
    uint32_t maxDofs = 0;
    pt::TensorDesc tfDesc, velDesc, forceDesc[kBodies], torqueDesc[kBodies], rbIndexDesc, dofVelDesc, artIndexDesc;

    std::mutex mu; // 保護以下狀態與 core
    PegasusKitFrame frame = {};
    PegasusKitStats stats = {};
    std::string info;

    void onStep(float elapsed);
};

void PegasusKit::onStep(float elapsed)
{
    std::lock_guard<std::mutex> lock(mu);
    const auto t0 = Clock::now();
    frame.callbacks++;
    frame.sim_time += static_cast<double>(elapsed);
    if (!sim->getValid())
    {
        // Python 版 _get_batch_prims 在 view 失效時略過施力；這裡整步略過
        stats.skipped_invalid++;
        return;
    }

    // 1. 讀機身狀態（tensor 為 float32，四元數 xyzw）
    if (!rb[0]->getTransforms(&tfDesc) || !rb[0]->getVelocities(&velDesc))
    {
        stats.read_failures++;
        return;
    }
    const double pos[3] = { tf[0], tf[1], tf[2] };
    const double quat[4] = { tf[6], tf[3], tf[4], tf[5] }; // wxyz，同 RigidPrim.get_world_poses 的 [6, 3, 4, 5]
    const double lin[3] = { vel[0], vel[1], vel[2] };
    const double ang[3] = { vel[3], vel[4], vel[5] };
    const auto t1 = Clock::now();
    lap(stats.read_state, profile, t0, t1);

    // 2. Rust 核心：dt 與 Python 回呼收到的 step_dt 相同（float32 轉 double）
    PegasusStepOut out;
    const int rc = pegasus_core_step(core, static_cast<double>(elapsed), pos, quat, lin, ang, &out);
    const auto t2 = Clock::now();
    lap(stats.rs_step, profile, t1, t2);
    frame.last_rc = rc;
    if (rc != PEGASUS_OK)
    {
        if (stats.step_errors++ < 5)
            logf("pegasus_core_step 回傳 %d（第 %llu 次回呼），本步不施力", rc, (unsigned long long)frame.callbacks);
        return;
    }

    // 3. 施力：各剛體自身座標、施於質心（positions 為 NULL，同 Python 傳 None）
    bool ok = true;
    for (int b = 0; b < kBodies; ++b)
    {
        for (int j = 0; j < 3; ++j)
        {
            force[b][j] = static_cast<float>(out.forces[b][j]);
            torque[b][j] = static_cast<float>(out.torques[b][j]);
        }
        ok &= rb[b]->applyForcesAndTorquesAtPosition(&forceDesc[b], &torqueDesc[b], nullptr, &rbIndexDesc, false);
    }
    // 旋翼動畫：同 Articulation.set_dof_velocities，讀全部 DOF 速度、改 4 個、寫回速度與速度目標
    ok &= art->getDofVelocities(&dofVelDesc);
    for (int i = 0; i < kRotors; ++i)
        dofVel[dofIdx[i]] = static_cast<float>(out.rotor_anim[i]);
    ok &= art->setDofVelocities(&dofVelDesc, &artIndexDesc);
    ok &= art->setDofVelocityTargets(&dofVelDesc, &artIndexDesc);
    const auto t3 = Clock::now();
    lap(stats.apply, profile, t2, t3);
    if (!ok && stats.apply_failures++ < 5)
        logf("施力或設 DOF 速度回傳 false（第 %llu 次回呼）", (unsigned long long)frame.callbacks);

    std::memcpy(frame.pos, pos, sizeof(pos));
    std::memcpy(frame.quat_wxyz, quat, sizeof(quat));
    std::memcpy(frame.lin_vel, lin, sizeof(lin));
    std::memcpy(frame.ang_vel, ang, sizeof(ang));
    frame.steps++;
    frame.valid = 1;
    lap(stats.callback, profile, t0, Clock::now());
}

namespace
{

void releaseViews(PegasusKit* k)
{
    for (auto*& v : k->rb)
    {
        if (v)
            v->release();
        v = nullptr;
    }
    if (k->art)
        k->art->release();
    k->art = nullptr;
    if (k->sim)
        k->sim->release(false);
    k->sim = nullptr;
}

bool setup(PegasusKit* k, const PegasusKitConfig* cfg, std::string& why)
{
    carb::Framework* fw = acquireRunningFramework(why);
    if (!fw)
        return false;
    auto* tensorApi = fw->tryAcquireInterface<pt::TensorApi>();
    if (!tensorApi)
    {
        why = "取不到 omni::physics::tensors::TensorApi（omni.physics.tensors 擴充未啟用？）";
        return false;
    }
    k->physicsSim = fw->tryAcquireInterface<omni::physics::IPhysicsSimulation>();
    if (!k->physicsSim)
    {
        why = "取不到 omni::physics::IPhysicsSimulation";
        return false;
    }

    const char* backend = cfg->backend ? cfg->backend : "physx";
    k->sim = tensorApi->createSimulationView(static_cast<long>(cfg->stage_id), backend);
    if (!k->sim || !k->sim->getValid())
    {
        why = fmt("createSimulationView(stage %lld, \"%s\") 失敗或無效（物理尚未開始？）", (long long)cfg->stage_id, backend);
        return false;
    }
    // 同 SimulationManager 建 view 後的 set_subspace_roots("/")：位姿以世界原點為準
    if (!k->sim->setSubspaceRoots("/"))
    {
        why = "setSubspaceRoots(\"/\") 失敗";
        return false;
    }
    if (k->sim->getDeviceOrdinal() != -1)
    {
        why = fmt("simulation view 在 GPU（device %d）；本外掛只處理 CPU 物理（Pegasus 預設 device: cpu）",
                  k->sim->getDeviceOrdinal());
        return false;
    }

    std::string info = fmt("backend=%s stage=%lld", backend, (long long)cfg->stage_id);
    for (int b = 0; b < kBodies; ++b)
    {
        const char* p = cfg->body_paths[b];
        if (!p)
        {
            why = fmt("body_paths[%d] 是 NULL", b);
            return false;
        }
        k->rb[b] = k->sim->createRigidBodyView(p);
        if (!k->rb[b] || !k->rb[b]->check() || k->rb[b]->getCount() != 1)
        {
            why = fmt("剛體 view %s 建立失敗或數量不是 1（%u）", p, k->rb[b] ? k->rb[b]->getCount() : 0u);
            return false;
        }
        const char* got = k->rb[b]->getUsdPrimPath(0);
        if (!got || std::strcmp(got, p) != 0)
        {
            why = fmt("剛體 view %s 對到 %s", p, got ? got : "(null)");
            return false;
        }
        info += fmt(" rb%d=%s", b, got);
    }

    if (!cfg->articulation_path)
    {
        why = "articulation_path 是 NULL";
        return false;
    }
    k->art = k->sim->createArticulationView(cfg->articulation_path);
    if (!k->art || !k->art->check() || k->art->getCount() != 1)
    {
        why = fmt("articulation view %s 建立失敗或數量不是 1", cfg->articulation_path);
        return false;
    }
    const pt::IArticulationMetatype* meta = k->art->getSharedMetatype();
    if (!meta)
        meta = k->art->getMetatype(0);
    k->maxDofs = k->art->getMaxDofs();
    if (!meta || k->maxDofs == 0)
    {
        why = "articulation 沒有 metatype 或 DOF";
        return false;
    }
    info += fmt(" art=%s dofs=%u", k->art->getUsdPrimPath(0), k->maxDofs);
    for (int i = 0; i < kRotors; ++i)
    {
        const char* name = cfg->joint_names[i];
        int32_t idx = name ? meta->findDofIndex(name) : -1;
        if (idx < 0 || static_cast<uint32_t>(idx) >= k->maxDofs)
        {
            why = fmt("找不到 DOF %s", name ? name : "(null)");
            return false;
        }
        k->dofIdx[i] = idx;
        info += fmt(" %s=%d", name, idx);
    }

    // tensor 描述（指向 kit 內的固定緩衝區）
    using DT = pt::TensorDataType;
    k->tfDesc = makeDesc(k->tf, DT::eFloat32, { 1, 7 });
    k->velDesc = makeDesc(k->vel, DT::eFloat32, { 1, 6 });
    for (int b = 0; b < kBodies; ++b)
    {
        k->forceDesc[b] = makeDesc(k->force[b], DT::eFloat32, { 1, 3 });
        k->torqueDesc[b] = makeDesc(k->torque[b], DT::eFloat32, { 1, 3 });
    }
    k->rbIndexDesc = makeDesc(k->rbIndex, DT::eInt32, { 1 });
    k->dofVel.assign(k->maxDofs, 0.0f);
    k->dofVelDesc = makeDesc(k->dofVel.data(), DT::eFloat32, { 1, static_cast<int>(k->maxDofs) });
    k->artIndexDesc = makeDesc(k->artIndex, DT::eInt32, { 1 });

    // 第一次讀取確認 tensor 形狀被接受
    if (!k->rb[0]->getTransforms(&k->tfDesc) || !k->rb[0]->getVelocities(&k->velDesc) ||
        !k->art->getDofVelocities(&k->dofVelDesc))
    {
        why = "第一次讀取 tensor 失敗（形狀或 dtype 不被接受）";
        return false;
    }
    info += fmt(" pos0=(%.3f,%.3f,%.3f)", k->tf[0], k->tf[1], k->tf[2]);

    // Rust 核心（有連線設定時開始監聽）
    char cerr[512] = {};
    k->core = pegasus_core_new(&cfg->core, cerr, sizeof(cerr));
    if (!k->core)
    {
        why = std::string("pegasus_core_new：") + cerr;
        return false;
    }
    if (cfg->use_fixed_reference)
        pegasus_core_set_rotor_reference(k->core, cfg->fixed_reference);
    k->profile = cfg->core.profile;

    // 訂閱物理步
    k->sub = k->physicsSim->subscribePhysicsOnStepEvents(
        cfg->pre_step != 0, cfg->order,
        [k](float elapsed, const omni::physics::PhysicsStepContext&) { k->onStep(elapsed); });
    if (k->sub == omni::physics::kInvalidSubscriptionId)
    {
        why = "subscribePhysicsOnStepEvents 失敗";
        return false;
    }
    info += fmt(" pre_step=%d order=%d", cfg->pre_step, cfg->order);
    k->info = info;
    return true;
}

} // namespace

extern "C"
{

uint32_t pegasus_kit_abi_version(void)
{
    return PEGASUS_KIT_ABI_VERSION;
}

PegasusKit* pegasus_kit_attach(const PegasusKitConfig* cfg, char* err, size_t err_len)
{
    if (!cfg)
    {
        writeErr(err, err_len, "cfg 是 NULL");
        return nullptr;
    }
    auto* k = new PegasusKit();
    std::string why;
    bool ok = false;
    try
    {
        ok = setup(k, cfg, why);
    }
    catch (const std::exception& e)
    {
        why = std::string("例外：") + e.what();
    }
    catch (...)
    {
        why = "未知例外";
    }
    if (!ok)
    {
        if (k->sub != omni::physics::kInvalidSubscriptionId)
            k->physicsSim->unsubscribePhysicsOnStepEvents(k->sub);
        releaseViews(k);
        pegasus_core_free(k->core);
        delete k;
        logf("attach 失敗：%s", why.c_str());
        writeErr(err, err_len, why);
        return nullptr;
    }
    logf("attach：%s", k->info.c_str());
    return k;
}

void pegasus_kit_detach(PegasusKit* k)
{
    if (!k)
        return;
    if (k->core)
        pegasus_core_request_abort(k->core); // 回呼若卡在 lockstep 等待，50 ms 內返回
    if (k->sub != omni::physics::kInvalidSubscriptionId)
        k->physicsSim->unsubscribePhysicsOnStepEvents(k->sub);
    {
        std::lock_guard<std::mutex> lock(k->mu);
        releaseViews(k);
        pegasus_core_free(k->core);
        k->core = nullptr;
    }
    logf("detach：回呼 %llu 次，Rust step %llu 次", (unsigned long long)k->frame.callbacks,
         (unsigned long long)k->frame.steps);
    delete k;
}

void pegasus_kit_frame(PegasusKit* k, PegasusKitFrame* out)
{
    if (!k || !out)
        return;
    std::lock_guard<std::mutex> lock(k->mu);
    *out = k->frame;
    if (k->core)
    {
        PegasusCoreStatus st;
        pegasus_core_status(k->core, &st);
        std::memcpy(out->rotor_reference, st.rotor_reference, sizeof(st.rotor_reference));
    }
}

void pegasus_kit_stats(PegasusKit* k, PegasusKitStats* out)
{
    if (!k || !out)
        return;
    std::lock_guard<std::mutex> lock(k->mu);
    *out = k->stats;
    if (k->core)
        pegasus_core_stats(k->core, out->core, nullptr);
}

void pegasus_kit_reset_stats(PegasusKit* k)
{
    if (!k)
        return;
    std::lock_guard<std::mutex> lock(k->mu);
    k->stats = PegasusKitStats{};
    if (k->core)
        pegasus_core_reset_stats(k->core);
}

void pegasus_kit_core_status(PegasusKit* k, PegasusCoreStatus* out)
{
    if (!k || !out)
        return;
    std::lock_guard<std::mutex> lock(k->mu);
    if (k->core)
        pegasus_core_status(k->core, out);
    else
        *out = PegasusCoreStatus{};
}

const char* pegasus_kit_info(PegasusKit* k)
{
    return k ? k->info.c_str() : "";
}

} // extern "C"
