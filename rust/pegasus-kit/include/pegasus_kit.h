/*
 * pegasus-kit：pegasus-rs 第 2 級。C++ 薄殼在 Isaac Sim 6.2 的程序內訂閱每個物理步，
 * 經 omni.physics.tensors 讀機身狀態、呼叫 Rust 核心（pegasus_core.h）、施力並設旋翼動畫，整個物理步不經過 Python。
 *
 * 用法（Python 端，見 drone/sitl/kit_impl.py）：world.reset()、timeline.play() 之後以 ctypes 載入 libpegasus_kit.so，
 * 呼叫一次 pegasus_kit_attach；之後每個渲染幀呼叫 pegasus_kit_frame 取位置與旋翼參考；結束時 pegasus_kit_detach。
 *
 * 執行緒：物理步回呼與 pegasus_kit_frame 等查詢函式以同一把鎖保護，可在不同執行緒呼叫。
 * 同一個 PegasusKit 不可同時呼叫 attach／detach 與其他函式。
 */
#pragma once

#include "pegasus_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 介面版本；結構或函式有變動時加一。Python 端載入時比對。 */
#define PEGASUS_KIT_ABI_VERSION 1

/* 機身加 4 個旋翼 */
#define PEGASUS_KIT_NUM_BODIES 5

/* 建置時以 -fvisibility=hidden 隱藏其他符號，對外函式要明確標成 default */
#define PEGASUS_KIT_API __attribute__((visibility("default")))

typedef struct PegasusKit PegasusKit;

typedef struct PegasusKitConfig {
    /* omni.usd 的 stage id（UsdUtils.StageCache 的 id） */
    int64_t stage_id;
    /* omni.physics.tensors 的 backend 名稱，Isaac 6.2 的 SimulationManager 用 "physx" */
    const char* backend;
    /* 依序是機身與 rotor0..rotor3 的剛體路徑；力與力矩的列順序同此 */
    const char* body_paths[PEGASUS_KIT_NUM_BODIES];
    /* 套用 ArticulationRootAPI 的 prim 路徑 */
    const char* articulation_path;
    /* 旋翼動畫的 DOF 名稱，依序 joint0..joint3 */
    const char* joint_names[PEGASUS_NUM_ROTORS];
    /* 物理步訂閱：pre_step 1 表示在 PhysX 推進之前呼叫；order 0 是最高優先。與 Python 的 add_physics_callback 相同 */
    int32_t pre_step;
    int32_t order;
    /* 1 時建立核心後以 fixed_reference 設旋翼參考（不接飛控的 P4） */
    int32_t use_fixed_reference;
    double fixed_reference[PEGASUS_NUM_ROTORS];
    PegasusCoreConfig core;
} PegasusKitConfig;

/* 最近一個物理步讀到的機身狀態與旋翼參考 */
typedef struct PegasusKitFrame {
    double pos[3];       /* 世界 ENU，m */
    double quat_wxyz[4];
    double lin_vel[3];   /* 世界座標，m/s */
    double ang_vel[3];   /* 世界座標，rad/s */
    double rotor_reference[PEGASUS_NUM_ROTORS]; /* rad/s，backend.input_reference() */
    double sim_time;     /* 回呼收到的 dt 累加，s */
    uint64_t callbacks;  /* 物理步回呼次數 */
    uint64_t steps;      /* 實際跑完 Rust step 的次數 */
    int32_t last_rc;     /* 最近一次 pegasus_core_step 的回傳碼 */
    int32_t valid;       /* 1：至少跑過一步 */
} PegasusKitFrame;

/* 各段累計時間（profile 關閉時 ns 為 0，calls 照算） */
typedef struct PegasusKitStats {
    PegasusPhaseStat read_state; /* getTransforms、getVelocities 與 float32 轉 float64 */
    PegasusPhaseStat rs_step;    /* pegasus_core_step，含 lockstep 等待 PX4 */
    PegasusPhaseStat apply;      /* 5 個剛體施力、讀寫旋翼 DOF 速度與速度目標 */
    PegasusPhaseStat callback;   /* 整個物理步回呼，含上鎖與狀態快照 */
    uint64_t skipped_invalid;    /* simulation view 失效而略過的步數 */
    uint64_t read_failures;
    uint64_t apply_failures;
    uint64_t step_errors;        /* pegasus_core_step 回傳非 0 的次數 */
    PegasusPhaseStat core[PEGASUS_NUM_PHASES]; /* Rust 核心各段，順序同 pegasus_core_stats */
} PegasusKitStats;

PEGASUS_KIT_API uint32_t pegasus_kit_abi_version(void);
/* 失敗回傳 NULL，原因寫進 err（UTF-8，NUL 結尾）。成功時已開始訂閱物理步。 */
PEGASUS_KIT_API PegasusKit* pegasus_kit_attach(const PegasusKitConfig* cfg, char* err, size_t err_len);
/* 取消訂閱、釋放 tensor view、關閉 MAVLink 連線並釋放核心。NULL 不做事。 */
PEGASUS_KIT_API void pegasus_kit_detach(PegasusKit* kit);
PEGASUS_KIT_API void pegasus_kit_frame(PegasusKit* kit, PegasusKitFrame* out);
PEGASUS_KIT_API void pegasus_kit_stats(PegasusKit* kit, PegasusKitStats* out);
PEGASUS_KIT_API void pegasus_kit_reset_stats(PegasusKit* kit);
PEGASUS_KIT_API void pegasus_kit_core_status(PegasusKit* kit, PegasusCoreStatus* out);
/* attach 時的視圖資訊（剛體路徑、DOF 索引等），以 NUL 結尾，生命週期同 kit */
PEGASUS_KIT_API const char* pegasus_kit_info(PegasusKit* kit);

#ifdef __cplusplus
}
#endif
