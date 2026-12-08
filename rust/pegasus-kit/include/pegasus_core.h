/*
 * pegasus-rs 的 C ABI（Rust 端 rust/pegasus-rs/src/capi.rs，feature `capi`）。
 * 結構欄位的順序與型別要和 capi.rs 的 #[repr(C)] 定義一致；bool 對應 Rust 的 bool（1 位元組）。
 * 各函式的語意見 capi.rs 的註解，這裡只列宣告。
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PEGASUS_NUM_ROTORS 4
#define PEGASUS_NUM_PHASES 7

/* pegasus_core_step 的回傳碼 */
#define PEGASUS_OK 0
#define PEGASUS_ERR_ZERO_QUATERNION 1
#define PEGASUS_ERR_ABORTED 2
#define PEGASUS_ERR_NULL (-1)
#define PEGASUS_ERR_PANIC (-2)

typedef struct PegasusCore PegasusCore;

typedef struct PegasusCoreConfig {
    double latitude;
    double longitude;
    double altitude;
    bool noise;
    bool has_seed;
    uint32_t seed;
    bool profile;
    bool lockstep;
    const char* connection; /* NULL：不連線 */
    uint32_t baud;
    double lockstep_timeout_s; /* <= 0：無限等待 */
} PegasusCoreConfig;

typedef struct PegasusStepOut {
    double forces[PEGASUS_NUM_ROTORS + 1][3];
    double torques[PEGASUS_NUM_ROTORS + 1][3];
    double rotor_anim[PEGASUS_NUM_ROTORS];
} PegasusStepOut;

typedef struct PegasusCoreStatus {
    bool received_first_heartbeat;
    bool received_first_actuator;
    bool received_actuator;
    bool lockstep;
    bool noise;
    bool has_link;
    bool connected;
    int32_t last_mode;
    int32_t port;
    int32_t seq;
    double rotor_reference[PEGASUS_NUM_ROTORS];
    double rotor_velocity[PEGASUS_NUM_ROTORS];
    int64_t current_utime;
    uint64_t steps;
    uint64_t actuator_messages;
    uint64_t heartbeats_sent;
    uint64_t lockstep_timeouts;
    uint64_t rx_bytes;
    uint64_t rx_messages;
    uint64_t tx_messages;
    uint64_t tx_bytes;
    uint64_t tx_dropped;
    uint64_t accepts;
    uint64_t disconnects;
    uint64_t io_errors;
    uint64_t crc_errors;
    uint64_t unknown_messages;
} PegasusCoreStatus;

typedef struct PegasusPhaseStat {
    uint64_t ns;
    uint64_t calls;
} PegasusPhaseStat;

void pegasus_core_default_config(PegasusCoreConfig* out);
PegasusCore* pegasus_core_new(const PegasusCoreConfig* cfg, char* err, size_t err_len);
void pegasus_core_free(PegasusCore* core);
int pegasus_core_step(PegasusCore* core,
                      double dt,
                      const double* pos,
                      const double* quat_wxyz,
                      const double* lin_vel,
                      const double* ang_vel,
                      PegasusStepOut* out);
void pegasus_core_set_rotor_reference(PegasusCore* core, const double* reference);
void pegasus_core_status(const PegasusCore* core, PegasusCoreStatus* out);
size_t pegasus_core_stats(const PegasusCore* core, PegasusPhaseStat* out, const char** names);
void pegasus_core_reset_stats(PegasusCore* core);
void pegasus_core_close(PegasusCore* core);
void pegasus_core_request_abort(const PegasusCore* core);
size_t pegasus_core_debug_sensor(const PegasusCore* core, double* out, size_t n);

#ifdef __cplusplus
}
#endif
