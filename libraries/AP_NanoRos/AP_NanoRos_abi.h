#pragma once
/*
  The C ABI AP_NanoRos calls, exported by the nano-ros image's staticlib.

  - nros_app_start / nros_app_stop: the start/stop entry shape (nano-ros
    <nros/app_start_stop.h>): start returns 0 once the image runs, -1 when it
    did not start, -2 when this process already started it once.
  - nros_bridge_*: the vehicle bridge's lock-free handoff
    (onboard-autonomy crates/vehicle-bridge/include/nros_vehicle_bridge.h).
    None of them blocks or allocates. Positions are local ENU metres (z up)
    relative to the EKF origin.
  - nros_chibios_set_allocator (ChibiOS boards only): the heap the image
    allocates from; call it before nros_app_start().
  - nros_chibios_host_console_write (ChibiOS boards only): the other way
    round, we define it and the image calls it, from its threads, with the
    text it prints: any piece of a line, without a final zero.

  Declared here so the library builds without the image's source tree; the
  constant values and the layout are pinned by the static_asserts below,
  which mirror the bridge header's. Keep them in step.
 */

#include <AP_HAL/AP_HAL_Boards.h>

#include <stddef.h>
#include <stdint.h>

extern "C" {

int nros_app_start(void);
void nros_app_stop(void);

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
void nros_chibios_set_allocator(void *(*alloc)(size_t), void (*free_fn)(void *));
void nros_chibios_host_console_write(const uint8_t *buf, size_t len);
#endif

// VehicleStatus MODE_*
#define NROS_MODE_UNKNOWN 0u
#define NROS_MODE_GUIDED  1u
#define NROS_MODE_LAND    2u
#define NROS_MODE_RTL     3u
#define NROS_MODE_OTHER   255u

// NrosVehicleCmd.kind
#define NROS_CMD_NONE    0u
#define NROS_CMD_MODE    1u // mode
#define NROS_CMD_ARM     2u
#define NROS_CMD_DISARM  3u
#define NROS_CMD_TAKEOFF 4u // value = altitude, m
#define NROS_CMD_GOTO    5u // target_enu_m
#define NROS_CMD_LAND    6u

// The values are the ABI: pin them to the bridge header's (and so to
// drone_interfaces/VehicleStatus MODE_*, which the bridge's Rust test pins).
static_assert(NROS_MODE_UNKNOWN == 0u, "NROS_MODE_UNKNOWN");
static_assert(NROS_MODE_GUIDED == 1u, "NROS_MODE_GUIDED");
static_assert(NROS_MODE_LAND == 2u, "NROS_MODE_LAND");
static_assert(NROS_MODE_RTL == 3u, "NROS_MODE_RTL");
static_assert(NROS_MODE_OTHER == 255u, "NROS_MODE_OTHER");
static_assert(NROS_CMD_NONE == 0u, "NROS_CMD_NONE");
static_assert(NROS_CMD_MODE == 1u, "NROS_CMD_MODE");
static_assert(NROS_CMD_ARM == 2u, "NROS_CMD_ARM");
static_assert(NROS_CMD_DISARM == 3u, "NROS_CMD_DISARM");
static_assert(NROS_CMD_TAKEOFF == 4u, "NROS_CMD_TAKEOFF");
static_assert(NROS_CMD_GOTO == 5u, "NROS_CMD_GOTO");
static_assert(NROS_CMD_LAND == 6u, "NROS_CMD_LAND");

struct NrosVehicleState {
    uint64_t t_ms;
    uint8_t armed;
    uint8_t mode;
    uint8_t estimate_ok;
    uint8_t home_set;
    uint8_t failsafe;
    uint8_t landed; /* the autopilot's land detector; also 1 when disarmed */
    float pos_enu_m[3];
    float vel_enu_mps[3];
    float q_wxyz[4];
    float batt_v;
};

struct NrosVehicleCmd {
    uint8_t kind;
    uint8_t mode;
    float value;
    float target_enu_m[3];
    uint32_t seq;
};

static_assert(sizeof(NrosVehicleState) == 64, "NrosVehicleState size");
static_assert(offsetof(NrosVehicleState, t_ms) == 0, "t_ms");
static_assert(offsetof(NrosVehicleState, armed) == 8, "armed");
static_assert(offsetof(NrosVehicleState, mode) == 9, "mode");
static_assert(offsetof(NrosVehicleState, estimate_ok) == 10, "estimate_ok");
static_assert(offsetof(NrosVehicleState, home_set) == 11, "home_set");
static_assert(offsetof(NrosVehicleState, failsafe) == 12, "failsafe");
static_assert(offsetof(NrosVehicleState, landed) == 13, "landed");
static_assert(offsetof(NrosVehicleState, pos_enu_m) == 16, "pos_enu_m");
static_assert(offsetof(NrosVehicleState, vel_enu_mps) == 28, "vel_enu_mps");
static_assert(offsetof(NrosVehicleState, q_wxyz) == 40, "q_wxyz");
static_assert(offsetof(NrosVehicleState, batt_v) == 56, "batt_v");
static_assert(sizeof(NrosVehicleCmd) == 24, "NrosVehicleCmd size");
static_assert(offsetof(NrosVehicleCmd, kind) == 0, "kind");
static_assert(offsetof(NrosVehicleCmd, mode) == 1, "mode");
static_assert(offsetof(NrosVehicleCmd, value) == 4, "value");
static_assert(offsetof(NrosVehicleCmd, target_enu_m) == 8, "target_enu_m");
static_assert(offsetof(NrosVehicleCmd, seq) == 20, "seq");

void nros_bridge_push_state(const NrosVehicleState *s);
uint8_t nros_bridge_pop_cmd(NrosVehicleCmd *out);
void nros_bridge_cmd_result(uint32_t seq, uint8_t accepted);
uint32_t nros_bridge_dropped_cmds(void);

}  // extern "C"
