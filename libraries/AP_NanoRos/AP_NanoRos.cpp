/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  AP_NanoRos: run a nano-ros image inside the autopilot.

  Threading. nros_app_start() runs once; nano-ros then runs the image on
  threads it spawns and is never spun from here. On SITL and Linux boards
  init() calls it on the main thread. On ChibiOS boards the image's thread
  inherits the priority of the thread that calls it, and init() runs in
  setup(), at priority 10, below nearly every other thread. There init()
  creates a thread one below the IO thread (57) and returns without waiting,
  and that thread makes the call. So until the start has succeeded, and for
  good if it fails, no code here touches the image: the exchange threads are
  created only after it, by the thread that saw it succeed, and shutdown()
  checks the atomic flag that thread sets.

  The exchange runs on two threads of its own at IO priority
  (hal.scheduler->thread_create, PRIORITY_IO), the way AP_Scripting runs Lua
  and AP_DDS runs its client: one pushes state at 20 Hz, the other applies
  commands. They are separate because a command can wait: arm() reaches
  AP_Logger_File::PrepForArming, which polls up to 1 s for the log to open.
  On one shared thread no state would be pushed meanwhile, the pushed t_ms
  would stall past the bridge's 500 ms stale cutoff, and the mission would
  yield at arm. Pushing a state just before the command would not help, as
  the wait comes after it. With two threads, a waiting command only delays
  the next command; the state thread never runs vehicle commands, and holds
  its locks only for reads. Not an IO process: on SITL
  IO processes run on the main thread while simulated time is stopped
  (HAL_SITL Scheduler::stop_clock -> _run_io_procs, and SITL_State::wait_clock
  only steps time from the main thread), so arming from one (which waits, see
  apply_commands) hangs the vehicle; that was observed.

  Every vehicle call made here is one AP_Scripting makes from its own thread,
  under the same lock its binding takes (pinned commit 33c97de: bindings.desc
  and the generated lua_generated_bindings.cpp):

  - AP::ahrs() reads (get_relative_position_NED_origin_float, get_velocity_NED,
    get_quaternion, healthy, home_is_set, get_origin): "singleton AP_AHRS
    semaphore" -> the binding holds AP::ahrs().get_semaphore().
  - AP::vehicle()->get_mode / get_likely_flying / set_mode(.., ModeReason::SCRIPTING) /
    start_takeoff / set_target_location: "singleton AP_Vehicle
    scheduler-semaphore" -> the binding holds AP::scheduler().get_semaphore().
  - AP::arming().is_armed / arm / disarm (Method::SCRIPTING): "singleton
    AP_Arming" has no semaphore line; Lua calls them with no lock held, and so
    does apply_commands (is_armed is read inside the state block, harmless).
  - AP::battery().voltage(): "singleton AP_BattMonitor", no semaphore line.
  - AP_Notify::flags (pre_arm_check, failsafe_*): plain bools the main loop
    writes; read only, a stale read is harmless at 20 Hz.

  Blocking. The main loop never waits on these threads: it only shares the
  semaphores above, held here for single calls as Lua holds them. The threads
  may wait for them as Lua's does, which costs at most one main-loop cycle
  (the main loop gives the scheduler semaphore every cycle, in its sample
  wait). Only the command thread makes calls that can wait longer (arming),
  and the state path never runs behind one. The bridge calls (nros_bridge_*)
  are lock-free and try-only by contract. If the state thread ever stalls,
  the bridge stops publishing after 500 ms of unchanged t_ms and the mission
  yields.
 */

#include "AP_NanoRos.h"

#if AP_NANOROS_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_AHRS/AP_AHRS.h>
#include <AP_Arming/AP_Arming.h>
#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_Common/Location.h>
#include <AP_Math/AP_Math.h>
#include <AP_Notify/AP_Notify.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <AP_Vehicle/AP_Vehicle.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <GCS_MAVLink/GCS.h>

#include <stdio.h>
#include <stdlib.h>

#include "AP_NanoRos_abi.h"
#include "AP_NanoRos_Console.h"

extern const AP_HAL::HAL& hal;

// exchange period: 20 Hz
static constexpr uint16_t UPDATE_PERIOD_MS = 50;
// commands applied per exchange at most (the bridge's ring holds 8)
static constexpr uint8_t MAX_CMDS_PER_UPDATE = 4;

// Copter only (heli included). The mode numbers below are ArduCopter's
// Mode::Number and exist nowhere else in this library; another vehicle gives
// the same numbers to other modes. ArduCopter is also the only vehicle that
// calls init(). UNKNOWN is the library build that tests and examples share.
#if !APM_BUILD_COPTER_OR_HELI && !APM_BUILD_TYPE(APM_BUILD_UNKNOWN)
#error "--enable-nanoros: AP_NanoRos supports only Copter (it uses ArduCopter's mode numbers, and only ArduCopter starts it)"
#endif

static constexpr uint8_t COPTER_GUIDED = 4;
static constexpr uint8_t COPTER_RTL = 6;
static constexpr uint8_t COPTER_LAND = 9;

std::atomic<bool> AP_NanoRos::started;

static uint8_t mode_to_nros(uint8_t ap_mode)
{
    switch (ap_mode) {
    case COPTER_GUIDED: return NROS_MODE_GUIDED;
    case COPTER_LAND:   return NROS_MODE_LAND;
    case COPTER_RTL:    return NROS_MODE_RTL;
    default:            return NROS_MODE_OTHER;
    }
}

// contract mode -> ArduCopter mode number; false for a mode it has no number for
static bool mode_from_nros(uint8_t nros_mode, uint8_t &ap_mode)
{
    switch (nros_mode) {
    case NROS_MODE_GUIDED: ap_mode = COPTER_GUIDED; return true;
    case NROS_MODE_LAND:   ap_mode = COPTER_LAND;   return true;
    case NROS_MODE_RTL:    ap_mode = COPTER_RTL;    return true;
    default:               return false;
    }
}

static void log_line(const char *msg)
{
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
    // in order with the image's own text, and kept for the log
    AP_NanoRos_Console::line(msg);
#else
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s", msg);
#endif
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL || CONFIG_HAL_BOARD == HAL_BOARD_LINUX
    // also on the process's stderr (SITL's log), where the image prints
    ::fprintf(stderr, "%s\n", msg);
#endif
}

void AP_NanoRos::init()
{
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
    if (starter_created) {
        return;
    }
    // PRIORITY_IO - 1 is 57. The thread never ends, so its stack stays
    // allocated; it holds nros_app_start(), which prints a report and creates
    // the image's own thread, whose stack is separate.
    starter_created = hal.scheduler->thread_create(
        FUNCTOR_BIND_MEMBER(&AP_NanoRos::starter_thread, void),
        "nanoros_init", 4096, AP_HAL::Scheduler::PRIORITY_IO, -1);
    if (!starter_created) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "AP_NanoRos: no starter thread");
    }
#else
    if (started.load()) {
        return;
    }
    start_image();
#endif
}

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
void AP_NanoRos::starter_thread()
{
    // ArduPilot's malloc spans all its RAM regions; the image's default heap
    // does not
    nros_chibios_set_allocator(malloc, free);
    start_image();
    while (true) {
        // one sleep of 50 ms; delay() would wake every 1 ms
        hal.scheduler->delay_microseconds(50000);
        AP_NanoRos_Console::update();
    }
}
#endif

void AP_NanoRos::start_image()
{
    const int rc = nros_app_start();
    if (rc != 0) {
        char msg[64];
        hal.util->snprintf(msg, sizeof(msg), "AP_NanoRos: nros_app_start failed (%d)", rc);
        log_line(msg);
        return;
    }
    started.store(true);
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL || CONFIG_HAL_BOARD == HAL_BOARD_LINUX
    // stop the image (join its threads, close its session) on a clean exit
    atexit(&AP_NanoRos::shutdown);
#endif
    if (!hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AP_NanoRos::state_thread, void),
                                      "nanoros", 8192, AP_HAL::Scheduler::PRIORITY_IO, 0) ||
        !hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AP_NanoRos::cmd_thread, void),
                                      "nanoros_cmd", 8192, AP_HAL::Scheduler::PRIORITY_IO, 0)) {
        log_line("AP_NanoRos: thread_create failed");
        return;
    }
    log_line("AP_NanoRos: started");
}

void AP_NanoRos::shutdown()
{
    if (started.exchange(false)) {
        nros_app_stop();
    }
}

// state out, at 20 Hz, whatever the command thread is doing
void AP_NanoRos::state_thread()
{
    while (true) {
        hal.scheduler->delay(UPDATE_PERIOD_MS);
        // read under the locks Lua's bindings take for these calls
        // (scheduler for AP_Vehicle, AHRS for AP_AHRS, in the main loop's
        // order), held only for the reads
        WITH_SEMAPHORE(AP::scheduler().get_semaphore());
        WITH_SEMAPHORE(AP::ahrs().get_semaphore());
        push_state();
    }
}

// commands in: may wait inside a vehicle call (arming), which stalls only
// this thread
void AP_NanoRos::cmd_thread()
{
    while (true) {
        hal.scheduler->delay(UPDATE_PERIOD_MS);
        apply_commands();
    }
}

// called with the scheduler and AHRS semaphores held
void AP_NanoRos::push_state()
{
    AP_AHRS &ahrs = AP::ahrs();
    NrosVehicleState s {};
    s.t_ms = AP_HAL::millis64();
    s.armed = AP::arming().is_armed() ? 1 : 0;
    s.mode = mode_to_nros(AP::vehicle()->get_mode());

    // position and velocity: NED relative to the EKF origin -> ENU (E, N, -D)
    Vector3f pos_ned, vel_ned;
    const bool have_pos = ahrs.get_relative_position_NED_origin_float(pos_ned);
    if (have_pos) {
        s.pos_enu_m[0] = pos_ned.y;
        s.pos_enu_m[1] = pos_ned.x;
        s.pos_enu_m[2] = -pos_ned.z;
    }
    if (ahrs.get_velocity_NED(vel_ned)) {
        s.vel_enu_mps[0] = vel_ned.y;
        s.vel_enu_mps[1] = vel_ned.x;
        s.vel_enu_mps[2] = -vel_ned.z;
    }

    // attitude: AP's quaternion rotates body (FRD) into NED. The contract
    // carries a ROS pose: base_link (FLU) into ENU, as in REP 103:
    //   q_enu_flu = q(NED->ENU) * q_ned_frd * q(FLU->FRD)
    Quaternion q_ned_frd;
    if (ahrs.get_quaternion(q_ned_frd)) {
        const Quaternion q_ned_to_enu {0.0f, float(M_SQRT1_2), float(M_SQRT1_2), 0.0f};
        const Quaternion q_flu_to_frd {0.0f, 1.0f, 0.0f, 0.0f};
        const Quaternion q = q_ned_to_enu * q_ned_frd * q_flu_to_frd;
        s.q_wxyz[0] = q.q1;
        s.q_wxyz[1] = q.q2;
        s.q_wxyz[2] = q.q3;
        s.q_wxyz[3] = q.q4;
    } else {
        s.q_wxyz[0] = 1.0f;
    }

    // "estimate ok" = the vehicle could fly on it: AHRS healthy, a position
    // relative to the origin, and (until armed) Copter's 1 Hz pre-arm checks
    // passing, so the mission does not spend its bounded arm retries early.
    s.estimate_ok = (ahrs.healthy() && have_pos &&
                     (s.armed || AP_Notify::flags.pre_arm_check)) ? 1 : 0;
    s.home_set = ahrs.home_is_set() ? 1 : 0;
    s.failsafe = (AP_Notify::flags.failsafe_radio ||
                  AP_Notify::flags.failsafe_battery ||
                  AP_Notify::flags.failsafe_gcs ||
                  AP_Notify::flags.failsafe_ekf) ? 1 : 0;
    // Copter sets this to the inverse of ap.land_complete, its land detector
    s.landed = AP::vehicle()->get_likely_flying() ? 0 : 1;
#if AP_BATTERY_ENABLED
    s.batt_v = AP::battery().voltage();
#endif
    nros_bridge_push_state(&s);
}

// takes, per call, the lock Lua's binding takes for it; none is held across
// arm/disarm: arming waits (AP_Logger_File::PrepForArming polls up to 1 s
// with delay(1) for the IO thread to open the log, and on SITL simulated time
// only advances while the main loop runs), so holding the scheduler lock
// there would deadlock the vehicle
void AP_NanoRos::apply_commands()
{
    AP_Vehicle *vehicle = AP::vehicle();
    for (uint8_t i = 0; i < MAX_CMDS_PER_UPDATE; i++) {
        NrosVehicleCmd cmd {};
        if (nros_bridge_pop_cmd(&cmd) == 0) {
            return;
        }
        bool ok = false;
        switch (cmd.kind) {
        case NROS_CMD_MODE: {
            uint8_t ap_mode;
            if (mode_from_nros(cmd.mode, ap_mode)) {
                WITH_SEMAPHORE(AP::scheduler().get_semaphore());
                ok = vehicle->set_mode(ap_mode, ModeReason::SCRIPTING);
            }
            break;
        }
        case NROS_CMD_ARM:
            ok = AP::arming().arm(AP_Arming::Method::SCRIPTING);
            break;
        case NROS_CMD_DISARM:
            ok = AP::arming().disarm(AP_Arming::Method::SCRIPTING);
            break;
        case NROS_CMD_TAKEOFF:
            if (is_positive(cmd.value)) {
                WITH_SEMAPHORE(AP::scheduler().get_semaphore());
                ok = vehicle->start_takeoff(cmd.value);
            }
            break;
        case NROS_CMD_GOTO: {
            // ENU target relative to the EKF origin -> NED offset -> Location
            Location loc;
            bool have_origin;
            {
                WITH_SEMAPHORE(AP::ahrs().get_semaphore());
                have_origin = AP::ahrs().get_origin(loc);
            }
            // never hand the vehicle a NaN/inf target
            const bool finite = isfinite(cmd.target_enu_m[0]) &&
                                isfinite(cmd.target_enu_m[1]) &&
                                isfinite(cmd.target_enu_m[2]);
            if (have_origin && finite) {
                loc.offset(cmd.target_enu_m[1], cmd.target_enu_m[0]);
                loc.set_alt_m(cmd.target_enu_m[2], Location::AltFrame::ABOVE_ORIGIN);
                WITH_SEMAPHORE(AP::scheduler().get_semaphore());
                ok = vehicle->set_target_location(loc);
            }
            break;
        }
        case NROS_CMD_LAND: {
            WITH_SEMAPHORE(AP::scheduler().get_semaphore());
            ok = vehicle->set_mode(COPTER_LAND, ModeReason::SCRIPTING);
            break;
        }
        default:
            ok = false;
            break;
        }
        // the bridge keeps only its outstanding seq's verdict (gotos are ignored)
        nros_bridge_cmd_result(cmd.seq, ok ? 1 : 0);
    }
}

#endif  // AP_NANOROS_ENABLED
