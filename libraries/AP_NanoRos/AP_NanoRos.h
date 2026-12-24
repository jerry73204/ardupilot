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

  The image (vehicle bridge + onboard mission) is a start/stop staticlib:
  init() starts it once, and nano-ros then runs its own threads. Two threads
  at IO priority exchange vehicle state and commands with the image's bridge
  through a small lock-free C ABI at 20 Hz; the main loop never waits on them.
 */
#pragma once

#include "AP_NanoRos_config.h"

#if AP_NANOROS_ENABLED

#include <stdint.h>

class AP_NanoRos {
public:
    AP_NanoRos() {}

    CLASS_NO_COPY(AP_NanoRos);

    // start the image and register the exchange; call once, after AHRS init
    void init();

    // stop the image (joins nano-ros's threads, closes its session)
    static void shutdown();

private:
    // IO-priority threads: state out at 20 Hz; commands in (may wait)
    void state_thread();
    void cmd_thread();
    void push_state();
    void apply_commands();

    bool started;
};

#endif  // AP_NANOROS_ENABLED
