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
  Text from the nano-ros image on ChibiOS boards, where a thread has no
  stderr: complete lines go to the GCS link and to the dataflash log.
 */
#pragma once

#include "AP_NanoRos_config.h"

#include <AP_HAL/AP_HAL_Boards.h>

#if AP_NANOROS_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS

#include <stddef.h>
#include <stdint.h>

namespace AP_NanoRos_Console {

// store text in any pieces; from any thread, not from an interrupt
void write(const uint8_t *buf, size_t len);

// store one line of our own, ending first any line the image left open
void line(const char *msg);

// send what is stored. Call periodically, always from the same thread
void update();

}  // namespace AP_NanoRos_Console

#endif  // AP_NANOROS_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
