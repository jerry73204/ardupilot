#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

// AP_NanoRos runs a nano-ros image (built separately, as a start/stop
// staticlib) inside the autopilot. Off unless the build is configured with
// `./waf configure --enable-nanoros=<path to the image's staticlib>`, which
// defines AP_NANOROS_ENABLED=1 in ap_config.h and links the archive.
#ifndef AP_NANOROS_ENABLED
#define AP_NANOROS_ENABLED 0
#endif
