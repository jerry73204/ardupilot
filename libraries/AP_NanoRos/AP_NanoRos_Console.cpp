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
  The image's console (nros_chibios_host_console_write) on ChibiOS boards.

  The image prints its boot report from its own threads, in pieces and early.
  Printing must not hold those threads up, so write() only copies the text
  into a fixed buffer, under a mutex that nobody holds for longer than a copy,
  and update() sends it later from AP_NanoRos's starter thread.

  Each line goes out twice:
  - at once as GCS text, which reaches only links that are already streaming;
  - to the dataflash log, once one is open. The log normally opens on arming,
    long after the image started, so lines are kept until then.
  The USB console is not used: nobody reads it in flight or in Renode.

  When the buffer is full, new lines are dropped and counted: the boot report
  comes first and is what must survive.
 */

#include "AP_NanoRos_Console.h"

#if AP_NANOROS_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS

#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS.h>

#include <string.h>

#include "AP_NanoRos_abi.h"

// a line fits one STATUSTEXT, which is also all of it that send_text() logs
static constexpr uint8_t LINE_LEN = MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN;
static constexpr uint8_t MAX_LINES = 16;
// a line without a newline is taken as complete after this long
static constexpr uint32_t OPEN_LINE_MS = 200;
// The logger refuses other threads' messages while the main thread writes a
// new log's header, and does not say so. The header takes under 1 s.
static constexpr uint32_t LOG_SETTLE_MS = 5000;

// All under sem. write() only appends; only update() removes lines or changes
// num_sent, so an index update() holds stays valid between two locks.
static struct {
    HAL_Semaphore sem;
    char lines[MAX_LINES][LINE_LEN+1];
    uint8_t num_lines;
    uint8_t num_sent;       // lines already sent as GCS text
    uint16_t dropped;
    char open[LINE_LEN+1];  // the line being written
    uint8_t open_len;
    uint32_t open_ms;       // when it last grew
} con;

// store the first len characters of the open line. con.sem held
static void store_line(uint8_t len)
{
    if (con.num_lines >= MAX_LINES) {
        con.dropped++;
        return;
    }
    char *dest = con.lines[con.num_lines++];
    memcpy(dest, con.open, len);
    dest[len] = 0;
}

// con.sem held
static void close_line()
{
    if (con.open_len > 0) {
        store_line(con.open_len);
        con.open_len = 0;
    }
}

// con.sem held
static void put(uint8_t c)
{
    if (c == '\n') {
        close_line();
        return;
    }
    if (c == '\r' || (c & 0xC0) == 0x80) {
        // also the later bytes of a UTF-8 character: it becomes one '?'
        return;
    }
    if (c < ' ' || c > '~') {
        c = '?';
    }
    if (con.open_len >= LINE_LEN) {
        // too long: break at the last space, so that no number is cut in two
        uint8_t brk = LINE_LEN;
        if (c != ' ') {
            while (brk > 0 && con.open[brk-1] != ' ') {
                brk--;
            }
            if (brk == 0) {
                brk = LINE_LEN;
            }
        }
        store_line(brk);
        con.open_len = LINE_LEN - brk;
        memmove(con.open, &con.open[brk], con.open_len);
        if (c == ' ') {
            return;
        }
    }
    con.open[con.open_len++] = char(c);
}

void AP_NanoRos_Console::write(const uint8_t *buf, size_t len)
{
    const uint32_t now_ms = AP_HAL::millis();
    WITH_SEMAPHORE(con.sem);
    for (size_t i=0; i<len; i++) {
        put(buf[i]);
    }
    con.open_ms = now_ms;
}

void AP_NanoRos_Console::line(const char *msg)
{
    WITH_SEMAPHORE(con.sem);
    close_line();
    for (const char *p=msg; *p; p++) {
        put(uint8_t(*p));
    }
    close_line();
}

extern "C" void nros_chibios_host_console_write(const uint8_t *buf, size_t len)
{
    AP_NanoRos_Console::write(buf, len);
}

// copy line i out, so that it is sent without holding the lock
static void copy_line(uint8_t i, char (&text)[LINE_LEN+1])
{
    WITH_SEMAPHORE(con.sem);
    memcpy(text, con.lines[i], sizeof(text));
}

static void remove_lines(uint8_t n)
{
    WITH_SEMAPHORE(con.sem);
    con.num_lines -= n;
    con.num_sent -= n;
    memmove(con.lines[0], con.lines[n], con.num_lines * sizeof(con.lines[0]));
}

// true once a log has been open for LOG_SETTLE_MS (or there is no logger)
static bool log_ready()
{
#if HAL_LOGGING_ENABLED
    static bool was_open;
    static uint32_t open_since_ms;
    const AP_Logger *logger = AP_Logger::get_singleton();
    const bool is_open = logger != nullptr && logger->logging_started();
    const uint32_t now_ms = AP_HAL::millis();
    if (is_open && !was_open) {
        open_since_ms = now_ms;
    }
    was_open = is_open;
    return is_open && now_ms - open_since_ms >= LOG_SETTLE_MS;
#else
    return true;
#endif
}

void AP_NanoRos_Console::update()
{
    const bool can_log = log_ready();
    uint8_t num_lines, num_sent;
    uint16_t dropped = 0;
    {
        WITH_SEMAPHORE(con.sem);
        if (con.open_len > 0 && AP_HAL::millis() - con.open_ms >= OPEN_LINE_MS) {
            close_line();
        }
        num_lines = con.num_lines;
        num_sent = con.num_sent;
        if (can_log) {
            dropped = con.dropped;
            con.dropped = 0;
        }
    }

    char text[LINE_LEN+1];
#if HAL_LOGGING_ENABLED
    // lines that went out as GCS text before a log was ready
    if (can_log) {
        for (uint8_t i=0; i<num_sent; i++) {
            copy_line(i, text);
            AP::logger().Write_Message(text);
        }
    }
#endif
    // send_text() also logs, if a log is ready
    for (uint8_t i=num_sent; i<num_lines; i++) {
        copy_line(i, text);
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s", text);
    }
    if (dropped > 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "AP_NanoRos: %u lines dropped", unsigned(dropped));
    }

    {
        WITH_SEMAPHORE(con.sem);
        con.num_sent = num_lines;
    }
    if (can_log) {
        remove_lines(num_lines);
    }
}

#endif  // AP_NANOROS_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
