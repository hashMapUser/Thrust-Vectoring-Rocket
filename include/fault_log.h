#pragma once

#include <stdint.h>
#include <stdbool.h>

// ============================================================
// FAULT LOG
// ============================================================
// Why the board last refused to fly, kept in EEPROM so a fault that only
// happens on battery can be read over USB afterwards, power-off included.
// The last FAULT_LOG_SLOTS faults are kept. Written on the ground only: an
// EEPROM write can stall the loop.
// ============================================================

#ifdef SIM_MODE
#define FAULT_LOG_EEPROM_ADDR  600   // simulated faults never mix with real ones
#else
#define FAULT_LOG_EEPROM_ADDR  300
#endif
#define FAULT_LOG_SLOTS        4
#define FAULT_LOG_MAGIC        0xFA17u

typedef enum {
    FAULT_IMU_BOOT     = 1,   // IMU didn't answer at power-up
    FAULT_IMU_PAD      = 2,   // IMU stopped giving usable data on the pad
    FAULT_FALSE_LAUNCH = 3,   // SW401 closed after a liftoff was already called on the ground
} FaultCause;

#define FAULT_F_USB    0x01   // USB was connected
#define FAULT_F_ARMED  0x02   // SW401 was closed
#define FAULT_F_CLIMB  0x04   // false launch: called by the baro climb, not the accelerometer
// Was the IMU still good at each step of this power-up? Narrows a boot-time
// fault down to what switched on just before it.
#define FAULT_F_STAGES    0x08   // the three bits below were recorded
#define FAULT_F_OK_SERVO  0x10   // good after the servos powered up and centred
#define FAULT_F_OK_LOGGER 0x20   // good after the SD card and flash started
#define FAULT_F_OK_BOOT   0x40   // good at the end of setup()

typedef struct {
    uint16_t magic;
    uint16_t seq;          // 1, 2, 3... — highest is the newest
    uint8_t  cause;        // FaultCause
    uint8_t  flags;        // FAULT_F_*
    uint8_t  imu_who;      // WHO_AM_I read back at the fault (0x6C = answering)
    uint8_t  imu_ctrl1;    // CTRL1_XL at the fault (0 = the chip restarted; other wrong values = garbled)
    uint32_t uptime_ms;    // when it happened (false launch: when liftoff was called)
    float    pack_v;       // 0 with SW401 open
    float    a[3], g[3];   // body-frame reading at that moment [g, deg/s]
    float    baro_alt_m;
    uint32_t check;
} FaultRecord;

/** Save a fault (magic, seq and checksum are filled in). Blocks on EEPROM. */
void fault_log_save(FaultRecord *r);

/** Print one fault in plain words. */
void fault_log_print(const FaultRecord *r);

/** Print every saved fault, newest first. */
void fault_log_dump();

/** Forget the saved faults. */
void fault_log_clear();
