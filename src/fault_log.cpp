#include <Arduino.h>
#include <EEPROM.h>
#include <math.h>
#include <stddef.h>
#include "fault_log.h"
#include "lsm6dsox.h"

static int slot_addr(int i) { return FAULT_LOG_EEPROM_ADDR + i * (int)sizeof(FaultRecord); }

static uint32_t checksum(const FaultRecord *r) {
    const uint8_t *p = (const uint8_t *)r;
    uint32_t h = 2166136261u;   // FNV-1a
    for (size_t i = 0; i < offsetof(FaultRecord, check); i++) h = (h ^ p[i]) * 16777619u;
    return h;
}

static bool load(int i, FaultRecord *r) {
    EEPROM.get(slot_addr(i), *r);
    return r->magic == FAULT_LOG_MAGIC && r->check == checksum(r);
}

void fault_log_save(FaultRecord *r) {
    int slot = 0;
    uint16_t newest = 0;
    for (int i = 0; i < FAULT_LOG_SLOTS; i++) {
        FaultRecord old;
        if (load(i, &old) && old.seq > newest) { newest = old.seq; slot = (i + 1) % FAULT_LOG_SLOTS; }
    }
    r->magic = FAULT_LOG_MAGIC;
    r->seq   = newest + 1;
    r->check = checksum(r);
    EEPROM.put(slot_addr(slot), *r);
}

void fault_log_print(const FaultRecord *r) {
    const char *what = r->cause == FAULT_IMU_BOOT     ? "MOTION SENSOR DID NOT ANSWER AT POWER-UP"
                     : r->cause == FAULT_IMU_PAD      ? "MOTION SENSOR FAILED WHILE RUNNING"
                     : r->cause == FAULT_FALSE_LAUNCH ? "FALSE LAUNCH: thought it had lifted off before SW401 was closed"
                                                      : "UNKNOWN";
    Serial.printf("[FAULT #%u] %s\n", (unsigned)r->seq, what);
    Serial.printf("    %.1f s after power-up, %s, SW401 %s, pack %.2f V\n",
                  r->uptime_ms / 1000.0f, (r->flags & FAULT_F_USB) ? "USB connected" : "no USB (battery)",
                  (r->flags & FAULT_F_ARMED) ? "closed" : "open", r->pack_v);
    if (r->cause != FAULT_IMU_BOOT)
        Serial.printf("    accel %.2f %.2f %.2f g, gyro %.1f %.1f %.1f deg/s, baro %.1f m\n",
                      r->a[0], r->a[1], r->a[2], r->g[0], r->g[1], r->g[2], r->baro_alt_m);
    Serial.printf("    sensor ID 0x%02X (good = 0x%02X), settings 0x%02X (good = 0x%02X)\n",
                  r->imu_who, LSM6DSOX_CHIP_ID, r->imu_ctrl1, LSM6DSOX_XL_833HZ_16G);

    if (r->flags & FAULT_F_STAGES) {
        bool sv = r->flags & FAULT_F_OK_SERVO, lg = r->flags & FAULT_F_OK_LOGGER, bt = r->flags & FAULT_F_OK_BOOT;
        Serial.printf("    sensor during power-up: servos on %s, SD/flash on %s, end of setup %s\n",
                      sv ? "ok" : "BAD", lg ? "ok" : "BAD", bt ? "ok" : "BAD");
    }

    if (r->cause == FAULT_FALSE_LAUNCH)
        Serial.println((r->flags & FAULT_F_CLIMB)
            ? "    -> The barometer jumped 8 m. Suspect the baro or its supply."
            : "    -> The accelerometer read a launch-sized push. Board moved, or bad readings.");
    if (r->imu_who != LSM6DSOX_CHIP_ID)
        Serial.println("    -> The sensor isn't answering: connection, supply or chip.");
    else if (r->imu_ctrl1 != 0 && r->imu_ctrl1 != LSM6DSOX_XL_833HZ_16G)
        Serial.println("    -> The sensor answers but its data is garbled: connection or an unsteady supply.");
    else if (r->imu_ctrl1 == 0)
        Serial.println("    -> The sensor restarted and lost its settings: its supply dipped.");
    else if (r->cause == FAULT_IMU_PAD)
        Serial.println("    -> The sensor answers again and kept its settings: a brief dropout, suspect a joint.");
}

void fault_log_dump() {
    FaultRecord r;
    uint16_t below = 0xFFFF;
    int n = 0;
    for (int k = 0; k < FAULT_LOG_SLOTS; k++) {
        int best = -1;
        uint16_t seq = 0;
        for (int i = 0; i < FAULT_LOG_SLOTS; i++)
            if (load(i, &r) && r.seq < below && r.seq > seq) { seq = r.seq; best = i; }
        if (best < 0) break;
        if (n++ == 0) Serial.println("[FAULT] Saved faults, newest first (send E to repeat, e to clear):");
        load(best, &r);
        fault_log_print(&r);
        below = seq;
    }
    if (n == 0) Serial.println("[FAULT] No saved faults.");
}

void fault_log_clear() {
    for (int i = 0; i < FAULT_LOG_SLOTS; i++) EEPROM.put(slot_addr(i), (uint16_t)0);
    Serial.println("[FAULT] Saved faults cleared.");
}
