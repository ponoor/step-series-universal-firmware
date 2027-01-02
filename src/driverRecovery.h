// driverRecovery.h
// Detection of a motor driver that lost its registers (the motor supply VS went away while
// the MCU kept running on USB power), without hardware access, so that it can be tested on
// the host.
//
// A long VS loss takes the driver back to its power-up state (registers at their defaults,
// position 0, outputs HiZ); a short dip only sets the latched UVLO flag and keeps the
// registers. The UVLO flag cannot tell the two apart, so after the UVLO ends the firmware
// reads ALARM_EN, which it writes at startup (ALARM_EN_EXPECTED) and no OSC command
// changes. The default (ALARM_EN_DEFAULT) means the driver was reset: reinitialize it. The
// value is also read every DRIVER_RECOVERY_CHECK_INTERVAL_MS as a safety net for a UVLO
// that was not seen (another GetStatus cleared the latched flag).
// While the driver is untrusted (UVLO seen, not yet checked) motion commands are refused
// and the servo mode and the pending motions are cancelled by the caller.

#ifndef _DRIVERRECOVERY_h
#define _DRIVERRECOVERY_h

#include <stdint.h>

constexpr uint8_t ALARM_EN_EXPECTED = 0xEF; // written by the firmware at startup
constexpr uint8_t ALARM_EN_DEFAULT = 0xFF;  // power-up value of the driver
constexpr uint32_t DRIVER_RECOVERY_CHECK_INTERVAL_MS = 100;

// Zero-initialized: trusted, never checked.
struct DriverRecovery
{
    bool untrusted;
    bool readNow; // the UVLO ended: read ALARM_EN at the next poll
    bool checked; // lastCheckMs is valid
    uint32_t lastCheckMs;
};

enum DriverRecoveryAction : uint8_t
{
    DR_NONE,
    DR_BECAME_UNTRUSTED, // UVLO seen: cancel the servo mode and the pending motions now
    DR_READ_ALARM_EN     // read ALARM_EN of this motor and call driverRecoveryResult()
};

enum DriverRecoveryResult : uint8_t
{
    DR_RESULT_OK,     // registers intact
    DR_RESULT_REINIT, // the driver was reset: reinitialize it, then driverRecoveryReinitDone()
    DR_RESULT_UNKNOWN // neither value: try again later
};

// Called at every status read with the UVLO state and millis().
DriverRecoveryAction driverRecoveryPoll(DriverRecovery &r, bool uvloActive, uint32_t nowMs);

// The value read of ALARM_EN. Updates the trust (OK trusts the driver again).
DriverRecoveryResult driverRecoveryResult(DriverRecovery &r, uint8_t alarmEn);

// The driver was reinitialized.
void driverRecoveryReinitDone(DriverRecovery &r);

inline bool driverRecoveryUntrusted(const DriverRecovery &r) { return r.untrusted; }

#endif
