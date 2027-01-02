// driverRecovery.cpp
// See driverRecovery.h.

#include "driverRecovery.h"

DriverRecoveryAction driverRecoveryPoll(DriverRecovery &r, bool uvloActive, uint32_t nowMs)
{
    if (uvloActive)
    {
        const bool was = r.untrusted;
        r.untrusted = true;
        r.readNow = true;
        return was ? DR_NONE : DR_BECAME_UNTRUSTED;
    }
    // Unsigned difference: correct across the wrap of millis().
    if (r.readNow || !r.checked || (uint32_t)(nowMs - r.lastCheckMs) >= DRIVER_RECOVERY_CHECK_INTERVAL_MS)
    {
        r.readNow = false;
        r.checked = true;
        r.lastCheckMs = nowMs;
        return DR_READ_ALARM_EN;
    }
    return DR_NONE;
}

DriverRecoveryResult driverRecoveryResult(DriverRecovery &r, uint8_t alarmEn)
{
    if (alarmEn == ALARM_EN_EXPECTED)
    {
        r.untrusted = false;
        return DR_RESULT_OK;
    }
    if (alarmEn == ALARM_EN_DEFAULT)
        return DR_RESULT_REINIT;
    return DR_RESULT_UNKNOWN;
}

void driverRecoveryReinitDone(DriverRecovery &r)
{
    r.untrusted = false;
}
