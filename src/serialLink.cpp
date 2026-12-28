// serialLink.cpp

#include "serialLink.h"

void serialLinkReceived(SerialLink &link, uint32_t nowMs)
{
    link.watching = true;
    link.notifying = true;
    link.aliveMs = nowMs;
    link.frameMs = nowMs;
}

void serialLinkRestart(SerialLink &link, uint32_t nowMs)
{
    link.aliveMs = nowMs;
}

void serialLinkMotorMoved(SerialLink &link, uint8_t motorId, OscSource source)
{
    if (source == OSC_SOURCE_SERIAL)
        link.motors |= (uint16_t)(1u << motorId);
    else if (source == OSC_SOURCE_UDP)
        serialLinkMotorStopped(link, motorId);
}

void serialLinkMotorStopped(SerialLink &link, uint8_t motorId)
{
    link.motors &= (uint16_t)~(1u << motorId);
}

// Unsigned differences: correct across the wrap of millis(). The flags are cleared once the
// time is over, so an old time never looks recent again after a wrap.
bool serialLinkNotifies(const SerialLink &link, uint32_t nowMs)
{
    return link.notifying && (uint32_t)(nowMs - link.frameMs) < SERIAL_NOTIFY_MS;
}

SerialLinkEvent serialLinkPoll(SerialLink &link, uint32_t nowMs, bool dtr, uint16_t &motors)
{
    motors = 0;
    if (!link.watching && !link.notifying)
        return SERIAL_LINK_OK;
    if (dtr)
    {
        link.dtrSeen = true;
    }
    else if (link.dtrSeen)
    {
        motors = link.motors;
        link = SerialLink();
        return SERIAL_LINK_CLOSED;
    }
    if (link.notifying && !serialLinkNotifies(link, nowMs))
        link.notifying = false;
    if (link.watching && (uint32_t)(nowMs - link.aliveMs) >= SERIAL_LINK_TIMEOUT_MS)
    {
        link.watching = false;
        motors = link.motors;
        link.motors = 0;
        return SERIAL_LINK_TIMEOUT;
    }
    return SERIAL_LINK_OK;
}
