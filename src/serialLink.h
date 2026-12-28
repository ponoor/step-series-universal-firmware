// serialLink.h
// State of the OSC link on USB serial, without hardware access, so that it can be tested
// on the host: which motors the serial host moves, when they must be stopped because the
// host is gone, and whether the reports go to serial too.
//
// The link starts with the first OSC message received on serial. Until then nothing here
// has any effect.
//
// Motors: a motion command from serial adds its motor, a motion command from UDP takes the
// motor over (removes it), and a stop or HiZ command from either removes it: SoftStop must
// not be sent to it later (it would energize a HiZ motor, or cancel an engaging brake).
//
// The motors are stopped when no message came for SERIAL_LINK_TIMEOUT_MS, or when DTR
// falls (the host closed the port). A host that never sets DTR is judged by time only.

#ifndef _SERIALLINK_h
#define _SERIALLINK_h

#include <stdint.h>

constexpr uint32_t SERIAL_LINK_TIMEOUT_MS = 1000;
// The reports go to serial too for this long after the last message.
constexpr uint32_t SERIAL_NOTIFY_MS = 3000;

// Where the OSC message being handled came from.
enum OscSource : uint8_t
{
    OSC_SOURCE_NONE, // no message is being handled: reports, alarms
    OSC_SOURCE_UDP,
    OSC_SOURCE_SERIAL
};

enum SerialLinkEvent : uint8_t
{
    SERIAL_LINK_OK,
    SERIAL_LINK_TIMEOUT,
    SERIAL_LINK_CLOSED // DTR fell
};

// Zero-initialized: no link.
struct SerialLink
{
    bool watching;    // the timeout runs
    bool notifying;   // reports go to serial too
    bool dtrSeen;     // DTR was high during this link
    uint32_t aliveMs; // start of the timeout
    uint32_t frameMs; // last message
    uint16_t motors;  // bit i: motor i was last moved by serial
};

// A valid OSC message was received on serial.
void serialLinkReceived(SerialLink &link, uint32_t nowMs);
// The board itself did not read serial for a while (SD card, 'G'), or '{' or 'F' took the
// bytes: the timeout starts again. No effect when it does not run.
void serialLinkRestart(SerialLink &link, uint32_t nowMs);
// A motion command to the motor was carried out. OSC_SOURCE_NONE (a step of a running
// homing) changes nothing.
void serialLinkMotorMoved(SerialLink &link, uint8_t motorId, OscSource source);
// A stop or HiZ command to the motor, or the motor went HiZ.
void serialLinkMotorStopped(SerialLink &link, uint8_t motorId);
bool serialLinkNotifies(const SerialLink &link, uint32_t nowMs);
// Every pass of loop(), after the received bytes were handled, and while '{' or 'F' waits for
// the host. Except with SERIAL_LINK_OK,
// motors gets the motors to stop (may be 0) and the set is empty afterwards.
SerialLinkEvent serialLinkPoll(SerialLink &link, uint32_t nowMs, bool dtr, uint16_t &motors);

#endif
