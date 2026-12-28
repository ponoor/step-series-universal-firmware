// serialOsc.h
// OSC on USB serial: SLIP frames (slip.h) on the port of the diagnosis commands.
//
// - A message from a frame is handled as one from UDP. Its replies go to serial only.
// - Reports and alarms (sent while no message is handled) also go to serial for
//   SERIAL_NOTIFY_MS after the last frame.
// - The motors moved from serial are soft-stopped when the host is gone (serialLink.h).

#ifndef _SERIALOSC_h
#define _SERIALOSC_h

#include <stdint.h>
#include "serialLink.h"

// "oscSerial" of the board information in G and T: this firmware accepts the frames. An
// older one would take the bytes of a frame for diagnosis commands.
constexpr uint8_t SERIAL_OSC_VERSION = 1;

// Source of the message being handled. Set with OscSourceScope.
extern OscSource oscSource;
class OscSourceScope
{
public:
    explicit OscSourceScope(OscSource source) : previous(oscSource) { oscSource = source; }
    ~OscSourceScope() { oscSource = previous; }

private:
    const OscSource previous;
};

// Every pass of loop(): reads the waiting bytes up to one frame or one diagnosis command,
// handles it, then checks whether the host is gone.
void updateSerialOsc();
// Stops the motors moved from serial if the host is gone. Also called by '{' and 'F' while
// they wait for the host (up to 10 s without loop()): the bytes they receive do not count as
// a message, since a /softStop among them would not be carried out either.
void checkSerialLink();
// Whether the message being sent now goes to serial: the reply to a frame, or a report
// shortly after one.
bool sendsToSerial();
// Sends an encoded OSC message as a frame. Never waits long: if the host does not read, the
// frame is dropped (perfStats.serialDroppedCount).
void sendSerialFrame(const uint8_t *data, uint16_t length);
// The loop was held by the board itself (SD card): the timeout of the host starts again.
void restartSerialLinkTimeout();
// Records which host moves the motor (after a motion command was accepted), and that it
// was stopped or went HiZ.
void noteMotorMoved(uint8_t motorId);
void noteMotorStopped(uint8_t motorId);

#endif
