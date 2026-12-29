// serialOsc.cpp

#include "serialOsc.h"
#include "slip.h"
#include "utils.h"
#include "oscListeners.h"
#include "oscRouter.h"
#include "diagnosis.h"
#include "perfStats.h"

OscSource oscSource = OSC_SOURCE_NONE;

// Receive buffer with guard bytes for oscRouteMatches(), see oscRouter.h
static uint8_t frameStorage[OSC_RX_GUARD_BEFORE + OSC_RX_BUFFER_SIZE + OSC_RX_GUARD_AFTER];
static uint8_t *const frameBuffer = frameStorage + OSC_RX_GUARD_BEFORE;
static SlipReceiver receiver(frameBuffer, OSC_RX_BUFFER_SIZE);
static SerialLink serialLink;

// Bytes read in one pass of loop(), so that a long frame does not delay a slot: the rest is
// read in the next passes. One USB packet.
constexpr uint8_t RX_BYTES_PER_PASS = 64;

// Transmit. SerialUSB.availableForWrite() of the SAMD core always returns 63, and write()
// waits up to 70 ms for the host to take the packet before. The endpoint tells whether
// that packet is still waiting, so ask it before every write().
// Endpoint of the CDC data IN: 1 (notifications), 2 (OUT) and 3 (IN) in the SAMD core.
constexpr uint8_t CDC_IN_ENDPOINT = 3;
// Less than the packet size of 64: a short packet reaches the host at once.
constexpr uint8_t TX_PIECE = 63;
// A host that reads takes a packet within about 1 ms.
constexpr uint32_t TX_PACKET_WAIT_US = 5000;
constexpr uint32_t TX_FRAME_WAIT_US = 20000;

static bool packetWaiting()
{
    return USB->DEVICE.DeviceEndpoint[CDC_IN_ENDPOINT].EPSTATUS.bit.BK1RDY;
}

// Waits until write() would not. After a wait that was too long, returns false without
// waiting until the host has taken the packet.
static bool waitForHost(uint32_t frameStart)
{
    static bool stalled = false;
    if (packetWaiting())
    {
        if (stalled)
            return false;
        const uint32_t start = micros();
        while (packetWaiting())
        {
            const uint32_t now = micros();
            if ((now - start) >= TX_PACKET_WAIT_US || (now - frameStart) >= TX_FRAME_WAIT_US)
            {
                stalled = true;
                return false;
            }
        }
    }
    stalled = false;
    return true;
}

void sendSerialFrame(const uint8_t *data, uint16_t length)
{
    const uint32_t start = micros();
    SlipSender sender(data, length);
    uint8_t piece[TX_PIECE];
    uint8_t n;
    while ((n = sender.next(piece, sizeof(piece))) > 0)
    {
        // A frame given up in the middle has no END; the END that starts the next frame
        // ends it, and the host drops it as a malformed message.
        if (!waitForHost(start) || SerialUSB.write(piece, n) != n)
        {
            perfStats.serialDroppedCount++;
            break;
        }
    }
    perfAdd(perfStats.serialSend, micros() - start);
}

bool sendsToSerial()
{
    return (oscSource == OSC_SOURCE_SERIAL) ||
           ((oscSource == OSC_SOURCE_NONE) && serialLinkNotifies(serialLink, millis()));
}

void restartSerialLinkTimeout()
{
    serialLinkRestart(serialLink, millis());
}

void noteMotorMoved(uint8_t motorId)
{
    serialLinkMotorMoved(serialLink, motorId, oscSource);
}

void noteMotorStopped(uint8_t motorId)
{
    serialLinkMotorStopped(serialLink, motorId);
}

static void handleFrame(bool complete)
{
    const uint32_t start = micros();
    OscSourceScope scope(OSC_SOURCE_SERIAL);
    if (handleOscPacket(frameBuffer, receiver.length(), complete))
        serialLinkReceived(serialLink, millis()); // after the handler, which can take long
    perfAdd(perfStats.serialReceive, micros() - start);
}

static void handleCommand(uint8_t command)
{
    diagnosisCommand(command);
    // These hold the loop: the messages of the host could not be handled meanwhile. No
    // effect if checkSerialLink() has stopped the motors while '{' or 'F' waited.
    if (command == '{' || command == 'F' || command == 'G')
        restartSerialLinkTimeout();
}

static void receiveSerial()
{
    for (uint8_t i = 0; i < RX_BYTES_PER_PASS; i++)
    {
        if (SerialUSB.available() <= 0)
        {
            receiver.expire(millis());
            return;
        }
        // One by one: '{' and 'F' read the bytes after them from SerialUSB themselves.
        const int value = SerialUSB.read();
        if (value < 0)
            return;
        switch (receiver.feed((uint8_t)value, millis()))
        {
        case SLIP_TEXT:
            handleCommand((uint8_t)value);
            return;
        case SLIP_FRAME:
            handleFrame(true);
            return;
        case SLIP_BAD_FRAME:
            handleFrame(false);
            return;
        default:
            break;
        }
    }
}

static void stopMotors(uint16_t motors)
{
    for (uint8_t i = 0; i < NUM_OF_MOTOR; i++)
    {
        if (!(motors & (1u << i)))
            continue;
        // HiZ by itself (overcurrent, thermal shutdown): SoftStop would energize it. Read
        // now, HiZ[] is up to a few ms old. GetParam does not clear the latched flags.
        if (stepper[i].getParam(REG_STATUS) & STATUS_HIZ)
            cancelPendingMotion(i);
        else
            executeSoftStop(i);
    }
}

void checkSerialLink()
{
    uint16_t motors;
    // Not "!SerialUSB": that waits 10 ms.
    const SerialLinkEvent event = serialLinkPoll(serialLink, millis(), SerialUSB.dtr(), motors);
    if (event == SERIAL_LINK_OK)
        return;
    if (event == SERIAL_LINK_CLOSED)
        receiver.reset();
    if (motors == 0)
        return;
    stopMotors(motors);
    // After the stop: printing can wait 70 ms for a host that does not read.
    dbgPrint("USB serial host %s, motors stopped: 0x%02X\n",
             event == SERIAL_LINK_CLOSED ? "closed the port" : "timed out", motors);
}

void updateSerialOsc()
{
    // The bytes first: messages that waited while the loop was busy keep the link.
    receiveSerial();
    checkSerialLink();
}
