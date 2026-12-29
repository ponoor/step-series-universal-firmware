// slip.h
// SLIP (RFC 1055) framing of the OSC messages on USB serial, without hardware access, so
// that it can be tested on the host.
//
// The frames share the port with the one-letter diagnosis commands and their text output.
// A frame is END, the OSC message, END. It starts only where END is followed by '/', the
// first byte of an OSC message: 0xC0 alone also occurs in text (a half-width kana of
// Shift_JIS). Bundles ("#bundle") are not frames, '#' occurs in the diagnosis output.
// One END may both end a frame and start the next one.

#ifndef _SLIP_h
#define _SLIP_h

#include <stdint.h>

constexpr uint8_t SLIP_END = 0xC0;
constexpr uint8_t SLIP_ESC = 0xDB;
constexpr uint8_t SLIP_ESC_END = 0xDC;
constexpr uint8_t SLIP_ESC_ESC = 0xDD;

// A frame that gets no byte for this long is given up, so that a frame cut off by the host
// does not swallow the diagnosis commands typed later.
constexpr uint32_t SLIP_FRAME_IDLE_MS = 1000;

enum SlipResult : uint8_t
{
    SLIP_CONSUMED,  // part of a frame, or an END
    SLIP_TEXT,      // not in a frame: a byte for the diagnosis commands
    SLIP_FRAME,     // a frame is complete: length() bytes in the buffer
    SLIP_BAD_FRAME, // a frame ended that was too long or had a wrong escape sequence
};

class SlipReceiver
{
public:
    SlipReceiver(uint8_t *buffer, uint16_t capacity) : buffer(buffer), capacity(capacity) {}

    // One received byte. After SLIP_FRAME the buffer is valid until the next feed().
    SlipResult feed(uint8_t value, uint32_t nowMs);
    uint16_t length() const { return count; }
    bool inFrame() const { return state >= FRAME; }
    // Call when no received byte is waiting: gives up an idle frame (true if it did).
    bool expire(uint32_t nowMs);
    void reset() { state = TEXT; }

private:
    enum State : uint8_t
    {
        TEXT,
        AFTER_END, // the last byte was an END outside a frame, or the END of a frame
        FRAME,
        FRAME_ESCAPE,
        FRAME_DISCARD // too long or wrong: skipped until END
    };
    void store(uint8_t value);

    uint8_t *const buffer;
    const uint16_t capacity;
    uint16_t count = 0;
    State state = TEXT;
    uint32_t lastByteMs = 0;
};

// Encodes data[0..length-1] as one frame, in pieces (one USB packet each).
class SlipSender
{
public:
    SlipSender(const uint8_t *data, uint16_t length) : data(data), length(length) {}
    // Writes the next piece, at most capacity (2 or more) bytes. Returns its size, 0 after
    // the end of the frame.
    uint8_t next(uint8_t *out, uint8_t capacity);

private:
    const uint8_t *const data;
    const uint16_t length;
    uint16_t pos = 0;
    bool started = false;
    bool ended = false;
};

#endif
