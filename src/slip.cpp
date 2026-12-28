// slip.cpp

#include "slip.h"

void SlipReceiver::store(uint8_t value)
{
    if (count >= capacity)
    {
        state = FRAME_DISCARD;
        return;
    }
    buffer[count++] = value;
    state = FRAME;
}

SlipResult SlipReceiver::feed(uint8_t value, uint32_t nowMs)
{
    lastByteMs = nowMs;
    if (value == SLIP_END)
    {
        const State ended = state;
        state = AFTER_END;
        if (ended == FRAME)
            return SLIP_FRAME;
        if (ended == FRAME_ESCAPE || ended == FRAME_DISCARD)
            return SLIP_BAD_FRAME;
        return SLIP_CONSUMED;
    }
    switch (state)
    {
    case AFTER_END:
        if (value == '/')
        {
            count = 0;
            store(value);
            return SLIP_CONSUMED;
        }
        state = TEXT;
        return SLIP_TEXT;
    case FRAME:
        if (value == SLIP_ESC)
            state = FRAME_ESCAPE;
        else
            store(value);
        return SLIP_CONSUMED;
    case FRAME_ESCAPE:
        if (value == SLIP_ESC_END)
            store(SLIP_END);
        else if (value == SLIP_ESC_ESC)
            store(SLIP_ESC);
        else
            state = FRAME_DISCARD;
        return SLIP_CONSUMED;
    case FRAME_DISCARD:
        return SLIP_CONSUMED;
    default:
        return SLIP_TEXT;
    }
}

bool SlipReceiver::expire(uint32_t nowMs)
{
    // Unsigned difference: correct across the wrap of millis().
    if (!inFrame() || (uint32_t)(nowMs - lastByteMs) < SLIP_FRAME_IDLE_MS)
        return false;
    state = TEXT;
    return true;
}

uint8_t SlipSender::next(uint8_t *out, uint8_t capacity)
{
    uint8_t n = 0;
    if (ended)
        return 0;
    if (!started)
    {
        out[n++] = SLIP_END;
        started = true;
    }
    while (pos < length)
    {
        const uint8_t value = data[pos];
        const bool escape = (value == SLIP_END) || (value == SLIP_ESC);
        if (n + (escape ? 2 : 1) > capacity)
            return n;
        if (escape)
        {
            out[n++] = SLIP_ESC;
            out[n++] = (value == SLIP_END) ? SLIP_ESC_END : SLIP_ESC_ESC;
        }
        else
        {
            out[n++] = value;
        }
        pos++;
    }
    if (n < capacity)
    {
        out[n++] = SLIP_END;
        ended = true;
    }
    return n;
}
