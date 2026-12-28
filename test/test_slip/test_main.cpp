// Host tests of the SLIP framing on USB serial (src/slip.cpp).

#include <unity.h>
#include <string.h>
#include <string>
#include <vector>
#include "slip.h"
#include "oscParser.h"

void setUp() {}
void tearDown() {}

typedef std::string Bytes;
static const Bytes END("\xC0");
static const Bytes ESC("\xDB");

// Feeds a stream as loop() does and records what comes out.
struct Stream
{
    uint8_t buffer[OSC_RX_BUFFER_SIZE];
    SlipReceiver rx{buffer, sizeof(buffer)};
    Bytes text;
    std::vector<Bytes> frames;
    int bad = 0;

    void feed(const Bytes &in, uint32_t nowMs = 0)
    {
        for (char c : in)
        {
            switch (rx.feed((uint8_t)c, nowMs))
            {
            case SLIP_TEXT:
                text += c;
                break;
            case SLIP_FRAME:
                frames.push_back(Bytes((const char *)buffer, rx.length()));
                break;
            case SLIP_BAD_FRAME:
                bad++;
                break;
            default:
                break;
            }
        }
    }
};

static Bytes encode(const Bytes &data, uint8_t capacity = 63)
{
    SlipSender tx((const uint8_t *)data.data(), data.size());
    Bytes out;
    uint8_t piece[255];
    uint8_t n;
    while ((n = tx.next(piece, capacity)) > 0)
    {
        TEST_ASSERT_TRUE(n <= capacity);
        out.append((const char *)piece, n);
    }
    TEST_ASSERT_EQUAL(0, tx.next(piece, capacity));
    return out;
}

static void assertBytes(const Bytes &expected, const Bytes &actual)
{
    TEST_ASSERT_EQUAL(expected.size(), actual.size());
    TEST_ASSERT_TRUE(expected == actual);
}

void test_one_frame()
{
    Stream s;
    s.feed(END + "/run" + END);
    TEST_ASSERT_EQUAL(1, s.frames.size());
    assertBytes("/run", s.frames[0]);
    assertBytes("", s.text);
}

void test_letters_in_a_frame_are_not_commands()
{
    Stream s;
    s.feed(END + "/GT{RFpsc" + END);
    assertBytes("", s.text);
    TEST_ASSERT_EQUAL(1, s.frames.size());
}

void test_end_without_slash_is_ignored()
{
    Stream s;
    s.feed(END + "G" + END + "#bundle" + END + END + "T");
    assertBytes("G#bundleT", s.text);
    TEST_ASSERT_EQUAL(0, s.frames.size());
    TEST_ASSERT_EQUAL(0, s.bad);
}

void test_slash_without_end_is_text()
{
    Stream s;
    s.feed("/run");
    assertBytes("/run", s.text);
}

void test_escapes()
{
    Stream s;
    s.feed(END + "/a" + ESC + "\xDC" + "b" + ESC + "\xDD" + "c" + END);
    TEST_ASSERT_EQUAL(1, s.frames.size());
    assertBytes("/a\xC0" "b\xDB" "c", s.frames[0]);
}

void test_wrong_escape_discards_the_frame()
{
    Stream s;
    s.feed(END + "/a" + ESC + "GTR" + END + "/b" + END);
    TEST_ASSERT_EQUAL(1, s.bad);
    TEST_ASSERT_EQUAL(1, s.frames.size());
    assertBytes("/b", s.frames[0]);
    assertBytes("", s.text);
}

void test_end_right_after_escape_ends_a_bad_frame()
{
    Stream s;
    s.feed(END + "/a" + ESC + END + "T");
    TEST_ASSERT_EQUAL(1, s.bad);
    TEST_ASSERT_EQUAL(0, s.frames.size());
    assertBytes("T", s.text);
}

void test_longest_frame()
{
    Stream s;
    const Bytes data = "/" + Bytes(OSC_RX_BUFFER_SIZE - 1, 'x');
    s.feed(END + data + END);
    TEST_ASSERT_EQUAL(1, s.frames.size());
    assertBytes(data, s.frames[0]);
}

void test_the_limit_counts_decoded_bytes()
{
    Stream s;
    const Bytes data = "/" + Bytes(OSC_RX_BUFFER_SIZE - 1, '\xC0');
    s.feed(encode(data));
    TEST_ASSERT_EQUAL(1, s.frames.size());
    assertBytes(data, s.frames[0]);
}

void test_too_long_is_skipped_until_end_then_recovers()
{
    Stream s;
    s.feed(END + "/" + Bytes(OSC_RX_BUFFER_SIZE, 'G'));
    TEST_ASSERT_EQUAL(0, s.bad);
    s.feed(Bytes(2000, 'T'));
    assertBytes("", s.text);
    s.feed(END);
    TEST_ASSERT_EQUAL(1, s.bad);
    s.feed(END + "/ok" + END + "G");
    TEST_ASSERT_EQUAL(1, s.frames.size());
    assertBytes("/ok", s.frames[0]);
    assertBytes("G", s.text);
}

void test_consecutive_frames_with_one_or_two_ends()
{
    Stream s;
    s.feed(END + "/a" + END + "/b" + END + END + "/c" + END);
    TEST_ASSERT_EQUAL(3, s.frames.size());
    assertBytes("/a", s.frames[0]);
    assertBytes("/b", s.frames[1]);
    assertBytes("/c", s.frames[2]);
}

void test_mixed_with_commands()
{
    Stream s;
    s.feed("G" + END + "/a" + END + "T" + END + "/b" + END + "p");
    assertBytes("GTp", s.text);
    TEST_ASSERT_EQUAL(2, s.frames.size());
}

void test_cut_off_frame_expires()
{
    Stream s;
    s.feed(END + "/ru", 5000);
    TEST_ASSERT_TRUE(s.rx.inFrame());
    TEST_ASSERT_FALSE(s.rx.expire(5000 + SLIP_FRAME_IDLE_MS - 1));
    TEST_ASSERT_TRUE(s.rx.expire(5000 + SLIP_FRAME_IDLE_MS));
    TEST_ASSERT_FALSE(s.rx.inFrame());
    TEST_ASSERT_FALSE(s.rx.expire(20000));
    s.feed("G", 9000);
    assertBytes("G", s.text);
}

void test_a_cut_off_too_long_frame_expires()
{
    Stream s;
    s.feed(END + "/" + Bytes(600, 'x'), 0);
    TEST_ASSERT_TRUE(s.rx.expire(SLIP_FRAME_IDLE_MS));
    s.feed("G", 2000);
    assertBytes("G", s.text);
    TEST_ASSERT_EQUAL(0, s.bad);
}

void test_every_byte_restarts_the_idle_time_across_the_wrap()
{
    Stream s;
    s.feed(END + "/a", 0xFFFFFF00u);
    s.feed("b", 0x00000100u);
    TEST_ASSERT_FALSE(s.rx.expire(0x00000100u + SLIP_FRAME_IDLE_MS - 1));
    s.feed(END, 0x00000300u);
    TEST_ASSERT_EQUAL(1, s.frames.size());
}

void test_nothing_to_expire_outside_a_frame()
{
    Stream s;
    TEST_ASSERT_FALSE(s.rx.expire(100000));
    s.feed(END, 0);
    TEST_ASSERT_FALSE(s.rx.expire(100000));
}

void test_the_frame_after_a_cut_off_one_is_received()
{
    Stream s;
    s.feed(END + "/cut" + END + "/ok" + END);
    TEST_ASSERT_EQUAL(2, s.frames.size());
    assertBytes("/ok", s.frames[1]);
}

void test_reset()
{
    Stream s;
    s.feed(END + "/a");
    s.rx.reset();
    s.feed("G");
    assertBytes("G", s.text);
}

void test_encode()
{
    assertBytes(END + "/a" + END, encode("/a"));
    assertBytes(END + "/\xDB\xDC\xDB\xDD" + END, encode("/\xC0\xDB"));
    assertBytes(END + END, encode(""));
}

void test_encode_in_pieces_of_any_size()
{
    Bytes data = "/";
    for (int i = 0; i < 640; i++)
        data += (char)(i * 7);
    data += "\xC0\xDB\xC0\xC0";
    const Bytes whole = encode(data, 255);
    for (int capacity = 2; capacity <= 64; capacity++)
        assertBytes(whole, encode(data, capacity));
}

void test_round_trip()
{
    Bytes data = "/";
    for (int i = 0; i < 256; i++)
        data += (char)i;
    Stream s;
    s.feed(encode(data));
    TEST_ASSERT_EQUAL(1, s.frames.size());
    assertBytes(data, s.frames[0]);
}

int main(int argc, char **argv)
{
    UNITY_BEGIN();
    RUN_TEST(test_one_frame);
    RUN_TEST(test_letters_in_a_frame_are_not_commands);
    RUN_TEST(test_end_without_slash_is_ignored);
    RUN_TEST(test_slash_without_end_is_text);
    RUN_TEST(test_escapes);
    RUN_TEST(test_wrong_escape_discards_the_frame);
    RUN_TEST(test_end_right_after_escape_ends_a_bad_frame);
    RUN_TEST(test_longest_frame);
    RUN_TEST(test_the_limit_counts_decoded_bytes);
    RUN_TEST(test_too_long_is_skipped_until_end_then_recovers);
    RUN_TEST(test_consecutive_frames_with_one_or_two_ends);
    RUN_TEST(test_mixed_with_commands);
    RUN_TEST(test_cut_off_frame_expires);
    RUN_TEST(test_a_cut_off_too_long_frame_expires);
    RUN_TEST(test_every_byte_restarts_the_idle_time_across_the_wrap);
    RUN_TEST(test_nothing_to_expire_outside_a_frame);
    RUN_TEST(test_the_frame_after_a_cut_off_one_is_received);
    RUN_TEST(test_reset);
    RUN_TEST(test_encode);
    RUN_TEST(test_encode_in_pieces_of_any_size);
    RUN_TEST(test_round_trip);
    return UNITY_END();
}
