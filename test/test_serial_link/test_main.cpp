// Host tests of the OSC link on USB serial (src/serialLink.cpp).

#include <unity.h>
#include "serialLink.h"

void setUp() {}
void tearDown() {}

static uint16_t motors;

// A link with DTR high whose last message came at t.
static SerialLink linkedAt(uint32_t t)
{
    SerialLink link = {};
    serialLinkReceived(link, t);
    TEST_ASSERT_EQUAL(SERIAL_LINK_OK, serialLinkPoll(link, t, true, motors));
    return link;
}

void test_nothing_without_a_link()
{
    SerialLink link = {};
    TEST_ASSERT_EQUAL(SERIAL_LINK_OK, serialLinkPoll(link, 0, true, motors));
    TEST_ASSERT_EQUAL(SERIAL_LINK_OK, serialLinkPoll(link, 100000, false, motors));
    serialLinkRestart(link, 100000);
    TEST_ASSERT_EQUAL(SERIAL_LINK_OK, serialLinkPoll(link, 200000, true, motors));
    TEST_ASSERT_FALSE(serialLinkNotifies(link, 200000));
    TEST_ASSERT_EQUAL(0, motors);
}

void test_timeout_stops_the_motors_once()
{
    SerialLink link = linkedAt(5000);
    serialLinkMotorMoved(link, 0, OSC_SOURCE_SERIAL);
    serialLinkMotorMoved(link, 7, OSC_SOURCE_SERIAL);
    TEST_ASSERT_EQUAL(SERIAL_LINK_OK, serialLinkPoll(link, 5999, true, motors));
    TEST_ASSERT_EQUAL(0, motors);
    TEST_ASSERT_EQUAL(SERIAL_LINK_TIMEOUT, serialLinkPoll(link, 6000, true, motors));
    TEST_ASSERT_EQUAL_HEX16(0x81, motors);
    TEST_ASSERT_EQUAL(SERIAL_LINK_OK, serialLinkPoll(link, 6001, true, motors));
    TEST_ASSERT_EQUAL(0, motors);
}

void test_messages_keep_the_link()
{
    SerialLink link = linkedAt(0);
    serialLinkMotorMoved(link, 1, OSC_SOURCE_SERIAL);
    for (uint32_t t = 250; t <= 10000; t += 250)
    {
        TEST_ASSERT_EQUAL(SERIAL_LINK_OK, serialLinkPoll(link, t, true, motors));
        serialLinkReceived(link, t);
    }
}

void test_dtr_fall_stops_at_once()
{
    SerialLink link = linkedAt(100);
    serialLinkMotorMoved(link, 2, OSC_SOURCE_SERIAL);
    TEST_ASSERT_EQUAL(SERIAL_LINK_CLOSED, serialLinkPoll(link, 101, false, motors));
    TEST_ASSERT_EQUAL_HEX16(0x04, motors);
    TEST_ASSERT_FALSE(serialLinkNotifies(link, 101));
    TEST_ASSERT_EQUAL(SERIAL_LINK_OK, serialLinkPoll(link, 5000, false, motors));
}

void test_a_host_without_dtr_is_judged_by_time()
{
    SerialLink link = {};
    serialLinkReceived(link, 0);
    serialLinkMotorMoved(link, 0, OSC_SOURCE_SERIAL);
    TEST_ASSERT_EQUAL(SERIAL_LINK_OK, serialLinkPoll(link, 999, false, motors));
    TEST_ASSERT_EQUAL(SERIAL_LINK_TIMEOUT, serialLinkPoll(link, 1000, false, motors));
    TEST_ASSERT_EQUAL_HEX16(0x01, motors);
}

void test_udp_takes_a_motor_over()
{
    SerialLink link = linkedAt(0);
    serialLinkMotorMoved(link, 0, OSC_SOURCE_SERIAL);
    serialLinkMotorMoved(link, 1, OSC_SOURCE_SERIAL);
    serialLinkMotorMoved(link, 1, OSC_SOURCE_UDP);
    serialLinkMotorMoved(link, 2, OSC_SOURCE_UDP);
    serialLinkPoll(link, 1000, true, motors);
    TEST_ASSERT_EQUAL_HEX16(0x01, motors);
}

void test_serial_takes_a_motor_over()
{
    SerialLink link = linkedAt(0);
    serialLinkMotorMoved(link, 3, OSC_SOURCE_UDP);
    serialLinkMotorMoved(link, 3, OSC_SOURCE_SERIAL);
    serialLinkPoll(link, 1000, true, motors);
    TEST_ASSERT_EQUAL_HEX16(0x08, motors);
}

void test_a_homing_step_keeps_the_owner()
{
    SerialLink link = linkedAt(0);
    serialLinkMotorMoved(link, 0, OSC_SOURCE_SERIAL);
    serialLinkMotorMoved(link, 0, OSC_SOURCE_NONE);
    serialLinkMotorMoved(link, 1, OSC_SOURCE_NONE);
    serialLinkPoll(link, 1000, true, motors);
    TEST_ASSERT_EQUAL_HEX16(0x01, motors);
}

void test_a_stopped_motor_is_not_stopped_again()
{
    SerialLink link = linkedAt(0);
    serialLinkMotorMoved(link, 0, OSC_SOURCE_SERIAL);
    serialLinkMotorMoved(link, 1, OSC_SOURCE_SERIAL);
    serialLinkMotorStopped(link, 0);
    serialLinkPoll(link, 1000, true, motors);
    TEST_ASSERT_EQUAL_HEX16(0x02, motors);
}

void test_restart_gives_a_full_timeout()
{
    SerialLink link = linkedAt(0);
    serialLinkMotorMoved(link, 0, OSC_SOURCE_SERIAL);
    serialLinkRestart(link, 10000); // the board did not poll for 10 s
    TEST_ASSERT_EQUAL(SERIAL_LINK_OK, serialLinkPoll(link, 10999, true, motors));
    TEST_ASSERT_EQUAL(SERIAL_LINK_TIMEOUT, serialLinkPoll(link, 11000, true, motors));
    TEST_ASSERT_EQUAL_HEX16(0x01, motors);
}

void test_restart_does_not_hide_a_closed_port()
{
    SerialLink link = linkedAt(0);
    serialLinkMotorMoved(link, 0, OSC_SOURCE_SERIAL);
    serialLinkRestart(link, 10000);
    TEST_ASSERT_EQUAL(SERIAL_LINK_CLOSED, serialLinkPoll(link, 10000, false, motors));
    TEST_ASSERT_EQUAL_HEX16(0x01, motors);
}

void test_restart_after_the_timeout_does_not_start_it()
{
    SerialLink link = linkedAt(0);
    TEST_ASSERT_EQUAL(SERIAL_LINK_TIMEOUT, serialLinkPoll(link, 1000, true, motors));
    serialLinkRestart(link, 1100);
    TEST_ASSERT_EQUAL(SERIAL_LINK_OK, serialLinkPoll(link, 5000, true, motors));
}

// '{' was cut off: polled while it waits, restarted when it gives up after 10 s.
void test_the_timeout_runs_while_a_command_waits()
{
    SerialLink link = linkedAt(0);
    serialLinkMotorMoved(link, 0, OSC_SOURCE_SERIAL);
    uint32_t stoppedAt = 0;
    for (uint32_t t = 200; t <= 10200; t++)
    {
        if (serialLinkPoll(link, t, true, motors) == SERIAL_LINK_TIMEOUT)
        {
            TEST_ASSERT_EQUAL(0, stoppedAt);
            TEST_ASSERT_EQUAL_HEX16(0x01, motors);
            stoppedAt = t;
        }
    }
    TEST_ASSERT_EQUAL(1000, stoppedAt);
    serialLinkRestart(link, 10200);
    TEST_ASSERT_EQUAL(SERIAL_LINK_OK, serialLinkPoll(link, 20000, true, motors));
}

void test_link_comes_back_after_a_timeout()
{
    SerialLink link = linkedAt(0);
    serialLinkPoll(link, 1000, true, motors);
    serialLinkReceived(link, 8000);
    serialLinkMotorMoved(link, 4, OSC_SOURCE_SERIAL);
    TEST_ASSERT_EQUAL(SERIAL_LINK_OK, serialLinkPoll(link, 8999, true, motors));
    TEST_ASSERT_EQUAL(SERIAL_LINK_TIMEOUT, serialLinkPoll(link, 9000, true, motors));
    TEST_ASSERT_EQUAL_HEX16(0x10, motors);
}

void test_reports_for_3_s_after_the_last_message()
{
    SerialLink link = linkedAt(0);
    TEST_ASSERT_TRUE(serialLinkNotifies(link, 0));
    serialLinkPoll(link, 1000, true, motors);
    TEST_ASSERT_TRUE(serialLinkNotifies(link, 2999));
    TEST_ASSERT_FALSE(serialLinkNotifies(link, 3000));
}

void test_an_old_link_does_not_come_back_after_the_wrap()
{
    SerialLink link = linkedAt(1000);
    serialLinkPoll(link, 2000, true, motors);
    serialLinkPoll(link, 4000, true, motors);
    TEST_ASSERT_FALSE(serialLinkNotifies(link, 1001)); // 2^32 ms later
}

void test_wrap_of_millis()
{
    SerialLink link = linkedAt(0xFFFFFF00u);
    serialLinkMotorMoved(link, 0, OSC_SOURCE_SERIAL);
    TEST_ASSERT_EQUAL(SERIAL_LINK_OK, serialLinkPoll(link, 0xFFFFFF00u + 999, true, motors));
    TEST_ASSERT_TRUE(serialLinkNotifies(link, 0x00000100u));
    TEST_ASSERT_EQUAL(SERIAL_LINK_TIMEOUT, serialLinkPoll(link, 0xFFFFFF00u + 1000, true, motors));
}

int main(int argc, char **argv)
{
    UNITY_BEGIN();
    RUN_TEST(test_nothing_without_a_link);
    RUN_TEST(test_timeout_stops_the_motors_once);
    RUN_TEST(test_messages_keep_the_link);
    RUN_TEST(test_dtr_fall_stops_at_once);
    RUN_TEST(test_a_host_without_dtr_is_judged_by_time);
    RUN_TEST(test_udp_takes_a_motor_over);
    RUN_TEST(test_serial_takes_a_motor_over);
    RUN_TEST(test_a_homing_step_keeps_the_owner);
    RUN_TEST(test_a_stopped_motor_is_not_stopped_again);
    RUN_TEST(test_restart_gives_a_full_timeout);
    RUN_TEST(test_restart_does_not_hide_a_closed_port);
    RUN_TEST(test_restart_after_the_timeout_does_not_start_it);
    RUN_TEST(test_the_timeout_runs_while_a_command_waits);
    RUN_TEST(test_link_comes_back_after_a_timeout);
    RUN_TEST(test_reports_for_3_s_after_the_last_message);
    RUN_TEST(test_an_old_link_does_not_come_back_after_the_wrap);
    RUN_TEST(test_wrap_of_millis);
    return UNITY_END();
}
