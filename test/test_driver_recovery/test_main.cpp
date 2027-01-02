// Host tests of the detection of a driver that lost its registers (src/driverRecovery.cpp).

#include <unity.h>
#include "driverRecovery.h"

void setUp() {}
void tearDown() {}

void test_uvlo_makes_untrusted_once()
{
    DriverRecovery r = {};
    TEST_ASSERT_EQUAL(DR_BECAME_UNTRUSTED, driverRecoveryPoll(r, true, 1000));
    TEST_ASSERT_TRUE(driverRecoveryUntrusted(r));
    TEST_ASSERT_EQUAL(DR_NONE, driverRecoveryPoll(r, true, 1005));
}

void test_uvlo_end_reads_alarm_en_at_once()
{
    DriverRecovery r = {};
    driverRecoveryPoll(r, false, 1000); // first read (never checked)
    driverRecoveryResult(r, ALARM_EN_EXPECTED);
    driverRecoveryPoll(r, true, 1010);
    TEST_ASSERT_EQUAL(DR_READ_ALARM_EN, driverRecoveryPoll(r, false, 1015));
}

void test_registers_kept_trusts_again_without_reinit()
{
    DriverRecovery r = {};
    driverRecoveryPoll(r, true, 0);
    TEST_ASSERT_EQUAL(DR_READ_ALARM_EN, driverRecoveryPoll(r, false, 5));
    TEST_ASSERT_EQUAL(DR_RESULT_OK, driverRecoveryResult(r, ALARM_EN_EXPECTED));
    TEST_ASSERT_FALSE(driverRecoveryUntrusted(r));
}

void test_default_value_asks_reinit_and_stays_untrusted_until_done()
{
    DriverRecovery r = {};
    driverRecoveryPoll(r, true, 0);
    driverRecoveryPoll(r, false, 5);
    TEST_ASSERT_EQUAL(DR_RESULT_REINIT, driverRecoveryResult(r, ALARM_EN_DEFAULT));
    TEST_ASSERT_TRUE(driverRecoveryUntrusted(r));
    driverRecoveryReinitDone(r);
    TEST_ASSERT_FALSE(driverRecoveryUntrusted(r));
}

void test_unknown_value_keeps_untrusted_and_retries_after_interval()
{
    DriverRecovery r = {};
    driverRecoveryPoll(r, true, 0);
    TEST_ASSERT_EQUAL(DR_READ_ALARM_EN, driverRecoveryPoll(r, false, 5));
    TEST_ASSERT_EQUAL(DR_RESULT_UNKNOWN, driverRecoveryResult(r, 0x00));
    TEST_ASSERT_TRUE(driverRecoveryUntrusted(r));
    TEST_ASSERT_EQUAL(DR_NONE, driverRecoveryPoll(r, false, 50));
    TEST_ASSERT_EQUAL(DR_READ_ALARM_EN, driverRecoveryPoll(r, false, 105));
}

void test_periodic_check_every_100_ms_while_trusted()
{
    DriverRecovery r = {};
    int reads = 0;
    for (uint32_t t = 0; t < 1000; t += 5)
        if (driverRecoveryPoll(r, false, t) == DR_READ_ALARM_EN)
            reads++;
    TEST_ASSERT_EQUAL(10, reads);
}

void test_missed_uvlo_found_by_periodic_check()
{
    DriverRecovery r = {};
    driverRecoveryPoll(r, false, 0);
    TEST_ASSERT_EQUAL(DR_READ_ALARM_EN, driverRecoveryPoll(r, false, 100));
    TEST_ASSERT_EQUAL(DR_RESULT_REINIT, driverRecoveryResult(r, ALARM_EN_DEFAULT));
}

void test_wrap_of_millis()
{
    DriverRecovery r = {};
    driverRecoveryPoll(r, false, 0xFFFFFFF0u);
    TEST_ASSERT_EQUAL(DR_NONE, driverRecoveryPoll(r, false, 0xFFFFFFFFu));
    TEST_ASSERT_EQUAL(DR_READ_ALARM_EN, driverRecoveryPoll(r, false, 100));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_uvlo_makes_untrusted_once);
    RUN_TEST(test_uvlo_end_reads_alarm_en_at_once);
    RUN_TEST(test_registers_kept_trusts_again_without_reinit);
    RUN_TEST(test_default_value_asks_reinit_and_stays_untrusted_until_done);
    RUN_TEST(test_unknown_value_keeps_untrusted_and_retries_after_interval);
    RUN_TEST(test_periodic_check_every_100_ms_while_trusted);
    RUN_TEST(test_missed_uvlo_found_by_periodic_check);
    RUN_TEST(test_wrap_of_millis);
    return UNITY_END();
}
