// Host tests of the configuration table (src/configItems.cpp): ranges, types, booleans as
// 0 / 1, numbers with a fraction, and the round trip through ArduinoJson.

#include <unity.h>
#include <string.h>
#include <string>
#include "configItems.h"

static const ConfigBoard step400 = {4, true, true, true};
static const ConfigBoard step800 = {8, false, false, true};
static ConfigSettings c;
static ConfigWarnings w;

void setUp()
{
    configSetDefaults(c, step400);
    w = {};
}
void tearDown() {}

static uint8_t sectionIndex(const char *name)
{
    for (uint8_t i = 0; i < CONFIG_SECTION_COUNT; i++)
        if (strcmp(configSectionNames[i], name) == 0)
            return i;
    TEST_FAIL_MESSAGE("unknown section");
    return 0;
}

static void readJson(const char *section, const char *json, const ConfigBoard &board = step400)
{
    JsonDocument doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, json));
    configReadSection(c, sectionIndex(section), doc.as<JsonVariantConst>(), board, w);
}

static std::string warning(uint8_t n)
{
    char buf[96];
    configWarningText(w, n, buf, sizeof(buf));
    return buf;
}

static void test_tval_is_clamped_to_64()
{
    readJson("currentMode", "{\"TVAL_RUN\":[127,64,-1,3]}");
    TEST_ASSERT_EQUAL(64, c.tvalRun[0]);
    TEST_ASSERT_EQUAL(64, c.tvalRun[1]);
    TEST_ASSERT_EQUAL(0, c.tvalRun[2]);
    TEST_ASSERT_EQUAL(3, c.tvalRun[3]);
    TEST_ASSERT_EQUAL(2, w.total);
    TEST_ASSERT_EQUAL_STRING("currentMode.TVAL_RUN[0]: out of range, clamped", warning(0).c_str());
}

static void test_no_wrap_around()
{
    readJson("voltageMode", "{\"KVAL_RUN\":[300,-1,1e40,16.0]}");
    TEST_ASSERT_EQUAL(255, c.kvalRun[0]);
    TEST_ASSERT_EQUAL(0, c.kvalRun[1]);
    TEST_ASSERT_EQUAL(16, c.kvalRun[3]);
    readJson("driverSettings", "{\"goUntilTimeout\":[-5,3000000000],\"brakeTransitionDuration\":[-5,70000]}");
    TEST_ASSERT_EQUAL_UINT32(0, c.goUntilTimeout[0]);
    TEST_ASSERT_EQUAL_UINT32(2147483520u, c.goUntilTimeout[1]);
    TEST_ASSERT_EQUAL(0, c.brakeTransitionDuration[0]);
    TEST_ASSERT_EQUAL(65535, c.brakeTransitionDuration[1]);
    readJson("network", "{\"inPort\":70000}");
    TEST_ASSERT_EQUAL(65535, c.inPort);
}

static void test_wrong_types_keep_the_value()
{
    readJson("voltageMode", "{\"KVAL_RUN\":[\"20\",null,true,16.5]}");
    for (int i = 0; i < 4; i++)
        TEST_ASSERT_EQUAL(16, c.kvalRun[i]);
    TEST_ASSERT_EQUAL(4, w.total);
    readJson("voltageMode", "{\"KVAL_ACC\":5}");
    TEST_ASSERT_EQUAL(16, c.kvalAcc[0]);
    TEST_ASSERT_EQUAL(5, w.total);
    readJson("servoMode", "5");
    TEST_ASSERT_EQUAL_STRING("servoMode: not an object, ignored", warning(5).c_str());
}

static void test_booleans_take_0_and_1()
{
    readJson("driverSettings", "{\"homingDirection\":[1,true,0,false],\"homeSwMode\":[0,1,2,\"x\"]}");
    TEST_ASSERT_TRUE(c.homingDirection[0]);
    TEST_ASSERT_TRUE(c.homingDirection[1]);
    TEST_ASSERT_FALSE(c.homingDirection[2]);
    TEST_ASSERT_FALSE(c.homingDirection[3]);
    TEST_ASSERT_FALSE(c.homeSwMode[0]);
    TEST_ASSERT_TRUE(c.homeSwMode[1]);
    TEST_ASSERT_TRUE(c.homeSwMode[2]); // 2 is not a boolean: the default stays
    TEST_ASSERT_EQUAL(2, w.total);
}

static void test_absent_items_and_short_arrays_keep_the_value()
{
    c.kvalRun[1] = 77;
    readJson("voltageMode", "{\"KVAL_RUN\":[20]}");
    TEST_ASSERT_EQUAL(20, c.kvalRun[0]);
    TEST_ASSERT_EQUAL(77, c.kvalRun[1]);
    TEST_ASSERT_EQUAL(0, w.total);
}

static void test_legacy_timeout_key()
{
    readJson("driverSettings", "{\"goUnitlTimeout\":[1234]}");
    TEST_ASSERT_EQUAL_UINT32(1234, c.goUntilTimeout[0]);
    readJson("driverSettings", "{\"goUnitlTimeout\":[1],\"goUntilTimeout\":[2]}");
    TEST_ASSERT_EQUAL_UINT32(2, c.goUntilTimeout[0]);
}

static void test_driver_dependent_ranges()
{
    readJson("alarmAndReport", "{\"OCThreshold\":[31]}");
    TEST_ASSERT_EQUAL(31, c.overCurrentThreshold[0]);
    configSetDefaults(c, step800);
    TEST_ASSERT_EQUAL(7, c.overCurrentThreshold[7]);
    TEST_ASSERT_EQUAL(127, c.stallThreshold[0]);
    readJson("alarmAndReport", "{\"OCThreshold\":[16]}", step800);
    TEST_ASSERT_EQUAL(15, c.overCurrentThreshold[0]);
    readJson("currentMode", "{\"TVAL_RUN\":[10]}", step800); // ignored, no warning
    TEST_ASSERT_EQUAL(1, w.total);
}

static void test_position_list_replaces_the_single_reports()
{
    readJson("alarmAndReport", "{\"reportPositionInterval\":[50],\"reportPositionListInterval\":100}");
    configNormalize(c);
    TEST_ASSERT_EQUAL(0, c.reportPositionInterval[0]);
    TEST_ASSERT_EQUAL(100, c.reportPositionListInterval);
}

static void roundTrip(const ConfigBoard &board)
{
    configSetDefaults(c, board);
    w = {};
    c.homingDirection[0] = true;
    c.canSendMsgBeforeDestIp = true;
    c.inPort = 12345;
    c.myIp[2] = 7;
    c.goUntilTimeout[1] = 2147483520u;
    c.homingSpeed[0] = 123.45f;
    c.kP[0] = 0.0601f;
    c.minSpeed[0] = 0.357628f;
    c.lowSpeedOptimizeThreshold[0] = CFG_MAX_MIN_SPEED;
    c.acc[0] = CFG_MAX_ACC;
    ConfigSettings read;
    configSetDefaults(read, board);
    for (uint8_t s = 0; s < CONFIG_SECTION_COUNT; s++)
    {
        if (!configSectionUsed(s, board))
            continue;
        JsonDocument doc;
        configWriteSection(c, s, doc.to<JsonObject>(), board);
        std::string text;
        serializeJson(doc, text);
        JsonDocument again;
        TEST_ASSERT_FALSE(deserializeJson(again, text));
        configReadSection(read, s, again.as<JsonVariantConst>(), board, w);
    }
    TEST_ASSERT_EQUAL(0, w.total);
    // Floats go through 7 significant digits: compare what a save writes, and the values.
    for (uint8_t i = 0; i < CONFIG_SECTION_COUNT; i++)
    {
        JsonDocument a, b;
        configWriteSection(c, i, a.to<JsonObject>(), board);
        configWriteSection(read, i, b.to<JsonObject>(), board);
        std::string x, y;
        serializeJson(a, x);
        serializeJson(b, y);
        TEST_ASSERT_EQUAL_STRING(x.c_str(), y.c_str());
    }
    TEST_ASSERT_EQUAL_UINT32(c.goUntilTimeout[1], read.goUntilTimeout[1]);
    TEST_ASSERT_TRUE(read.homingDirection[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, c.homingSpeed[0], read.homingSpeed[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, c.minSpeed[0], read.minSpeed[0]);
}
static void test_round_trip_step400() { roundTrip(step400); }
static void test_round_trip_step800() { roundTrip(step800); }

void test_filename_of_the_save()
{
    const char *ok[] = {"/config.txt", "/CONFIG.TXT", "/a.json", "/My Config.JSON"};
    for (const char *p : ok)
        TEST_ASSERT_TRUE_MESSAGE(configFilenameAllowed(p), p);
    const char *ng[] = {"", "/", "a.json", "/a.txt", "/.a.json", "/d/a.json", "/a\"b.json", "/a\\b.json", "/a\tb.json", "/a.jsonx"};
    for (const char *p : ng)
        TEST_ASSERT_FALSE_MESSAGE(configFilenameAllowed(p), p);
    char name[70];
    memset(name, 'a', sizeof(name));
    name[0] = '/';
    memcpy(name + 58, ".json", 6); // 63 bytes
    TEST_ASSERT_TRUE(configFilenameAllowed(name));
    memcpy(name + 59, ".json", 6); // 64 bytes
    TEST_ASSERT_FALSE(configFilenameAllowed(name));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_filename_of_the_save);
    RUN_TEST(test_tval_is_clamped_to_64);
    RUN_TEST(test_no_wrap_around);
    RUN_TEST(test_wrong_types_keep_the_value);
    RUN_TEST(test_booleans_take_0_and_1);
    RUN_TEST(test_absent_items_and_short_arrays_keep_the_value);
    RUN_TEST(test_legacy_timeout_key);
    RUN_TEST(test_driver_dependent_ranges);
    RUN_TEST(test_position_list_replaces_the_single_reports);
    RUN_TEST(test_round_trip_step400);
    RUN_TEST(test_round_trip_step800);
    return UNITY_END();
}
