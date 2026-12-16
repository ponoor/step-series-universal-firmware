// configItems.cpp

#include "configItems.h"
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

const char *const configSectionNames[CONFIG_SECTION_COUNT] = {
    "network", "alarmAndReport", "driverSettings", "speedProfile", "voltageMode", "currentMode", "servoMode"};

namespace
{
enum Section : uint8_t { NET, ALARM, DRIVER, SPEED, VOLTAGE, CURRENT, SERVO };
enum Type : uint8_t { BOOL, U8, U16, U32, F32 };
enum : uint8_t { ANY = 0, POWERSTEP = 1, L6470 = 2, LIMIT = 4, BRAKE = 8 };
constexpr uint8_t PER_MOTOR = 0;

struct Item
{
    const char *key;
    Section section;
    Type type;
    uint8_t count; // PER_MOTOR, 1 (a single value) or the length of a fixed array
    uint8_t needs;
    uint16_t offset;
    float min, max; // of the numbers (all exactly representable where it matters)
    float def;
};

#define AT(member) ((uint16_t)offsetof(ConfigSettings, member))
#define B(sec, key, member, needs, def) {key, sec, BOOL, PER_MOTOR, needs, AT(member), 0, 1, def}
#define N(sec, key, member, type, needs, lo, hi, def) {key, sec, type, PER_MOTOR, needs, AT(member), lo, hi, def}
#define NB(key, member, def) {key, NET, BOOL, 1, ANY, AT(member), 0, 1, def}
#define NA(key, member, count) {key, NET, U8, count, ANY, AT(member), 0, 255, 0}

// The order is that of the keys in a saved file.
const Item items[] = {
    NA("myIp", myIp, 4), NA("destIp", destIp, 4), NA("dns", dns, 4), NA("gateway", gateway, 4), NA("subnet", subnet, 4),
    NB("isMyIpAddId", isMyIpAddId, 1),
    {"inPort", NET, U16, 1, ANY, AT(inPort), 0, 65535, 50000},
    {"outPort", NET, U16, 1, ANY, AT(outPort), 0, 65535, 50100},
    NB("isOutPortAddId", isOutPortAddId, 1),
    NA("mac", mac, 6),
    NB("isMacAddId", isMacAddId, 1),
    NB("bootedMsgEnable", bootedMsgEnable, 1),
    NB("canSendMsgBeforeDestIp", canSendMsgBeforeDestIp, 0),
    NB("reportError", reportErrors, 1),

    B(ALARM, "reportBUSY", reportBUSY, ANY, 0),
    B(ALARM, "reportHiZ", reportHiZ, ANY, 0),
    B(ALARM, "reportHomeSwStatus", reportHomeSwStatus, ANY, 0),
    B(ALARM, "reportDir", reportDir, ANY, 0),
    B(ALARM, "reportMotorStatus", reportMotorStatus, ANY, 0),
    B(ALARM, "reportSwEvn", reportSwEvn, ANY, 0),
    B(ALARM, "reportUVLO", reportUVLO, ANY, 1),
    B(ALARM, "reportThermalStatus", reportThermalStatus, ANY, 1),
    B(ALARM, "reportOCD", reportOCD, ANY, 1),
    B(ALARM, "reportStall", reportStall, ANY, 0),
    B(ALARM, "reportLimitSwStatus", reportLimitSwStatus, LIMIT, 0),
    N(ALARM, "OCThreshold", overCurrentThreshold, U8, POWERSTEP, 0, 31, 15), // 15 = 5 A
    N(ALARM, "OCThreshold", overCurrentThreshold, U8, L6470, 0, 15, 7),      // 7 = 3 A
    N(ALARM, "reportPositionInterval", reportPositionInterval, U16, ANY, 0, 65535, 0),
    {"reportPositionListInterval", ALARM, U16, 1, ANY, AT(reportPositionListInterval), 0, 65535, 0},

    B(DRIVER, "homingAtStartup", bHomingAtStartup, ANY, 0),
    B(DRIVER, "homingDirection", homingDirection, ANY, 0),
    N(DRIVER, "homingSpeed", homingSpeed, F32, ANY, 0, CFG_MAX_SPEED, 50),
    B(DRIVER, "homeSwMode", homeSwMode, ANY, 1), // true: SW_USER, false: SW_HARDSTOP
    B(DRIVER, "prohibitMotionOnHomeSw", bProhibitMotionOnHomeSw, ANY, 0),
    B(DRIVER, "limitSwMode", limitSwMode, LIMIT, 1),
    B(DRIVER, "prohibitMotionOnLimitSw", bProhibitMotionOnLimitSw, LIMIT, 0),
    // 2147483520 is the largest float below 2^31.
    N(DRIVER, "goUntilTimeout", goUntilTimeout, U32, ANY, 0, 2147483520.0f, 10000),
    N(DRIVER, "releaseSwTimeout", releaseSwTimeout, U32, ANY, 0, 2147483520.0f, 10000),
    N(DRIVER, "stepMode", microStepMode, U8, ANY, 0, 7, 7), // 7 = 1/128
    B(DRIVER, "isCurrentMode", isCurrentMode, POWERSTEP, 0),
    N(DRIVER, "slewRate", slewRateNum, U8, POWERSTEP, 0, 5, 5),
    N(DRIVER, "slewRate", slewRateNum, U8, L6470, 0, 2, 2),
    B(DRIVER, "electromagnetBrakeEnable", electromagnetBrakeEnable, BRAKE, 0),
    N(DRIVER, "brakeTransitionDuration", brakeTransitionDuration, U16, BRAKE, 0, 65535, 100),

    N(SPEED, "acc", acc, F32, ANY, 0, CFG_MAX_ACC, 1000),
    N(SPEED, "dec", dec, F32, ANY, 0, CFG_MAX_DEC, 1000),
    N(SPEED, "maxSpeed", maxSpeed, F32, ANY, 0, CFG_MAX_SPEED, 650),
    N(SPEED, "fullStepSpeed", fullStepSpeed, F32, ANY, 0, CFG_MAX_FS_SPEED, 15610),
    N(SPEED, "minSpeed", minSpeed, F32, ANY, 0, CFG_MAX_MIN_SPEED, 0),

    N(VOLTAGE, "KVAL_HOLD", kvalHold, U8, ANY, 0, 255, 0),
    N(VOLTAGE, "KVAL_RUN", kvalRun, U8, ANY, 0, 255, 16),
    N(VOLTAGE, "KVAL_ACC", kvalAcc, U8, ANY, 0, 255, 16),
    N(VOLTAGE, "KVAL_DEC", kvalDec, U8, ANY, 0, 255, 16),
    N(VOLTAGE, "INT_SPEED", intersectSpeed, U16, ANY, 0, 0x3FFF, 0x0408),
    N(VOLTAGE, "ST_SLP", startSlope, U8, ANY, 0, 255, 0x19),
    N(VOLTAGE, "FN_SLP_ACC", accFinalSlope, U8, ANY, 0, 255, 0x29),
    N(VOLTAGE, "FN_SLP_DEC", decFinalSlope, U8, ANY, 0, 255, 0x29),
    N(VOLTAGE, "STALL_TH", stallThreshold, U8, POWERSTEP, 0, 31, 31),
    N(VOLTAGE, "STALL_TH", stallThreshold, U8, L6470, 0, 127, 127),
    B(VOLTAGE, "lowSpeedOptimizeEnable", lowSpeedOptimizeEnable, ANY, 0),
    N(VOLTAGE, "lowSpeedOptimize", lowSpeedOptimizeThreshold, F32, ANY, 0, CFG_MAX_MIN_SPEED, 20),

    N(CURRENT, "TVAL_HOLD", tvalHold, U8, POWERSTEP, 0, 64, 0), // 64: TVAL_LIMIT_VAL, about 5 A
    N(CURRENT, "TVAL_RUN", tvalRun, U8, POWERSTEP, 0, 64, 16),
    N(CURRENT, "TVAL_ACC", tvalAcc, U8, POWERSTEP, 0, 64, 16),
    N(CURRENT, "TVAL_DEC", tvalDec, U8, POWERSTEP, 0, 64, 16),
    N(CURRENT, "T_FAST", fastDecaySetting, U8, POWERSTEP, 0, 255, 25),
    N(CURRENT, "TON_MIN", minOnTime, U8, POWERSTEP, 0, 127, 41),
    N(CURRENT, "TOFF_MIN", minOffTime, U8, POWERSTEP, 0, 127, 41),

    N(SERVO, "kP", kP, F32, ANY, 0, FLT_MAX, 0.06f),
    N(SERVO, "kI", kI, F32, ANY, 0, FLT_MAX, 0),
    N(SERVO, "kD", kD, F32, ANY, 0, FLT_MAX, 0),
};
constexpr uint8_t ITEM_COUNT = sizeof(items) / sizeof(items[0]);

bool used(const Item &it, const ConfigBoard &b)
{
    if ((it.needs & POWERSTEP) && !b.powerStep) return false;
    if ((it.needs & L6470) && b.powerStep) return false;
    if ((it.needs & LIMIT) && !b.hasLimit) return false;
    if ((it.needs & BRAKE) && !b.hasBrake) return false;
    return true;
}

uint8_t length(const Item &it, const ConfigBoard &b)
{
    if (it.count != PER_MOTOR)
        return it.count;
    return b.numMotors < CONFIG_MOTORS ? b.numMotors : CONFIG_MOTORS;
}

size_t sizeOf(Type t)
{
    switch (t)
    {
    case BOOL: return sizeof(bool);
    case U8: return 1;
    case U16: return 2;
    default: return 4; // U32, F32
    }
}

void *element(ConfigSettings &c, const Item &it, uint8_t i)
{
    return reinterpret_cast<uint8_t *>(&c) + it.offset + i * sizeOf(it.type);
}

void store(void *p, Type t, double v)
{
    switch (t)
    {
    case BOOL: *static_cast<bool *>(p) = v != 0; break;
    case U8: *static_cast<uint8_t *>(p) = (uint8_t)v; break;
    case U16: *static_cast<uint16_t *>(p) = (uint16_t)v; break;
    case U32: *static_cast<uint32_t *>(p) = (uint32_t)v; break;
    case F32: *static_cast<float *>(p) = (float)v; break;
    }
}

// A value present in the file. Booleans also take the integers 0 and 1; integers also
// take a number with no fraction (16.0).
void readValue(ConfigSettings &c, uint8_t item, uint8_t i, int8_t warnIndex, JsonVariantConst v,
               ConfigWarnings &w)
{
    const Item &it = items[item];
    void *p = element(c, it, i);
    if (it.type == BOOL && v.is<bool>())
    {
        *static_cast<bool *>(p) = v.as<bool>();
        return;
    }
    if (v.is<bool>() || !v.is<double>())
    {
        configAddWarning(w, item, warnIndex, CONFIG_WARN_TYPE);
        return;
    }
    double d = v.as<double>();
    if (!isfinite(d) || (it.type == BOOL && d != 0 && d != 1) || (it.type != BOOL && it.type != F32 && d != floor(d)))
    {
        configAddWarning(w, item, warnIndex, CONFIG_WARN_TYPE);
        return;
    }
    if (d < it.min || d > it.max)
    {
        d = d < it.min ? it.min : it.max;
        configAddWarning(w, item, warnIndex, CONFIG_WARN_CLAMPED);
    }
    store(p, it.type, d);
}

template <class T>
void put(JsonObject json, JsonArray array, const Item &it, const void *p)
{
    if (it.count == 1)
        json[it.key] = *static_cast<const T *>(p);
    else
        array.add(*static_cast<const T *>(p));
}

bool hasKey(JsonObjectConst o, const char *key)
{
    for (JsonPairConst kv : o)
        if (strcmp(kv.key().c_str(), key) == 0)
            return true;
    return false;
}
} // namespace

bool configSectionUsed(uint8_t section, const ConfigBoard &board)
{
    return section != CURRENT || board.powerStep;
}

void configAddWarning(ConfigWarnings &w, uint8_t item, int8_t index, uint8_t kind)
{
    if (w.total < CONFIG_WARNING_MAX)
        w.entry[w.total] = {item, index, kind};
    if (w.total < 0xFFFF)
        w.total++;
}

void configWarningText(const ConfigWarnings &w, uint8_t n, char *buf, size_t size)
{
    const ConfigWarnings::Entry &e = w.entry[n];
    if (e.kind == CONFIG_WARN_NAME)
    {
        snprintf(buf, size, "information.configName: not a string, ignored");
        return;
    }
    if (e.kind == CONFIG_WARN_SECTION)
    {
        snprintf(buf, size, "%s: not an object, ignored", configSectionNames[e.item]);
        return;
    }
    const Item &it = items[e.item];
    const char *what = e.kind == CONFIG_WARN_CLAMPED ? "out of range, clamped" : "wrong type, ignored";
    if (e.index < 0)
        snprintf(buf, size, "%s.%s: %s", configSectionNames[it.section], it.key, what);
    else
        snprintf(buf, size, "%s.%s[%d]: %s", configSectionNames[it.section], it.key, e.index, what);
}

void configSetDefaults(ConfigSettings &c, const ConfigBoard &board)
{
    memset(&c, 0, sizeof(c));
    for (const Item &it : items)
    {
        if (!used(it, board))
            continue;
        const uint8_t n = length(it, board);
        for (uint8_t i = 0; i < n; i++)
            store(element(c, it, i), it.type, it.def);
    }
    static const uint8_t ip[4] = {10, 0, 0, 100}, dest[4] = {10, 0, 0, 10}, router[4] = {10, 0, 0, 1},
                         mask[4] = {255, 255, 255, 0}, mac[6] = {0x60, 0x95, 0xCE, 0x10, 0x06, 0x00};
    memcpy(c.myIp, ip, 4);
    memcpy(c.destIp, dest, 4);
    memcpy(c.dns, router, 4);
    memcpy(c.gateway, router, 4);
    memcpy(c.subnet, mask, 4);
    memcpy(c.mac, mac, 6);
}

void configReadSection(ConfigSettings &c, uint8_t section, JsonVariantConst json,
                       const ConfigBoard &board, ConfigWarnings &warnings)
{
    if (json.isNull() || !configSectionUsed(section, board))
        return;
    if (!json.is<JsonObjectConst>())
    {
        configAddWarning(warnings, section, -1, CONFIG_WARN_SECTION);
        return;
    }
    const JsonObjectConst object = json.as<JsonObjectConst>();
    for (uint8_t item = 0; item < ITEM_COUNT; item++)
    {
        const Item &it = items[item];
        if (it.section != section || !used(it, board))
            continue;
        const char *key = it.key;
        // The misspelled key of the older files and tools.
        if (!hasKey(object, key) && strcmp(key, "goUntilTimeout") == 0)
            key = "goUnitlTimeout";
        if (!hasKey(object, key))
            continue;
        const JsonVariantConst value = object[key];
        if (it.count == 1)
        {
            readValue(c, item, 0, -1, value, warnings);
            continue;
        }
        if (!value.is<JsonArrayConst>())
        {
            configAddWarning(warnings, item, -1, CONFIG_WARN_TYPE);
            continue;
        }
        const JsonArrayConst array = value.as<JsonArrayConst>();
        const uint8_t n = length(it, board);
        uint8_t i = 0;
        for (JsonVariantConst v : array) // a shorter array: the rest keeps its value
        {
            if (i >= n)
                break;
            readValue(c, item, i, i, v, warnings);
            i++;
        }
    }
}

void configNormalize(ConfigSettings &c)
{
    if (c.reportPositionListInterval > 0)
        memset(c.reportPositionInterval, 0, sizeof(c.reportPositionInterval));
}

void configWriteSection(const ConfigSettings &c, uint8_t section, JsonObject json, const ConfigBoard &board)
{
    for (const Item &it : items)
    {
        if (it.section != section || !used(it, board))
            continue;
        const uint8_t n = length(it, board);
        JsonArray array;
        if (it.count != 1)
            array = json[it.key].to<JsonArray>();
        for (uint8_t i = 0; i < n; i++)
        {
            const void *p = element(const_cast<ConfigSettings &>(c), it, i);
            switch (it.type)
            {
            case BOOL: put<bool>(json, array, it, p); break;
            case U8: put<uint8_t>(json, array, it, p); break;
            case U16: put<uint16_t>(json, array, it, p); break;
            case U32: put<uint32_t>(json, array, it, p); break;
            case F32: put<float>(json, array, it, p); break;
            }
        }
    }
}

bool configFilenameAllowed(const char *path)
{
    const size_t len = strlen(path);
    if (len < 2 || len > 63 || path[0] != '/')
        return false;
    for (const char *p = path + 1; *p; p++)
    {
        if ((unsigned char)*p < 0x20 || *p == '"' || *p == '\\' || *p == '/')
            return false;
    }
    if (strcasecmp(path, "/config.txt") == 0)
        return true;
    const char *dot = strrchr(path, '.');
    return path[1] != '.' && dot && strcasecmp(dot, ".json") == 0;
}
