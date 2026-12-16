// configItems.h
// The saved settings (ConfigSettings) and the one table of their names, types, ranges and
// defaults (configItems.cpp). The SD load, the USB '{' command and the save all use it.
// No hardware access, so that it can be tested on the host.

#ifndef _CONFIGITEMS_h
#define _CONFIGITEMS_h

#include <stdint.h>
#include <stddef.h>
#include <ArduinoJson.h>

#ifdef ARDUINO
#include "boardsDef.h"
#define CONFIG_MOTORS NUM_OF_MOTOR
#else
#define CONFIG_MOTORS 8 // host tests
#endif

// What the board has (items of the other driver or of missing hardware are skipped).
struct ConfigBoard
{
    uint8_t numMotors;
    bool powerStep; // PowerSTEP01, else L6470
    bool hasLimit;
    bool hasBrake;
};

// The values of the configuration file. The member names are those of the running
// variables (globals.h), which configApply() (loadConfig.cpp) sets from them at boot.
struct ConfigSettings
{
    // network
    uint8_t myIp[4], destIp[4], dns[4], gateway[4], subnet[4], mac[6];
    bool isMyIpAddId, isOutPortAddId, isMacAddId, bootedMsgEnable, canSendMsgBeforeDestIp, reportErrors;
    uint16_t inPort, outPort;
    // alarmAndReport
    bool reportBUSY[CONFIG_MOTORS], reportHiZ[CONFIG_MOTORS], reportHomeSwStatus[CONFIG_MOTORS],
        reportDir[CONFIG_MOTORS], reportMotorStatus[CONFIG_MOTORS], reportSwEvn[CONFIG_MOTORS],
        reportUVLO[CONFIG_MOTORS], reportThermalStatus[CONFIG_MOTORS], reportOCD[CONFIG_MOTORS],
        reportStall[CONFIG_MOTORS], reportLimitSwStatus[CONFIG_MOTORS];
    uint8_t overCurrentThreshold[CONFIG_MOTORS];
    uint16_t reportPositionInterval[CONFIG_MOTORS];
    uint16_t reportPositionListInterval;
    // driverSettings
    bool bHomingAtStartup[CONFIG_MOTORS], homingDirection[CONFIG_MOTORS], homeSwMode[CONFIG_MOTORS],
        bProhibitMotionOnHomeSw[CONFIG_MOTORS], limitSwMode[CONFIG_MOTORS],
        bProhibitMotionOnLimitSw[CONFIG_MOTORS], isCurrentMode[CONFIG_MOTORS],
        electromagnetBrakeEnable[CONFIG_MOTORS];
    float homingSpeed[CONFIG_MOTORS];
    uint32_t goUntilTimeout[CONFIG_MOTORS], releaseSwTimeout[CONFIG_MOTORS];
    uint8_t microStepMode[CONFIG_MOTORS], slewRateNum[CONFIG_MOTORS];
    uint16_t brakeTransitionDuration[CONFIG_MOTORS];
    // speedProfile
    float acc[CONFIG_MOTORS], dec[CONFIG_MOTORS], maxSpeed[CONFIG_MOTORS],
        fullStepSpeed[CONFIG_MOTORS], minSpeed[CONFIG_MOTORS];
    // voltageMode
    uint8_t kvalHold[CONFIG_MOTORS], kvalRun[CONFIG_MOTORS], kvalAcc[CONFIG_MOTORS], kvalDec[CONFIG_MOTORS],
        startSlope[CONFIG_MOTORS], accFinalSlope[CONFIG_MOTORS], decFinalSlope[CONFIG_MOTORS],
        stallThreshold[CONFIG_MOTORS];
    uint16_t intersectSpeed[CONFIG_MOTORS];
    bool lowSpeedOptimizeEnable[CONFIG_MOTORS];
    float lowSpeedOptimizeThreshold[CONFIG_MOTORS];
    // currentMode
    uint8_t tvalHold[CONFIG_MOTORS], tvalRun[CONFIG_MOTORS], tvalAcc[CONFIG_MOTORS], tvalDec[CONFIG_MOTORS],
        fastDecaySetting[CONFIG_MOTORS], minOnTime[CONFIG_MOTORS], minOffTime[CONFIG_MOTORS];
    // servoMode
    float kP[CONFIG_MOTORS], kI[CONFIG_MOTORS], kD[CONFIG_MOTORS];
};

// Upper ends of the speed settings [step/s, step/s/s]: the largest values of the registers.
// Also used by the OSC commands, so that a variable (and a save) never exceeds them.
// True for a file name of the SD save that the board reads at start: "/config.txt", or a
// *.json file in the root whose name does not start with '.'. At most 63 bytes (with the
// '/'), no '"', '\\' or control characters.
bool configFilenameAllowed(const char *path);

constexpr float CFG_MAX_ACC = 59575.0f;       // ACC 0xFFE
constexpr float CFG_MAX_DEC = 59590.0f;       // DEC 0xFFF
constexpr float CFG_MAX_SPEED = 15610.0f;     // MAX_SPEED 0x3FF
constexpr float CFG_MAX_FS_SPEED = 15625.0f;  // FS_SPD 0x3FF
constexpr float CFG_MAX_MIN_SPEED = 976.5f;   // MIN_SPEED 0xFFF

constexpr uint8_t CONFIG_SECTION_COUNT = 7;
extern const char *const configSectionNames[CONFIG_SECTION_COUNT]; // without "information"
bool configSectionUsed(uint8_t section, const ConfigBoard &board);

// Values that could not be used as they were. The first CONFIG_WARNING_MAX are kept.
constexpr uint8_t CONFIG_WARNING_MAX = 24;
struct ConfigWarnings
{
    struct Entry
    {
        uint8_t item;  // index in the table, or section index (CONFIG_WARN_SECTION)
        int8_t index;  // element of an array, -1 for a single value
        uint8_t kind;
    };
    uint16_t total;
    Entry entry[CONFIG_WARNING_MAX];
};
enum
{
    CONFIG_WARN_CLAMPED = 0, // out of range: the nearest value of the range is used
    CONFIG_WARN_TYPE,        // wrong type: ignored
    CONFIG_WARN_SECTION,     // a section that is not an object: ignored
    CONFIG_WARN_NAME         // information.configName is not a string: ignored
};
void configAddWarning(ConfigWarnings &w, uint8_t item, int8_t index, uint8_t kind);
// "section.key[index]: what happened" of entry n (n < min(total, CONFIG_WARNING_MAX)).
void configWarningText(const ConfigWarnings &w, uint8_t n, char *buf, size_t size);

void configSetDefaults(ConfigSettings &c, const ConfigBoard &board);
// Reads the items of one section into c. Items that are absent keep their value in c.
void configReadSection(ConfigSettings &c, uint8_t section, JsonVariantConst json,
                       const ConfigBoard &board, ConfigWarnings &warnings);
// After the sections: a position list report replaces the reports of the single motors.
void configNormalize(ConfigSettings &c);
void configWriteSection(const ConfigSettings &c, uint8_t section, JsonObject json, const ConfigBoard &board);

#endif
