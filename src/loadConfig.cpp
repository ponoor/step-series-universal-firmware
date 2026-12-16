//
//
//
#include "loadConfig.h"
#include "watchdog.h"
#include <strings.h>

static bool findFirstValidJson(JsonDocument& doc) {
    char bestName[MAX_CONFIG_FILENAME] = "";
    char candidateName[MAX_CONFIG_FILENAME];

    File32 dir;
    File32 entry;
    if (!dir.open("/")) return false;

    while (entry.openNext(&dir, O_RDONLY)) {
        Watchdog.reset();
        if (entry.isDir()) { entry.close(); continue; }
        candidateName[0] = '/';
        entry.getName(candidateName + 1, MAX_CONFIG_FILENAME - 1);
        entry.close();

        // Hidden files: the AppleDouble files (._name.json) that macOS writes next to
        // every file it copies to the card, .Trashes, ...
        if (candidateName[1] == '.') continue;

        char* dot = strrchr(candidateName, '.');
        if (!dot || strcasecmp(dot, ".json") != 0) continue;

        if (bestName[0] == '\0' || strcasecmp(candidateName, bestName) < 0) {
            strncpy(bestName, candidateName, MAX_CONFIG_FILENAME);
        }
    }
    dir.close();

    if (bestName[0] == '\0') return false;

    // On every failure below `doc` is cleared: the caller uses it for the defaults, and
    // the values of a file that was not accepted must not be applied.
    File32 file;
    if (!file.open(bestName, O_RDONLY)) return false;
    DeserializationError err = deserializeJson(doc, file);
    file.close();
    if (err) {
        doc.clear();
        return false;
    }

    if (doc["information"]["configVersion"].isNull()) {
        doc.clear();
        return false;
    }

    strncpy(configFilename, bestName, MAX_CONFIG_FILENAME);
    return true;
}

const ConfigBoard configBoard = {
    NUM_OF_MOTOR,
#ifdef DRIVER_POWERSTEP01
    true,
#else
    false,
#endif
#if defined(HAVE_LIMIT_ADC) || defined(HAVE_LIMIT_GPIO)
    true,
#else
    false,
#endif
#ifdef HAVE_BRAKE
    true
#else
    false
#endif
};
ConfigSettings cfg;
ConfigWarnings bootConfigWarnings;

#define APPLY(name) name[i] = cfg.name[i]

// The running variables from the saved settings. At boot only.
static void configApply() {
    uint8_t i;
    for (i = 0; i < 4; i++) {
        myIp[i] = cfg.myIp[i];
        destIp[i] = cfg.destIp[i];
        dns[i] = cfg.dns[i];
        gateway[i] = cfg.gateway[i];
        subnet[i] = cfg.subnet[i];
    }
    for (i = 0; i < 6; i++) mac[i] = cfg.mac[i];
    bootIpLast = cfg.myIp[3];
    bootMacLast = cfg.mac[5];
    bootOutPort = cfg.outPort;
    outPort = cfg.outPort;
    inPort = cfg.inPort;
    isMyIpAddId = cfg.isMyIpAddId;
    isOutPortAddId = cfg.isOutPortAddId;
    isMacAddId = cfg.isMacAddId;
    bootedMsgEnable = cfg.bootedMsgEnable;
    isDestIpSet = cfg.canSendMsgBeforeDestIp;
    reportErrors = cfg.reportErrors;

#ifdef DRIVER_POWERSTEP01
    const uint16_t slewRateVal[6] = { SR_114V_us, SR_220V_us, SR_400V_us, SR_520V_us, SR_790V_us, SR_980V_us };
#elif defined(DRIVER_L6470)
    const uint16_t slewRateVal[3] = { SR_180V_us, SR_290V_us, SR_530V_us };
#endif
    for (i = 0; i < NUM_OF_MOTOR; i++) {
        APPLY(reportBUSY);
        APPLY(reportHiZ);
        APPLY(reportHomeSwStatus);
        APPLY(reportDir);
        APPLY(reportMotorStatus);
        APPLY(reportSwEvn);
        APPLY(reportUVLO);
        APPLY(reportThermalStatus);
        APPLY(reportOCD);
        APPLY(reportStall);
        APPLY(overCurrentThreshold);
        APPLY(reportPositionInterval);
        reportPosition[i] = reportPositionInterval[i] > 0;
        APPLY(bHomingAtStartup);
        APPLY(homingDirection);
        APPLY(homingSpeed);
        APPLY(homeSwMode);
        APPLY(bProhibitMotionOnHomeSw);
        homingStatus[i] = 0;
        bHoming[i] = false;
#if defined(HAVE_LIMIT_ADC) || defined(HAVE_LIMIT_GPIO)
        APPLY(reportLimitSwStatus);
        APPLY(limitSwMode);
        APPLY(bProhibitMotionOnLimitSw);
#endif
        APPLY(goUntilTimeout);
        APPLY(releaseSwTimeout);
        APPLY(microStepMode);
#ifdef DRIVER_POWERSTEP01
        APPLY(isCurrentMode);
#endif
        APPLY(slewRateNum);
        slewRate[i] = slewRateVal[slewRateNum[i]];
#ifdef HAVE_BRAKE
        APPLY(electromagnetBrakeEnable);
        APPLY(brakeTransitionDuration);
        brakeStatus[i] = BRAKE_ENGAGED;
        brakeStatusFresh[i] = false;
        homingAtStartupPending[i] = false;
#endif
        APPLY(acc);
        APPLY(dec);
        APPLY(maxSpeed);
        APPLY(fullStepSpeed);
        APPLY(minSpeed);
        APPLY(kvalHold);
        APPLY(kvalRun);
        APPLY(kvalAcc);
        APPLY(kvalDec);
        APPLY(intersectSpeed);
        APPLY(startSlope);
        APPLY(accFinalSlope);
        APPLY(decFinalSlope);
        APPLY(stallThreshold);
        APPLY(lowSpeedOptimizeEnable);
        APPLY(lowSpeedOptimizeThreshold);
#ifdef DRIVER_POWERSTEP01
        APPLY(tvalHold);
        APPLY(tvalRun);
        APPLY(tvalAcc);
        APPLY(tvalDec);
        APPLY(fastDecaySetting);
        APPLY(minOnTime);
        APPLY(minOffTime);
#endif
        APPLY(kP);
        APPLY(kI);
        APPLY(kD);
    }
    reportPositionListInterval = cfg.reportPositionListInterval;
    reportPositionList = reportPositionListInterval > 0;
}
#undef APPLY

void loadConfig() {
    uint8_t i;
#ifndef HAVE_SD
    sdInitializeSucceeded = false;
    configFileOpenSucceeded = false;
    configFileParseSucceeded = false;
    JsonDocument doc;
#else
    #ifdef PIN_SD_DETECT
    if (digitalRead(PIN_SD_DETECT) == LOW)
    #endif
    {
        sdInitializeSucceeded = sd.begin(PIN_SD_CS);
    }
    JsonDocument doc;
    configFileOpenSucceeded = false;
    configFileParseSucceeded = false;
    if (sdInitializeSucceeded) {
        // Priority 1: config.txt
        File32 file;
        if (file.open(defaultConfigFilename, O_RDONLY)) {
            configFileOpenSucceeded = true;
            DeserializationError error = deserializeJson(doc, file);
            file.close();
            if (!error) {
                configFileParseSucceeded = true;
                strncpy(configFilename, defaultConfigFilename, MAX_CONFIG_FILENAME);
            } else {
                dbgPrint("Failed to read file: %s\nUsing default configuration.\n", error.f_str());
            }
        }
        // Priority 2: alphabetically first *.json
        if (!configFileParseSucceeded) {
            if (findFirstValidJson(doc)) {
                configFileOpenSucceeded = true;
                configFileParseSucceeded = true;
            } else {
                doc.clear(); // a config.txt that failed to parse may have left values
            }
        }
    }
#endif

    // Information
    JsonObject information = doc["information"];
    configName = information["configName"] | "Default";
    cfgConfigName = configName;
    if (configFileOpenSucceeded) {
        for (i=0;i<2; i++) {
            loadedConfigVersion[i] = information["configVersion"][i] | 0;
        }
    }
    configTargetProduct = information["targetProduct"] | "---";
    configProductApplicable = (configTargetProduct == PRODUCT_NAME);

    configSetDefaults(cfg, configBoard);
    bootConfigWarnings = {};
    for (i = 0; i < CONFIG_SECTION_COUNT; i++) {
        configReadSection(cfg, i, doc[configSectionNames[i]], configBoard, bootConfigWarnings);
    }
    configNormalize(cfg);
    configApply();
}

uint8_t checkConfigVersion() {
    if (loadedConfigVersion[0] == -1) {
        return CONFIG_VERSION_NOTLOADED;
    } else if ((loadedConfigVersion[0] == 0) && (loadedConfigVersion[1] == 0)) {
        return CONFIG_VERSION_UNDEFINED;
    } else if (loadedConfigVersion[0] > applicableConfigVersion[0]) {
        return CONFIG_VERSION_NEW;
    } else if (loadedConfigVersion[0] < applicableConfigVersion[0]) {
        return CONFIG_VERSION_OLD;
    } else {
        if (loadedConfigVersion[1] > applicableConfigVersion[1]) {
            return CONFIG_VERSION_NEW;
        } else if (loadedConfigVersion[1] < applicableConfigVersion[1]) {
            return CONFIG_VERSION_OLD;
        } else {
            return CONFIG_VERSION_APPLICABLE;
        }
    }
}
