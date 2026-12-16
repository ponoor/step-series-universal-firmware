// loadConfig.h

#ifndef _LOADCONFIG_h
#define _LOADCONFIG_h
#pragma once
#if defined(ARDUINO) && ARDUINO >= 100
	#include "arduino.h"
#else
	#include "WProgram.h"
#endif

#include <ArduinoJson.h>
#include "sdConfig.h"
#include <SdFat.h>
#include <SPI.h>
#include "globals.h"
extern SdFat sd;
#include "utils.h"
#include "boardsDef.h"
#include "configItems.h"

// The saved settings: read from the card at boot, changed by the OSC set commands and by
// '{', written by the saves. The running variables (globals.h) are set from them at boot
// only; what the firmware changes by itself (servo mode, brake, current mode) stays out.
extern ConfigSettings cfg;
extern const ConfigBoard configBoard;
extern ConfigWarnings bootConfigWarnings; // of the file read at boot, printed by 's'

void loadConfig();
uint8_t checkConfigVersion();
enum {
	CONFIG_VERSION_UNDEFINED = 0,
	CONFIG_VERSION_NOTLOADED,
	CONFIG_VERSION_OLD,
	CONFIG_VERSION_APPLICABLE,
	CONFIG_VERSION_NEW
};
enum {
	CONFIG_PRODUCT_NOT_APPLICABLE = 0,
	CONFIG_PRODUCT_APPLICABLE
};
#endif

