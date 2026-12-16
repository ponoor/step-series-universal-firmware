// diagnosis.h

#ifndef _DIAGNOSIS_h
#define _DIAGNOSIS_h

#if defined(ARDUINO) && ARDUINO >= 100
	#include "arduino.h"
#else
	#include "WProgram.h"
#endif

#include "watchdog.h"
#include "boardsDef.h"
#include "globals.h"
#include "loadConfig.h"

void diagnosisCommand(uint8_t inByte);
void printMenu();
void testMotion();
void printCurrentState();
void printConfigurations();
void printTitle(String title);
void showBoolResult(String title, bool val);
template <class T>
void printAllData(String title, T* val);

void printAllBools(String title, bool* val);
void printIpAddress(String title, IPAddress ip);
void boldHeader(String header);
void printHeader(String header);
#if defined(HAVE_BRAKE) && defined(HIL_PROBE) // test builds only: ignores the brake state
void testBrake();
#endif

// Web Serial API commands
void printConfigAsJson();
void printStatusAsJson();
void receiveConfigJson();
void receiveFilename();
void rebootBoard();

// Shared config serialization (writes all sections except "board" to any Print stream)
void serializeConfigSectionsTo(Print& out); // the saved settings (cfg)
void serializeConfigSectionsTo(Print& out, const ConfigSettings& c, const String& name);

// SD save helpers
bool saveCurrentConfigAsJson(const ConfigSettings& c, const String& name, const ConfigWarnings& warnings); // Web Serial: c → SD, respond with JSON
void saveCurrentConfigToSd();     // OSC /saveConfig: same write, respond with OSC

#endif
