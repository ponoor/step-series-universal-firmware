// globals.h

#ifndef _GLOBALS_h
#define _GLOBALS_h

#if defined(ARDUINO) && ARDUINO >= 100
	#include "arduino.h"
#else
	#include "WProgram.h"
#endif
#include <SPI.h>
#include <Ethernet.h>
#include "boardsDef.h"
#include "brakeControl.h"
#include "latchedReport.h"
#include "driverRecovery.h"
#ifdef DRIVER_POWERSTEP01
#include <Ponoor_PowerSTEP01Library.h>
#elif defined(DRIVER_L6470)
#include <Ponoor_L6470Library.h>
#endif

// =============================================================================
// Constants and variables
// =============================================================================

// General
#define COMPILE_DATE __DATE__
#define COMPILE_TIME __TIME__
extern const uint8_t firmwareVersion[3]; // defined in boardsDef.h
extern int8_t loadedConfigVersion[2];
extern const uint8_t applicableConfigVersion[2]; // defined in boardsDef.h
extern uint8_t resetCause;    // ResetCause (resetCause.h), sent with /booted
extern uint8_t resetCauseRaw; // raw MCU register value, diagnosis output only
// loop() runs its periodic tasks in slots scheduled on micros(). Every slot: status read,
// brake, limit switches, homing timeouts, servo update. Every HOUSEKEEPING_SLOTS slots
// (10 ms): position reports, Tx/Rx LEDs, DIP switch, boot message, watchdog reset.
#define SLOT_PERIOD_US       5000 // [us]
#define HOUSEKEEPING_SLOTS   2
#define HOUSEKEEPING_PERIOD_MS (SLOT_PERIOD_US * HOUSEKEEPING_SLOTS / 1000) // [ms]
static_assert(HOUSEKEEPING_PERIOD_MS * 1000 == SLOT_PERIOD_US * HOUSEKEEPING_SLOTS,
              "the housekeeping period must be a whole number of milliseconds");
// Watchdog: the early warning (brakes engaged, then reset; watchdog.h) comes this long
// after the last Watchdog.reset(): 256 WDT cycles (about 250 ms), the period 512 cycles
// (about 500 ms). At least twice and 100 ms more than the longest interval between two
// resets in normal operation: 117.4 ms measured (TASK_fault_reset, STEP800, /get* 255 with
// 276 replies to a reachable destination; the loop resets the watchdog every 10 ms).
#define WATCHDOG_TIMEOUT_MS  250 // [ms] early warning; enable() rounds down to a power of two of cycles


// Tx, Rx LED
extern bool rxLedEnabled, txLedEnabled;
extern uint32_t RXL_blinkStartTime, TXL_blinkStartTime;
#define RXL_TXL_BLINK_DURATION	30 // ms

// Json configuration file
constexpr char defaultConfigFilename[] = "/config.txt";
constexpr uint8_t MAX_CONFIG_FILENAME = 64;
extern char configFilename[MAX_CONFIG_FILENAME];
extern String configName;
extern String cfgConfigName; // the name of the saved settings (cfg, loadConfig.h)
extern String configTargetProduct;
extern bool sdInitializeSucceeded;
extern bool configFileOpenSucceeded;
extern bool configFileParseSucceeded;
extern bool configProductApplicable;

// Motor drivers
#ifdef DRIVER_POWERSTEP01
typedef powerSTEP MotorDriver;
#else
typedef AutoDriver MotorDriver;
#endif
extern MotorDriver stepper[]; // boardsSpecific.cpp
#define MOTOR_ID_ALL    255
#define MOTOR_ID_FIRST  1
#define MOTOR_ID_LAST   NUM_OF_MOTOR

// Network
extern uint8_t mac[6], myId;
// The network values before the DIP switch ID is added, read at boot (initEthernet()).
extern uint8_t bootIpLast, bootMacLast;
extern uint16_t bootOutPort;
extern IPAddress
    myIp,
    destIp,
    dns,
    gateway,
    subnet;
const IPAddress broadcastIp(255, 255, 255, 255);
extern unsigned int inPort, outPort;
// EthernetUDP that gives the socket number (protected in the library), for reading the
// socket registers of the W5500 (readDestMac()). Otherwise the same as EthernetUDP.
class StepUdp : public EthernetUDP
{
public:
    uint8_t socketIndex() const { return sockindex; } // MAX_SOCK_NUM: not open
};
extern StepUdp Udp;
extern bool
    isDestIpSet,
    isMyIpAddId,
    isMacAddId,
    isOutPortAddId,
    bootedMsgEnable,
    isWaitingSendBootMsg,
    reportErrors;
#define BOOT_MSG_WAIT_TIME  1000    //[ms], The waiting duration for sending a boot message after Ethernet has been linked
#define W5500_RETRANSMISSION_TIMEOUT_MS 20 // [ms], W5500 RTR (see setEthernetRetransmission())
#define W5500_RETRANSMISSION_COUNT      2  // W5500 RCR; a send to an address without ARP reply blocks 20 ms x 2 (measured 40.8 ms)

// Motor settings.
#ifdef DRIVER_POWERSTEP01
#define TVAL_LIMIT_VAL  64 // approx. 5A
#endif

// Brake
#ifdef HAVE_BRAKE
extern uint8_t brakeOut;
extern BrakeState brakeStatus[NUM_OF_MOTOR]; // brakeControl.h
extern uint32_t brakeTransitionTrigTime[NUM_OF_MOTOR];
// false from a brake action (state change or driver command) until the next status read
extern bool brakeStatusFresh[NUM_OF_MOTOR];
// Homing at startup waits for the brake release (setup())
extern bool homingAtStartupPending[NUM_OF_MOTOR];
#endif

// BUSY clear waiting for cascading GOTO, GOTO_DIR, GOHOME, and GOMARK
enum BusyClearWaitStatus
{
    NONE = 0,
    WAIT_FOR_GOTO,
    WAIT_FOR_GOTO_DIR,
    WAIT_FOR_GOHOME,
    WAIT_FOR_GOMARK
};
extern enum BusyClearWaitStatus busyClearWaitStatus[NUM_OF_MOTOR];
extern int32_t busyClearWaitGoToPosition[NUM_OF_MOTOR]; // Store the target position for /goto and /gotoDir during the BUSY clear waiting.
extern bool busyClearWaitGoToDir[NUM_OF_MOTOR]; // Store the target direction

// Homing
extern uint32_t homingStartTime[NUM_OF_MOTOR];
extern uint8_t homingStatus[NUM_OF_MOTOR];
extern bool bHoming[NUM_OF_MOTOR];
extern float homingSpeed[NUM_OF_MOTOR];
enum {
    HOMING_UNDEFINED = 0,
    HOMING_GOUNTIL,
    HOMING_RELEASESW,
    HOMING_COMPLETED,
    HOMING_TIMEOUT
};

// Command errors
enum {
    ERROR_COMMAND_IGNORED = 0,
    ERROR_MOTORID_NOTMATCH,
    ERROR_BRAKE_ENGAGED,
    ERROR_HOMESW_ACTIVATING,
#if defined(HAVE_LIMIT_ADC) || defined(HAVE_LIMIT_GPIO)
    ERROR_LIMITSW_ACTIVATING,
#endif
    ERROR_GOUNTIL_TIMEOUT,
    ERROR_RELEASESW_TIMEOUT,
    ERROR_IN_SERVO_MODE,
    ERROR_BRAKE_RELEASE_FAILED,
    ERROR_BRAKE_ENGAGED_ON_HIZ,
    ERROR_SERVO_MODE_CANCELLED_ON_HIZ,
    ERROR_MOTOR_NOT_HIZ,     // register writable only while the outputs are HiZ (WH)
    ERROR_MOTOR_NOT_STOPPED, // register writable only while the motor is stopped or HiZ (WS)
    ERROR_ARGUMENT_OUT_OF_RANGE, // a value outside the range of the command
    ERROR_DRIVER_REINITIALIZED, // the driver lost its registers (VS loss) and was set up again; its position is 0
    ERROR_COUNT // number of error codes, keep last
};
extern const char *const commandErrorText[]; // globals.cpp, ERROR_COUNT entries
// These values will be initialized at loadConfig()
extern bool
    busy[NUM_OF_MOTOR],
    HiZ[NUM_OF_MOTOR],
    homeSwState[NUM_OF_MOTOR],
    dir[NUM_OF_MOTOR],
    uvloStatus[NUM_OF_MOTOR];
extern uint8_t
    motorStatus[NUM_OF_MOTOR],
    thermalStatus[NUM_OF_MOTOR];

extern bool
    reportBUSY[NUM_OF_MOTOR],
    reportHiZ[NUM_OF_MOTOR],
    reportHomeSwStatus[NUM_OF_MOTOR],
    reportDir[NUM_OF_MOTOR],
    reportMotorStatus[NUM_OF_MOTOR],
    reportSwEvn[NUM_OF_MOTOR],
    reportUVLO[NUM_OF_MOTOR],
    reportThermalStatus[NUM_OF_MOTOR],
    reportOCD[NUM_OF_MOTOR],
    reportStall[NUM_OF_MOTOR],
    reportPosition[NUM_OF_MOTOR],
    reportPositionList,
#if defined(HAVE_LIMIT_ADC) || defined(HAVE_LIMIT_GPIO)
    limitSwState[NUM_OF_MOTOR],
    reportLimitSwStatus[NUM_OF_MOTOR],
    limitSwMode[NUM_OF_MOTOR],
#endif
    homingDirection[NUM_OF_MOTOR],
    bProhibitMotionOnHomeSw[NUM_OF_MOTOR],
#if defined(HAVE_LIMIT_ADC) || defined(HAVE_LIMIT_GPIO)
    bProhibitMotionOnLimitSw[NUM_OF_MOTOR],
#endif
    bHomingAtStartup[NUM_OF_MOTOR];
// Rate limit of /overCurrent and /stall (latchedReport.h)
extern LatchedReport overCurrentReport[NUM_OF_MOTOR], stallReport[NUM_OF_MOTOR];
extern uint32_t
    goUntilTimeout[NUM_OF_MOTOR],
    releaseSwTimeout[NUM_OF_MOTOR];
extern uint16_t
    reportPositionInterval[NUM_OF_MOTOR],
    reportPositionListInterval;
extern uint8_t kvalHold[NUM_OF_MOTOR], kvalRun[NUM_OF_MOTOR], kvalAcc[NUM_OF_MOTOR], kvalDec[NUM_OF_MOTOR];
#ifdef DRIVER_POWERSTEP01
extern uint8_t tvalHold[NUM_OF_MOTOR], tvalRun[NUM_OF_MOTOR], tvalAcc[NUM_OF_MOTOR], tvalDec[NUM_OF_MOTOR];
extern bool isCurrentMode[NUM_OF_MOTOR];
#endif
extern bool homeSwMode[NUM_OF_MOTOR];

extern uint16_t intersectSpeed[NUM_OF_MOTOR]; // INT_SPEED
extern uint8_t
    startSlope[NUM_OF_MOTOR], // ST_SLP
    accFinalSlope[NUM_OF_MOTOR], // FN_SLP_ACC
    decFinalSlope[NUM_OF_MOTOR], // FN_SLP_DEC
    stallThreshold[NUM_OF_MOTOR]; // STALL_TH
#ifdef DRIVER_POWERSTEP01
extern uint8_t
    fastDecaySetting[NUM_OF_MOTOR], // T_FAST
    minOnTime[NUM_OF_MOTOR], // TON_MIN
    minOffTime[NUM_OF_MOTOR]; // TOFF_MIN
#endif
extern uint8_t
    overCurrentThreshold[NUM_OF_MOTOR], // OCD
    microStepMode[NUM_OF_MOTOR]; // STEP_MODE
extern uint16_t slewRate[NUM_OF_MOTOR]; // GATECFG1
extern uint8_t slewRateNum[NUM_OF_MOTOR]; // [0]114, [1]220, [2]400, [3]520, [4]790, [5]980.
extern float lowSpeedOptimizeThreshold[NUM_OF_MOTOR];
extern bool lowSpeedOptimizeEnable[NUM_OF_MOTOR];
#ifdef HAVE_BRAKE
extern bool electromagnetBrakeEnable[NUM_OF_MOTOR];
extern uint16_t brakeTransitionDuration[NUM_OF_MOTOR];
#endif
extern float
    acc[NUM_OF_MOTOR],
    dec[NUM_OF_MOTOR],
    maxSpeed[NUM_OF_MOTOR],
    minSpeed[NUM_OF_MOTOR],
    fullStepSpeed[NUM_OF_MOTOR];

// Servo mode
constexpr uint32_t servoPollPeriod = 5; // [ms], the slot period (loop())
extern int32_t targetPosition[NUM_OF_MOTOR];
extern float kP[NUM_OF_MOTOR], kI[NUM_OF_MOTOR], kD[NUM_OF_MOTOR];
extern boolean isServoMode[NUM_OF_MOTOR];
extern DriverRecovery driverRecovery[NUM_OF_MOTOR]; // globals.cpp, see driverRecovery.h
void resetServoState(uint8_t motorId); // main.cpp
#endif

