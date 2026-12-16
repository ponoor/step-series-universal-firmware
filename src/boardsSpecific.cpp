#include "boardsSpecific.h"
#include "packedTransfer.h"
#include "hilProbe.h"
#include "wiring_private.h" // pinPeripheral() function

#if defined(STEP400_R1) || defined(STEP400_PROTO_R4) || defined(STEP400_PROTO_R3)
powerSTEP stepper[] = {
    powerSTEP(3, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    powerSTEP(2, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    powerSTEP(1, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    powerSTEP(0, PIN_DRIVER_CS, PIN_DRIVER_RESET)};
#elif defined(STEP800_R1) || defined(STEP800_PROTO_R3)
SPIClassSAMD shiftRegisterSPI(&DIPSW_SERCOM, PIN_DIPSW_MISO, PIN_DIPSW_SCK, PIN_DIPSW_MOSI, PAD_DIPSW_SPI, PAD_DIPSW_RX);
AutoDriver stepper[] = {
    AutoDriver(7, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    AutoDriver(6, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    AutoDriver(5, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    AutoDriver(4, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    AutoDriver(3, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    AutoDriver(2, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    AutoDriver(1, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    AutoDriver(0, PIN_DRIVER_CS, PIN_DRIVER_RESET)};
#elif defined(STEP800_PROTO_R1)
AutoDriver stepper[] = {
    AutoDriver(7, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    AutoDriver(6, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    AutoDriver(5, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    AutoDriver(4, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    AutoDriver(3, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    AutoDriver(2, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    AutoDriver(1, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    AutoDriver(0, PIN_DRIVER_CS, PIN_DRIVER_RESET)};
#elif defined(STEP100_R1)
powerSTEP stepper[] = {
    powerSTEP(0, PIN_DRIVER_CS, PIN_DRIVER_RESET)};
#elif defined(STEP200_R1)
AutoDriver stepper[] = {
    AutoDriver(1, PIN_DRIVER_CS, PIN_DRIVER_RESET),
    AutoDriver(0, PIN_DRIVER_CS, PIN_DRIVER_RESET)};
#elif defined(BOARD_CUSTOM)
// The driver libraries keep the reset pin but do not use it; -1 when the MCU does not
// drive the driver reset.
#ifdef PIN_DRIVER_RESET
#define CUSTOM_DRIVER_RESET_PIN PIN_DRIVER_RESET
#else
#define CUSTOM_DRIVER_RESET_PIN (-1)
#endif
#define CUSTOM_STEPPER(position) MotorDriver(position, PIN_DRIVER_CS, CUSTOM_DRIVER_RESET_PIN)
// stepper[0] is the last position of the daisy chain, as on the boards above.
MotorDriver stepper[] = {
#if NUM_OF_MOTOR > 7
    CUSTOM_STEPPER(7),
#endif
#if NUM_OF_MOTOR > 6
    CUSTOM_STEPPER(6),
#endif
#if NUM_OF_MOTOR > 5
    CUSTOM_STEPPER(5),
#endif
#if NUM_OF_MOTOR > 4
    CUSTOM_STEPPER(4),
#endif
#if NUM_OF_MOTOR > 3
    CUSTOM_STEPPER(3),
#endif
#if NUM_OF_MOTOR > 2
    CUSTOM_STEPPER(2),
#endif
#if NUM_OF_MOTOR > 1
    CUSTOM_STEPPER(1),
#endif
    CUSTOM_STEPPER(0)};
#endif

void initDipSw()
{
#if defined(STEP400_R1) || defined(STEP400_PROTO_R4) || defined(STEP400_PROTO_R3)
    for (uint8_t i = 0; i < DIP_SW_DIGITS; i++)
    {
        pinMode(dipSwPin[i], INPUT_PULLUP);
    }

#elif defined(STEP800_R1) || defined(STEP800_PROTO_R3)
    shiftRegisterSPI.begin();
    pinPeripheral(PIN_DIPSW_MISO, EPIO_DIPSW_MISO);
    pinPeripheral(PIN_DIPSW_MOSI, EPIO_DIPSW_MOSI);
    pinPeripheral(PIN_DIPSW_SCK, EPIO_DRIVER_SCK);
    shiftRegisterSPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
    pinMode(PIN_DIPSW_LATCH, OUTPUT);
    digitalWrite(PIN_DIPSW_LATCH, HIGH);
#elif defined(STEP800_PROTO_R1)
    pinMode(PIN_DIPSW_MISO, INPUT);
    pinMode(PIN_DIPSW_SCK, OUTPUT);
    pinMode(PIN_DIPSW_LATCH, OUTPUT);
    digitalWrite(PIN_DIPSW_LATCH, HIGH);
#elif defined(STEP100_R1) || defined(STEP200_R1) || defined(BOARD_CUSTOM)
    #ifdef HAVE_DIP_SW
    for (uint8_t i = 0; i < DIP_SW_DIGITS; i++)
    {
        pinMode(dipSwPin[i], INPUT_PULLUP);
    }
    #endif
#endif

#if defined(STEP800_PROTO_R3)
    pinMode(SETUP_SW_PIN, INPUT_PULLUP);
#endif
}

#if defined(STEP800_R1)
// Shift register chain: MOSI -> 74HC165 (DIP switch) -> 74HC595 (brake outputs) -> MISO.
// The latch (PIN_DIPSW_LATCH) is the SH/LD of the 74HC165 and the RCK of the 74HC595.
// The first latch loads the DIP switch; after the two bytes, brakeOut is in the shift
// register of the 74HC595 and the second latch puts it on the outputs.
static uint8_t exchangeShiftRegisters()
{
    PROBE_HIGH(4);
    digitalWrite(PIN_DIPSW_LATCH, LOW);
    digitalWrite(PIN_DIPSW_LATCH, HIGH);
    shiftRegisterSPI.transfer(brakeOut);
    const uint8_t dipSw = shiftRegisterSPI.transfer(0);
    digitalWrite(PIN_DIPSW_LATCH, LOW);
    digitalWrite(PIN_DIPSW_LATCH, HIGH);
    PROBE_LOW(4);
    return dipSw;
}
#endif

#ifdef HAVE_BRAKE
// First thing in setup(): engages every brake output before the drivers are reset.
// Mainly for a restart that did not engage the brakes first (watchdog, reset button,
// brown-out): the MCU reset puts the drivers in standby, while the brakes keep their
// state until here.
void initBrakeOutputsEngaged()
{
#ifdef STEP400_R1
    // The pins float (Brake Board pull-down: engaged) until here.
    for (uint8_t i = 0; i < NUM_OF_MOTOR; i++)
    {
        digitalWrite(brakePin[i], LOW);
        pinMode(brakePin[i], OUTPUT);
    }
#elif defined(STEP800_R1)
    // The 74HC595 keeps its output register through an MCU reset (G is tied to GND),
    // while the shift register is cleared (SHIFTOUT_ENABLE floats and R3 pulls it down).
    // Latch the cleared shift register: all outputs low. initBrake() enables the shift
    // register afterwards. (At power-up the outputs are released until here; the
    // bootloader takes most of that time.)
    digitalWrite(PIN_BRAKE_SHIFTOUT_ENABLE, LOW);
    pinMode(PIN_BRAKE_SHIFTOUT_ENABLE, OUTPUT);
    digitalWrite(PIN_DIPSW_LATCH, LOW);
    pinMode(PIN_DIPSW_LATCH, OUTPUT);
    digitalWrite(PIN_DIPSW_LATCH, HIGH);
#endif
}

// Watchdog early warning: engages every brake output without SPI, so it does not matter
// what the interrupted code was doing.
void engageAllBrakeOutputsFromIsr()
{
#ifdef STEP400_R1
    for (uint8_t i = 0; i < NUM_OF_MOTOR; i++)
        digitalWrite(brakePin[i], LOW);
#elif defined(STEP800_R1)
    // SHIFTOUT_ENABLE low clears the shift register of the 74HC595 at once; the latch
    // then puts the zeros on the outputs.
    digitalWrite(PIN_BRAKE_SHIFTOUT_ENABLE, LOW);
    digitalWrite(PIN_DIPSW_LATCH, LOW);
    digitalWrite(PIN_DIPSW_LATCH, HIGH);
    brakeOut = 0;
#endif
}

void initBrake()
{
#if defined(STEP800_R1)
    pinMode(PIN_BRAKE_SHIFTOUT_ENABLE, OUTPUT);
    digitalWrite(PIN_BRAKE_SHIFTOUT_ENABLE, HIGH);
#endif
}

// HIGH: released, LOW: engaged. The output changes at once.
void setBrake(uint8_t motorId, bool state)
{
#ifdef STEP400_R1
    digitalWrite(brakePin[motorId], state);
#elif defined(STEP800_R1)
    if (state)
    {
        bitSet(brakeOut, motorId);
    }
    else
    {
        bitClear(brakeOut, motorId);
    }
    exchangeShiftRegisters();
#endif
}

#endif

uint8_t getMyId()
{
    uint8_t _id = 0;
#if defined(STEP400_R1) || defined(STEP400_PROTO_R4) || defined(STEP400_PROTO_R3)
    for (auto i = 0; i < DIP_SW_DIGITS; ++i)
    {
        _id |= (!digitalRead(dipSwPin[i])) << i;
    }
#elif defined(STEP800_R1)
    _id = ~exchangeShiftRegisters();
#elif defined(STEP800_PROTO_R3)
    byte shiftInByte[3];
    digitalWrite(PIN_DIPSW_LATCH, LOW);
    digitalWrite(PIN_DIPSW_LATCH, HIGH);
    for (uint8_t i = 0; i < 3; i++)
    {
        shiftInByte[i] = shiftRegisterSPI.transfer(0);
    }
    _id = shiftInByte[2];
#elif defined(STEP800_PROTO_R1)
    uint32_t shiftInByte;
    digitalWrite(PIN_DIPSW_LATCH, LOW);
    digitalWrite(PIN_DIPSW_LATCH, HIGH);
    shiftInByte = !digitalRead(PIN_DIPSW_MISO);
    for (uint8_t i = 1; i < 24; i++)
    {
        digitalWrite(PIN_DIPSW_SCK, HIGH);
        shiftInByte |= (!digitalRead(PIN_DIPSW_MISO)) << i;
        digitalWrite(PIN_DIPSW_SCK, LOW);
    }
    _id = shiftInByte >> 16;
#elif defined(STEP100_R1) || defined(STEP200_R1) || defined(BOARD_CUSTOM)
    #ifndef HAVE_DIP_SW
    _id = ID;
    #else
    for (auto i = 0; i < DIP_SW_DIGITS; ++i)
    {
        _id |= (!digitalRead(dipSwPin[i])) << i;
    }
    #endif
#endif
    return _id;
}

#if defined(HAVE_LIMIT_ADC) || defined(HAVE_LIMIT_GPIO)

#ifdef HAVE_LIMIT_GPIO
void initLimitSw()
{
    for (uint8_t i = 0; i < NUM_OF_MOTOR; i++)
    {
        pinMode(limitSwPin[i], INPUT_PULLUP);
    }
}
#endif
void checkLimitSw()
{
#ifdef HAVE_LIMIT_ADC
    uint32_t adcOut[NUM_OF_MOTOR];
    readAllParams(ADC_OUT, adcOut);
#endif
    for (uint8_t i = 0; i < NUM_OF_MOTOR; i++)
    {
        bool t;
#ifdef HAVE_LIMIT_ADC
        t = (adcOut[i] < 15U);
#elif defined(HAVE_LIMIT_GPIO)
        t = !digitalRead(limitSwPin[i]);
#endif
        if (limitSwState[i] != t)
        {
            limitSwState[i] = !limitSwState[i];
            // Stops in the HardStop mode, and when motion on the switch is prohibited and the
            // motor runs toward it (!homingDirection, as servoSwitchBlocks()).
            // Not to a HiZ motor: HardStop would energize it.
            if (limitSwState[i] && !HiZ[i] &&
                ((limitSwMode[i] == SW_HARD_STOP) || (bProhibitMotionOnLimitSw[i] && (dir[i] != homingDirection[i]))))
            {
                stepper[i].hardStop();
            }
            if (reportLimitSwStatus[i])
            {
                sendThreeInt("/limitSw", i + MOTOR_ID_FIRST, limitSwState[i], dir[i]);
            }
        }
    }
}
#endif