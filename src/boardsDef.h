// boards definitions

// other board dependended functions:
// - getId
// 
#ifndef _BOARDSDEF_h
#define _BOARDSDEF_h

#if defined(ARDUINO) && ARDUINO >= 100
	#include "arduino.h"
#else
	#include "WProgram.h"
#endif

#include <SPI.h>

// Products
// Arduino IDE: uncomment ONE line to select the board.
// PlatformIO: pass the board as a build flag instead (e.g. -D STEP800_R1).
// #define STEP400_R1
// #define STEP800_R1

// X-Nucleos
// #define STEP100_R1 // X-NUCLEO-IHM03A1, PowerSTEP01 x1
// #define STEP200_R1 // X-NUCLEO-IHM02A1, L6470 x2 

// Prototypes
// #define STEP400_PROTO_R4 // rev.2020-04-06
// #define STEP400_PROTO_R3 // rev.2020-01-07
// #define STEP800_PROTO_R3 // rev.2020-03-02
// #define STEP800_PROTO_R1 // rev.2016-12-12

// A board defined outside this repository: build with -D BOARD_CUSTOM and put the board
// definition in "board_custom.h" on the include path (e.g. the include/ folder of your
// PlatformIO project), or name the header with -D BOARD_CUSTOM_HEADER. See README.md,
// "Custom boards", and examples/custom_board.

// Default board: used only when no board macro is defined above or by a build flag.
#if !defined(STEP400_R1) && !defined(STEP800_R1) && \
    !defined(STEP100_R1) && !defined(STEP200_R1) && \
    !defined(STEP400_PROTO_R4) && !defined(STEP400_PROTO_R3) && \
    !defined(STEP800_PROTO_R3) && !defined(STEP800_PROTO_R1) && \
    !defined(BOARD_CUSTOM)
    #define STEP400_R1
#endif

#if (defined(STEP400_R1) + defined(STEP800_R1) + defined(STEP100_R1) + defined(STEP200_R1) + \
     defined(STEP400_PROTO_R4) + defined(STEP400_PROTO_R3) + defined(STEP800_PROTO_R3) + \
     defined(STEP800_PROTO_R1) + defined(BOARD_CUSTOM)) > 1
    #error "More than one board is selected (boardsDef.h / -D flags): select one"
#endif

// Uncomment this line if the board is M0 with Zero bootloader (Swap D2 and D4) 
// Only work for STEP100/STEP200
// #define MZERO_WITH_ZERO_BOOTLOADER

// Common version number
const uint8_t firmwareVersion[3] = {2,3,0};

#ifdef STEP400_R1
    #define PRODUCT_NAME    "STEP400"
    #define FIRMWARE_NAME   "STEP400_R1_UNIVERSAL"
    const uint8_t applicableConfigVersion[2] = {1,2};
    #define NUM_OF_MOTOR (4)
    #define HAVE_SD
    #define HAVE_BRAKE
    #define HAVE_LIMIT_ADC
    #define HAVE_DIP_SW
    #define DIP_SW_DIGITS   8
    #define DRIVER_POWERSTEP01
    #define DRIVER_OSC EXT_16MHZ_OSCOUT_INVERT
    #define DRIVER_RESET_PIN_OPERATION_STATE  HIGH
    #define W5500_RESET_PIN_OPERATION_STATE    HIGH // HIGH: Operation, LOW: RESET

    // pins
    #define ledPin 13u
    const uint8_t dipSwPin[8] = { 7u,30u,A5,31u,2u,9u,3u,0u };
    #define PIN_SD_CS	4u
    const uint8_t brakePin[4] = { A1,8u,5u,1u };
    #define PIN_SD_DETECT   A4
    #define PIN_DRIVER_MISO 6u	// D6 /SERCOM3/PAD[2] miso
    #define PIN_DRIVER_MOSI 11u	// D11/SERCOM3/PAD[0] mosi
    #define PIN_DRIVER_SCK	12u	// D12/SERCOM3/PAD[3] sck
    #define EPIO_DRIVER_MISO    PIO_SERCOM_ALT
    #define EPIO_DRIVER_MOSI    PIO_SERCOM_ALT
    #define EPIO_DRIVER_SCK PIO_SERCOM_ALT
    #define PAD_DRIVER_SPI  SPI_PAD_0_SCK_3
    #define PAD_DRIVER_RX   SERCOM_RX_PAD_2
    #define PIN_DRIVER_CS   A0
    #define PIN_DRIVER_RESET A2
    #define PIN_W5500_RESET A3
    #define PIN_W5500_CS    10u
    #define DRIVER_SERCOM sercom3

#elif defined(STEP400_PROTO_R4)
    #define PRODUCT_NAME    "STEP400"
    #define FIRMWARE_NAME   "STEP400_PROTO_R4_UNIVERSAL"
    const uint8_t applicableConfigVersion[2] = {1,2};
    #define NUM_OF_MOTOR (4)
    #define HAVE_SD
    #define HAVE_LIMIT_GPIO
    #define HAVE_DIP_SW
    #define DIP_SW_DIGITS   (8)
    #define DRIVER_POWERSTEP01
    #define DRIVER_OSC EXT_16MHZ_OSCOUT_INVERT
    #define DRIVER_RESET_PIN_OPERATION_STATE  HIGH
    #define W5500_RESET_PIN_OPERATION_STATE    HIGH // HIGH: Operation, LOW: RESET
    // pins
    #define ledPin 13u
    const uint8_t dipSwPin[8] = { A5,SCL,7u,SDA,2u,9u,3u,0u }; // Prototype_r4
    const uint8_t limitSwPin[4] = { 1u,5u,8u,A1 };
    #define PIN_SD_CS	4u
    #define PIN_SD_DETECT   A4
    #define PIN_DRIVER_MISO 6u	// D6 /SERCOM3/PAD[2] miso
    #define PIN_DRIVER_MOSI 11u	// D11/SERCOM3/PAD[0] mosi
    #define PIN_DRIVER_SCK	12u	// D12/SERCOM3/PAD[3] sck
    #define EPIO_DRIVER_MISO    PIO_SERCOM_ALT
    #define EPIO_DRIVER_MOSI    PIO_SERCOM_ALT
    #define EPIO_DRIVER_SCK PIO_SERCOM_ALT
    #define PAD_DRIVER_SPI  SPI_PAD_0_SCK_3
    #define PAD_DRIVER_RX   SERCOM_RX_PAD_2
    #define PIN_DRIVER_CS   A0
    #define PIN_DRIVER_RESET    A2
    #define PIN_W5500_RESET A3
    #define PIN_W5500_CS    10u
    #define DRIVER_SERCOM sercom3
#elif defined(STEP400_PROTO_R3)
    #define PRODUCT_NAME    "STEP400"
    #define FIRMWARE_NAME   "STEP400_PROTO_R3_UNIVERSAL"
    const uint8_t applicableConfigVersion[2] = {1,2};
    #define NUM_OF_MOTOR (4)
    #define HAVE_SD
    // #define HAVE_LIMIT_GPIO
    #define HAVE_DIP_SW
    #define DIP_SW_DIGITS   (8)
    #define DRIVER_POWERSTEP01
    #define DRIVER_OSC EXT_24MHZ_OSCOUT_INVERT
    #define DRIVER_RESET_PIN_OPERATION_STATE  HIGH
    #define W5500_RESET_PIN_OPERATION_STATE    HIGH // HIGH: Operation, LOW: RESET
    // pins
    #define ledPin 13u
    const uint8_t dipSwPin[8] = { A5,SCL,7u,SDA,2u,9u,3u,0u }; // Prototype_r4
    const uint8_t limitSwPin[4] = { 1u,5u,8u,A1 };
    #define PIN_SD_CS	4u
    #define PIN_SD_DETECT   A4
    #define PIN_DRIVER_MISO 6u	// D6 /SERCOM3/PAD[2] miso
    #define PIN_DRIVER_MOSI 11u	// D11/SERCOM3/PAD[0] mosi
    #define PIN_DRIVER_SCK	12u	// D12/SERCOM3/PAD[3] sck
    #define EPIO_DRIVER_MISO    PIO_SERCOM_ALT
    #define EPIO_DRIVER_MOSI    PIO_SERCOM_ALT
    #define EPIO_DRIVER_SCK PIO_SERCOM_ALT
    #define PAD_DRIVER_SPI  SPI_PAD_0_SCK_3
    #define PAD_DRIVER_RX   SERCOM_RX_PAD_2
    #define PIN_DRIVER_CS   A0
    #define PIN_DRIVER_RESET    A2
    #define PIN_W5500_RESET A3
    #define PIN_W5500_CS    10u
    #define DRIVER_SERCOM sercom3
#elif defined(STEP800_R1)
    #define PRODUCT_NAME    "STEP800"
    #define FIRMWARE_NAME   "STEP800_R1_UNIVERSAL"
    const uint8_t applicableConfigVersion[2] = {1,2};
    #define NUM_OF_MOTOR (8)
    #define HAVE_SD
    #define HAVE_BRAKE
    #define HAVE_DIP_SW_SPI
    #define DRIVER_L6470
    #define DRIVER_OSC EXT_16MHZ_OSCOUT_INVERT
    #define DRIVER_RESET_PIN_OPERATION_STATE   HIGH
    #define W5500_RESET_PIN_OPERATION_STATE    HIGH // HIGH: Operation, LOW: RESET

    #define ledPin 13u
    #define PIN_SD_CS	4u
    #define PIN_SD_DETECT   A4
    #define PIN_DRIVER_MISO 6u	// D6 /SERCOM3/PAD[2] miso
    #define PIN_DRIVER_MOSI 11u	// D11/SERCOM3/PAD[0] mosi
    #define PIN_DRIVER_SCK	12u	// D12/SERCOM3/PAD[3] sck
    #define EPIO_DRIVER_MISO    PIO_SERCOM_ALT
    #define EPIO_DRIVER_MOSI    PIO_SERCOM_ALT
    #define EPIO_DRIVER_SCK PIO_SERCOM_ALT
    #define PAD_DRIVER_SPI  SPI_PAD_0_SCK_3
    #define PAD_DRIVER_RX   SERCOM_RX_PAD_2
    #define PIN_DRIVER_CS   A0
    #define PIN_DRIVER_RESET    A2
    #define PIN_W5500_RESET A3
    #define PIN_W5500_CS    10u
    #define DRIVER_SERCOM   sercom3

    #define PIN_DIPSW_MISO  3u
    #define PIN_DIPSW_MOSI  2u
    #define PIN_DIPSW_SCK   0u
    #define EPIO_DIPSW_MISO PIO_SERCOM_ALT
    #define EPIO_DIPSW_MOSI PIO_SERCOM
    #define EPIO_DIPSW_SCK  PIO_SERCOM_ALT
    #define PAD_DIPSW_SPI   SPI_PAD_2_SCK_3
    #define PAD_DIPSW_RX    SERCOM_RX_PAD_1
    #define PIN_DIPSW_LATCH A5

    #define DIPSW_SERCOM    sercom2
    
    #define PIN_BRAKE_SHIFTOUT_ENABLE    5u

#elif defined(STEP800_PROTO_R3)
    #define PRODUCT_NAME    "STEP800"
    #define FIRMWARE_NAME   "STEP800_PROTO_R3_UNIVERSAL"
    const uint8_t applicableConfigVersion[2] = {1,2};
    #define NUM_OF_MOTOR (8)
    #define HAVE_SD
    #define HAVE_DIP_SW_SPI
    #define DRIVER_L6470
    #define DRIVER_OSC EXT_16MHZ_OSCOUT_INVERT
    
    #define DRIVER_RESET_PIN_OPERATION_STATE   HIGH
    #define W5500_RESET_PIN_OPERATION_STATE    HIGH // HIGH: Operation, LOW: RESET

    #define ledPin 13u
    #define PIN_SD_CS	4u
    #define PIN_SD_DETECT   A4
    #define PIN_DRIVER_MISO 6u	// D6 /SERCOM3/PAD[2] miso
    #define PIN_DRIVER_MOSI 11u	// D11/SERCOM3/PAD[0] mosi
    #define PIN_DRIVER_SCK	12u	// D12/SERCOM3/PAD[3] sck
    #define EPIO_DRIVER_MISO    PIO_SERCOM_ALT
    #define EPIO_DRIVER_MOSI    PIO_SERCOM_ALT
    #define EPIO_DRIVER_SCK PIO_SERCOM_ALT
    #define PAD_DRIVER_SPI  SPI_PAD_0_SCK_3
    #define PAD_DRIVER_RX   SERCOM_RX_PAD_2
    #define PIN_DRIVER_CS   A0
    #define PIN_DRIVER_RESET    A2
    #define PIN_W5500_RESET A3
    #define PIN_W5500_CS    10u
    #define DRIVER_SERCOM   sercom3

    #define PIN_DIPSW_MISO  3u
    #define PIN_DIPSW_MOSI  2u
    #define PIN_DIPSW_SCK   0u
    #define EPIO_DIPSW_MISO PIO_SERCOM_ALT
    #define EPIO_DIPSW_MOSI PIO_SERCOM
    #define EPIO_DIPSW_SCK  PIO_SERCOM_ALT
    #define PAD_DIPSW_SPI   SPI_PAD_2_SCK_3
    #define PAD_DIPSW_RX    SERCOM_RX_PAD_1
    #define PIN_DIPSW_LATCH A5

    #define DIPSW_SERCOM    sercom2

    #define SETUP_SW_PIN	5u

#elif defined(STEP800_PROTO_R1)
    #define PRODUCT_NAME    "STEP800"
    #define FIRMWARE_NAME   "STEP800_PROTO_R1_UNIVERSAL"
    const uint8_t applicableConfigVersion[2] = {1,2};
    #define NUM_OF_MOTOR (8)
    #define HAVE_DIP_SW_SPI
    #define DRIVER_L6470
    #define DRIVER_OSC EXT_24MHZ_OSCOUT_INVERT
    #define DRIVER_RESET_PIN_OPERATION_STATE   LOW
    #define W5500_RESET_PIN_OPERATION_STATE    LOW

    #define ledPin 4u
    #define PIN_DRIVER_MISO 12u	// D6 /SERCOM3/PAD[2] miso
    #define PIN_DRIVER_MOSI 11u	// D11/SERCOM3/PAD[0] mosi
    #define PIN_DRIVER_SCK	13u	// D12/SERCOM3/PAD[3] sck
    #define EPIO_DRIVER_MISO    PIO_SERCOM
    #define EPIO_DRIVER_MOSI    PIO_SERCOM
    #define EPIO_DRIVER_SCK     PIO_SERCOM
    #define PAD_DRIVER_SPI  SPI_PAD_0_SCK_1
    #define PAD_DRIVER_RX   SERCOM_RX_PAD_3
    #define PIN_DRIVER_CS   9u
    #define PIN_DRIVER_RESET    A5
    #define PIN_W5500_RESET 8u
    #define PIN_W5500_CS    10u
    #define DRIVER_SERCOM   sercom1

    #define PIN_DIPSW_MISO  A3
    #define PIN_DIPSW_SCK   A2
    #define PIN_DIPSW_LATCH A1

#elif defined(STEP100_R1)
    #define PRODUCT_NAME    "STEP100"
    #define FIRMWARE_NAME   "STEP100_R1_UNIVERSAL"
    const uint8_t applicableConfigVersion[2] = {1,2};
    #define NUM_OF_MOTOR (1)
    #define HAVE_SD
    // #define HAVE_LIMIT_GPIO
    // #define HAVE_DIP_SW
    #define DRIVER_POWERSTEP01
    #define DRIVER_OSC INT_16MHZ
    #define DRIVER_RESET_PIN_OPERATION_STATE   HIGH
    // #define W5500_RESET_PIN_OPERATION_STATE    HIGH
    // pins
    #define ledPin 3u
#ifdef MZERO_WITH_ZERO_BOOTLOADER
    #define PIN_SD_CS   2u
#else
    #define PIN_SD_CS	4u
#endif
    // #define PIN_SD_DETECT   A4
    #define PIN_DRIVER_MISO 12u	// 
    #define PIN_DRIVER_MOSI 11u	// 
    #define PIN_DRIVER_SCK	13u	// 
    #define EPIO_DRIVER_MISO    PIO_SERCOM
    #define EPIO_DRIVER_MOSI    PIO_SERCOM
    #define EPIO_DRIVER_SCK     PIO_SERCOM
    #define PAD_DRIVER_SPI  SPI_PAD_0_SCK_1
    #define PAD_DRIVER_RX   SERCOM_RX_PAD_3
    #define PIN_DRIVER_CS   A2
    #define PIN_DRIVER_RESET    8u
    // #define PIN_W5500_RESET A3
    #define PIN_W5500_CS    10u
    #define DRIVER_SERCOM sercom1

    #define ID  1

#elif defined(STEP200_R1)
    #define PRODUCT_NAME    "STEP200"
    #define FIRMWARE_NAME   "STEP200_R1_UNIVERSAL"
    const uint8_t applicableConfigVersion[2] = {1,2};
    #define NUM_OF_MOTOR (2)
    #define HAVE_SD
    // #define HAVE_LIMIT_GPIO
    // #define HAVE_DIP_SW
    #define DRIVER_L6470
    #define DRIVER_OSC INT_16MHZ
    #define DRIVER_RESET_PIN_OPERATION_STATE   HIGH
    // #define W5500_RESET_PIN_OPERATION_STATE    HIGH // ENABLE: Operation
    // pins
    #define ledPin 3u
#ifdef MZERO_WITH_ZERO_BOOTLOADER
    #define PIN_SD_CS   2u
#else
    #define PIN_SD_CS	4u
#endif
    // #define PIN_SD_DETECT   A4
    #define PIN_DRIVER_MISO 12u	// 
    #define PIN_DRIVER_MOSI 11u	// 
    #define PIN_DRIVER_SCK	13u	// 
    #define EPIO_DRIVER_MISO    PIO_SERCOM
    #define EPIO_DRIVER_MOSI    PIO_SERCOM
    #define EPIO_DRIVER_SCK     PIO_SERCOM
    #define PAD_DRIVER_SPI  SPI_PAD_0_SCK_1
    #define PAD_DRIVER_RX   SERCOM_RX_PAD_3
    #define PIN_DRIVER_CS   A2
    #define PIN_DRIVER_RESET    8u
    // #define PIN_W5500_RESET A3
    #define PIN_W5500_CS    10u
    #define DRIVER_SERCOM sercom1

    #define ID  1

#elif defined(BOARD_CUSTOM)
    // The header defines the same macros as a board above (see examples/custom_board):
    // required: PRODUCT_NAME, FIRMWARE_NAME, NUM_OF_MOTOR, DRIVER_L6470 or
    //   DRIVER_POWERSTEP01, DRIVER_OSC, ledPin, the driver SPI pins (PIN_DRIVER_MISO,
    //   _MOSI, _SCK, EPIO_DRIVER_*, PAD_DRIVER_SPI, PAD_DRIVER_RX, DRIVER_SERCOM),
    //   PIN_DRIVER_CS, PIN_W5500_CS, and ID unless HAVE_DIP_SW is defined.
    // optional: PIN_DRIVER_RESET with DRIVER_RESET_PIN_OPERATION_STATE (left out when the
    //   driver reset is not driven by the MCU), PIN_W5500_RESET with
    //   W5500_RESET_PIN_OPERATION_STATE, HAVE_SD with PIN_SD_CS (and PIN_SD_DETECT),
    //   PIN_SD_CS alone (an unused card slot: its CS is kept high), HAVE_DIP_SW with
    //   DIP_SW_DIGITS and dipSwPin[], HAVE_LIMIT_GPIO with limitSwPin[].
    // The brake, the ADC limit inputs and the shift-register DIP switch are not supported.
    #ifdef BOARD_CUSTOM_HEADER
        #include BOARD_CUSTOM_HEADER
    #else
        #include "board_custom.h"
    #endif
    const uint8_t applicableConfigVersion[2] = {1,2};

    #if !defined(PRODUCT_NAME) || !defined(FIRMWARE_NAME) || !defined(NUM_OF_MOTOR) || \
        !defined(DRIVER_OSC) || !defined(ledPin) || !defined(PIN_DRIVER_CS) || \
        !defined(PIN_DRIVER_MISO) || !defined(PIN_DRIVER_MOSI) || !defined(PIN_DRIVER_SCK) || \
        !defined(EPIO_DRIVER_MISO) || !defined(EPIO_DRIVER_MOSI) || !defined(EPIO_DRIVER_SCK) || \
        !defined(PAD_DRIVER_SPI) || !defined(PAD_DRIVER_RX) || !defined(DRIVER_SERCOM) || \
        !defined(PIN_W5500_CS)
        #error "BOARD_CUSTOM: a required macro is not defined by the board header (see boardsDef.h)"
    #endif
    #if defined(DRIVER_L6470) == defined(DRIVER_POWERSTEP01)
        #error "BOARD_CUSTOM: define exactly one of DRIVER_L6470 and DRIVER_POWERSTEP01"
    #endif
    #if NUM_OF_MOTOR < 1 || NUM_OF_MOTOR > 8
        #error "BOARD_CUSTOM: NUM_OF_MOTOR must be 1 to 8"
    #endif
    #if defined(HAVE_BRAKE) || defined(HAVE_LIMIT_ADC) || defined(HAVE_DIP_SW_SPI)
        #error "BOARD_CUSTOM: HAVE_BRAKE, HAVE_LIMIT_ADC and HAVE_DIP_SW_SPI are not supported"
    #endif
    #if defined(HAVE_DIP_SW) && !defined(DIP_SW_DIGITS)
        #error "BOARD_CUSTOM: HAVE_DIP_SW needs DIP_SW_DIGITS and dipSwPin[]"
    #endif
    #if !defined(HAVE_DIP_SW) && !defined(ID)
        #error "BOARD_CUSTOM: define ID (the board ID) when there is no DIP switch"
    #endif
    #if defined(PIN_DRIVER_RESET) && !defined(DRIVER_RESET_PIN_OPERATION_STATE)
        #error "BOARD_CUSTOM: PIN_DRIVER_RESET needs DRIVER_RESET_PIN_OPERATION_STATE"
    #endif
    #if defined(PIN_W5500_RESET) && !defined(W5500_RESET_PIN_OPERATION_STATE)
        #error "BOARD_CUSTOM: PIN_W5500_RESET needs W5500_RESET_PIN_OPERATION_STATE"
    #endif
    #if defined(HAVE_SD) && !defined(PIN_SD_CS)
        #error "BOARD_CUSTOM: HAVE_SD needs PIN_SD_CS"
    #endif
#endif

#endif