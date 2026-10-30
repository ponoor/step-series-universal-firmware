// Custom board: Arduino Zero + Arduino Ethernet Shield 2 (W5500) + one L6470.
// Included by src/boardsDef.h when the firmware is built with -D BOARD_CUSTOM.
//
// - The L6470 is on the same SPI as the STEP400 / STEP800: SERCOM3, MOSI D11, MISO D6,
//   SCK D12, CS A0. Its oscillator is the internal 16 MHz one.
// - Its STBY/RESET is tied to the RESET of the Arduino Zero, so PIN_DRIVER_RESET is not
//   defined: the firmware sets the driver up with a software reset (resetDev()) at every
//   start, as on the other boards.
// - BUSY (A2) and FLAG (A1) of the L6470 are wired but not used, and the firmware leaves
//   both pins as inputs. (On STEP400_R1 / STEP800_R1, A2 is the driver reset output and
//   A1 a brake output of STEP400_R1: do not copy those definitions here.)
// - The reset of the W5500 is not wired to the Arduino: no PIN_W5500_RESET.
// - No DIP switch, brake or limit switch. The ID is fixed, and with no microSD the
//   configuration is the default one: IP address 10.0.0.100 + ID = 10.0.0.121.
#ifndef BOARD_CUSTOM_H
#define BOARD_CUSTOM_H

// The tools (config tool, OSC clients) take the product name to tell the driver:
// "STEP200" / "STEP800" for the L6470, "STEP100" / "STEP400" for the PowerSTEP01.
#define PRODUCT_NAME    "STEP200"
#define FIRMWARE_NAME   "ZERO_L6470X1_CUSTOM"   // returned by /getVersion
#define NUM_OF_MOTOR    (1)
#define DRIVER_L6470
#define DRIVER_OSC      INT_16MHZ

#define ID  21  // 10.0.0.100 + 21 = 10.0.0.121; also adds 21 to outPort and the MAC address

// pins
#define ledPin  13u
#define PIN_DRIVER_MISO 6u	// D6 /SERCOM3/PAD[2] miso
#define PIN_DRIVER_MOSI 11u	// D11/SERCOM3/PAD[0] mosi
#define PIN_DRIVER_SCK	12u	// D12/SERCOM3/PAD[3] sck
#define EPIO_DRIVER_MISO    PIO_SERCOM_ALT
#define EPIO_DRIVER_MOSI    PIO_SERCOM_ALT
#define EPIO_DRIVER_SCK     PIO_SERCOM_ALT
#define PAD_DRIVER_SPI  SPI_PAD_0_SCK_3
#define PAD_DRIVER_RX   SERCOM_RX_PAD_2
#define PIN_DRIVER_CS   A0
#define DRIVER_SERCOM   sercom3
#define PIN_W5500_CS    10u
// The card slot of the shield is not used (no HAVE_SD); its CS is kept high.
#define PIN_SD_CS       4u

#endif
