# Custom board example

A build of the firmware for a board that is not a STEP series product, without changing the firmware. The board here is an Arduino Zero with an Arduino Ethernet Shield 2 (W5500) and one L6470 wired as on the STEP800, with a fixed ID (IP address 10.0.0.121). See [include/board_custom.h](include/board_custom.h).

Build it from this folder:

```sh
cd examples/custom_board
pio run
pio run -t upload --upload-port /dev/cu.usbmodemXXXX
```

## In your own project

Keep the board definition and the PlatformIO project in your repository, and the firmware as a git submodule at a release tag:

```
my-project/
  firmware/
    platformio.ini                     <- this platformio.ini, with src_dir changed
    include/board_custom.h             <- your board
    step-series-universal-firmware/    <- git submodule
```

```sh
cd my-project/firmware
git submodule add https://github.com/ponoor/step-series-universal-firmware.git
git -C step-series-universal-firmware checkout vX.Y.Z
```

In `platformio.ini`, set `src_dir = step-series-universal-firmware/src`. To update the firmware, check out a newer tag in the submodule, compare `lib_deps` with `[samd_base]` of the firmware's `platformio.ini`, and build again.

The macros the header defines, the required and the optional ones, are listed in `src/boardsDef.h` at `BOARD_CUSTOM`. Start from the board in `boardsDef.h` that is closest to yours, and check that no pin of the definition is wired to something else on your board.
