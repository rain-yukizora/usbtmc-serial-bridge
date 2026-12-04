# Core patch: tusb_config_rp2040.h

The Arduino core for RP2040/RP2350 (Earle Philhower arduino-pico)
bundles the Adafruit TinyUSB library. Its configuration header

    libraries/Adafruit_TinyUSB_Arduino/src/arduino/ports/rp2040/tusb_config_rp2040.h

must enable the USBTMC device class, or this sketch fails to build
with `#error "CFG_TUD_USBTMC is 0..."`.

Core 6.3.2 enables it by default; core 6.4.0 does not. The file
`tusb_config_rp2040.h` in this folder is the core **6.4.0** file
with the following three definitions added (the only change):

```c
#ifndef CFG_TUD_USBTMC
#define CFG_TUD_USBTMC 1
#endif
#ifndef CFG_TUD_USBTMC_ENABLE_488
#define CFG_TUD_USBTMC_ENABLE_488 1
#endif
#ifndef CFG_TUD_USBTMC_ENABLE_INT_EP
#define CFG_TUD_USBTMC_ENABLE_INT_EP 1
#endif
```

## How to apply

Copy `tusb_config_rp2040.h` over the file of the same name in your
installed core, e.g.:

    Arduino15/packages/rp2040/hardware/rp2040/6.4.0/libraries/
        Adafruit_TinyUSB_Arduino/src/arduino/ports/rp2040/

Notes:

- The patch is lost whenever the core is updated; re-apply it after
  updating the core.
- If your core version already defines these macros (e.g. 6.3.2),
  no patch is needed.
- A standalone Adafruit_TinyUSB_Library in the sketchbook
  `libraries` folder shadows the core-bundled library and breaks
  this build; move it out of `libraries` if present.

## License of the patched file

`tusb_config_rp2040.h` is part of Adafruit_TinyUSB_Arduino and is
MIT licensed (Copyright (c) 2018, hathach for Adafruit). The
original license header is kept intact in the file, as the MIT
license requires.
