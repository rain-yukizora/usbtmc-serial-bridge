#pragma once

// Adafruit_USBD_USBTMC - USBTMC (USB Test & Measurement Class) interface
// for the Adafruit TinyUSB Arduino library.
//
// TinyUSB itself ships a complete USBTMC device driver
// (src/class/usbtmc/usbtmc_device.c), but the Adafruit Arduino wrapper
// has no class for it. This class only adds the USBTMC interface
// descriptor on top of TinyUSBDevice, exactly like Adafruit_USBD_HID /
// Adafruit_USBD_MSC do for their classes. All protocol callbacks
// (tud_usbtmc_*) and a small command/response API for the sketch are
// implemented in Adafruit_USBD_USBTMC.cpp - see usbtmc_app.h.
//
// Requires CFG_TUD_USBTMC=1 in the TinyUSB configuration, see README.md.

#include "Adafruit_TinyUSB.h"

class Adafruit_USBD_USBTMC : public Adafruit_USBD_Interface {
public:
  Adafruit_USBD_USBTMC(void) {}

  // Register the USBTMC interface with TinyUSBDevice.
  // Call in setup() AFTER TinyUSBDevice is initialized (the core does
  // that for you on arduino-pico). CDC Serial is added by the device
  // layer first, so USBTMC becomes interface 2.
  bool begin(void);

  // Adafruit_USBD_Interface implementation
  uint16_t getInterfaceDescriptor(uint8_t itfnum_deprecated, uint8_t *buf,
                                  uint16_t bufsize) override;

private:
  bool _begun = false;
};
