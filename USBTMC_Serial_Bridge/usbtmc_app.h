#pragma once

// usbtmc_app - tiny bridge between the TinyUSB USBTMC callbacks
// (in Adafruit_USBD_USBTMC.cpp) and your sketch.
//
// Flow:
//   1. Host (VISA) sends a command message, e.g. "*IDN?"
//   2. usbtmcCommandReady() becomes true in loop()
//   3. Your code reads it with usbtmcCommand(), builds a reply and
//      hands it back with usbtmcSendResponse() - or throws the command
//      away with usbtmcDiscardCommand() if it has no reply
//   4. When the host asks for the reply (DEV_DEP_MSG_IN), it is sent
//      automatically and the MAV bit in the status byte is cleared
//
// Call usbtmcTask() at the top of every loop() iteration.

#include <stddef.h>

// Run USBTMC housekeeping (delivers a pending response if the host
// already asked for it before the response was ready).
void usbtmcTask(void);

// True when a complete command message from the host is waiting.
bool usbtmcCommandReady(void);

// The received command, NUL-terminated. Valid until
// usbtmcSendResponse() / usbtmcDiscardCommand() is called.
// Note: the raw message may contain a trailing "\r\n" - trim it in
// your parser if you do exact string matching.
const char *usbtmcCommand(void);

// Queue a response for the host and set MAV (message available).
// The string is copied, so it may be a local buffer. A trailing
// newline is NOT added automatically - include "\n" yourself if your
// instrument protocol wants one (IEEE 488.2 style replies do).
void usbtmcSendResponse(const char *response);

// Drop the current command without sending a response.
void usbtmcDiscardCommand(void);

// IEEE 488.2 status byte handling.
// MAV (0x10) is managed automatically. Use these for your own bits,
// e.g. usbtmcSetStatusBits(0x20) for ESB after an error event.
void usbtmcSetStatusBits(uint8_t bits);
void usbtmcClearStatusBits(uint8_t bits);
uint8_t usbtmcStatusByte(void);

// True once after the host sent a USB488 *TRG / DEV_DEP trigger
// message. Reading clears the flag.
bool usbtmcTriggerReceived(void);

// True once after the host sent an INDICATOR_PULSE request.
// Reading clears the flag. The USBTMC spec asks for a visible
// 0.5 - 1.0 s pulse, e.g. blinking the board LED.
bool usbtmcIndicatorPulseRequested(void);
