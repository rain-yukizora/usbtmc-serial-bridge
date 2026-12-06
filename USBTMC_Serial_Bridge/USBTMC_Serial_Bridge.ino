/*
 * USBTMC_Serial_Bridge - USBTMC (VISA) <-> RS-232C serial bridge
 * for Raspberry Pi Pico 2 / Seeed XIAO RP2350 (RP2350).
 *
 * The board enumerates as a composite USB device:
 *   - USBTMC/USB488 instrument (the bridge itself)
 *   - CDC Serial (a second, equivalent command channel)
 *
 * Behaviour:
 *   - SCPI messages received over USBTMC *or* CDC are forwarded to
 *     the instrument on Serial1 (UART0, GP0=TX / GP1=RX, via an
 *     external RS-232C level converter such as MAX3232).
 *   - Replies return to the side the command came from (USBTMC ->
 *     USBTMC, CDC -> CDC). A CDC reply ends at '\n'. A USBTMC reply
 *     is collected whole, with or without '?': '\n' inside it is
 *     data and the reply ends after a 500 ms no-data gap, so
 *     multi-line proprietary replies come back as one message. A
 *     '?'-less USBTMC command whose reply never starts within
 *     500 ms completes as send-only; CDC messages without '?' stay
 *     send-only (their replies reach the CDC port as unsolicited
 *     data anyway).
 *   - The line terminator is forwarded as sent: a message ending
 *     in "\r\n" reaches the instrument with "\r\n", likewise "\n"
 *     or "\r". A message with no terminator (common over USBTMC)
 *     is terminated with "\n". A reply to a USBTMC query is
 *     terminated the same way the query was; a reply on the CDC
 *     channel is streamed back exactly as received, terminator
 *     included (with LOG ON it is shown as one annotated line).
 *   - The instrument serves one query at a time: a message arriving
 *     while another query is in flight is queued (one slot) and
 *     forwarded once the previous reply has been delivered.
 *   - CDC doubles as a debug console: CONVerter:CDC:LOG ON enables
 *     human-readable TX/RX logs on the CDC port. With LOG OFF
 *     (default) the CDC port is a clean pass-through channel -
 *     send a line, get the reply line, nothing else.
 *   - CDC input streams: characters are forwarded to the UART as
 *     they arrive, except while they could still become a CONVerter
 *     command - those are held, and flushed to the UART the moment
 *     they stop matching any local command header. A local header
 *     (up to the first space) switches to collecting the argument
 *     until the terminator, judged by the local parser as a whole.
 *     USBTMC input stays whole-message, as the protocol dictates.
 *   - Which UART settings a message uses depends on its origin:
 *     USBTMC messages always use the CONVerter:SERial settings.
 *     CDC messages use the line coding the host set on the virtual
 *     serial port (baud / parity / stop / data bits) - mode LINE,
 *     the default - or the CONV settings in mode CONV. The UART is
 *     re-initialised on the fly whenever the needed settings differ.
 *   - Messages starting with the CONVerter subsystem (short form
 *     CONV) are handled by the bridge itself and are NOT forwarded:
 *       CONVerter:SERial:BAUDRate <300..921600>  / BAUDRate?
 *       CONVerter:SERial:PARity NONE|EVEN|ODD    / PARity?
 *       CONVerter:SERial:STOPbits 1|2            / STOPbits?
 *       CONVerter:SERial?     -> e.g. "9600,NONE,1"
 *       CONVerter:CDC:LOG ON|OFF  / LOG?  (debug logs on CDC)
 *       CONVerter:CDC:SERial:MODE LINE|CONV  / MODE?
 *                             (which settings CDC traffic uses;
 *                              LINE = CDC line coding, default)
 *       CONVerter:CDC:SERial? -> settings CDC traffic actually
 *                              uses, resolved, e.g. "9600,NONE,1"
 *       CONVerter:IDN?        -> bridge identity
 *       CONVerter:ERRor?      -> bridge error queue
 *     Short forms (CONV:SER:BAUD etc.) are accepted. Settings are
 *     applied immediately and saved to flash (EEPROM emulation).
 *   - The same CONV commands can be sent over USBTMC and CDC alike.
 *
 * Arduino IDE settings (earlephilhower arduino-pico core):
 *   Board:        Raspberry Pi Pico 2  (or Seeed XIAO RP2350)
 *   USB Stack:    Adafruit TinyUSB
 *   (plus the one-time CFG_TUD_USBTMC patch - see README.md)
 *
 * Factory default serial format: 9600 baud, 8 data bits,
 * no parity, 1 stop bit, no flow control.
 */

#include <Adafruit_TinyUSB.h>

#if defined(USE_TINYUSB_HOST) || !defined(USE_TINYUSB)
#error "Please select Tools > USB Stack: Adafruit TinyUSB"
#endif

#include "Adafruit_USBD_USBTMC.h"
#include "usbtmc_app.h"

// For tud_cdc_get_line_coding(): the line coding the host set on the CDC
// (virtual serial) port, used when the CDC serial mode is LINE.
#include "class/cdc/cdc_device.h"

#include <EEPROM.h>

#include <ctype.h>
#include <stdlib.h>
#include <string.h>

// VID 0xCAFE / PID 0x4022 are TinyUSB demo IDs - fine for the bench,
// NOT for a product. Get your own VID/PID before shipping anything.
#define BRIDGE_IDN "AmagasaLaboratory,USBTMC-Serial-Bridge,000001,1.0.1"

// Reply collection limits / timing (ms)
#define REPLY_TIMEOUT_MS 5000 // give up waiting for a reply
#define REPLY_GAP_MS 1000     // no-data gap that ends a reply lacking '\n'
#define USBTMC_REPLY_WINDOW_MS 500 // after a '?'-less USBTMC command, a
                                   // reply that starts within this
                                   // window is routed back to USBTMC
#define USBTMC_REPLY_GAP_MS 500    // no-data gap that ends a reply to
                                   // a USBTMC command ('\n' alone does
                                   // not: replies may span lines)
#define UART_BUF_SIZE 512     // matches the USBTMC response buffer

// Onboard (monochrome) LED: serial activity indicator. It blinks with
// a 100 ms period while the instrument UART is sending or receiving
// and stays on while idle. The pin is the core's per-board LED_BUILTIN
// (GPIO25 on both supported boards); only the polarity differs, and it
// is selected by the board macro the Arduino build defines.
#ifdef ARDUINO_SEEED_XIAO_RP2350
#define BOARD_LED_ON LOW // XIAO RP2350 user LED (yellow): active-low
#define BOARD_LED_OFF HIGH
#else // Raspberry Pi Pico 2
#define BOARD_LED_ON HIGH // Pico 2 onboard LED: active-high
#define BOARD_LED_OFF LOW
#endif
#define LED_BLINK_HALF_MS 50 // 50 ms on + 50 ms off = 100 ms period
#define LED_ACTIVITY_HOLD_MS 250 // keep blinking this long after the
                                 // last UART byte, so even a short
                                 // exchange shows as a few blinks

Adafruit_USBD_USBTMC usbTMC;

//--------------------------------------------------------------------+
// Serial settings (persisted in flash via EEPROM emulation)
//--------------------------------------------------------------------+

enum ParityMode : uint8_t { PAR_NONE = 0, PAR_EVEN = 1, PAR_ODD = 2 };

// Who receives an instrument reply (declared early: the Arduino
// builder generates function prototypes at the top of the file).
enum ReplyTarget : uint8_t { TGT_NONE = 0, TGT_USBTMC, TGT_CDC };

// Line terminator a message arrived with (also declared early, for
// the same prototype reason). Forwarding reproduces it exactly;
// TERM_NONE (no terminator, common over USBTMC) is sent as "\n".
enum TermKind : uint8_t { TERM_NONE, TERM_LF, TERM_CR, TERM_CRLF };

// A fully resolved UART configuration (also declared early, for the
// same prototype reason). The CONV settings fix the data bits at 8;
// the CDC line coding may carry 5-8 data bits.
struct UartCfg {
  uint32_t baud;
  uint8_t parity; // PAR_*
  uint8_t stop;   // 1 or 2
  uint8_t data;   // 5..8
};

struct SerialSettings {
  uint32_t baud = 9600;
  uint8_t parity = PAR_NONE;
  uint8_t stop = 1; // 1 or 2
  uint8_t log = 0;  // CDC debug logs: 0 = OFF (clean pass-through)
  // Which settings CDC-originated messages use on the UART:
  // 1 = LINE (the CDC line coding set by the host, default),
  // 0 = CONV (the CONVerter:SERial settings, like USBTMC traffic).
  uint8_t cdc_mode = 1;
};

#define CDC_MODE_CONV 0
#define CDC_MODE_LINE 1

static SerialSettings g_settings;
static char g_error[48] = "0,\"No error\"";

static bool logEnabled(void) { return g_settings.log != 0; }

#define SETTINGS_MAGIC 0x42524731u // "BRG1"
struct StoredSettings {
  uint32_t magic;
  SerialSettings s;
  uint32_t checksum;
};

static uint32_t settingsChecksum(const SerialSettings &s) {
  return SETTINGS_MAGIC ^ s.baud ^ ((uint32_t)s.parity << 8) ^
         ((uint32_t)s.stop << 16) ^ ((uint32_t)s.cdc_mode << 20) ^
         ((uint32_t)s.log << 24) ^ 0xA5A5A5A5u;
}

static void loadSettings(void) {
  EEPROM.begin(128);
  StoredSettings st;
  EEPROM.get(0, st);
  if (st.magic == SETTINGS_MAGIC &&
      st.checksum == settingsChecksum(st.s) && st.s.baud >= 300 &&
      st.s.baud <= 921600 && st.s.parity <= PAR_ODD &&
      (st.s.stop == 1 || st.s.stop == 2) && st.s.log <= 1 &&
      st.s.cdc_mode <= 1) {
    g_settings = st.s;
  }
}

static void saveSettings(void) {
  StoredSettings st;
  st.magic = SETTINGS_MAGIC;
  st.s = g_settings;
  st.checksum = settingsChecksum(st.s);
  EEPROM.put(0, st);
  EEPROM.commit();
}

static UartCfg convCfg(void) {
  UartCfg c;
  c.baud = g_settings.baud;
  c.parity = g_settings.parity;
  c.stop = g_settings.stop;
  c.data = 8;
  return c;
}

// The CDC line coding the host last set on the virtual serial port
// (SET_LINE_CODING). TinyUSB's power-on default is 115200 8N1, which is
// what this returns until the host application sets its own values.
static UartCfg cdcLineCfg(void) {
  cdc_line_coding_t lc;
  tud_cdc_get_line_coding(&lc);
  UartCfg c;
  c.baud = lc.bit_rate;
  switch (lc.parity) {
  case 1:
    c.parity = PAR_ODD;
    break;
  case 2:
    c.parity = PAR_EVEN;
    break;
  default: // 0 = none; 3/4 = mark/space, unsupported by this UART
    c.parity = PAR_NONE;
    break;
  }
  c.stop = (lc.stop_bits == 2) ? 2 : 1; // 1.5 stop bits -> 1
  c.data = (lc.data_bits >= 5 && lc.data_bits <= 8) ? lc.data_bits : 8;
  if (c.baud < 300 || c.baud > 921600) {
    c = convCfg(); // implausible host value: fall back to the CONV settings
  }
  return c;
}

// The configuration CDC-originated messages actually use.
static UartCfg cdcEffectiveCfg(void) {
  return (g_settings.cdc_mode == CDC_MODE_LINE) ? cdcLineCfg() : convCfg();
}

static bool cfgEqual(const UartCfg &a, const UartCfg &b) {
  return a.baud == b.baud && a.parity == b.parity && a.stop == b.stop &&
         a.data == b.data;
}

static uint16_t configValue(const UartCfg &c) {
  uint16_t v = (uint16_t)((uint16_t)(c.data - 5 + 1) << 8); // SERIAL_DATA_5..8
  switch (c.parity) {
  case PAR_EVEN:
    v |= 0x1; // SERIAL_PARITY_EVEN
    break;
  case PAR_ODD:
    v |= 0x2; // SERIAL_PARITY_ODD
    break;
  default:
    v |= 0x3; // SERIAL_PARITY_NONE
    break;
  }
  v |= (c.stop == 2) ? 0x30 : 0x10; // SERIAL_STOP_BIT_2 / _1
  return v;
}

// The configuration the UART is currently running with.
static UartCfg g_applied = {0, 0, 0, 0};

// (Re)initialise the UART only when the wanted configuration differs.
static void ensureSerial(const UartCfg &want) {
  if (!cfgEqual(want, g_applied)) {
    Serial1.end();
    Serial1.begin(want.baud, configValue(want));
    g_applied = want;
  }
}

static const char *parityName(uint8_t p) {
  switch (p) {
  case PAR_EVEN:
    return "EVEN";
  case PAR_ODD:
    return "ODD";
  default:
    return "NONE";
  }
}

static void applySerialSettings(void) {
  Serial1.end();
  UartCfg c = convCfg();
  Serial1.begin(c.baud, configValue(c));
  g_applied = c;
}

// Switch the UART to the configuration a message from 'target' needs:
// USBTMC traffic always uses the CONV settings; CDC traffic uses the
// CDC line coding in LINE mode, the CONV settings in CONV mode.
static void applyOriginConfig(ReplyTarget target) {
  UartCfg want = (target == TGT_CDC) ? cdcEffectiveCfg() : convCfg();
  if (!cfgEqual(want, g_applied)) {
    if (logEnabled()) {
      char line[64];
      snprintf(line, sizeof(line), "UART cfg: %lu,%s,%u,%u (%s)",
               (unsigned long)want.baud, parityName(want.parity), want.stop,
               want.data,
               (target == TGT_CDC && g_settings.cdc_mode == CDC_MODE_LINE)
                   ? "CDC line coding"
                   : "CONV");
      Serial.println(line);
    }
    ensureSerial(want);
  }
}

static void setLocalError(const char *msg) {
  strncpy(g_error, msg, sizeof(g_error) - 1);
  g_error[sizeof(g_error) - 1] = 0;
}

//--------------------------------------------------------------------+
// Small text helpers (case-insensitive SCPI-ish matching)
//--------------------------------------------------------------------+

static bool ciEq(const char *a, const char *b) {
  while (*a && *b) {
    if (tolower((uint8_t)*a++) != tolower((uint8_t)*b++)) {
      return false;
    }
  }
  return *a == *b;
}

static bool ciStartsWith(const char *s, const char *prefix) {
  while (*prefix) {
    if (tolower((uint8_t)*s++) != tolower((uint8_t)*prefix++)) {
      return false;
    }
  }
  return true;
}

// SCPI keyword match: token must equal the long form or the short form.
static bool kwMatch(const char *tok, const char *longForm,
                    const char *shortForm) {
  return ciEq(tok, longForm) || ciEq(tok, shortForm);
}

static void trimInPlace(char *s) {
  size_t n = strlen(s);
  while (n > 0 && (s[n - 1] == '\r' || s[n - 1] == '\n' ||
                   s[n - 1] == ' ' || s[n - 1] == '\t')) {
    s[--n] = 0;
  }
  char *p = s;
  while (*p == ' ' || *p == '\t') {
    p++;
  }
  if (p != s) {
    memmove(s, p, strlen(p) + 1);
  }
}

//--------------------------------------------------------------------+
// Local (CONVerter) command handling.
// Returns true if the message was a local command. If it produces a
// response, it is written to resp (with trailing '\n').
//--------------------------------------------------------------------+

static bool handleLocalCommand(const char *raw, char *resp,
                               size_t resp_size) {
  char cmd[160];
  strncpy(cmd, raw, sizeof(cmd) - 1);
  cmd[sizeof(cmd) - 1] = 0;
  trimInPlace(cmd);
  if (cmd[0] == 0) {
    return false;
  }

  // Root keyword: CONVerter (short CONV), followed by ':', '?' or end.
  const char *p = cmd;
  if (ciStartsWith(p, "CONVERTER")) {
    p += 9;
  } else if (ciStartsWith(p, "CONV")) {
    p += 4;
  } else {
    return false; // not ours - forward to the instrument
  }
  if (*p != ':' && *p != '?' && *p != 0) {
    return false; // e.g. "CONVEX..." belongs to the instrument
  }

  // "CONV?" / "CONVerter?" -> identity (handy discovery shortcut)
  if (*p == '?' || *p == 0) {
    snprintf(resp, resp_size, "%s\n", BRIDGE_IDN);
    return true;
  }
  p++; // skip ':'

  // Token 1
  char tok1[24];
  size_t i = 0;
  while (*p && *p != ':' && *p != '?' && *p != ' ' && i < sizeof(tok1) - 1) {
    tok1[i++] = *p++;
  }
  tok1[i] = 0;

  if (kwMatch(tok1, "IDN", "IDN") && *p == '?') {
    snprintf(resp, resp_size, "%s\n", BRIDGE_IDN);
    return true;
  }
  if (kwMatch(tok1, "ERROR", "ERR") && *p == '?') {
    snprintf(resp, resp_size, "%s\n", g_error);
    strcpy(g_error, "0,\"No error\"");
    return true;
  }

  if (kwMatch(tok1, "CDC", "CDC")) {
    // "CONV:CDC?" -> current log state
    if (*p == '?') {
      snprintf(resp, resp_size, "%s\n", logEnabled() ? "ON" : "OFF");
      return true;
    }
    if (*p != ':') {
      setLocalError("-113,\"Undefined header\"");
      return true;
    }
    p++; // skip ':'
    char tok2[24];
    i = 0;
    while (*p && *p != '?' && *p != ' ' && *p != ':' &&
           i < sizeof(tok2) - 1) {
      tok2[i++] = *p++;
    }
    tok2[i] = 0;
    bool is_query = (*p == '?');
    if (is_query) {
      p++;
    }
    while (*p == ' ') {
      p++;
    }
    if (kwMatch(tok2, "SERIAL", "SER")) {
      if (is_query || *p == 0) {
        // "CONV:CDC:SER?" -> the settings CDC-originated messages
        // actually use, resolved (mode + values).
        UartCfg c = cdcEffectiveCfg();
        if (c.data == 8) {
          snprintf(resp, resp_size, "%lu,%s,%u\n", (unsigned long)c.baud,
                   parityName(c.parity), c.stop);
        } else {
          snprintf(resp, resp_size, "%lu,%s,%u,%u\n", (unsigned long)c.baud,
                   parityName(c.parity), c.stop, c.data);
        }
        return true;
      }
      if (*p != ':') {
        setLocalError("-113,\"Undefined header\"");
        return true;
      }
      p++; // skip ':'
      char tok3[24];
      i = 0;
      while (*p && *p != '?' && *p != ' ' && i < sizeof(tok3) - 1) {
        tok3[i++] = *p++;
      }
      tok3[i] = 0;
      bool q3 = (*p == '?');
      if (q3) {
        p++;
      }
      while (*p == ' ') {
        p++;
      }
      if (kwMatch(tok3, "MODE", "MODE")) {
        if (q3) {
          snprintf(resp, resp_size, "%s\n",
                   (g_settings.cdc_mode == CDC_MODE_LINE) ? "LINE" : "CONV");
          return true;
        }
        if (ciEq(p, "LINE")) {
          g_settings.cdc_mode = CDC_MODE_LINE;
        } else if (ciEq(p, "CONV")) {
          g_settings.cdc_mode = CDC_MODE_CONV;
        } else {
          setLocalError("-224,\"Illegal parameter value\"");
          return true;
        }
        saveSettings();
        return true;
      }
      setLocalError("-113,\"Undefined header\"");
      return true;
    }
    if (kwMatch(tok2, "LOG", "LOG")) {
      if (is_query) {
        snprintf(resp, resp_size, "%s\n", logEnabled() ? "ON" : "OFF");
        return true;
      }
      if (ciEq(p, "ON") || ciEq(p, "1")) {
        g_settings.log = 1;
      } else if (ciEq(p, "OFF") || ciEq(p, "0")) {
        g_settings.log = 0;
      } else {
        setLocalError("-224,\"Illegal parameter value\"");
        return true;
      }
      saveSettings();
      return true;
    }
    setLocalError("-113,\"Undefined header\"");
    return true;
  }

  if (!kwMatch(tok1, "SERIAL", "SER")) {
    setLocalError("-113,\"Undefined header\"");
    return true;
  }

  // "CONV:SER?" -> one-line summary of all settings
  if (*p == '?') {
    snprintf(resp, resp_size, "%lu,%s,%u\n", (unsigned long)g_settings.baud,
             parityName(g_settings.parity), g_settings.stop);
    return true;
  }
  if (*p != ':') {
    setLocalError("-113,\"Undefined header\"");
    return true;
  }
  p++; // skip ':'

  // Token 2
  char tok2[24];
  i = 0;
  while (*p && *p != '?' && *p != ' ' && i < sizeof(tok2) - 1) {
    tok2[i++] = *p++;
  }
  tok2[i] = 0;
  bool is_query = (*p == '?');
  if (is_query) {
    p++;
  }
  while (*p == ' ') {
    p++;
  }
  const char *arg = p; // may be ""

  if (kwMatch(tok2, "BAUDRATE", "BAUD")) {
    if (is_query) {
      snprintf(resp, resp_size, "%lu\n", (unsigned long)g_settings.baud);
      return true;
    }
    long v = strtol(arg, nullptr, 10);
    if (v < 300 || v > 921600) {
      setLocalError("-224,\"Illegal parameter value\"");
      return true;
    }
    g_settings.baud = (uint32_t)v;
    applySerialSettings();
    saveSettings();
    return true;
  }

  if (kwMatch(tok2, "PARITY", "PAR")) {
    if (is_query) {
      snprintf(resp, resp_size, "%s\n", parityName(g_settings.parity));
      return true;
    }
    if (ciEq(arg, "NONE") || ciEq(arg, "N")) {
      g_settings.parity = PAR_NONE;
    } else if (ciEq(arg, "EVEN") || ciEq(arg, "E")) {
      g_settings.parity = PAR_EVEN;
    } else if (ciEq(arg, "ODD") || ciEq(arg, "O")) {
      g_settings.parity = PAR_ODD;
    } else {
      setLocalError("-224,\"Illegal parameter value\"");
      return true;
    }
    applySerialSettings();
    saveSettings();
    return true;
  }

  if (kwMatch(tok2, "STOPBITS", "STOP")) {
    if (is_query) {
      snprintf(resp, resp_size, "%u\n", g_settings.stop);
      return true;
    }
    long v = strtol(arg, nullptr, 10);
    if (v != 1 && v != 2) {
      setLocalError("-224,\"Illegal parameter value\"");
      return true;
    }
    g_settings.stop = (uint8_t)v;
    applySerialSettings();
    saveSettings();
    return true;
  }

  setLocalError("-113,\"Undefined header\"");
  return true;
}

//--------------------------------------------------------------------+
// Bridge state machine
//--------------------------------------------------------------------+

static bool g_waiting = false;       // a query is in flight on the UART
static ReplyTarget g_target = TGT_NONE; // who gets the reply
static TermKind g_query_term = TERM_NONE; // terminator the in-flight
                                          // query arrived with; a reply
                                          // to a USBTMC query is
                                          // terminated the same way
static bool g_reply_stream = false;  // the in-flight CDC reply is
                                     // echoed to the CDC port byte by
                                     // byte as it arrives (decided when
                                     // the query starts; LOG OFF only)
static uint32_t g_led_last_activity = 0; // last UART TX/RX time (ms)
static void ledActivity(uint32_t now) { g_led_last_activity = now; }
static bool g_maybe_reply = false;   // the in-flight wait belongs to a
                                     // send-only USBTMC command: a reply
                                     // is optional and is only accepted
                                     // if it starts within the window
static char g_reply[UART_BUF_SIZE];
static size_t g_reply_len = 0;
static uint32_t g_query_start = 0;
static uint32_t g_last_rx = 0;

// One-slot queue for a message that arrives while another query is
// in flight; forwarded once the in-flight reply has been delivered.
static bool g_pending_valid = false;
static ReplyTarget g_pending_target = TGT_NONE;
static char g_pending_msg[256];
static TermKind g_pending_term = TERM_NONE;

// True while a USBTMC command has been consumed but not yet
// completed (query in flight or queued). The USBTMC layer keeps
// reporting that command as "ready" until it is answered or
// discarded, so the bridge task must not read it again meanwhile.
static bool g_tmc_cmd_open = false;

// True while a CDC line is being streamed byte-by-byte to the UART
// (see serialConsoleTask). The UART is owned by that line until its
// terminator, so other messages must queue meanwhile.
static bool g_cdc_streaming = false;

static void dispatchPending(void);

// Line received from the instrument while nobody asked. With LOG
// OFF it is streamed to the CDC port as it arrives; this buffer is
// only for the annotated LOG ON view.
static char g_stray[UART_BUF_SIZE];
static size_t g_stray_len = 0;

static void finishReply(void) {
  // For a USBTMC reply, g_reply holds the payload without terminator
  // and is terminated the same way the query was (TERM_NONE gets
  // '\n'). For a CDC reply, g_reply holds the reply exactly as
  // received, terminator included, and is passed through as-is.
  if (g_target == TGT_USBTMC) {
    char out[UART_BUF_SIZE + 4];
    size_t n = g_reply_len;
    if (n > UART_BUF_SIZE) {
      n = UART_BUF_SIZE;
    }
    memcpy(out, g_reply, n);
    if (g_query_term == TERM_CRLF) {
      out[n++] = '\r';
      out[n++] = '\n';
    } else if (g_query_term == TERM_CR) {
      out[n++] = '\r';
    } else {
      out[n++] = '\n';
    }
    out[n] = 0;
    usbtmcSendResponse(out);
  } else if (g_target == TGT_CDC) {
    if (g_reply_stream) {
      // Already echoed byte-by-byte as it arrived; nothing to add.
    } else if (logEnabled()) {
      Serial.print("UART RX: ");
      Serial.write((const uint8_t *)g_reply, g_reply_len);
      Serial.println();
    } else {
      // Through-pass: the reply exactly as received from the
      // instrument, terminator included; nothing added or stripped.
      Serial.write((const uint8_t *)g_reply, g_reply_len);
    }
  }
  if (g_target == TGT_USBTMC) {
    g_tmc_cmd_open = false;
  }
  g_waiting = false;
  g_maybe_reply = false;
  g_reply_stream = false;
  g_target = TGT_NONE;
  g_reply_len = 0;
  dispatchPending();
}

static void abandonReply(const char *why) {
  if (logEnabled()) {
    Serial.print("Bridge: reply abandoned (");
    Serial.print(why);
    Serial.println(")");
  }
  if (g_target == TGT_USBTMC) {
    // Nothing can be delivered; drop the pending USBTMC command so the
    // host side simply times out on its read.
    usbtmcDiscardCommand();
    g_tmc_cmd_open = false;
  }
  g_waiting = false;
  g_maybe_reply = false;
  g_reply_stream = false;
  g_target = TGT_NONE;
  g_reply_len = 0;
  dispatchPending();
}

// Forward one message (already stripped of CR/LF) to the instrument.
// Terminator at the end of a received message (before any trim).
static TermKind detectTerminator(const char *s) {
  size_t n = strlen(s);
  if (n == 0) {
    return TERM_NONE;
  }
  if (s[n - 1] == '\n') {
    return (n >= 2 && s[n - 2] == '\r') ? TERM_CRLF : TERM_LF;
  }
  if (s[n - 1] == '\r') {
    return TERM_CR;
  }
  return TERM_NONE;
}

static void writeTerminator(TermKind t) {
  switch (t) {
    case TERM_LF:
    case TERM_NONE:
      Serial1.print('\n');
      break;
    case TERM_CR:
      Serial1.print('\r');
      break;
    case TERM_CRLF:
    default:
      Serial1.print("\r\n");
      break;
  }
}

static void forwardToInstrument(const char *msg, ReplyTarget target,
                                TermKind term) {
  bool is_query = (strchr(msg, '?') != nullptr);
  applyOriginConfig(target);
  Serial1.print(msg);
  writeTerminator(term);
  Serial1.flush();
  ledActivity(millis());
  if (logEnabled()) {
    Serial.print("UART TX: ");
    Serial.println(msg);
  }
  if (is_query) {
    g_waiting = true;
    g_maybe_reply = false;
    g_target = target;
    g_query_term = term;
    g_reply_stream = (target == TGT_CDC && !logEnabled());
    g_reply_len = 0;
    g_query_start = millis();
    g_last_rx = g_query_start;
  } else if (target == TGT_USBTMC) {
    // Send-only USBTMC command. Proprietary instruments also answer
    // commands that carry no '?' (their query form), so hold the
    // route briefly: a reply that starts within USBTMC_REPLY_WINDOW_MS
    // is collected and returned to USBTMC (see uartTask()); if
    // nothing arrives, the command completes silently, exactly like
    // a plain send-only message before.
    g_waiting = true;
    g_maybe_reply = true;
    g_target = target;
    g_query_term = term;
    g_reply_stream = false;
    g_reply_len = 0;
    g_query_start = millis();
    g_last_rx = g_query_start;
  }
}

// Submit a message for forwarding: immediately if the instrument is
// idle, otherwise into the one-slot queue.
static void submitForward(const char *msg, ReplyTarget target,
                          TermKind term) {
  if ((!g_waiting || (target == TGT_CDC && g_target == TGT_CDC)) &&
      !g_cdc_streaming) {
    // Idle, or the in-flight query belongs to the CDC channel and so
    // does this message: the route is already CDC's, so it goes now
    // (a query re-arms the reply wait in forwardToInstrument()).
    forwardToInstrument(msg, target, term);
    return;
  }
  if (!g_pending_valid) {
    strncpy(g_pending_msg, msg, sizeof(g_pending_msg) - 1);
    g_pending_msg[sizeof(g_pending_msg) - 1] = 0;
    g_pending_target = target;
    g_pending_term = term;
    g_pending_valid = true;
    if (logEnabled()) {
      Serial.println("Bridge: queued behind in-flight query");
    }
    return;
  }
  if (logEnabled()) {
    Serial.println("Bridge: queue full, dropping command");
  }
  if (target == TGT_USBTMC) {
    usbtmcDiscardCommand();
    g_tmc_cmd_open = false;
  }
}

static void dispatchPending(void) {
  if (!g_pending_valid || g_waiting || g_cdc_streaming) {
    return;
  }
  char msg[256];
  ReplyTarget target = g_pending_target;
  TermKind term = g_pending_term;
  strncpy(msg, g_pending_msg, sizeof(msg) - 1);
  msg[sizeof(msg) - 1] = 0;
  g_pending_valid = false;
  g_pending_target = TGT_NONE;
  forwardToInstrument(msg, target, term);
}

// Normalise the tail of a collected USBTMC reply: drop one trailing
// '\n' and any trailing '\r'. finishReply() re-terminates the reply
// the way the command was terminated; line breaks inside the reply
// are kept.
static void stripTmcReplyTail(void) {
  if (g_reply_len > 0 && g_reply[g_reply_len - 1] == '\n') {
    g_reply_len--;
  }
  while (g_reply_len > 0 && g_reply[g_reply_len - 1] == '\r') {
    g_reply_len--;
  }
}

static void uartTask(void) {
  while (Serial1.available()) {
    char c = (char)Serial1.read();
    ledActivity(millis());
    if (g_waiting) {
      g_last_rx = millis();
      if (g_reply_stream) {
        Serial.write((uint8_t)c); // CDC reply, echoed as it arrives
      }
      if (c == '\n' && g_target == TGT_CDC) {
        // A reply to the CDC channel ends at '\n' and is passed
        // through with its terminator: keep the '\n' (a '\r' before
        // it is already in the buffer).
        if (g_reply_len < sizeof(g_reply)) {
          g_reply[g_reply_len++] = c;
        }
        finishReply();
      } else if (g_reply_len < sizeof(g_reply)) {
        // A USBTMC reply is collected whole: '\n' is ordinary data
        // here (proprietary replies may span several lines); the
        // no-data gap in the check below ends the reply.
        g_reply[g_reply_len++] = c;
      }
      // overflow bytes are dropped; the reply is truncated
    } else if (logEnabled()) {
      // Unsolicited data, debug view: collect a line and show it
      // annotated, so the log stays readable.
      if (c == '\n') {
        while (g_stray_len > 0 && g_stray[g_stray_len - 1] == '\r') {
          g_stray_len--;
        }
        Serial.print("UART (unsolicited): ");
        Serial.write((const uint8_t *)g_stray, g_stray_len);
        Serial.println();
        g_stray_len = 0;
      } else if (g_stray_len < sizeof(g_stray)) {
        g_stray[g_stray_len++] = c;
      }
    } else {
      // Unsolicited data with LOG OFF: stream it straight to the
      // CDC port as it arrives. Together with the streaming send
      // direction, the CDC port then also works as a plain
      // USB-serial receive channel whenever no reply is awaited.
      Serial.write((uint8_t)c);
    }
  }

  if (g_waiting) {
    uint32_t now = millis();
    uint32_t gap = (g_target == TGT_USBTMC) ? USBTMC_REPLY_GAP_MS
                                            : REPLY_GAP_MS;
    if (g_reply_len > 0 && (now - g_last_rx) >= gap) {
      // The instrument has gone quiet: deliver what we have. A
      // USBTMC reply is re-terminated by finishReply(), so drop its
      // trailing terminator here; a CDC reply is passed through
      // exactly as received.
      if (g_target == TGT_USBTMC) {
        stripTmcReplyTail();
      }
      finishReply();
    } else if (g_maybe_reply && g_reply_len == 0 &&
               (now - g_query_start) >= USBTMC_REPLY_WINDOW_MS) {
      // No reply to the send-only USBTMC command within the window:
      // complete it silently (nothing is sent back) and free the
      // route. Later instrument data is unsolicited again.
      if (logEnabled()) {
        Serial.println("Bridge: no reply to send-only command");
      }
      usbtmcDiscardCommand();
      g_tmc_cmd_open = false;
      g_waiting = false;
      g_maybe_reply = false;
      g_target = TGT_NONE;
      dispatchPending();
    } else if ((now - g_query_start) >= REPLY_TIMEOUT_MS) {
      if (g_reply_len > 0) {
        if (g_target == TGT_USBTMC) {
          stripTmcReplyTail();
        }
        finishReply();
      } else {
        abandonReply("timeout, no data");
      }
    }
  }
}

//--------------------------------------------------------------------+
// USBTMC side
//--------------------------------------------------------------------+

static void usbtmcBridgeTask(void) {
  if (g_tmc_cmd_open) {
    // A consumed command is still being served (query in flight or
    // queued); the layer keeps it "ready" until it completes.
    return;
  }
  if (!usbtmcCommandReady()) {
    return;
  }
  const char *raw = usbtmcCommand();
  if (logEnabled()) {
    Serial.print("USBTMC RX: ");
    Serial.println(raw);
  }

  char resp[160];
  resp[0] = 0;
  if (handleLocalCommand(raw, resp, sizeof(resp))) {
    if (resp[0]) {
      usbtmcSendResponse(resp);
    } else {
      usbtmcDiscardCommand();
    }
    return;
  }

  char msg[256];
  strncpy(msg, raw, sizeof(msg) - 1);
  msg[sizeof(msg) - 1] = 0;
  TermKind term = detectTerminator(msg);
  trimInPlace(msg);
  if (msg[0] == 0) {
    usbtmcDiscardCommand();
    return;
  }
  g_tmc_cmd_open = true; // cleared when the command completes
  submitForward(msg, TGT_USBTMC, term);
}

//--------------------------------------------------------------------+
// CDC channel: CONV commands work here too; anything else goes to
// the instrument and its reply returns on this port.
//
// Unlike the USBTMC side (whole messages by protocol), CDC input is
// sent on as it arrives ("streaming"), with one exception: while the
// characters typed so far could still become a CONVerter command,
// they are held back. The moment they can no longer match any local
// command header, the held characters are flushed to the UART and
// the rest of the line streams byte-by-byte. A line that does match
// a local header is judged as a whole: the header (up to the first
// space) decides, the argument after the space is free input that
// is collected until the terminator and judged by the parser.
// If the instrument is busy (a query in flight) when a line stops
// matching, the line falls back to being buffered whole and is
// forwarded when the instrument frees up.
//--------------------------------------------------------------------+

// Local command headers, without the CONV/CONVERTER root: the part
// after "ROOT:". A typed line is held while it is a prefix of one of
// these (or of a settable header below plus its argument).
static const char *const kSubHeaders[] = {
    "IDN?",     "ERR?",       "ERROR?",
    "SER?",     "SERIAL?",
    "SER:BAUD", "SER:BAUDRATE", "SERIAL:BAUD", "SERIAL:BAUDRATE",
    "SER:PAR",  "SER:PARITY",   "SERIAL:PAR",  "SERIAL:PARITY",
    "SER:STOP", "SER:STOPBITS", "SERIAL:STOP", "SERIAL:STOPBITS",
    "CDC?",
    "CDC:LOG",
    "CDC:SER?",    "CDC:SERIAL?",
    "CDC:SER:MODE", "CDC:SERIAL:MODE",
};

// Headers that take a free-form argument after a space.
static const char *const kSettableSubs[] = {
    "SER:BAUD",   "SER:BAUDRATE",   "SERIAL:BAUD",   "SERIAL:BAUDRATE",
    "SER:PAR",    "SER:PARITY",     "SERIAL:PAR",    "SERIAL:PARITY",
    "SER:STOP",   "SER:STOPBITS",   "SERIAL:STOP",   "SERIAL:STOPBITS",
    "CDC:LOG",
    "CDC:SER:MODE", "CDC:SERIAL:MODE",
};

// Complete query headers (including the trailing '?').
static const char *const kQuerySubs[] = {
    "IDN?",   "ERR?",        "ERROR?",     "SER?",     "SERIAL?",
    "CDC?",   "CDC:LOG?",    "CDC:SER?",   "CDC:SERIAL?",
    "CDC:SER:MODE?", "CDC:SERIAL:MODE?",
};

// True when buf[0..len) is a case-insensitive prefix of cand.
static bool ciIsPrefix(const char *buf, size_t len, const char *cand) {
  if (len > strlen(cand)) {
    return false;
  }
  for (size_t i = 0; i < len; i++) {
    if (tolower((uint8_t)buf[i]) != tolower((uint8_t)cand[i])) {
      return false;
    }
  }
  return true;
}

// Length of the local root (4 for CONV, 9 for CONVERTER) when buf
// starts with a complete root followed by ':' or '?'; else 0.
static size_t localRootLen(const char *buf) {
  size_t len = strlen(buf);
  if (len > 9 && ciStartsWith(buf, "CONVERTER") &&
      (buf[9] == ':' || buf[9] == '?')) {
    return 9;
  }
  if (len > 4 && ciStartsWith(buf, "CONV") &&
      (buf[4] == ':' || buf[4] == '?')) {
    return 4;
  }
  return 0;
}

// True while the typed text could still become a local command.
static bool isLocalPrefix(const char *buf) {
  size_t len = strlen(buf);
  if (len == 0) {
    return true;
  }
  if (ciIsPrefix(buf, len, "CONVERTER")) {
    return true; // still inside the root word (covers "CONV" too)
  }
  size_t rl = localRootLen(buf);
  if (rl == 0) {
    return false;
  }
  const char *rest = buf + rl;
  if (*rest == '?') {
    return rest[1] == 0; // bare "CONV?" / "CONVERTER?"
  }
  const char *sub = rest + 1; // skip ':'
  if (*sub == 0) {
    return true; // just typed the ':'
  }
  size_t sn = strlen(sub);
  for (size_t i = 0; i < sizeof(kSubHeaders) / sizeof(kSubHeaders[0]); i++) {
    if (ciIsPrefix(sub, sn, kSubHeaders[i])) {
      return true;
    }
  }
  return false;
}

// True when buf (a header without its argument) takes an argument.
static bool isSettableHeader(const char *buf) {
  size_t rl = localRootLen(buf);
  if (rl == 0 || buf[rl] != ':') {
    return false;
  }
  const char *sub = buf + rl + 1;
  for (size_t i = 0; i < sizeof(kSettableSubs) / sizeof(kSettableSubs[0]);
       i++) {
    if (ciEq(sub, kSettableSubs[i])) {
      return true;
    }
  }
  return false;
}

// True when buf (including the trailing '?') is a complete local
// query header.
static bool isQueryHeader(const char *buf) {
  size_t rl = localRootLen(buf);
  if (rl == 0) {
    return false;
  }
  const char *rest = buf + rl;
  if (rest[0] == '?' && rest[1] == 0) {
    return true; // bare "CONV?" / "CONVERTER?"
  }
  if (*rest != ':') {
    return false;
  }
  const char *sub = rest + 1;
  for (size_t i = 0; i < sizeof(kQuerySubs) / sizeof(kQuerySubs[0]); i++) {
    if (ciEq(sub, kQuerySubs[i])) {
      return true;
    }
  }
  // Settable headers double as queries with a trailing '?'.
  size_t sn = strlen(sub);
  if (sn > 1 && sub[sn - 1] == '?') {
    char tmp[32];
    if (sn - 1 < sizeof(tmp)) {
      memcpy(tmp, sub, sn - 1);
      tmp[sn - 1] = 0;
      for (size_t i = 0;
           i < sizeof(kSettableSubs) / sizeof(kSettableSubs[0]); i++) {
        if (ciEq(tmp, kSettableSubs[i])) {
          return true;
        }
      }
    }
  }
  return false;
}

// Judge one completed CDC line: a local command if the parser claims
// it (unless the line was already decided to be instrument traffic),
// otherwise forward it to the instrument.
static void cdcFinishLine(char *line, bool decided_forward, TermKind term) {
  char resp[160];
  resp[0] = 0;
  if (!decided_forward && handleLocalCommand(line, resp, sizeof(resp))) {
    if (resp[0]) {
      Serial.print(resp);
    } else if (logEnabled()) {
      Serial.println("(ok)");
    }
    return;
  }
  char msg[256];
  strncpy(msg, line, sizeof(msg) - 1);
  msg[sizeof(msg) - 1] = 0;
  trimInPlace(msg);
  if (msg[0]) {
    bool queued = g_waiting;
    submitForward(msg, TGT_CDC, term);
    if (logEnabled() && !strchr(msg, '?')) {
      Serial.println(queued ? "(queued, send-only)"
                            : "(sent, no reply expected)");
    }
  }
}

enum CdcLineState : uint8_t { CDC_WATCH, CDC_ARG, CDC_STREAM };

static void serialConsoleTask(void) {
  static char line[256];
  static size_t len = 0;
  static CdcLineState state = CDC_WATCH;
  static bool query_determined = false; // a '?' completed a local query
  static bool decided_forward = false;  // mismatch while busy: the
                                        // whole line goes to the UART
  static bool stream_query = false;     // streamed line contains '?'
  static bool stream_cr_pending = false; // a streamed line ended with
                                         // '\r': a '\n' right after it
                                         // is the terminator's 2nd half

  while (Serial.available()) {
    char c = (char)Serial.read();

    if (stream_cr_pending) {
      stream_cr_pending = false;
      if (c == '\n') {
        // Second half of a streamed "\r\n": pass it on as well, so
        // the instrument sees the terminator exactly as typed.
        Serial1.write((uint8_t)'\n');
        ledActivity(millis());
        continue;
      }
    }

    if (state == CDC_STREAM) {
      Serial1.write((uint8_t)c);
      ledActivity(millis());
      if (c == '?') {
        stream_query = true;
      }
      if (c == '\n' || c == '\r') {
        bool was_query = stream_query;
        stream_query = false;
        g_cdc_streaming = false;
        state = CDC_WATCH;
        if (c == '\r') {
          stream_cr_pending = true;
        }
        if (was_query) {
          // The instrument now owes us a reply on this channel.
          g_waiting = true;
          g_target = TGT_CDC;
          g_reply_stream = !logEnabled();
          g_reply_len = 0;
          g_query_start = millis();
          g_last_rx = g_query_start;
        } else {
          dispatchPending();
        }
      }
      continue;
    }

    if (c == '\n' || c == '\r') {
      if (len > 0) {
        TermKind term = TERM_LF;
        if (c == '\r') {
          term = TERM_CR;
          if (Serial.available() > 0 && Serial.peek() == '\n') {
            Serial.read(); // the '\n' of "\r\n" belongs to the
                           // terminator, not to the next line
            term = TERM_CRLF;
          }
        }
        line[len] = 0;
        cdcFinishLine(line, decided_forward, term);
      }
      len = 0;
      state = CDC_WATCH;
      query_determined = false;
      decided_forward = false;
      continue;
    }

    if (state == CDC_ARG) {
      // Free input (an argument, or a line being buffered while the
      // instrument is busy): collect until the terminator.
      if (len < sizeof(line) - 1) {
        line[len++] = c;
      }
      continue;
    }

    // CDC_WATCH: the header region, before the first space.
    if (query_determined) {
      // Trailing characters after a query '?': the parser ignores
      // them; just hold them until the terminator.
      if (len < sizeof(line) - 1) {
        line[len++] = c;
      }
      continue;
    }

    if (len < sizeof(line) - 1) {
      line[len++] = c;
    }
    line[len] = 0;
    bool mismatch = false;
    if (c == '?') {
      if (isQueryHeader(line)) {
        query_determined = true;
      } else {
        mismatch = true;
      }
    } else if (c == ' ') {
      line[len - 1] = 0; // judge the header without the space
      bool settable = isSettableHeader(line);
      line[len - 1] = ' ';
      if (settable) {
        state = CDC_ARG;
      } else {
        mismatch = true;
      }
    } else if (!isLocalPrefix(line)) {
      mismatch = true;
    }

    if (mismatch) {
      if (!g_waiting || g_target == TGT_CDC) {
        // Flush what was held; the rest of the line streams as typed.
        // Streaming is also allowed while a CDC query is in flight
        // ("TMC block mode": the route already belongs to CDC, so
        // typed data passes straight through and the reply keeps
        // flowing back to CDC; USBTMC stays blocked until the reply
        // completes. A queued USBTMC command simply waits behind
        // the stream, as it does behind any CDC stream.)
        applyOriginConfig(TGT_CDC);
        if (logEnabled()) {
          Serial.println("UART TX (stream)");
        }
        stream_query = (strchr(line, '?') != nullptr);
        for (size_t i = 0; i < len; i++) {
          Serial1.write((uint8_t)line[i]);
        }
        ledActivity(millis());
        len = 0;
        g_cdc_streaming = true;
        state = CDC_STREAM;
      } else {
        // Busy: cannot stream now, so buffer the whole line and
        // forward it when the instrument frees up.
        decided_forward = true;
        state = CDC_ARG;
      }
    }
  }
}

//--------------------------------------------------------------------+
// Setup / loop
//--------------------------------------------------------------------+

static void ledPulseTask(void) {
  // The USBTMC indicator pulse is not used: the onboard LED is the
  // serial activity indicator. Consume the request so it does not
  // latch inside the USBTMC class.
  (void)usbtmcIndicatorPulseRequested();
  uint32_t now = millis();
  bool active = (now - g_led_last_activity) < LED_ACTIVITY_HOLD_MS;
  bool on = !active || ((now / LED_BLINK_HALF_MS) % 2 == 0);
  digitalWrite(LED_BUILTIN, on ? BOARD_LED_ON : BOARD_LED_OFF);
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, BOARD_LED_ON); // idle: on
  g_led_last_activity = millis() - LED_ACTIVITY_HOLD_MS;

  loadSettings();
  applySerialSettings();

  if (!TinyUSBDevice.isInitialized()) {
    TinyUSBDevice.begin(0);
  }
  // Present device class 0 instead of the IAD class EF/02/01
  // that TinyUSBDevice.begin() sets: NI-VISA does not enumerate
  // the USBTMC function of a device presenting EF/02/01 (the
  // same cause found on the USBCDC bridge 2026-12-03; Keysight's
  // stack accepts either class). The interface order stays CDC
  // first / USBTMC at interface 2. Serial.end() clears the
  // configuration (device class back to 0) and resets the CDC
  // instance; the Serial.begin() here re-registers the CDC at
  // interfaces 0/1, ahead of the TMC added by usbTMC.begin().
  Serial.end();
  Serial.begin(115200);
  TinyUSBDevice.setID(0xCAFE, 0x4022);
  TinyUSBDevice.setManufacturerDescriptor("AmagasaLaboratory");
  TinyUSBDevice.setProductDescriptor("USBTMC Serial Bridge");

  usbTMC.begin();

  if (TinyUSBDevice.mounted()) {
    TinyUSBDevice.detach();
    delay(10);
    TinyUSBDevice.attach();
  }

  Serial.begin(115200);
  uint32_t start = millis();
  while (!Serial && (millis() - start) < 2000) {
    // wait a bit for the debug console, but don't block forever
  }
  if (logEnabled()) {
    Serial.println();
    Serial.println("USBTMC Serial Bridge started");
    Serial.print("UART (Serial1, GP0/GP1): ");
    Serial.print((unsigned long)g_settings.baud);
    Serial.print(" baud, 8 data, parity=");
    Serial.print(parityName(g_settings.parity));
    Serial.print(", stop=");
    Serial.println(g_settings.stop);
    Serial.println("Local commands: CONV:SER:BAUD? / PAR? / STOP? / "
                   "CONV:SER? / CONV:CDC:LOG? / CONV:IDN?");
    Serial.println("Any other line typed here is forwarded to the "
                   "instrument.");
  }
}

void loop() {
  usbtmcTask();
  usbtmcBridgeTask();

  if (usbtmcTriggerReceived()) {
    if (logEnabled()) {
      Serial.println("USBTMC: *TRG received, forwarding to UART");
    }
    if (!g_waiting && !g_cdc_streaming) {
      ensureSerial(convCfg()); // *TRG is USBTMC traffic: CONV settings
      Serial1.print("*TRG\n");
      ledActivity(millis());
    }
  }

  uartTask();
  ledPulseTask();
  serialConsoleTask();
}
