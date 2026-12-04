// Adafruit_USBD_USBTMC - see Adafruit_USBD_USBTMC.h / usbtmc_app.h
//
// The application logic here follows TinyUSB's official
// examples/device/usbtmc (usbtmc_app.c), simplified: no artificial
// response delay, and the command is handed to the sketch through the
// API in usbtmc_app.h instead of being parsed inside the callbacks.

#include "Adafruit_USBD_USBTMC.h"
#include "usbtmc_app.h"

#include <string.h>

#if !CFG_TUD_USBTMC
#error "CFG_TUD_USBTMC is 0, so the TinyUSB USBTMC driver is not built. \
Patch tusb_config_rp2040.h as described in README.md (add \
'#define CFG_TUD_USBTMC 1'), then rebuild."
#endif

extern "C" {
#include "class/usbtmc/usbtmc.h"
#include "class/usbtmc/usbtmc_device.h"
}

//--------------------------------------------------------------------+
// Interface descriptor
//--------------------------------------------------------------------+

bool Adafruit_USBD_USBTMC::begin(void) {
  if (_begun) {
    return true;
  }
  // Must be set before addInterface(): addInterface() immediately
  // asks for the descriptor, which embeds this string index.
  setStringDescriptor("USBTMC");
  if (!TinyUSBDevice.addInterface(*this)) {
    return false;
  }
  _begun = true;
  return true;
}

uint16_t Adafruit_USBD_USBTMC::getInterfaceDescriptor(
    uint8_t itfnum_deprecated, uint8_t *buf, uint16_t bufsize) {
  (void)itfnum_deprecated;

  uint8_t itfnum = 0;
  uint8_t ep_out = 0;
  uint8_t ep_in = 0;
  uint8_t ep_int = 0;

  // buf == NULL is the length-only query: do not allocate anything.
  if (buf) {
    // CDC Serial was added first (interfaces 0+1, endpoints
    // 0x81/0x82 IN and 0x01 OUT), so this allocates interface 2 and
    // endpoints 0x02 OUT / 0x83 IN / 0x84 IN on a normal build.
    itfnum = TinyUSBDevice.allocInterface(1);
    ep_out = TinyUSBDevice.allocEndpoint(TUSB_DIR_OUT);
    ep_in = TinyUSBDevice.allocEndpoint(TUSB_DIR_IN);
#if CFG_TUD_USBTMC_ENABLE_INT_EP
    ep_int = TinyUSBDevice.allocEndpoint(TUSB_DIR_IN);
#endif
  }

#if CFG_TUD_USBTMC_ENABLE_INT_EP
  uint8_t const desc[] = {
      TUD_USBTMC_IF_DESCRIPTOR(itfnum, 3, _strid, TUD_USBTMC_PROTOCOL_USB488),
      TUD_USBTMC_BULK_DESCRIPTORS(ep_out, ep_in, 64),
      TUD_USBTMC_INT_DESCRIPTOR(ep_int, 8, 16)};
#else
  uint8_t const desc[] = {
      TUD_USBTMC_IF_DESCRIPTOR(itfnum, 2, _strid, TUD_USBTMC_PROTOCOL_USB488),
      TUD_USBTMC_BULK_DESCRIPTORS(ep_out, ep_in, 64)};
#endif

  uint16_t const len = sizeof(desc);
  if (buf) {
    if (bufsize < len) {
      return 0;
    }
    memcpy(buf, desc, len);
  }
  return len;
}

//--------------------------------------------------------------------+
// Command / response state shared between callbacks and the sketch
//--------------------------------------------------------------------+

#define IEEE4882_STB_MAV 0x10u // Message AVailable
#define IEEE4882_STB_SRQ 0x40u // Service ReQuest

static char cmd_buf[256];
static volatile size_t cmd_len = 0;
static volatile bool cmd_ready = false;

static char resp_buf[512];
static size_t resp_len = 0;
static size_t resp_sent = 0;
static volatile bool resp_ready = false;

// Set by msgBulkIn_request_cb when the host asks for a response.
static volatile bool bulk_in_requested = false;
static volatile uint32_t bulk_in_req_size = 0;

static volatile uint8_t stb_status = 0;
static volatile bool trigger_flag = false;
static volatile bool pulse_flag = false;

static void response_reset(void) {
  resp_ready = false;
  resp_len = 0;
  resp_sent = 0;
  bulk_in_requested = false;
  stb_status &= (uint8_t)~IEEE4882_STB_MAV;
}

// Send the next (usually only) chunk of the pending response if the
// host has an outstanding DEV_DEP_MSG_IN request.
static void try_send_response(void) {
  if (!resp_ready || !bulk_in_requested) {
    return;
  }
  size_t remain = resp_len - resp_sent;
  size_t chunk = remain < bulk_in_req_size ? remain : bulk_in_req_size;
  bool last = (resp_sent + chunk) >= resp_len;
  if (tud_usbtmc_transmit_dev_msg_data(&resp_buf[resp_sent], chunk, last,
                                       false)) {
    resp_sent += chunk;
    bulk_in_requested = false; // re-set by the next request, if any
  }
}

//--------------------------------------------------------------------+
// Sketch-facing API (usbtmc_app.h)
//--------------------------------------------------------------------+

void usbtmcTask(void) { try_send_response(); }

bool usbtmcCommandReady(void) { return cmd_ready; }

const char *usbtmcCommand(void) { return cmd_buf; }

void usbtmcSendResponse(const char *response) {
  size_t len = strlen(response);
  if (len >= sizeof(resp_buf)) {
    len = sizeof(resp_buf) - 1;
  }
  memcpy(resp_buf, response, len);
  resp_buf[len] = 0;
  resp_len = len;
  resp_sent = 0;
  resp_ready = true;
  stb_status |= IEEE4882_STB_MAV;
  cmd_ready = false;
  try_send_response();
}

void usbtmcDiscardCommand(void) { cmd_ready = false; }

void usbtmcSetStatusBits(uint8_t bits) { stb_status |= bits; }

void usbtmcClearStatusBits(uint8_t bits) { stb_status &= (uint8_t)~bits; }

uint8_t usbtmcStatusByte(void) { return stb_status; }

bool usbtmcTriggerReceived(void) {
  bool flag = trigger_flag;
  trigger_flag = false;
  return flag;
}

bool usbtmcIndicatorPulseRequested(void) {
  bool flag = pulse_flag;
  pulse_flag = false;
  return flag;
}

//--------------------------------------------------------------------+
// TinyUSB USBTMC application callbacks
//--------------------------------------------------------------------+

extern "C" {

static usbtmc_response_capabilities_488_t const app_capabilities = {
    .USBTMC_status = USBTMC_STATUS_SUCCESS,
    .bcdUSBTMC = USBTMC_VERSION,
    .bmIntfcCapabilities =
        {
            .listenOnly = 0,
            .talkOnly = 0,
            .supportsIndicatorPulse = 1,
        },
    .bmDevCapabilities =
        {
            .canEndBulkInOnTermChar = 0,
        },
    .bcdUSB488 = USBTMC_488_VERSION,
    .bmIntfcCapabilities488 =
        {
            .supportsTrigger = 1,
            .supportsREN_GTL_LLO = 0,
            .is488_2 = 1,
        },
    .bmDevCapabilities488 =
        {
            // C++ designated initializers must follow the
            // declaration order in usbtmc.h: DT1, RL1, SR1, SCPI
            .DT1 = 0,
            .RL1 = 0,
            .SR1 = 0,
            .SCPI = 1,
        },
};

// The declaration of this callback in TinyUSB's usbtmc_device.h
// depends on CFG_TUD_USBTMC_ENABLE_488: with 488 support enabled it
// returns the 488 capabilities type, otherwise the base type. Match
// both, so this file builds whether or not the core config patch
// (CFG_TUD_USBTMC_ENABLE_488=1) is in effect. The 488 struct begins
// with the base fields, so returning it as the base type is safe;
// with 488 disabled the extra fields are simply ignored.
#if (CFG_TUD_USBTMC_ENABLE_488)
usbtmc_response_capabilities_488_t const *tud_usbtmc_get_capabilities_cb(void) {
  return &app_capabilities;
}
#else
usbtmc_response_capabilities_t const *tud_usbtmc_get_capabilities_cb(void) {
  return (usbtmc_response_capabilities_t const *)&app_capabilities;
}
#endif

void tud_usbtmc_open_cb(uint8_t interface_id) {
  (void)interface_id;
  tud_usbtmc_start_bus_read();
}

bool tud_usbtmc_msgBulkOut_start_cb(
    usbtmc_msg_request_dev_dep_out const *msgHeader) {
  // A new command message supersedes any response still in flight.
  response_reset();
  cmd_len = 0;
  cmd_ready = false;
  if (msgHeader->TransferSize > sizeof(cmd_buf) - 1) {
    return false; // message too large for our buffer: stall
  }
  return true;
}

bool tud_usbtmc_msg_data_cb(void *data, size_t len, bool transfer_complete) {
  if (cmd_len + len > sizeof(cmd_buf) - 1) {
    return false; // buffer overflow
  }
  memcpy(&cmd_buf[cmd_len], data, len);
  cmd_len += len;
  if (transfer_complete) {
    cmd_buf[cmd_len] = 0;
    cmd_ready = true;
  }
  tud_usbtmc_start_bus_read();
  return true;
}

bool tud_usbtmc_msgBulkIn_request_cb(
    usbtmc_msg_request_dev_dep_in const *request) {
  bulk_in_req_size = request->TransferSize;
  bulk_in_requested = true;
  // If no response is ready we simply do not transmit: the request
  // stays pending (NAK) until usbtmcSendResponse() + usbtmcTask()
  // deliver one. Always return true so the endpoint is not stalled.
  try_send_response();
  return true;
}

bool tud_usbtmc_msgBulkIn_complete_cb(void) {
  if (resp_ready && resp_sent >= resp_len) {
    response_reset();
  }
  tud_usbtmc_start_bus_read();
  return true;
}

bool tud_usbtmc_msg_trigger_cb(usbtmc_msg_generic_t *msg) {
  (void)msg;
  trigger_flag = true;
  stb_status |= IEEE4882_STB_SRQ;
  tud_usbtmc_start_bus_read();
  return true;
}

bool tud_usbtmc_initiate_clear_cb(uint8_t *tmcResult) {
  *tmcResult = USBTMC_STATUS_SUCCESS;
  response_reset();
  cmd_len = 0;
  cmd_ready = false;
  stb_status = 0;
  return true;
}

bool tud_usbtmc_check_clear_cb(usbtmc_get_clear_status_rsp_t *rsp) {
  response_reset();
  cmd_len = 0;
  cmd_ready = false;
  stb_status = 0;
  rsp->USBTMC_status = USBTMC_STATUS_SUCCESS;
  rsp->bmClear.BulkInFifoBytes = 0u;
  return true;
}

bool tud_usbtmc_initiate_abort_bulk_in_cb(uint8_t *tmcResult) {
  response_reset();
  *tmcResult = USBTMC_STATUS_SUCCESS;
  return true;
}

bool tud_usbtmc_check_abort_bulk_in_cb(usbtmc_check_abort_bulk_rsp_t *rsp) {
  (void)rsp;
  tud_usbtmc_start_bus_read();
  return true;
}

bool tud_usbtmc_initiate_abort_bulk_out_cb(uint8_t *tmcResult) {
  *tmcResult = USBTMC_STATUS_SUCCESS;
  return true;
}

bool tud_usbtmc_check_abort_bulk_out_cb(usbtmc_check_abort_bulk_rsp_t *rsp) {
  (void)rsp;
  tud_usbtmc_start_bus_read();
  return true;
}

void tud_usbtmc_bulkIn_clearFeature_cb(void) {
  // The driver dropped the reply in flight and re-arms Bulk-OUT
  // itself, so only forget our response state here.
  response_reset();
}

void tud_usbtmc_bulkOut_clearFeature_cb(void) {
  tud_usbtmc_start_bus_read();
}

bool tud_usbtmc_notification_complete_cb(void) { return true; }

bool tud_usbtmc_indicator_pulse_cb(tusb_control_request_t const *msg,
                                   uint8_t *tmcResult) {
  (void)msg;
  pulse_flag = true;
  *tmcResult = USBTMC_STATUS_SUCCESS;
  return true;
}

uint8_t tud_usbtmc_get_stb_cb(uint8_t *tmcResult) {
  uint8_t old_status = stb_status;
  stb_status &= (uint8_t)~IEEE4882_STB_SRQ; // reading clears SRQ
  *tmcResult = USBTMC_STATUS_SUCCESS;
  return old_status;
}

} // extern "C"
