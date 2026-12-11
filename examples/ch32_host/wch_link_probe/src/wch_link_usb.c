/*!
 * @file wch_link_usb.c
 *
 * TinyUSB class driver for the WCH-Link compatible vendor interface.
 *
 */

#if defined(USE_TINYUSB)

#include "wch_link_usb.h"

#include "device/usbd_pvt.h"
#include "tusb.h"

/// @cond
// One receive and one send buffer for each of the two endpoint pairs.
typedef struct {
  uint8_t ep_out;
  uint8_t ep_in;
  volatile bool rx_ready; // a packet is waiting in rx
  volatile uint16_t rx_len;
  volatile bool tx_busy; // a packet is being sent
  TU_ATTR_ALIGNED(4) uint8_t rx[WCH_LINK_PACKET_SIZE];
  TU_ATTR_ALIGNED(4) uint8_t tx[WCH_LINK_PACKET_SIZE];
} endpoint_pair_t;

static uint8_t _rhport = 0;
static uint8_t _itf_num = 0xFF; // interface number assigned at enumeration
static volatile bool _mounted = false;
static endpoint_pair_t _command; // 0x01 / 0x81
static endpoint_pair_t _data;    // 0x02 / 0x82
/// @endcond

void wch_link_usb_set_interface(uint8_t itf) { _itf_num = itf; }

bool wch_link_usb_mounted(void) { return _mounted; }

static int get_packet(endpoint_pair_t *pair, uint8_t **buf) {
  if (!_mounted || !pair->rx_ready) {
    return -1;
  }
  *buf = pair->rx;
  return pair->rx_len;
}

static void release_packet(endpoint_pair_t *pair) {
  pair->rx_ready = false;
  if (_mounted) {
    usbd_edpt_xfer(_rhport, pair->ep_out, pair->rx, WCH_LINK_PACKET_SIZE,
                   false);
  }
}

static bool send_packet(endpoint_pair_t *pair, const uint8_t *data,
                        uint16_t len) {
  if (!_mounted || pair->tx_busy || len > WCH_LINK_PACKET_SIZE) {
    return false;
  }
  memcpy(pair->tx, data, len);
  pair->tx_busy = true;
  if (!usbd_edpt_xfer(_rhport, pair->ep_in, pair->tx, len, false)) {
    pair->tx_busy = false;
    return false;
  }
  return true;
}

int wch_link_usb_get_command(uint8_t **buf) {
  return get_packet(&_command, buf);
}
void wch_link_usb_release_command(void) { release_packet(&_command); }
bool wch_link_usb_send_reply(const uint8_t *data, uint16_t len) {
  return send_packet(&_command, data, len);
}

int wch_link_usb_get_data(uint8_t **buf) { return get_packet(&_data, buf); }
void wch_link_usb_release_data(void) { release_packet(&_data); }
bool wch_link_usb_send_data(const uint8_t *data, uint16_t len) {
  return send_packet(&_data, data, len);
}

static void reset_pair(endpoint_pair_t *pair) {
  pair->rx_ready = false;
  pair->rx_len = 0;
  pair->tx_busy = false;
}

static void reset_state(void) {
  _mounted = false;
  reset_pair(&_command);
  reset_pair(&_data);
}

static void wch_link_init(void) { reset_state(); }

static void wch_link_reset(uint8_t rhport) {
  (void)rhport;
  reset_state();
}

static uint16_t wch_link_open(uint8_t rhport, tusb_desc_interface_t const *itf,
                              uint16_t max_len) {
  // Claim only our own interface.
  if (itf->bInterfaceNumber != _itf_num ||
      itf->bInterfaceClass != TUSB_CLASS_VENDOR_SPECIFIC ||
      itf->bNumEndpoints != 4) {
    return 0;
  }
  uint16_t const len =
      sizeof(tusb_desc_interface_t) + 4 * sizeof(tusb_desc_endpoint_t);
  if (max_len < len) {
    return 0;
  }
  // The descriptor lists the data pair first, as a real WCH-LinkE does.
  uint8_t const *p_ep = tu_desc_next(itf);
  if (!usbd_open_edpt_pair(rhport, p_ep, 2, TUSB_XFER_BULK, &_data.ep_out,
                           &_data.ep_in)) {
    return 0;
  }
  p_ep = tu_desc_next(tu_desc_next(p_ep));
  if (!usbd_open_edpt_pair(rhport, p_ep, 2, TUSB_XFER_BULK, &_command.ep_out,
                           &_command.ep_in)) {
    return 0;
  }
  _rhport = rhport;
  reset_state();
  _mounted = true;
  usbd_edpt_xfer(rhport, _command.ep_out, _command.rx, WCH_LINK_PACKET_SIZE,
                 false);
  usbd_edpt_xfer(rhport, _data.ep_out, _data.rx, WCH_LINK_PACKET_SIZE, false);
  return len;
}

static bool wch_link_control_xfer_cb(uint8_t rhport, uint8_t stage,
                                     tusb_control_request_t const *request) {
  (void)rhport;
  (void)stage;
  (void)request;
  return false; // no class-specific requests
}

static bool receive_done(endpoint_pair_t *pair, uint8_t rhport,
                         xfer_result_t result, uint32_t xferred_bytes) {
  if (result != XFER_RESULT_SUCCESS || xferred_bytes == 0) {
    // Ignore errors and zero-length packets: re-arm and wait.
    usbd_edpt_xfer(rhport, pair->ep_out, pair->rx, WCH_LINK_PACKET_SIZE, false);
    return true;
  }
  pair->rx_len = (uint16_t)xferred_bytes;
  pair->rx_ready = true; // handled, then re-armed, by the main loop
  return true;
}

static bool wch_link_xfer_cb(uint8_t rhport, uint8_t ep_addr,
                             xfer_result_t result, uint32_t xferred_bytes) {
  if (ep_addr == _command.ep_out) {
    return receive_done(&_command, rhport, result, xferred_bytes);
  }
  if (ep_addr == _data.ep_out) {
    return receive_done(&_data, rhport, result, xferred_bytes);
  }
  if (ep_addr == _command.ep_in) {
    _command.tx_busy = false;
    return true;
  }
  if (ep_addr == _data.ep_in) {
    _data.tx_busy = false;
    return true;
  }
  return false;
}

static usbd_class_driver_t const _wch_link_driver = {
#if CFG_TUSB_DEBUG >= CFG_TUD_LOG_LEVEL
    .name = "WCH-Link",
#endif
    .init = wch_link_init,
    .reset = wch_link_reset,
    .open = wch_link_open,
    .control_xfer_cb = wch_link_control_xfer_cb,
    .xfer_cb = wch_link_xfer_cb,
    .sof = NULL,
};

/*!
 * @brief Register the WCH-Link class driver with TinyUSB (application
 *        drivers take precedence over the built-in ones).
 * @param driver_count Receives the number of drivers.
 * @return The driver table.
 */
usbd_class_driver_t const *usbd_app_driver_get_cb(uint8_t *driver_count) {
  *driver_count = 1;
  return &_wch_link_driver;
}

// BOS + Microsoft OS 2.0 descriptors

enum { WCH_LINK_VENDOR_REQUEST_MICROSOFT = 0x20 };

#define MS_OS_20_DESC_LEN 0xA2       //!< total MS OS 2.0 descriptor set length
#define MS_OS_20_SET_HEADER_LEN 0x0A //!< set header length
#define MS_OS_20_COMPAT_ID_LEN 0x14  //!< compatible ID descriptor length
/*! BOS descriptor length. */
#define BOS_TOTAL_LEN (TUD_BOS_DESC_LEN + TUD_BOS_MICROSOFT_OS_DESC_LEN)

static uint8_t const _desc_bos[] = {
    TUD_BOS_DESCRIPTOR(BOS_TOTAL_LEN, 1),
    TUD_BOS_MS_OS_20_DESCRIPTOR(MS_OS_20_DESC_LEN,
                              WCH_LINK_VENDOR_REQUEST_MICROSOFT)};

// This probe has one interface: apply WinUSB and its GUID at device scope,
// without the function subset headers used for composite devices.
static uint8_t TU_ATTR_ALIGNED(4) _desc_ms_os_20[] = {
    // Set header: length, type, Windows version, total length
    U16_TO_U8S_LE(MS_OS_20_SET_HEADER_LEN),
    U16_TO_U8S_LE(MS_OS_20_SET_HEADER_DESCRIPTOR), U32_TO_U8S_LE(0x06030000),
    U16_TO_U8S_LE(MS_OS_20_DESC_LEN),

    // Compatible ID: WINUSB
    U16_TO_U8S_LE(MS_OS_20_COMPAT_ID_LEN),
    U16_TO_U8S_LE(MS_OS_20_FEATURE_COMPATBLE_ID), 'W', 'I', 'N', 'U', 'S', 'B',
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,

    // Registry property: DeviceInterfaceGUIDs (REG_MULTI_SZ)
    U16_TO_U8S_LE(MS_OS_20_DESC_LEN - MS_OS_20_SET_HEADER_LEN -
                  MS_OS_20_COMPAT_ID_LEN),
    U16_TO_U8S_LE(MS_OS_20_FEATURE_REG_PROPERTY), U16_TO_U8S_LE(0x0007),
    U16_TO_U8S_LE(0x002A), // property name length: "DeviceInterfaceGUIDs\0"
    'D', 0x00, 'e', 0x00, 'v', 0x00, 'i', 0x00, 'c', 0x00, 'e', 0x00, 'I', 0x00,
    'n', 0x00, 't', 0x00, 'e', 0x00, 'r', 0x00, 'f', 0x00, 'a', 0x00, 'c', 0x00,
    'e', 0x00, 'G', 0x00, 'U', 0x00, 'I', 0x00, 'D', 0x00, 's', 0x00, 0x00,
    0x00,
    U16_TO_U8S_LE(0x0050), // property data length
    // "{230B5E14-AFCD-45DF-B38B-BBF31E7F176D}\0\0" in UTF-16
    0x7b, 0x00, 0x32, 0x00, 0x33, 0x00, 0x30, 0x00, 0x42, 0x00, 0x35, 0x00,
    0x45, 0x00, 0x31, 0x00, 0x34, 0x00, 0x2d, 0x00, 0x41, 0x00, 0x46, 0x00,
    0x43, 0x00, 0x44, 0x00, 0x2d, 0x00, 0x34, 0x00, 0x35, 0x00, 0x44, 0x00,
    0x46, 0x00, 0x2d, 0x00, 0x42, 0x00, 0x33, 0x00, 0x38, 0x00, 0x42, 0x00,
    0x2d, 0x00, 0x42, 0x00, 0x42, 0x00, 0x46, 0x00, 0x33, 0x00, 0x31, 0x00,
    0x45, 0x00, 0x37, 0x00, 0x46, 0x00, 0x31, 0x00, 0x37, 0x00, 0x36, 0x00,
    0x44, 0x00, 0x7d, 0x00, 0x00, 0x00, 0x00, 0x00};

/// @cond
TU_VERIFY_STATIC(sizeof(_desc_ms_os_20) == MS_OS_20_DESC_LEN,
                 "MS OS 2.0 descriptor size");
/// @endcond

/*! @return The BOS descriptor (TinyUSB callback). */
uint8_t const *tud_descriptor_bos_cb(void) { return _desc_bos; }

/*!
 * @brief Answer the Microsoft OS 2.0 descriptor request (TinyUSB callback).
 * @param rhport USB port.
 * @param stage Control transfer stage.
 * @param request Setup packet.
 * @return False to stall unknown requests.
 */
bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage,
                               tusb_control_request_t const *request) {
  if (stage != CONTROL_STAGE_SETUP) {
    return true;
  }
  if (request->bmRequestType == 0xC0 && request->wValue == 0 &&
      request->bRequest == WCH_LINK_VENDOR_REQUEST_MICROSOFT &&
      request->wIndex == 7) { // MS_OS_20_DESCRIPTOR_INDEX
    return tud_control_xfer(rhport, request, (void *)(uintptr_t)_desc_ms_os_20,
                           MS_OS_20_DESC_LEN);
  }
  return false; // stall anything else
}

#endif
