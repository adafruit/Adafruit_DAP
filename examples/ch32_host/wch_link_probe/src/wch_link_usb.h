/*!
 * @file wch_link_usb.h
 *
 * TinyUSB class driver for a WCH-Link compatible vendor interface: commands
 * on bulk endpoints 0x01/0x81 and flash data on 0x02/0x82, the layout host
 * tools such as wlink and minichlink expect.
 *
 */

#ifndef WCH_LINK_USB_H
#define WCH_LINK_USB_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*! Bulk packet size of every WCH-Link endpoint. */
#define WCH_LINK_PACKET_SIZE 64

/*!
 * @brief Set the interface number assigned at enumeration.
 * @param itf Interface number.
 */
void wch_link_usb_set_interface(uint8_t itf);
/*! @return True once the host has configured the interface. */
bool wch_link_usb_mounted(void);

/*!
 * @brief Get the waiting command packet, if any.
 * @param buf Receives the packet buffer.
 * @return Packet length, or -1 if none is waiting.
 */
int wch_link_usb_get_command(uint8_t **buf);
/*! @brief Free the command buffer and wait for the next command. */
void wch_link_usb_release_command(void);
/*!
 * @brief Send a reply on the command endpoint.
 * @param data Reply bytes.
 * @param len Reply length, at most WCH_LINK_PACKET_SIZE.
 * @return False if a reply is still being sent or the length is too long.
 */
bool wch_link_usb_send_reply(const uint8_t *data, uint16_t len);

/*!
 * @brief Get the waiting data packet, if any.
 * @param buf Receives the packet buffer.
 * @return Packet length, or -1 if none is waiting.
 */
int wch_link_usb_get_data(uint8_t **buf);
/*! @brief Free the data buffer and wait for the next data packet. */
void wch_link_usb_release_data(void);
/*!
 * @brief Send a status packet on the data endpoint.
 * @param data Status bytes.
 * @param len Status length, at most WCH_LINK_PACKET_SIZE.
 * @return False if a packet is still being sent or the length is too long.
 */
bool wch_link_usb_send_data(const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif
