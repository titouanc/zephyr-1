/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief USB MIDI 2.0 host class public header
 */

#ifndef ZEPHYR_INCLUDE_USB_CLASS_USBH_MIDI2_H_
#define ZEPHYR_INCLUDE_USB_CLASS_USBH_MIDI2_H_

#include <stdbool.h>

#include <zephyr/device.h>
#include <zephyr/audio/midi.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief USB MIDI 2.0 class host API
 * @defgroup usbh_midi2 USB MIDI 2.0 Class host API
 * @ingroup usb
 * @since 4.6
 * @version 0.1.0
 * @see midi20: "Universal Serial Bus Device Class Definition for MIDI Devices"
 *              Document Release 2.0 (May 5, 2020)
 * @{
 */

/**
 * @brief USB MIDI 2.0 host application event handlers
 *
 * The callbacks are invoked from the USB host stack context and must not
 * block.
 */
struct usbh_midi_ops {
	/**
	 * @brief A USB MIDI 2.0 device has been bound and is ready
	 * @param[in] dev The USB MIDI 2.0 host class device
	 */
	void (*connected)(const struct device *dev);

	/**
	 * @brief The USB MIDI 2.0 device has been removed
	 * @param[in] dev The USB MIDI 2.0 host class device
	 */
	void (*disconnected)(const struct device *dev);

	/**
	 * @brief A Universal MIDI Packet has been received from the device
	 * @param[in] dev The USB MIDI 2.0 host class device
	 * @param[in] ump The received packet, in Universal MIDI Packet format
	 */
	void (*rx_packet_cb)(const struct device *dev, const struct midi_ump ump);
};

/**
 * @brief Send a Universal MIDI Packet to the connected device
 *
 * The packet is queued and transmitted on the bulk OUT endpoint of the
 * USB MIDI 2.0 alternate setting.
 *
 * @param[in] dev The USB MIDI 2.0 host class device
 * @param[in] ump The packet to send, in Universal MIDI Packet format
 *
 * @retval 0 Packet queued for transmission
 * @retval -ENODEV No USB MIDI 2.0 device is connected
 * @retval -ENOBUFS Not enough space in the transmit queue
 */
int usbh_midi_send(const struct device *dev, const struct midi_ump ump);

/**
 * @brief Set the application event handlers on a USB MIDI 2.0 host class device
 * @param[in] dev The USB MIDI 2.0 host class device
 * @param[in] ops The event handlers, or NULL to reset all callbacks
 */
void usbh_midi_set_ops(const struct device *dev, const struct usbh_midi_ops *ops);

/**
 * @brief Check whether a USB MIDI 2.0 device is connected
 * @param[in] dev The USB MIDI 2.0 host class device
 *
 * @retval true A device is bound and ready
 * @retval false No device is bound
 */
bool usbh_midi_is_connected(const struct device *dev);

/**
 * @}
 */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_USB_CLASS_USBH_MIDI2_H_ */
