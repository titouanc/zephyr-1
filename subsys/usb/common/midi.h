/*
 * SPDX-FileCopyrightText: Copyright Titouan Christophe
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief USB MIDI Class private header
 */

/**
 * @defgroup midi20 USB Device Class Definition for MIDI Devices, Version 2.0
 * @{
 * @details Definitions based on the following document
 * <a href="https://www.usb.org/sites/default/files/USB%20MIDI%20v2_0.pdf">
 * Universal Serial Bus Device Class Definition for MIDI Devices
 * Document Release 2.0 - May 5, 2020
 * </a>
 * @}
 */

#ifndef ZEPHYR_SUBSYS_USB_COMMON_MIDI_H
#define ZEPHYR_SUBSYS_USB_COMMON_MIDI_H

/** @see midi20: A.1 MS Class-Specific Interface Descriptor Types */
#define CS_GR_TRM_BLOCK	0x26
/** @see midi20: A.1 MS Class-Specific Interface Descriptor Subtypes */
#define MS_HEADER	0x01

/** @see midi20: A.2 MS Class-Specific Endpoint Descriptor Subtypes */
#define MS_GENERAL	0x01
#define MS_GENERAL_2_0	0x02

/** @see midi20: A.3 MS Class-Specific Group Terminal Block Descriptor Subtypes */
#define GR_TRM_BLOCK_HEADER	0x01
#define GR_TRM_BLOCK		0x02

/** @see midi20: A.6 Group Terminal Block Type */
#define GR_TRM_BIDIRECTIONAL	0x00
#define GR_TRM_INPUT_ONLY	0x01
#define GR_TRM_OUTPUT_ONLY	0x02

/** @see midi20: A.7 Group Terminal Default MIDI Protocol */
#define USE_MIDI_CI			0x00
#define MIDI_1_0_UP_TO_64_BITS		0x01
#define MIDI_1_0_UP_TO_64_BITS_JRTS	0x02
#define MIDI_1_0_UP_TO_128_BITS		0x03
#define MIDI_1_0_UP_TO_128_BITS_JRTS	0x04
#define MIDI_2_0			0x11
#define MIDI_2_0_JRTS			0x12

/** @see midi20: B.2.2 Class-specific AC Interface Descriptor */
struct usb_midi_cs_ac_header_descriptor {
	uint8_t bLength;
	uint8_t bDescriptorType;
	uint8_t bDescriptorSubtype;
	uint16_t bcdADC;
	uint16_t wTotalLength;
	uint8_t bInCollection;
	uint8_t baInterfaceNr1;
} __packed;

/** @see midi20: 5.2.2.1 Class-Specific MS Interface Header Descriptor */
struct usb_midi_header_descriptor {
	uint8_t bLength;
	uint8_t bDescriptorType;
	uint8_t bDescriptorSubtype;
	uint16_t bcdMSC;
	uint16_t wTotalLength;
} __packed;

/** @see midi20: 5.3.2 Class-Specific MIDI Streaming Data Endpoint Descriptor */
struct usb_midi_cs_endpoint_descriptor {
	uint8_t bLength;
	uint8_t bDescriptorType;
	uint8_t bDescriptorSubtype;
	uint8_t bNumGrpTrmBlock;
	uint8_t baAssoGrpTrmBlkID[16];
} __packed;

/** @see midi20: 5.4.1 Class Specific Group Terminal Block Header Descriptor */
struct usb_midi_grptrm_header_descriptor {
	uint8_t bLength;
	uint8_t bDescriptorType;
	uint8_t bDescriptorSubtype;
	uint16_t wTotalLength;
} __packed;

/** @see midi20: 5.4.2.1 Group Terminal Block Descriptor */
struct usb_midi_grptrm_block_descriptor {
	uint8_t bLength;
	uint8_t bDescriptorType;
	uint8_t bDescriptorSubtype;
	uint8_t bGrpTrmBlkID;
	uint8_t bGrpTrmBlkType;
	uint8_t nGroupTrm;
	uint8_t nNumGroupTrm;
	uint8_t iBlockItem;
	uint8_t bMIDIProtocol;
	uint16_t wMaxInputBandwidth;
	uint16_t wMaxOutputBandwidth;
} __packed;

#endif
