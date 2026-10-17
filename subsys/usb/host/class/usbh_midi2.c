/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stddef.h>
#include <string.h>

#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/ring_buffer.h>

#include <zephyr/usb/usbh.h>
#include <zephyr/usb/usb_ch9.h>
#include <zephyr/usb/class/usbh_midi2.h>

#include <zephyr/drivers/usb/uhc.h>

#include "usbh_class.h"
#include "usbh_desc.h"
#include "usbh_device.h"
#include "../../common/midi.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(usbh_midi2, CONFIG_USBH_MIDI2_LOG_LEVEL);

/*
 * USB MIDI 2.0 host class. Only the USB MIDI 2.0 alternate setting of the
 * MIDI Streaming interface is used, on which Universal MIDI Packets are
 * exchanged as little-endian 32-bit words over a pair of bulk endpoints.
 * Devices that only provide the USB MIDI 1.0 alternate setting are rejected.
 */

/* Audio Interface Subclass Codes (audio10 A.2) */
#define AUDIO_SUBCLASS_AUDIOCONTROL	0x01
#define AUDIO_SUBCLASS_MIDISTREAMING	0x03

/* midi20 3.1 The USB MIDI 2.0 alternate setting is always 1 */
#define MIDI2_ALTERNATE			0x01

/* midi20 5.2.2.1 bcdMSC of the USB MIDI 2.0 alternate setting */
#define MIDI2_BCD_MSC			0x0200

/* Size of a Universal MIDI Packet word on the wire */
#define MIDI2_WORD_SIZE			sizeof(uint32_t)

struct usbh_midi2_data {
	const struct device *dev;
	/* Bound USB device, NULL when no device is bound */
	struct usb_device *udev;
	/* MIDI Streaming interface number */
	uint8_t ms_iface;
	/* Bulk IN endpoint of the USB MIDI 2.0 alternate setting */
	uint8_t in_ep;
	/* Bulk OUT endpoint of the USB MIDI 2.0 alternate setting */
	uint8_t out_ep;

	/* Mutex protecting the device and transfer state */
	struct k_mutex mutex;
	/* Active RX transfer, NULL when idle */
	struct uhc_transfer *rx_xfer;
	/* Active TX transfer, NULL when idle */
	struct uhc_transfer *tx_xfer;
	/* Work submitting the queued packets */
	struct k_work tx_work;

	/* Spinlock protecting the TX queue and the connected flag */
	struct k_spinlock tx_lock;
	struct ring_buf tx_queue;
	uint8_t tx_queue_buf[CONFIG_USBH_MIDI2_TX_QUEUE_SIZE];
	bool connected;

	/* Packet being reassembled from the received words */
	struct midi_ump rx_ump;
	size_t rx_words;

	/* Application event handlers */
	struct usbh_midi_ops ops;
};

#define USBH_MIDI2_DATA_DECLARE(n, _)						\
	static struct usbh_midi2_data usbh_midi2_data_##n;

#define USBH_MIDI2_DATA_PTR(n, _) &usbh_midi2_data_##n

LISTIFY(CONFIG_USBH_MIDI2_INSTANCES_COUNT, USBH_MIDI2_DATA_DECLARE, ())

static struct usbh_midi2_data *const midi2_instances[] = {
	LISTIFY(CONFIG_USBH_MIDI2_INSTANCES_COUNT, USBH_MIDI2_DATA_PTR, (,))
};

static int midi2_rx_cb(struct usb_device *const udev,
		       struct uhc_transfer *const xfer);

static int midi2_tx_cb(struct usb_device *const udev,
		       struct uhc_transfer *const xfer);

/* Caller must hold data->mutex. */
static int midi2_rx_submit(struct usbh_midi2_data *const data)
{
	struct usb_device *const udev = data->udev;
	struct uhc_transfer *xfer;
	struct net_buf *buf;
	int ret;

	xfer = usbh_xfer_alloc(udev, data->in_ep, midi2_rx_cb, data);
	if (xfer == NULL) {
		LOG_ERR("Failed to allocate transfer");
		return -ENOMEM;
	}

	buf = usbh_xfer_buf_alloc(udev, xfer->mps);
	if (buf == NULL) {
		LOG_ERR("Failed to allocate buffer");
		(void)uhc_xfer_unref(xfer);
		return -ENOMEM;
	}

	ret = usbh_xfer_buf_add(udev, xfer, buf);
	if (ret != 0) {
		LOG_ERR("Failed to setup transfer");
		usbh_xfer_buf_free(udev, buf);
		(void)uhc_xfer_unref(xfer);
		return ret;
	}

	ret = usbh_xfer_enqueue(udev, xfer);
	if (ret != 0) {
		LOG_ERR("Failed to enqueue transfer");
		usbh_xfer_buf_free(udev, buf);
		(void)uhc_xfer_unref(xfer);
		return ret;
	}

	data->rx_xfer = xfer;

	return 0;
}

/* Caller must hold data->mutex. */
static int midi2_tx_submit(struct usbh_midi2_data *const data)
{
	struct usb_device *const udev = data->udev;
	struct uhc_transfer *xfer;
	struct net_buf *buf;
	k_spinlock_key_t key;
	size_t size;
	uint32_t len;
	int ret;

	xfer = usbh_xfer_alloc(udev, data->out_ep, midi2_tx_cb, data);
	if (xfer == NULL) {
		LOG_ERR("Failed to allocate transfer");
		return -ENOMEM;
	}

	/*
	 * The transfer is always kept shorter than the endpoint MPS. A
	 * transfer ending on a full packet would require a zero-length
	 * packet for the device to complete its bulk OUT buffer. It never
	 * carries more than the TX queue can hold. The endpoint MPS was
	 * checked in midi2_parse_ms_iface() to fit the largest packet.
	 */
	size = MIN(ROUND_DOWN(xfer->mps - 1U, MIDI2_WORD_SIZE),
		   CONFIG_USBH_MIDI2_TX_QUEUE_SIZE);

	buf = usbh_xfer_buf_alloc(udev, size);
	if (buf == NULL) {
		LOG_ERR("Failed to allocate buffer");
		(void)uhc_xfer_unref(xfer);
		return -ENOMEM;
	}

	/* Only whole packets are sent, a packet is never split across transfers. */
	len = 0U;
	key = k_spin_lock(&data->tx_lock);

	while (len + MIDI2_WORD_SIZE <= size) {
		struct midi_ump ump = {0};
		uint32_t word;
		uint32_t ump_len;

		if (ring_buf_peek(&data->tx_queue, (uint8_t *)&word,
				  sizeof(word)) != sizeof(word)) {
			break;
		}

		ump.data[0] = sys_le32_to_cpu(word);
		ump_len = UMP_NUM_WORDS(ump) * MIDI2_WORD_SIZE;
		if (len + ump_len > size) {
			break;
		}

		len += ring_buf_get(&data->tx_queue, &buf->data[len], ump_len);
	}

	k_spin_unlock(&data->tx_lock, key);

	if (len == 0U) {
		usbh_xfer_buf_free(udev, buf);
		(void)uhc_xfer_unref(xfer);
		return 0;
	}

	net_buf_add(buf, len);
	LOG_HEXDUMP_DBG(buf->data, buf->len, "TX data");

	ret = usbh_xfer_buf_add(udev, xfer, buf);
	if (ret != 0) {
		LOG_ERR("Failed to setup transfer");
		usbh_xfer_buf_free(udev, buf);
		(void)uhc_xfer_unref(xfer);
		return ret;
	}

	data->tx_xfer = xfer;

	ret = usbh_xfer_enqueue(udev, xfer);
	if (ret != 0) {
		LOG_ERR("Failed to enqueue transfer");
		data->tx_xfer = NULL;
		usbh_xfer_buf_free(udev, buf);
		(void)uhc_xfer_unref(xfer);
		return ret;
	}

	return 0;
}

static void midi2_tx_work(struct k_work *const work)
{
	struct usbh_midi2_data *const data =
		CONTAINER_OF(work, struct usbh_midi2_data, tx_work);

	k_mutex_lock(&data->mutex, K_FOREVER);

	/* The completion handler resubmits the work while data is pending. */
	if (data->udev != NULL && data->tx_xfer == NULL) {
		(void)midi2_tx_submit(data);
	}

	k_mutex_unlock(&data->mutex);
}

static bool midi2_tx_pending(struct usbh_midi2_data *const data)
{
	k_spinlock_key_t key;
	bool pending;

	key = k_spin_lock(&data->tx_lock);
	pending = !ring_buf_is_empty(&data->tx_queue);
	k_spin_unlock(&data->tx_lock, key);

	return pending;
}

static int midi2_tx_cb(struct usb_device *const udev,
		       struct uhc_transfer *const xfer)
{
	struct usbh_midi2_data *const data = xfer->priv;
	const int err = xfer->err;

	if (err != 0 && err != -ECONNRESET) {
		LOG_ERR("TX transfer failed with error %d", err);
	}

	k_mutex_lock(&data->mutex, K_FOREVER);
	data->tx_xfer = NULL;
	k_mutex_unlock(&data->mutex);

	usbh_xfer_buf_free(udev, xfer->buf);
	(void)uhc_xfer_unref(xfer);

	/* The TX queue is checked after tx_xfer is cleared, see usbh_midi_send(). */
	if (err == 0 && midi2_tx_pending(data)) {
		k_work_submit(&data->tx_work);
	}

	return 0;
}

/*
 * Reassemble Universal MIDI Packets from the received words. A packet may be
 * split across two transfers.
 */
static void midi2_rx_parse(struct usbh_midi2_data *const data,
			   struct net_buf *const buf)
{
	LOG_HEXDUMP_DBG(buf->data, buf->len, "RX data");

	while (buf->len >= MIDI2_WORD_SIZE) {
		if (data->rx_words == 0U) {
			memset(&data->rx_ump, 0, sizeof(data->rx_ump));
		}

		data->rx_ump.data[data->rx_words] = net_buf_pull_le32(buf);
		data->rx_words++;

		if (data->rx_words < UMP_NUM_WORDS(data->rx_ump)) {
			continue;
		}

		data->rx_words = 0U;

		if (data->ops.rx_packet_cb != NULL) {
			data->ops.rx_packet_cb(data->dev, data->rx_ump);
		}
	}

	if (buf->len > 0U) {
		LOG_HEXDUMP_WRN(buf->data, buf->len, "Trailing data in RX buffer");
	}
}

static int midi2_rx_cb(struct usb_device *const udev,
		       struct uhc_transfer *const xfer)
{
	struct usbh_midi2_data *const data = xfer->priv;
	struct net_buf *const buf = xfer->buf;

	k_mutex_lock(&data->mutex, K_FOREVER);

	if (xfer->err == 0) {
		midi2_rx_parse(data, buf);
	} else if (xfer->err != -ECONNRESET) {
		LOG_ERR("RX transfer failed with error %d", xfer->err);
	}

	/*
	 * Reuse the same transfer and buffer unless it was cancelled or the
	 * device is being removed (rx_xfer cleared by midi2_removed()).
	 */
	if (xfer->err == 0 && data->rx_xfer == xfer) {
		net_buf_reset(buf);

		if (usbh_xfer_enqueue(udev, xfer) == 0) {
			k_mutex_unlock(&data->mutex);
			return 0;
		}

		LOG_ERR("Failed to resubmit RX transfer");
	}

	if (data->rx_xfer == xfer) {
		data->rx_xfer = NULL;
	}

	k_mutex_unlock(&data->mutex);

	usbh_xfer_buf_free(udev, buf);
	(void)uhc_xfer_unref(xfer);

	return 0;
}

/*
 * Resolve the MIDI Streaming interface from the probed interface, which is
 * either the MIDI Streaming interface itself or the Audio Control interface
 * listing it in its header descriptor.
 */
static int midi2_get_ms_iface(struct usb_device *const udev, const uint8_t iface,
			      uint8_t *const ms_iface)
{
	const struct usb_midi_cs_ac_header_descriptor *ac_header = NULL;
	const struct usb_if_descriptor *if_desc;
	const struct usb_desc_header *desc;
	const uint8_t *if_nrs;

	if_desc = usbh_desc_get_iface(udev, iface);
	if (if_desc == NULL) {
		LOG_ERR("Interface %u not found", iface);
		return -ENODEV;
	}

	if (if_desc->bInterfaceClass != USB_BCC_AUDIO) {
		return -ENOTSUP;
	}

	if (if_desc->bInterfaceSubClass == AUDIO_SUBCLASS_MIDISTREAMING) {
		*ms_iface = iface;
		return 0;
	}

	if (if_desc->bInterfaceSubClass != AUDIO_SUBCLASS_AUDIOCONTROL) {
		return -ENOTSUP;
	}

	desc = usbh_desc_get_next(if_desc);
	while (desc != NULL && desc->bDescriptorType != USB_DESC_INTERFACE) {
		const struct usb_midi_cs_ac_header_descriptor *const hdr = (const void *)desc;

		if (desc->bDescriptorType == USB_DESC_CS_INTERFACE &&
		    desc->bLength >= sizeof(*hdr) &&
		    hdr->bDescriptorSubtype == MS_HEADER) {
			ac_header = hdr;
			break;
		}

		desc = usbh_desc_get_next(desc);
	}

	/* The header ends with bInCollection interface numbers. */
	if (ac_header == NULL ||
	    ac_header->bLength < offsetof(struct usb_midi_cs_ac_header_descriptor,
					  baInterfaceNr1) + ac_header->bInCollection) {
		LOG_ERR("No valid Audio Control header on interface %u", iface);
		return -ENODEV;
	}

	if_nrs = (const uint8_t *)ac_header +
		 offsetof(struct usb_midi_cs_ac_header_descriptor, baInterfaceNr1);

	for (uint8_t i = 0; i < ac_header->bInCollection; i++) {
		const uint8_t nr = if_nrs[i];

		if_desc = usbh_desc_get_iface(udev, nr);
		if (if_desc != NULL &&
		    if_desc->bInterfaceClass == USB_BCC_AUDIO &&
		    if_desc->bInterfaceSubClass == AUDIO_SUBCLASS_MIDISTREAMING) {
			*ms_iface = nr;
			return 0;
		}
	}

	LOG_DBG("No MIDI Streaming interface in Audio Control interface %u", iface);

	return -ENOTSUP;
}

/* Find the bulk endpoints of the USB MIDI 2.0 alternate setting. */
static int midi2_parse_ms_iface(struct usbh_midi2_data *const data,
				struct usb_device *const udev,
				const uint8_t ms_iface)
{
	const struct usb_midi_header_descriptor *ms_header = NULL;
	const struct usb_if_descriptor *if_desc;
	const struct usb_desc_header *desc;
	uint16_t out_mps = 0;
	uint8_t in_ep = 0;
	uint8_t out_ep = 0;

	if_desc = usbh_desc_get_iface(udev, ms_iface);
	if (if_desc == NULL) {
		LOG_ERR("MIDI Streaming interface %u not found", ms_iface);
		return -ENODEV;
	}

	desc = (const void *)if_desc;
	do {
		desc = usbh_desc_get_next_alt_setting(desc);
		if_desc = (const void *)desc;
	} while (if_desc != NULL &&
		 if_desc->bInterfaceNumber == ms_iface &&
		 if_desc->bAlternateSetting != MIDI2_ALTERNATE);

	if (if_desc == NULL || if_desc->bInterfaceNumber != ms_iface) {
		LOG_WRN("Interface %u has no USB MIDI 2.0 alternate setting", ms_iface);
		return -ENOTSUP;
	}

	desc = usbh_desc_get_next(if_desc);
	while (desc != NULL && desc->bDescriptorType != USB_DESC_INTERFACE) {
		if (desc->bDescriptorType == USB_DESC_CS_INTERFACE &&
		    desc->bLength >= sizeof(*ms_header)) {
			const struct usb_midi_header_descriptor *const hdr = (const void *)desc;

			if (hdr->bDescriptorSubtype == MS_HEADER) {
				ms_header = hdr;
			}
		}

		if (desc->bDescriptorType == USB_DESC_ENDPOINT &&
		    usbh_desc_is_valid_endpoint(desc)) {
			const struct usb_ep_descriptor *const ep_desc = (const void *)desc;
			const uint8_t ep_type = ep_desc->bmAttributes & USB_EP_TRANSFER_TYPE_MASK;

			if (ep_type != USB_EP_TYPE_BULK) {
				LOG_WRN("Ignoring endpoint 0x%02x with type %u",
					ep_desc->bEndpointAddress, ep_type);
			} else if (USB_EP_DIR_IS_IN(ep_desc->bEndpointAddress)) {
				in_ep = ep_desc->bEndpointAddress;
			} else {
				out_ep = ep_desc->bEndpointAddress;
				out_mps = sys_le16_to_cpu(ep_desc->wMaxPacketSize);
			}
		}

		desc = usbh_desc_get_next(desc);
	}

	if (ms_header == NULL || sys_le16_to_cpu(ms_header->bcdMSC) != MIDI2_BCD_MSC) {
		LOG_ERR("No USB MIDI 2.0 header on interface %u alternate %u",
			ms_iface, MIDI2_ALTERNATE);
		return -ENOTSUP;
	}

	if (in_ep == 0U || out_ep == 0U) {
		LOG_ERR("Bulk endpoints not found, in 0x%02x out 0x%02x", in_ep, out_ep);
		return -ENODEV;
	}

	/* A transfer of the largest packet must still be a short packet. */
	if (USB_MPS_EP_SIZE(out_mps) <= sizeof(struct midi_ump)) {
		LOG_ERR("Endpoint 0x%02x MPS %u too small", out_ep, out_mps);
		return -ENOTSUP;
	}

	data->in_ep = in_ep;
	data->out_ep = out_ep;

	return 0;
}

static bool midi2_is_bound(struct usb_device *const udev, const uint8_t ms_iface)
{
	ARRAY_FOR_EACH(midi2_instances, i) {
		const struct usbh_midi2_data *const data = midi2_instances[i];

		if (data->udev == udev && data->ms_iface == ms_iface) {
			return true;
		}
	}

	return false;
}

static int midi2_probe(struct usbh_class_data *const c_data,
		       struct usb_device *const udev, const uint8_t iface)
{
	const struct device *const dev = c_data->priv;
	struct usbh_midi2_data *const data = dev->data;
	k_spinlock_key_t key;
	uint8_t ms_iface;
	int ret;

	LOG_DBG("Probe %s bInterfaceNumber %u", c_data->name, iface);

	if (iface == USBH_CLASS_IFNUM_DEVICE) {
		return -ENOTSUP;
	}

	ret = midi2_get_ms_iface(udev, iface, &ms_iface);
	if (ret != 0) {
		return ret;
	}

	if (ms_iface > UHC_INTERFACES_MAX) {
		LOG_ERR("Unsupported interface number %u", ms_iface);
		return -ENOTSUP;
	}

	/*
	 * Without an IAD, both the Audio Control and the MIDI Streaming
	 * interface match the filters, bind the function only once.
	 */
	if (midi2_is_bound(udev, ms_iface)) {
		LOG_DBG("Interface %u already bound", ms_iface);
		return -EBUSY;
	}

	ret = midi2_parse_ms_iface(data, udev, ms_iface);
	if (ret != 0) {
		return ret;
	}

	/*
	 * The stack calls probe with udev->mutex held, which
	 * usbh_device_interface_set() needs to take. It does not report all
	 * failures, so the resulting alternate setting is checked as well.
	 */
	ret = usbh_device_interface_set(udev, ms_iface, MIDI2_ALTERNATE, false);
	if (ret != 0 || udev->ifaces[ms_iface].alternate != MIDI2_ALTERNATE) {
		LOG_ERR("Failed to select interface %u alternate %u",
			ms_iface, MIDI2_ALTERNATE);
		return -EIO;
	}

	k_mutex_lock(&data->mutex, K_FOREVER);

	data->udev = udev;
	data->ms_iface = ms_iface;
	data->rx_words = 0U;

	ret = midi2_rx_submit(data);
	if (ret != 0) {
		data->udev = NULL;
		k_mutex_unlock(&data->mutex);
		return ret;
	}

	k_mutex_unlock(&data->mutex);

	key = k_spin_lock(&data->tx_lock);
	ring_buf_reset(&data->tx_queue);
	data->connected = true;
	k_spin_unlock(&data->tx_lock, key);

	LOG_INF("%s bound to interface %u, endpoints 0x%02x 0x%02x",
		dev->name, ms_iface, data->in_ep, data->out_ep);

	if (data->ops.connected != NULL) {
		data->ops.connected(dev);
	}

	return 0;
}

static int midi2_removed(struct usbh_class_data *const c_data)
{
	const struct device *const dev = c_data->priv;
	struct usbh_midi2_data *const data = dev->data;
	k_spinlock_key_t key;

	LOG_DBG("Removed %s", c_data->name);

	key = k_spin_lock(&data->tx_lock);
	data->connected = false;
	ring_buf_reset(&data->tx_queue);
	k_spin_unlock(&data->tx_lock, key);

	k_work_cancel(&data->tx_work);

	k_mutex_lock(&data->mutex, K_FOREVER);

	/*
	 * The UHC driver returns the dequeued transfers to the completion
	 * handlers, which release them. Clearing rx_xfer prevents the RX
	 * completion handler from resubmitting the transfer.
	 */
	if (data->tx_xfer != NULL) {
		(void)usbh_xfer_dequeue(data->udev, data->tx_xfer);
	}

	if (data->rx_xfer != NULL) {
		(void)usbh_xfer_dequeue(data->udev, data->rx_xfer);
		data->rx_xfer = NULL;
	}

	data->udev = NULL;
	data->ms_iface = 0U;
	data->in_ep = 0U;
	data->out_ep = 0U;
	data->rx_words = 0U;

	k_mutex_unlock(&data->mutex);

	if (data->ops.disconnected != NULL) {
		data->ops.disconnected(dev);
	}

	return 0;
}

static int midi2_init(struct usbh_class_data *const c_data)
{
	LOG_DBG("%s: Init MIDI 2.0 class driver", c_data->name);

	return 0;
}

int usbh_midi_send(const struct device *dev, const struct midi_ump ump)
{
	struct usbh_midi2_data *const data = dev->data;
	const size_t words = UMP_NUM_WORDS(ump);
	k_spinlock_key_t key;
	int ret = 0;

	LOG_DBG("Send MT=%X group=%X", UMP_MT(ump), UMP_GROUP(ump));

	key = k_spin_lock(&data->tx_lock);

	if (!data->connected) {
		ret = -ENODEV;
	} else if (ring_buf_space_get(&data->tx_queue) < words * MIDI2_WORD_SIZE) {
		ret = -ENOBUFS;
	} else {
		for (size_t i = 0; i < words; i++) {
			const uint32_t word = sys_cpu_to_le32(ump.data[i]);

			ring_buf_put(&data->tx_queue, (const uint8_t *)&word, sizeof(word));
		}
	}

	k_spin_unlock(&data->tx_lock, key);

	if (ret == 0) {
		k_work_submit(&data->tx_work);
	}

	return ret;
}

void usbh_midi_set_ops(const struct device *dev, const struct usbh_midi_ops *ops)
{
	struct usbh_midi2_data *const data = dev->data;

	if (ops == NULL) {
		memset(&data->ops, 0, sizeof(data->ops));
	} else {
		memcpy(&data->ops, ops, sizeof(data->ops));
	}
}

bool usbh_midi_is_connected(const struct device *dev)
{
	struct usbh_midi2_data *const data = dev->data;
	k_spinlock_key_t key;
	bool connected;

	key = k_spin_lock(&data->tx_lock);
	connected = data->connected;
	k_spin_unlock(&data->tx_lock, key);

	return connected;
}

static int usbh_midi2_preinit(const struct device *dev)
{
	struct usbh_midi2_data *const data = dev->data;

	k_mutex_init(&data->mutex);
	k_work_init(&data->tx_work, midi2_tx_work);
	ring_buf_init(&data->tx_queue, sizeof(data->tx_queue_buf), data->tx_queue_buf);

	return 0;
}

static struct usbh_class_api usbh_midi2_api = {
	.probe = midi2_probe,
	.init = midi2_init,
	.removed = midi2_removed,
};

/*
 * The function is matched on the Audio Control interface when it is the first
 * interface of the IAD or when there is no IAD, and on the MIDI Streaming
 * interface when it is the first interface of the IAD or stands alone.
 */
static struct usbh_class_filter midi2_filters[] = {
	{
		.flags = USBH_CLASS_MATCH_CODE_TRIPLE,
		.class = USB_BCC_AUDIO,
		.sub = AUDIO_SUBCLASS_MIDISTREAMING,
		.proto = 0,
	},
	{
		.flags = USBH_CLASS_MATCH_CODE_TRIPLE,
		.class = USB_BCC_AUDIO,
		.sub = AUDIO_SUBCLASS_AUDIOCONTROL,
		.proto = 0,
	},
	{0},
};

#define USBH_MIDI2_DEVICE_DEFINE(n, _)						\
	DEVICE_DEFINE(usbh_midi2_##n, "usbh_midi2_" #n,				\
		      usbh_midi2_preinit, NULL,					\
		      &usbh_midi2_data_##n, NULL,				\
		      POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEVICE,		\
		      NULL);							\
										\
	USBH_DEFINE_CLASS(midi2_##n,						\
			  &usbh_midi2_api,					\
			  (void *)DEVICE_GET(usbh_midi2_##n),			\
			  midi2_filters);					\
										\
	static struct usbh_midi2_data usbh_midi2_data_##n = {			\
		.dev = DEVICE_GET(usbh_midi2_##n),				\
	};

LISTIFY(CONFIG_USBH_MIDI2_INSTANCES_COUNT, USBH_MIDI2_DEVICE_DEFINE, ())
