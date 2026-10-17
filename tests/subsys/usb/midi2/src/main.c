/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/audio/midi.h>
#include <zephyr/device.h>
#include <zephyr/drivers/usb/uhc.h>
#include <zephyr/logging/log.h>
#include <zephyr/usb/class/usbd_midi2.h>
#include <zephyr/usb/class/usbh_midi2.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/usb/usbh.h>
#include <zephyr/ztest.h>
#include <sample_usbd.h>

LOG_MODULE_REGISTER(app, LOG_LEVEL_INF);

static const struct device *const midi_dev = DEVICE_DT_GET(DT_NODELABEL(usb_midi));
static const struct device *midi_host;

#define RX_QUEUE_LEN 64

K_MSGQ_DEFINE(dev_rx_q, sizeof(struct midi_ump), RX_QUEUE_LEN, 4);
K_MSGQ_DEFINE(host_rx_q, sizeof(struct midi_ump), RX_QUEUE_LEN, 4);
static K_SEM_DEFINE(host_connected, 0, 1);
static K_SEM_DEFINE(host_disconnected, 0, 1);
static K_SEM_DEFINE(dev_ready, 0, 1);

/* One packet of each size and of several message types. */
static const struct midi_ump test_umps[] = {
	/* MIDI 1.0 Note On, group 1, channel 2 */
	UMP_MIDI1_CHANNEL_VOICE(1, UMP_MIDI_NOTE_ON, 2, 60, 100),
	/* System Real Time Timing Clock */
	UMP_SYS_RT_COMMON(0, UMP_SYS_TIMING_CLOCK, 0, 0),
	/* Complete 64-bit System Exclusive (7-bit) with 6 bytes */
	{.data = {0x30067e7f, 0x06010000}},
	/* MIDI 2.0 Note On, velocity 0xabcd */
	{.data = {0x40903c00, 0xabcd0000}},
	/* Flex Data Set Tempo */
	{.data = {0xd0100000, 0x02faf080, 0x00000000, 0x00000000}},
	/* UMP Stream Endpoint Discovery */
	{.data = {0xf0000101, 0x0000001f, 0x00000000, 0x00000000}},
};

static void dev_rx_packet_cb(const struct device *dev, const struct midi_ump ump)
{
	ARG_UNUSED(dev);

	if (k_msgq_put(&dev_rx_q, &ump, K_NO_WAIT) != 0) {
		LOG_ERR("Device RX queue full");
	}
}

static void dev_ready_cb(const struct device *dev, const bool ready)
{
	ARG_UNUSED(dev);

	if (ready) {
		k_sem_give(&dev_ready);
	}
}

static const struct usbd_midi_ops dev_ops = {
	.rx_packet_cb = dev_rx_packet_cb,
	.ready_cb = dev_ready_cb,
};

static void host_connected_cb(const struct device *dev)
{
	ARG_UNUSED(dev);

	k_sem_give(&host_connected);
}

static void host_disconnected_cb(const struct device *dev)
{
	ARG_UNUSED(dev);

	k_sem_give(&host_disconnected);
}

static void host_rx_packet_cb(const struct device *dev, const struct midi_ump ump)
{
	ARG_UNUSED(dev);

	if (k_msgq_put(&host_rx_q, &ump, K_NO_WAIT) != 0) {
		LOG_ERR("Host RX queue full");
	}
}

static const struct usbh_midi_ops host_ops = {
	.connected = host_connected_cb,
	.disconnected = host_disconnected_cb,
	.rx_packet_cb = host_rx_packet_cb,
};

static void expect_ump(struct k_msgq *const q, const struct midi_ump *const expected)
{
	struct midi_ump ump;

	zassert_ok(k_msgq_get(q, &ump, K_MSEC(10)), "UMP 0x%08x not received",
		   expected->data[0]);

	for (size_t i = 0; i < UMP_NUM_WORDS(*expected); i++) {
		zassert_equal(ump.data[i], expected->data[i],
			      "UMP word %zu is 0x%08x, expected 0x%08x",
			      i, ump.data[i], expected->data[i]);
	}
}

ZTEST(usb_midi2_test, test_connected)
{
	zassert_true(usbh_midi_is_connected(midi_host), "Host is not connected");
}

typedef int(* sendfunc)(const struct device *, struct midi_ump);

static inline void test_send_ump(const struct device *send_dev, sendfunc f, struct k_msgq *rx_q)
{
	int err;

	ARRAY_FOR_EACH(test_umps, i) {
		err = f(send_dev, test_umps[i]);
		zassert_ok(err, "send(ump) failed with %d", err);
		expect_ump(rx_q, &test_umps[i]);
	}
}

ZTEST(usb_midi2_test, test_host_to_device)
{
	test_send_ump(midi_host, usbh_midi_send, &dev_rx_q);
}

ZTEST(usb_midi2_test, test_device_to_host)
{
	test_send_ump(midi_dev, usbd_midi_send, &host_rx_q);
}

/*
 * Queue more packets than fit in a single transfer, retrying while the
 * transmit queue is full, and check that all of them arrive in order.
 */
ZTEST(usb_midi2_test, test_host_to_device_burst)
{
	const size_t count = RX_QUEUE_LEN;
	int err;

	for (size_t n = 0; n < count; n++) {
		const struct midi_ump *const ump = &test_umps[n % ARRAY_SIZE(test_umps)];

		for (int retry = 0; retry < 1000; retry++) {
			err = usbh_midi_send(midi_host, *ump);
			if (err != -ENOBUFS) {
				break;
			}

			k_msleep(1);
		}

		zassert_ok(err, "usbh_midi_send() failed with %d (packet %zu)", err, n);
	}

	for (size_t n = 0; n < count; n++) {
		expect_ump(&dev_rx_q, &test_umps[n % ARRAY_SIZE(test_umps)]);
	}
}

static struct usbd_context *test_usbd;

USBH_CONTROLLER_DEFINE(test_uhs_ctx, DEVICE_DT_GET(DT_NODELABEL(zephyr_uhc0)));

struct usbh_context *const uhs_ctx = &test_uhs_ctx;

static void *usb_midi2_test_setup(void)
{
	int ret;

	usbd_midi_set_ops(midi_dev, &dev_ops);

	midi_host = device_get_binding("usbh_midi2_0");
	zassert_not_null(midi_host, "No USB host MIDI 2.0 instance available");
	usbh_midi_set_ops(midi_host, &host_ops);

	zassert_false(usbh_midi_is_connected(midi_host), "Host connected before enumeration");
	ret = usbh_midi_send(midi_host, test_umps[0]);
	zassert_equal(ret, -ENODEV, "Send without device returned %d", ret);

	ret = usbh_init(uhs_ctx);
	zassert_ok(ret, "Failed to initialize USB host");

	ret = usbh_enable(uhs_ctx);
	zassert_ok(ret, "Failed to enable USB host");

	ret = uhc_bus_reset(uhs_ctx->dev);
	zassert_ok(ret, "Failed to signal bus reset");

	ret = uhc_bus_resume(uhs_ctx->dev);
	zassert_ok(ret, "Failed to signal bus resume");

	ret = uhc_sof_enable(uhs_ctx->dev);
	zassert_ok(ret, "Failed to enable SoF generator");

	LOG_INF("Host controller enabled");

	test_usbd = sample_usbd_setup_device(NULL);
	zassert_not_null(test_usbd, "Failed to setup USB device");

	ret = usbd_init(test_usbd);
	zassert_ok(ret, "Failed to initialize device support");

	ret = usbd_enable(test_usbd);
	zassert_ok(ret, "Failed to enable device support");

	LOG_INF("Device support enabled");

	zassert_ok(k_sem_take(&host_connected, K_SECONDS(2)), "Host class not bound");
	zassert_ok(k_sem_take(&dev_ready, K_SECONDS(2)),
		   "Device MIDI 2.0 alternate setting not selected");

	return NULL;
}

static void usb_midi2_test_teardown(void *f)
{
	int ret;

	ARG_UNUSED(f);

	ret = usbd_disable(test_usbd);
	zassert_ok(ret, "Failed to disable device support");

	ret = usbd_shutdown(test_usbd);
	zassert_ok(ret, "Failed to shutdown device support");

	LOG_INF("Device support disabled");

	zassert_ok(k_sem_take(&host_disconnected, K_SECONDS(1)), "Host class not removed");
	zassert_false(usbh_midi_is_connected(midi_host), "Host still connected");
	ret = usbh_midi_send(midi_host, test_umps[0]);
	zassert_equal(ret, -ENODEV, "Send after removal returned %d", ret);

	ret = usbh_disable(uhs_ctx);
	zassert_ok(ret, "Failed to disable USB host");

	ret = usbh_shutdown(uhs_ctx);
	zassert_ok(ret, "Failed to shutdown host support");

	LOG_INF("Host controller disabled");
}

static void usb_midi2_test_before(void *f)
{
	ARG_UNUSED(f);

	k_msgq_purge(&dev_rx_q);
	k_msgq_purge(&host_rx_q);
}

ZTEST_SUITE(usb_midi2_test, NULL,
	    usb_midi2_test_setup, usb_midi2_test_before,
	    NULL, usb_midi2_test_teardown);
