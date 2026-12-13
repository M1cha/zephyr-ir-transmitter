#include <zephyr/drivers/usb/usb_buf.h>
#include <zephyr/kernel.h>
#include <main/drivers/irtoy.h>
#include <main/platform.h>
#include <main/usb.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(main, CONFIG_APP_LOG_LEVEL);

static const struct device *const irtoy_dev = DEVICE_DT_GET_ONE(zephyr_irtoy);

static const uint8_t command_reset[] = {0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t command_version[] = {'v'};
static const uint8_t command_sample[] = {'s'};

static const uint8_t __aligned(USB_BUF_ALIGN) reply_version[] = {'V', '3', '5', '3'};
static const uint8_t __aligned(USB_BUF_ALIGN) reply_sample[] = {'S', '0', '1'};

K_MEM_SLAB_DEFINE_STATIC(rx_slab, 512, 64, USB_BUF_ALIGN);
static struct net_buf_simple usb_buf = {
	.size = 512,
};

static inline void rx_buffer_send(void)
{
	if (usb_buf.__buf == NULL || usb_buf.len == 0) {
		return;
	}

	// LOG_HEXDUMP_DBG(usb_buf.data, usb_buf.len, "samples");
	int ret = irtoy_send(irtoy_dev, usb_buf.data, usb_buf.len);
	if (ret != 0) {
		LOG_ERR("Failed to send sample reply: %d", ret);
		k_mem_slab_free(&rx_slab, usb_buf.data);
	}

	usb_buf.__buf = NULL;
	usb_buf.len = 0;
}

static inline int rx_buffer_make_space_for_sample(void)
{
	int ret;

	if (usb_buf.__buf != NULL && net_buf_simple_tailroom(&usb_buf) >= sizeof(uint16_t)) {
		return 0;
	}

	rx_buffer_send();

	if (usb_buf.__buf != NULL) {
		goto out_reset;
	}

	ret = k_mem_slab_alloc(&rx_slab, (void **)&usb_buf.__buf, K_FOREVER);
	if (ret != 0) {
		LOG_ERR("Failed to allocate block from rx slab: %d", ret);
		return ret;
	}

out_reset:
	net_buf_simple_reset(&usb_buf);

	return 0;
}

static void on_command(const struct device *dev, const void *data, size_t length)
{
	int ret;

	if (length == sizeof(command_reset) && !memcmp(command_reset, data, length)) {
		LOG_DBG("Command: reset");
	} else if (length == sizeof(command_version) && !memcmp(command_version, data, length)) {
		LOG_DBG("Command: version");

		ret = irtoy_send(irtoy_dev, reply_version, sizeof(reply_version));
		if (ret != 0) {
			LOG_ERR("Failed to send version reply: %d", ret);
		}
	} else if (length == sizeof(command_sample) && !memcmp(command_sample, data, length)) {
		LOG_DBG("Command: sample");

		ret = irtoy_send(irtoy_dev, reply_sample, sizeof(reply_sample));
		if (ret != 0) {
			LOG_ERR("Failed to send sample reply: %d", ret);
		}
	} else {
		LOG_ERR("Unsupported command");
	}
}

static void send_done(const struct device *dev, void *data)
{
	if (data == reply_version) {
		LOG_DBG("Version reply sent");
	} else if (data == reply_sample) {
		LOG_DBG("Sample reply sent");
	} else {
		LOG_DBG("Data reply sent");
		k_mem_slab_free(&rx_slab, data);
	}
}

static const struct irtoy_callbacks irtoy_callbacks = {
	.on_command = on_command,
	.send_done = send_done,
};

static uint8_t __noinit rx_buf_data[512];
static struct main_platform_data platform_data = {
	.rx_buf = RING_BUF_INIT(rx_buf_data, sizeof(rx_buf_data)),
};

static void process_rx_data(struct net_buf_simple *samples)
{
	int ret;
	bool had_timeout = false;

	while (samples->len >= 2) {
		ret = rx_buffer_make_space_for_sample();
		if (ret) {
			/* This should never happen, because we wait
			 * for buffer space forever.
			 */
			return;
		}

		uint16_t sample = net_buf_simple_pull_be16(samples);
		if (sample == 0xFFFF) {
			had_timeout = true;
		}
		net_buf_simple_add_be16(&usb_buf, sample);
	}

	if (had_timeout || usb_buf.len < sizeof(uint16_t)) {
		rx_buffer_send();
	}
}

int main(void)
{
	int ret;
	struct net_buf_simple rx_buf;

	if (!device_is_ready(irtoy_dev)) {
		LOG_ERR("irtoy device not ready");
		return -ENODEV;
	}

	LOG_INF("Hello World");

	irtoy_set_callbacks(irtoy_dev, &irtoy_callbacks);
	k_sem_init(&platform_data.rx_sem, 0, 1);

	ret = main_platform_init(&platform_data);
	if (ret != 0) {
		return ret;
	}

	ret = main_usb_enable();
	if (ret != 0) {
		return ret;
	}

	for (;;) {
		ret = k_sem_take(&platform_data.rx_sem, K_MSEC(100));
		if (ret == -EAGAIN) {
			if (usb_buf.__buf != NULL && usb_buf.len > 0) {
				LOG_DBG("timeout, flush");
				rx_buffer_send();
			}
			continue;
		}

		while (!ring_buf_is_empty(&platform_data.rx_buf)) {
			uint8_t *data;
			uint32_t data_size = ring_buf_get_ptr(&platform_data.rx_buf, &data, 0);

			net_buf_simple_init_with_data(&rx_buf, data,
						      ROUND_DOWN(data_size, sizeof(uint16_t)));

			process_rx_data(&rx_buf);
			ring_buf_consume(&platform_data.rx_buf, data_size);
		}
	}

	return 0;
}
