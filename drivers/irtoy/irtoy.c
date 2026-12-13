/*
 * Copyright (c) 2022 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT zephyr_irtoy

#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/usb/class/usb_cdc.h>
#include <zephyr/usb/usb_ch9.h>
#include <zephyr/usb/usbd.h>
#include <main/drivers/irtoy.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(usbd_irtoy, CONFIG_USBD_IRTOY_LOG_LEVEL);

#define CDC_ACM_CLASS_ENABLED      0
#define CDC_ACM_DEFAULT_INT_EP_MPS 16
#define CDC_ACM_FS_INT_EP_INTERVAL USB_FS_INT_EP_INTERVAL(10000U)
#define CDC_ACM_HS_INT_EP_INTERVAL USB_HS_INT_EP_INTERVAL(10000U)

struct usbd_cdc_acm_desc {
	struct usb_association_descriptor iad;
	struct usb_if_descriptor if0;
	struct cdc_header_descriptor if0_header;
	struct cdc_cm_descriptor if0_cm;
	struct cdc_acm_descriptor if0_acm;
	struct cdc_union_descriptor if0_union;
	struct usb_ep_descriptor if0_int_ep;

	struct usb_if_descriptor if1;
	struct usb_ep_descriptor if1_in_ep;
	struct usb_ep_descriptor if1_out_ep;

#if USBD_SUPPORTS_HIGH_SPEED
	struct usb_ep_descriptor if0_hs_int_ep;
	struct usb_ep_descriptor if1_hs_in_ep;
	struct usb_ep_descriptor if1_hs_out_ep;
#endif

	struct usb_desc_header nil_desc;
};

struct cdc_acm_uart_config {
	struct usbd_class_data *c_data;
	struct usbd_desc_node *const if_desc_data;
	struct usbd_cdc_acm_desc *const desc;
	const struct usb_desc_header *const *const fs_desc;
	const struct usb_desc_header *const *const hs_desc;

	struct net_buf_pool *pool_out;
	struct net_buf_pool *pool_in;
};

struct cdc_acm_uart_data {
	const struct device *dev;
	atomic_t state;
	struct k_sem in_sem;
	struct k_work output_work;
	const struct irtoy_callbacks *callbacks;
};

static uint8_t cdc_acm_get_int_in(struct usbd_class_data *const c_data)
{
	const struct device *dev = usbd_class_get_private(c_data);
	const struct cdc_acm_uart_config *cfg = dev->config;
	struct usbd_cdc_acm_desc *desc = cfg->desc;

#if USBD_SUPPORTS_HIGH_SPEED
	if (usbd_bus_speed(usbd_class_get_ctx(c_data)) == USBD_SPEED_HS) {
		return desc->if0_hs_int_ep.bEndpointAddress;
	}
#endif

	return desc->if0_int_ep.bEndpointAddress;
}

static uint8_t cdc_acm_get_bulk_in(struct usbd_class_data *const c_data)
{
	const struct device *dev = usbd_class_get_private(c_data);
	const struct cdc_acm_uart_config *cfg = dev->config;
	struct usbd_cdc_acm_desc *desc = cfg->desc;

#if USBD_SUPPORTS_HIGH_SPEED
	if (usbd_bus_speed(usbd_class_get_ctx(c_data)) == USBD_SPEED_HS) {
		return desc->if1_hs_in_ep.bEndpointAddress;
	}
#endif

	return desc->if1_in_ep.bEndpointAddress;
}

static uint8_t cdc_acm_get_bulk_out(struct usbd_class_data *const c_data)
{
	const struct device *dev = usbd_class_get_private(c_data);
	const struct cdc_acm_uart_config *cfg = dev->config;
	struct usbd_cdc_acm_desc *desc = cfg->desc;

#if USBD_SUPPORTS_HIGH_SPEED
	if (usbd_bus_speed(usbd_class_get_ctx(c_data)) == USBD_SPEED_HS) {
		return desc->if1_hs_out_ep.bEndpointAddress;
	}
#endif

	return desc->if1_out_ep.bEndpointAddress;
}

static int usbd_cdc_acm_request(struct usbd_class_data *const c_data, struct net_buf *buf, int err)
{
	struct usbd_context *uds_ctx = usbd_class_get_ctx(c_data);
	const struct device *dev = usbd_class_get_private(c_data);
	struct cdc_acm_uart_data *data = dev->data;
	struct udc_buf_info *bi;

	bi = udc_get_buf_info(buf);
	if (err) {
		if (err == -ECONNABORTED) {
			LOG_WRN("request ep 0x%02x, len %u cancelled", bi->ep, buf->len);
		} else {
			LOG_ERR("request ep 0x%02x, len %u failed", bi->ep, buf->len);
		}
	}

	if (bi->ep == cdc_acm_get_bulk_out(c_data)) {
		/* RX transfer completion */

		if (err == 0) {
			LOG_HEXDUMP_INF(buf->data, buf->len, "received data");
			if (data->callbacks && data->callbacks->on_command) {
				data->callbacks->on_command(dev, buf->data, buf->len);
			}
		}

		k_work_submit(&data->output_work);
	}

	if (bi->ep == cdc_acm_get_bulk_in(c_data)) {
		if (data->callbacks && data->callbacks->send_done) {
			data->callbacks->send_done(dev, buf->__buf);
		} else {
			k_sem_give(&data->in_sem);
		}
	}

	return usbd_ep_buf_free(uds_ctx, buf);
}

static void usbd_cdc_acm_update(struct usbd_class_data *const c_data, uint8_t iface,
				uint8_t alternate)
{
	LOG_DBG("New configuration, interface %u alternate %u", iface, alternate);
}

static void usbd_cdc_acm_enable(struct usbd_class_data *const c_data)
{
	const struct device *dev = usbd_class_get_private(c_data);
	struct cdc_acm_uart_data *data = dev->data;

	atomic_set_bit(&data->state, CDC_ACM_CLASS_ENABLED);
	LOG_DBG("Configuration enabled");

	k_work_submit(&data->output_work);
}

static void usbd_cdc_acm_disable(struct usbd_class_data *const c_data)
{
	const struct device *dev = usbd_class_get_private(c_data);
	struct cdc_acm_uart_data *data = dev->data;

	atomic_clear_bit(&data->state, CDC_ACM_CLASS_ENABLED);
	LOG_DBG("Configuration disabled");
}

static void usbd_cdc_acm_suspended(struct usbd_class_data *const c_data)
{
	LOG_DBG("Configuration suspended");
}

static void usbd_cdc_acm_resumed(struct usbd_class_data *const c_data)
{
	LOG_DBG("Configuration resumed");
}

static const void *usbd_cdc_acm_get_desc(struct usbd_class_data *const c_data,
					 const enum usbd_speed speed)
{
	const struct device *dev = usbd_class_get_private(c_data);
	const struct cdc_acm_uart_config *cfg = dev->config;

	if (USBD_SUPPORTS_HIGH_SPEED && speed == USBD_SPEED_HS) {
		return cfg->hs_desc;
	}

	return cfg->fs_desc;
}

static struct net_buf *usbd_cdc_acm_cth(struct usbd_class_data *const c_data,
					const struct usb_setup_packet *const setup)
{
	LOG_DBG("bmRequestType 0x%02x bRequest 0x%02x unsupported", setup->bmRequestType,
		setup->bRequest);
	return NULL;
}

static int usbd_cdc_acm_ctd(struct usbd_class_data *const c_data,
			    const struct usb_setup_packet *const setup,
			    const struct net_buf *const buf)
{
	switch (setup->bRequest) {
	case SET_CONTROL_LINE_STATE:
	case SET_LINE_CODING:
		return 0;

	default:
		break;
	}

	LOG_DBG("bmRequestType 0x%02x bRequest 0x%02x unsupported", setup->bmRequestType,
		setup->bRequest);
	return -ENOTSUP;
}

static int usbd_cdc_acm_init(struct usbd_class_data *const c_data)
{
	struct usbd_context *uds_ctx = usbd_class_get_ctx(c_data);
	const struct device *dev = usbd_class_get_private(c_data);
	const struct cdc_acm_uart_config *cfg = dev->config;
	struct usbd_cdc_acm_desc *desc = cfg->desc;

	LOG_DBG("CDC ACM class %s init", c_data->name);

	desc->if0_union.bControlInterface = desc->if0.bInterfaceNumber;
	desc->if0_union.bSubordinateInterface0 = desc->if1.bInterfaceNumber;
	desc->if0_cm.bDataInterface = desc->if1.bInterfaceNumber;

	if (cfg->if_desc_data != NULL && desc->if0.iInterface == 0) {
		if (usbd_add_descriptor(uds_ctx, cfg->if_desc_data)) {
			LOG_ERR("Failed to add interface string descriptor");
		} else {
			desc->if0.iInterface = usbd_str_desc_get_idx(cfg->if_desc_data);
		}
	}

	return 0;
}

static void usbd_cdc_acm_shutdown(struct usbd_class_data *const c_data)
{
	LOG_DBG("CDC ACM class %s shutdown", c_data->name);
}

static struct net_buf *cdc_acm_buf_alloc_out(const struct cdc_acm_uart_config *const cfg,
					     const uint8_t ep)
{
	struct net_buf *buf = NULL;
	struct udc_buf_info *bi;

	buf = net_buf_alloc(cfg->pool_out, K_NO_WAIT);
	if (!buf) {
		return NULL;
	}

	bi = udc_get_buf_info(buf);
	bi->ep = ep;

	return buf;
}

static struct net_buf *cdc_acm_buf_alloc_in(const struct cdc_acm_uart_config *const cfg,
					    const uint16_t size, void *const data, const uint8_t ep)
{
	struct net_buf *buf = NULL;
	struct udc_buf_info *bi;

	__ASSERT(IS_UDC_ALIGNED(data), "Application provided unaligned buffer");

	buf = net_buf_alloc_with_data(cfg->pool_in, data, size, K_NO_WAIT);
	if (!buf) {
		return NULL;
	}

	bi = udc_get_buf_info(buf);
	bi->ep = ep;

	return buf;
}

static void cdc_acm_output_handler(struct k_work *work)
{
	struct cdc_acm_uart_data *data = CONTAINER_OF(work, struct cdc_acm_uart_data, output_work);
	const struct device *dev = data->dev;
	const struct cdc_acm_uart_config *cfg = dev->config;
	struct usbd_class_data *c_data = cfg->c_data;
	struct net_buf *buf;

	if (!atomic_test_bit(&data->state, CDC_ACM_CLASS_ENABLED)) {
		return;
	}

	buf = cdc_acm_buf_alloc_out(cfg, cdc_acm_get_bulk_out(c_data));
	if (buf == NULL) {
		LOG_ERR("Failed to allocate buffer");
		return;
	}

	if (usbd_ep_enqueue(c_data, buf)) {
		net_buf_unref(buf);
		LOG_ERR("Failed to enqueue buffer");
	}
}

static int usbd_cdc_acm_preinit(const struct device *dev)
{
	struct cdc_acm_uart_data *const data = dev->data;

	k_sem_init(&data->in_sem, 0, 1);
	k_work_init(&data->output_work, cdc_acm_output_handler);

	return 0;
}

void irtoy_set_callbacks(const struct device *dev, const struct irtoy_callbacks *callbacks)
{
	struct cdc_acm_uart_data *const data = dev->data;

	data->callbacks = callbacks;
}

int irtoy_send(const struct device *dev, const void *buffer, size_t size)
{
	const struct cdc_acm_uart_config *cfg = dev->config;
	struct cdc_acm_uart_data *const data = dev->data;
	struct usbd_class_data *c_data = cfg->c_data;
	struct net_buf *buf;
	int ret;

	__ASSERT(IS_ALIGNED(report, sizeof(void *)), "Report buffer is not aligned");

	if (!atomic_test_bit(&data->state, CDC_ACM_CLASS_ENABLED)) {
		return -EACCES;
	}

	buf = cdc_acm_buf_alloc_in(cfg, size, (void *)buffer, cdc_acm_get_bulk_in(c_data));
	if (buf == NULL) {
		LOG_ERR("Failed to allocate net_buf");
		return -ENOMEM;
	}

	ret = usbd_ep_enqueue(c_data, buf);
	if (ret) {
		net_buf_unref(buf);
		return ret;
	}

	if (data->callbacks == NULL || data->callbacks->send_done == NULL) {
		k_sem_take(&data->in_sem, K_FOREVER);
	}

	return 0;
}

static const struct usbd_class_api usbd_cdc_acm_api = {
	.request = usbd_cdc_acm_request,
	.update = usbd_cdc_acm_update,
	.enable = usbd_cdc_acm_enable,
	.disable = usbd_cdc_acm_disable,
	.suspended = usbd_cdc_acm_suspended,
	.resumed = usbd_cdc_acm_resumed,
	.control_to_host = usbd_cdc_acm_cth,
	.control_to_dev = usbd_cdc_acm_ctd,
	.init = usbd_cdc_acm_init,
	.shutdown = usbd_cdc_acm_shutdown,
	.get_desc = usbd_cdc_acm_get_desc,
};

#define CDC_ACM_DEFINE_DESCRIPTOR_HS(n)                                                            \
	.if0_hs_int_ep =                                                                           \
		{                                                                                  \
			.bLength = sizeof(struct usb_ep_descriptor),                               \
			.bDescriptorType = USB_DESC_ENDPOINT,                                      \
			.bEndpointAddress = 0x81,                                                  \
			.bmAttributes = USB_EP_TYPE_INTERRUPT,                                     \
			.wMaxPacketSize = sys_cpu_to_le16(CDC_ACM_DEFAULT_INT_EP_MPS),             \
			.bInterval = CDC_ACM_HS_INT_EP_INTERVAL,                                   \
		},                                                                                 \
                                                                                                   \
	.if1_hs_in_ep =                                                                            \
		{                                                                                  \
			.bLength = sizeof(struct usb_ep_descriptor),                               \
			.bDescriptorType = USB_DESC_ENDPOINT,                                      \
			.bEndpointAddress = 0x82,                                                  \
			.bmAttributes = USB_EP_TYPE_BULK,                                          \
			.wMaxPacketSize = sys_cpu_to_le16(512U),                                   \
			.bInterval = 0,                                                            \
		},                                                                                 \
                                                                                                   \
	.if1_hs_out_ep = {                                                                         \
		.bLength = sizeof(struct usb_ep_descriptor),                                       \
		.bDescriptorType = USB_DESC_ENDPOINT,                                              \
		.bEndpointAddress = 0x01,                                                          \
		.bmAttributes = USB_EP_TYPE_BULK,                                                  \
		.wMaxPacketSize = sys_cpu_to_le16(512U),                                           \
		.bInterval = 0,                                                                    \
	},

#define CDC_ACM_DEFINE_DESCRIPTOR(n)                                                               \
	static struct usbd_cdc_acm_desc cdc_acm_desc_##n = {                                       \
		.iad =                                                                             \
			{                                                                          \
				.bLength = sizeof(struct usb_association_descriptor),              \
				.bDescriptorType = USB_DESC_INTERFACE_ASSOC,                       \
				.bFirstInterface = 0,                                              \
				.bInterfaceCount = 0x02,                                           \
				.bFunctionClass = USB_BCC_CDC_CONTROL,                             \
				.bFunctionSubClass = ACM_SUBCLASS,                                 \
				.bFunctionProtocol = 0,                                            \
				.iFunction = 0,                                                    \
			},                                                                         \
                                                                                                   \
		.if0 =                                                                             \
			{                                                                          \
				.bLength = sizeof(struct usb_if_descriptor),                       \
				.bDescriptorType = USB_DESC_INTERFACE,                             \
				.bInterfaceNumber = 0,                                             \
				.bAlternateSetting = 0,                                            \
				.bNumEndpoints = 1,                                                \
				.bInterfaceClass = USB_BCC_CDC_CONTROL,                            \
				.bInterfaceSubClass = ACM_SUBCLASS,                                \
				.bInterfaceProtocol = 0,                                           \
				.iInterface = 0,                                                   \
			},                                                                         \
                                                                                                   \
		.if0_header =                                                                      \
			{                                                                          \
				.bFunctionLength = sizeof(struct cdc_header_descriptor),           \
				.bDescriptorType = USB_DESC_CS_INTERFACE,                          \
				.bDescriptorSubtype = HEADER_FUNC_DESC,                            \
				.bcdCDC = sys_cpu_to_le16(USB_SRN_1_1),                            \
			},                                                                         \
                                                                                                   \
		.if0_cm =                                                                          \
			{                                                                          \
				.bFunctionLength = sizeof(struct cdc_cm_descriptor),               \
				.bDescriptorType = USB_DESC_CS_INTERFACE,                          \
				.bDescriptorSubtype = CALL_MANAGEMENT_FUNC_DESC,                   \
				.bmCapabilities = 0,                                               \
				.bDataInterface = 1,                                               \
			},                                                                         \
                                                                                                   \
		.if0_acm =                                                                         \
			{                                                                          \
				.bFunctionLength = sizeof(struct cdc_acm_descriptor),              \
				.bDescriptorType = USB_DESC_CS_INTERFACE,                          \
				.bDescriptorSubtype =                                              \
					ACM_FUNC_DESC, /* See CDC PSTN Subclass Chapter 5.3.2 */   \
				.bmCapabilities = BIT(1),                                          \
			},                                                                         \
                                                                                                   \
		.if0_union =                                                                       \
			{                                                                          \
				.bFunctionLength = sizeof(struct cdc_union_descriptor),            \
				.bDescriptorType = USB_DESC_CS_INTERFACE,                          \
				.bDescriptorSubtype = UNION_FUNC_DESC,                             \
				.bControlInterface = 0,                                            \
				.bSubordinateInterface0 = 1,                                       \
			},                                                                         \
                                                                                                   \
		.if0_int_ep =                                                                      \
			{                                                                          \
				.bLength = sizeof(struct usb_ep_descriptor),                       \
				.bDescriptorType = USB_DESC_ENDPOINT,                              \
				.bEndpointAddress = 0x81,                                          \
				.bmAttributes = USB_EP_TYPE_INTERRUPT,                             \
				.wMaxPacketSize = sys_cpu_to_le16(CDC_ACM_DEFAULT_INT_EP_MPS),     \
				.bInterval = CDC_ACM_FS_INT_EP_INTERVAL,                           \
			},                                                                         \
                                                                                                   \
		.if1 =                                                                             \
			{                                                                          \
				.bLength = sizeof(struct usb_if_descriptor),                       \
				.bDescriptorType = USB_DESC_INTERFACE,                             \
				.bInterfaceNumber = 1,                                             \
				.bAlternateSetting = 0,                                            \
				.bNumEndpoints = 2,                                                \
				.bInterfaceClass = USB_BCC_CDC_DATA,                               \
				.bInterfaceSubClass = 0,                                           \
				.bInterfaceProtocol = 0,                                           \
				.iInterface = 0,                                                   \
			},                                                                         \
                                                                                                   \
		.if1_in_ep =                                                                       \
			{                                                                          \
				.bLength = sizeof(struct usb_ep_descriptor),                       \
				.bDescriptorType = USB_DESC_ENDPOINT,                              \
				.bEndpointAddress = 0x82,                                          \
				.bmAttributes = USB_EP_TYPE_BULK,                                  \
				.wMaxPacketSize = sys_cpu_to_le16(64U),                            \
				.bInterval = 0,                                                    \
			},                                                                         \
                                                                                                   \
		.if1_out_ep =                                                                      \
			{                                                                          \
				.bLength = sizeof(struct usb_ep_descriptor),                       \
				.bDescriptorType = USB_DESC_ENDPOINT,                              \
				.bEndpointAddress = 0x01,                                          \
				.bmAttributes = USB_EP_TYPE_BULK,                                  \
				.wMaxPacketSize = sys_cpu_to_le16(64U),                            \
				.bInterval = 0,                                                    \
			},                                                                         \
                                                                                                   \
		COND_CODE_1(USBD_SUPPORTS_HIGH_SPEED,					\
		    (CDC_ACM_DEFINE_DESCRIPTOR_HS(n)),				\
		    ())                                        \
                                                                                                   \
							       .nil_desc =                         \
							       {                                   \
								       .bLength = 0,               \
								       .bDescriptorType = 0,       \
							       },                                  \
		};                                                                                 \
                                                                                                   \
	const static struct usb_desc_header *const cdc_acm_fs_desc_##n[] = {                       \
		(struct usb_desc_header *)&cdc_acm_desc_##n.iad,                                   \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if0,                                   \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if0_header,                            \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if0_cm,                                \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if0_acm,                               \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if0_union,                             \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if0_int_ep,                            \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if1,                                   \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if1_in_ep,                             \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if1_out_ep,                            \
		(struct usb_desc_header *)&cdc_acm_desc_##n.nil_desc,                              \
	}

#define CDC_ACM_DEFINE_HS_DESC_HEADER(n)                                                           \
	const static struct usb_desc_header *const cdc_acm_hs_desc_##n[] = {                       \
		(struct usb_desc_header *)&cdc_acm_desc_##n.iad,                                   \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if0,                                   \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if0_header,                            \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if0_cm,                                \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if0_acm,                               \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if0_union,                             \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if0_hs_int_ep,                         \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if1,                                   \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if1_hs_in_ep,                          \
		(struct usb_desc_header *)&cdc_acm_desc_##n.if1_hs_out_ep,                         \
		(struct usb_desc_header *)&cdc_acm_desc_##n.nil_desc,                              \
	};

#define CDC_ACM_RX_BUF_COUNT(n) 64

#define CDC_ACM_TX_BUF_COUNT(n) 64

#define USBD_CDC_ACM_DT_DEVICE_DEFINE(n)                                                           \
	BUILD_ASSERT(DT_INST_ON_BUS(n, usb),                                                       \
		     "node " DT_NODE_PATH(                                                         \
			     DT_DRV_INST(n)) " is not assigned to a USB device controller");       \
                                                                                                   \
	CDC_ACM_DEFINE_DESCRIPTOR(n);                                                              \
	COND_CODE_1(USBD_SUPPORTS_HIGH_SPEED,					\
		    (CDC_ACM_DEFINE_HS_DESC_HEADER(n)),				\
		    ())                                                \
                                                                                                   \
	USBD_DEFINE_CLASS(cdc_acm_##n, &usbd_cdc_acm_api, (void *)DEVICE_DT_GET(DT_DRV_INST(n)),   \
			  NULL);                                                                   \
                                                                                                   \
	BUILD_ASSERT(CDC_ACM_TX_BUF_COUNT(n) >= 2,                                                 \
		     "tx-fifo-size must be greater than the bulk endpoint MPS");                   \
	UDC_BUF_POOL_DEFINE(cdc_acm_buf_pool_in_##n, CDC_ACM_TX_BUF_COUNT(n), USBD_MAX_BULK_MPS,   \
			    sizeof(struct udc_buf_info), NULL);                                    \
	UDC_BUF_POOL_DEFINE(cdc_acm_buf_pool_out_##n, CDC_ACM_RX_BUF_COUNT(n), USBD_MAX_BULK_MPS,  \
			    sizeof(struct udc_buf_info), NULL);                                    \
                                                                                                   \
	static const struct cdc_acm_uart_config uart_config_##n = {                                \
		.c_data = &cdc_acm_##n,                                                            \
		.desc = &cdc_acm_desc_##n,                                                         \
		.fs_desc = cdc_acm_fs_desc_##n,                                                    \
		.hs_desc = COND_CODE_1(USBD_SUPPORTS_HIGH_SPEED,		\
				       (cdc_acm_hs_desc_##n,), (NULL,)) .pool_in = &cdc_acm_buf_pool_in_##n,              \
					.pool_out = &cdc_acm_buf_pool_out_##n,                     \
		};                                                                                 \
                                                                                                   \
	static struct cdc_acm_uart_data uart_data_##n = {                                          \
		.dev = DEVICE_DT_GET(DT_DRV_INST(n)),                                              \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, usbd_cdc_acm_preinit, NULL, &uart_data_##n, &uart_config_##n,     \
			      POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEVICE, NULL);

DT_INST_FOREACH_STATUS_OKAY(USBD_CDC_ACM_DT_DEVICE_DEFINE);
