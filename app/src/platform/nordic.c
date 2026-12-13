#include <zephyr/drivers/counter.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <gpiote_nrfx.h>
#include <helpers/nrfx_gppi.h>
#include <main/platform.h>
#include <nrfx_gpiote.h>
#include <nrfx_timer.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(main_nordic, CONFIG_APP_LOG_LEVEL);

#define IR_RX_GPIOTE_INST NRF_DT_GPIOTE_INST(DT_PATH(zephyr_user), ir_rx_gpios)
#define IR_RX_GPIOTE_NODE DT_NODELABEL(_CONCAT(gpiote, IR_RX_GPIOTE_INST))

#define IR_RX_TIMER_NODE DT_PROP(DT_PATH(zephyr_user), ir_rx_timer)
BUILD_ASSERT(DT_NODE_HAS_COMPAT(IR_RX_TIMER_NODE, nordic_nrf_timer),
	     "ir-rx-timer must be compatible to nordic,nrf-timer");
BUILD_ASSERT(DT_NODE_HAS_STATUS(IR_RX_TIMER_NODE, disabled),
	     "ir-rx-timer driver must be disabled, so it can be used with nrfx.");

static const struct gpio_dt_spec ir_rx_gpio = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), ir_rx_gpios);
static struct gpio_callback ir_rx_gpio_callback;
static const nrfx_gpiote_t *const ir_rx_gpio_nrfx = &GPIOTE_NRFX_INST_BY_NODE(IR_RX_GPIOTE_NODE);

static nrfx_timer_t ir_rx_timer = NRFX_TIMER_INSTANCE(DT_REG_ADDR(IR_RX_TIMER_NODE));

static struct main_platform_data *platform_data;
static uint16_t irunits_per_tick;
static bool previous_active = false;
static atomic_t rx_had_timeout = ATOMIC_INIT(1);
static struct k_spinlock rx_ringbuf_lock;

static void ir_rx_write_value(uint16_t value)
{
	K_SPINLOCK(&rx_ringbuf_lock) {
		uint8_t *data;
		uint32_t data_size = ring_buf_put_ptr(&platform_data->rx_buf, &data, 0);
		if (data_size < sizeof(value)) {
			/* The ringbuffer size must be a multiple of 2 and we always
			 * write two bytes at once.
			 */
			__ASSERT_NO_MSG(data_size == 0);
			LOG_ERR("rx ringbuffer is full, drop data");
			K_SPINLOCK_BREAK;
		}

		sys_put_be16(value, data);
		ring_buf_commit(&platform_data->rx_buf, sizeof(value));
		k_sem_give(&platform_data->rx_sem);
	}
}

static void ir_rx_timer_handler(nrf_timer_event_t event_type, void *p_context)
{
	ARG_UNUSED(p_context);

	if (event_type == NRF_TIMER_EVENT_COMPARE1) {
		LOG_DBG("timeout");
		ir_rx_write_value(0xFFFF);
		atomic_set(&rx_had_timeout, 1);
	}
}

static void ir_rx_handler(const struct device *port, struct gpio_callback *cb,
			  gpio_port_pins_t pins)
{
	bool active = gpio_pin_get_dt(&ir_rx_gpio) != 0;
	uint32_t cc = nrfx_timer_capture_get(&ir_rx_timer, NRF_TIMER_CC_CHANNEL0);
	uint16_t value = cc / irunits_per_tick;

	// LOG_DBG("ir-rx interrupt value=%d cc=%u", value, cc);

	if (active == previous_active) {
		LOG_ERR("Noise or we were too slow");
		return;
	}
	previous_active = active;

	if (atomic_clear(&rx_had_timeout)) {
		if (active) {
			/* We are at the start of the first transmission after
			 * boot or a long idle time.
			 */
		} else {
			/* The active time was long, that's weird. We already
			 * sent the special value anyway, because the timeout
			 * doesn't check the gpio state.
			 */
		}
		return;
	}

	ir_rx_write_value(value);
}

static int setup_gpios(void)
{
	int ret;

	if (!gpio_is_ready_dt(&ir_rx_gpio)) {
		LOG_ERR("ir-rx gpio is not ready");
		return -ENODEV;
	}

	ret = gpio_pin_configure_dt(&ir_rx_gpio, GPIO_INPUT);
	if (ret != 0) {
		LOG_ERR("Failed to configure ir-rx gpio: %d", ret);
		return ret;
	}

	ret = gpio_pin_interrupt_configure_dt(&ir_rx_gpio, GPIO_INT_EDGE_BOTH);
	if (ret != 0) {
		LOG_ERR("Failed to enable interrupts for ir-rx gpio: %d", ret);
		return ret;
	}

	gpio_init_callback(&ir_rx_gpio_callback, ir_rx_handler, BIT(ir_rx_gpio.pin));
	ret = gpio_add_callback_dt(&ir_rx_gpio, &ir_rx_gpio_callback);
	if (ret < 0) {
		LOG_ERR("Failed to add callback for ir-rx gpio: %d", ret);
		return ret;
	}

	return 0;
}

int main_platform_init(struct main_platform_data *platform_data_)
{
	int ret;

	IRQ_CONNECT(DT_IRQN(IR_RX_TIMER_NODE), IRQ_PRIO_LOWEST, nrfx_timer_irq_handler,
		    &ir_rx_timer, 0);

	platform_data = platform_data_;

	uint32_t base_frequency = NRF_TIMER_BASE_FREQUENCY_GET(timer_inst.p_reg);
	nrfx_timer_config_t timer_config = NRFX_TIMER_DEFAULT_CONFIG(base_frequency);
	timer_config.bit_width = NRF_TIMER_BIT_WIDTH_32;

	irunits_per_tick = IRUNITS_PER_TICK(base_frequency);

	ret = nrfx_timer_init(&ir_rx_timer, &timer_config, ir_rx_timer_handler);
	if (ret != 0) {
		LOG_ERR("Failed to init ir-rx-timer: %d", ret);
		return ret;
	}

	uint32_t timeout_ticks = nrfx_timer_ms_to_ticks(&ir_rx_timer, 100);
	nrfx_timer_extended_compare(&ir_rx_timer, NRF_TIMER_CC_CHANNEL1, timeout_ticks,
				    NRF_TIMER_SHORT_COMPARE1_STOP_MASK, true);

	nrfx_timer_clear(&ir_rx_timer);

	ret = setup_gpios();
	if (ret != 0) {
		return ret;
	}

	uint32_t event_ir_rx = nrfx_gpiote_in_event_address_get(ir_rx_gpio_nrfx, ir_rx_gpio.pin);

	nrfx_gppi_handle_t gppi_trigger_capture;
	ret = nrfx_gppi_conn_alloc(event_ir_rx,
				   nrfx_timer_capture_task_address_get(&ir_rx_timer, 0),
				   &gppi_trigger_capture);
	if (ret != 0) {
		LOG_ERR("Failed to connect gpio event to capture task: %d", ret);
		return ret;
	}

	nrfx_gppi_handle_t gppi_trigger_clear;
	ret = nrfx_gppi_conn_alloc(event_ir_rx,
				   nrfx_timer_task_address_get(&ir_rx_timer, NRF_TIMER_TASK_CLEAR),
				   &gppi_trigger_clear);
	if (ret != 0) {
		LOG_ERR("Failed to connect gpio event to clear task: %d", ret);
		return ret;
	}

	nrfx_gppi_handle_t gppi_trigger_start;
	ret = nrfx_gppi_conn_alloc(event_ir_rx,
				   nrfx_timer_task_address_get(&ir_rx_timer, NRF_TIMER_TASK_START),
				   &gppi_trigger_start);
	if (ret != 0) {
		LOG_ERR("Failed to connect gpio event to start task: %d", ret);
		return ret;
	}

	nrfx_gppi_conn_enable(gppi_trigger_capture);
	nrfx_gppi_conn_enable(gppi_trigger_clear);
	nrfx_gppi_conn_enable(gppi_trigger_start);

	return 0;
}
