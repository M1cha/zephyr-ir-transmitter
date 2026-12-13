#ifndef MAIN_INCLUDE_PLATFORM_H_
#define MAIN_INCLUDE_PLATFORM_H_

#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>

#define US_PER_IRUNIT          21
#define IRUNITS_PER_TICK(freq) (freq * US_PER_IRUNIT / USEC_PER_SEC)

struct main_platform_data {
	struct ring_buf rx_buf;
	struct k_sem rx_sem;
};

int main_platform_init(struct main_platform_data *platform_data);

#endif /* MAIN_INCLUDE_PLATFORM_H_ */
