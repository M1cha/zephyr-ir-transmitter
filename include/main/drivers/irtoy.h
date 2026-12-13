#ifndef MAIN_INCLUDE_DRIVERS_IRTOY_H_
#define MAIN_INCLUDE_DRIVERS_IRTOY_H_

struct irtoy_callbacks {
	void (*on_command)(const struct device *dev, const void *data, size_t length);
	void (*send_done)(const struct device *dev, void *data);
};

void irtoy_set_callbacks(const struct device *dev, const struct irtoy_callbacks *callbacks);
int irtoy_send(const struct device *dev, const void *data, size_t length);

#endif /* MAIN_INCLUDE_DRIVERS_IRTOY_H_ */
