/*
 * The two GPIO character device v2 requests the gpio backend uses
 * (include/uapi/linux/gpio.h, stable ABI since 5.10). Carried here because
 * the headers of the 3.10-era toolchains do not have linux/gpio.h at all.
 */
#ifndef GPIO_UAPI_H
#define GPIO_UAPI_H

#include <stdint.h>
#include <sys/ioctl.h>

#define GPIO_MAX_NAME_SIZE 32
#define GPIO_V2_LINES_MAX 64
#define GPIO_V2_LINE_NUM_ATTRS_MAX 10
#define GPIO_V2_LINE_FLAG_ACTIVE_LOW (1ULL << 1)
#define GPIO_V2_LINE_FLAG_OUTPUT (1ULL << 3)

struct gpio_v2_line_attribute {
	uint32_t id;
	uint32_t padding;
	uint64_t value;
} __attribute__((aligned(8)));

struct gpio_v2_line_config_attribute {
	struct gpio_v2_line_attribute attr;
	uint64_t mask;
} __attribute__((aligned(8)));

struct gpio_v2_line_config {
	uint64_t flags;
	uint32_t num_attrs;
	uint32_t padding[5];
	struct gpio_v2_line_config_attribute attrs[GPIO_V2_LINE_NUM_ATTRS_MAX];
} __attribute__((aligned(8)));

struct gpio_v2_line_request {
	uint32_t offsets[GPIO_V2_LINES_MAX];
	char consumer[GPIO_MAX_NAME_SIZE];
	struct gpio_v2_line_config config;
	uint32_t num_lines;
	uint32_t event_buffer_size;
	uint32_t padding[5];
	int32_t fd;
} __attribute__((aligned(8)));

struct gpio_v2_line_values {
	uint64_t bits;
	uint64_t mask;
} __attribute__((aligned(8)));

#define GPIO_V2_GET_LINE_IOCTL _IOWR(0xB4, 0x07, struct gpio_v2_line_request)
#define GPIO_V2_LINE_SET_VALUES_IOCTL _IOWR(0xB4, 0x0F, struct gpio_v2_line_values)

#endif
