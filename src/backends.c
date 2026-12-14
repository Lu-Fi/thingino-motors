#include <stdio.h>
#include <string.h>

#include "motors.h"

const struct motor_backend *backend_by_name(const char *name)
{
#ifdef MOTORS_BACKEND_GPIO
	if (!strcmp(name, backend_gpio.name))
		return &backend_gpio;
#endif
#ifdef MOTORS_BACKEND_VENDOR
	if (!strcmp(name, backend_vendor.name))
		return &backend_vendor;
#endif
#ifdef MOTORS_BACKEND_GC6153
	if (!strcmp(name, backend_gc6153.name))
		return &backend_gc6153;
#endif
#ifdef MOTORS_BACKEND_SIM
	extern const struct motor_backend backend_sim;
	if (!strcmp(name, backend_sim.name))
		return &backend_sim;
#endif
	(void)name;
	return NULL;
}

const char *motor_caps_str(unsigned caps, char *buf, size_t len)
{
	snprintf(buf, len, "%s%s%s%s", caps & MOTOR_CAP_SPEED ? "\"speed\"," : "",
		 caps & MOTOR_CAP_POSITION ? "\"position\"," : "",
		 caps & MOTOR_CAP_IRCUT ? "\"ircut\"," : "",
		 caps & MOTOR_CAP_HOMING ? "\"homing\"," : "");
	if (buf[0])
		buf[strlen(buf) - 1] = 0;
	return buf;
}
