/*
 * bluetoothd's controller profile. It picks Apple's chip by the model (LEHardwareModel, by MGIsDeviceOfType and
 * MGIsDeviceOneOfType, a list of types that ends with NULL): an iPhone 15 Pro has a BCM4388, whose vendor command
 * 0xfd23/0x0a (READ_LOCAL_CONTROLLER_CACHED_INFO) gets no usable answer from the Pixel 8's BCM4398: "timedout waiting for
 * controller", reason 3602, and bluetoothd starts again every 15 s. The iPhone 11's profile (BCM4378) is the one this
 * controller was brought up with, so in bluetoothd the answer is iPhone12,1's, as in gpsd
 * (components/location/gnss_device.cpp, the same identifier).
 */
#include <stdarg.h>
#include <stdbool.h>
#include <string.h>

extern bool MGIsDeviceOfType(const void *type);
extern bool MGIsDeviceOneOfType(const void *type, ...);

static bool is_device(const void *type)
{
	static const unsigned char iphone11[20] = { 0x4e, 0x9b, 0xbf, 0x98, 0xc3, 0xd9, 0xb4, 0xe5, 0x84, 0x50, 0xeb, 0x4d, 0x7a, 0x2c, 0xc2, 0xa4, 0x46, 0x44, 0x18, 0xcf };

	return type && memcmp(type, iphone11, sizeof(iphone11)) == 0;
}

static bool is_device_one_of(const void *type, ...)
{
	bool yes = false;
	va_list more;

	va_start(more, type);
	for (; type && !yes; type = va_arg(more, const void *)) {
		yes = is_device(type);
	}
	va_end(more);
	return yes;
}

__attribute__((used, section("__DATA,__interpose"))) static const struct { const void *with, *of; } interposed[] = {
	{ (const void *)is_device, (const void *)MGIsDeviceOfType },
	{ (const void *)is_device_one_of, (const void *)MGIsDeviceOneOfType },
};
