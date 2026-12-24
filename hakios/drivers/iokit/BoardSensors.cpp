/*
 * What iOS looks for in the IORegistry to believe in a sensor: CoreMotion and locationd take a compass for fitted when a
 * service has the property "name" = "compass" (on an iPhone the device tree's node of the magnetometer). Published once the
 * phone's sensor hub is set up (bsd/dev/board/zuma_usf.c); the samples come through backboardd's HID services.
 */
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>

class HakiosSensorNode : public IOService
{
	OSDeclareDefaultStructors(HakiosSensorNode);
};

OSDefineMetaClassAndStructors(HakiosSensorNode, IOService);

extern "C" void HakiosSensorPresent(const char * name);

void
HakiosSensorPresent(const char * name)
{
	HakiosSensorNode * made = OSTypeAlloc(HakiosSensorNode);
	IOService * platform = IOService::getPlatform();

	if (platform == NULL || made == NULL || !made->init() || !made->attach(platform)) {
		OSSafeReleaseNULL(made);
		IOLog("HakiosSensors: no node for the %s\n", name);
		return;
	}
	made->setName(name);
	made->setProperty("name", name);
	if (!made->start(platform)) {
		made->detach(platform);
		made->release();
		return;
	}
	made->registerService();
}
