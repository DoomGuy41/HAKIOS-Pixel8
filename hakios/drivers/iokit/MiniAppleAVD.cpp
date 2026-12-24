/*
 * MiniAppleAVD: the name and the one property by which every process learns that the phone decodes video in hardware.
 *
 * VideoToolbox loads AVD.videodecoder everywhere; its AVDRegister() looks for a service called AppleAVD and registers a
 * hardware decoder for each codec whose bit is set in "AVCSupported" (HEVC always). That is what
 * VTIsHardwareDecodeSupported() and the capabilities of players and web pages go by. The decoding itself is asked of
 * videocodecd, where the Pixel's own decoder comes first (zuma_mfc.c, components/video): this service cannot be opened.
 *
 * AV1 is said as well, though videocodecd decodes it with Apple's software: MediaToolbox opens no AV1 file in a process whose list has
 * no hardware decoder for it (mv_CheckIfVideoPresentable), and the iPhone 15 Pro has one.
 *
 * AppleAVE2Driver does the same for encoding: Apple's encoder plug-in (AVE_UC_Verify() in H9.videoencoder) registers H.264 and HEVC in a
 * process if a service of that name exists, nothing more. AVFoundation looks at the process's own list
 * (VTCopyVideoEncoderList) before it writes a film: without it "the encoder required for this media cannot be found" -- no
 * screen recording, no export from Photos (2026-12-23). The encoding is videocodecd's as well (components/video/encoder.c).
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <pexpert/pexpert.h>

#include "MiniDrivers.h"

enum { kAVDSupportsH264 = 1 << 1, kAVDSupportsVP9 = 1 << 2, kAVDSupportsAV1 = 1 << 3 };

class AppleAVD : public IOService
{
	OSDeclareDefaultStructors(AppleAVD);

public:
	virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AppleAVD, IOService);

bool
AppleAVD::start(IOService * provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	setName("AppleAVD");
	setProperty("AVCSupported", kAVDSupportsH264 | kAVDSupportsVP9 | kAVDSupportsAV1, 32);
	registerService();
	return true;
}

class AppleAVE2Driver : public IOService
{
	OSDeclareDefaultStructors(AppleAVE2Driver);

public:
	virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AppleAVE2Driver, IOService);

bool
AppleAVE2Driver::start(IOService * provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	setName("AppleAVE2Driver");
	registerService();
	return true;
}

static void
start_marker(IOService * service, IOService * resources)
{
	if (service == NULL || !service->init() || !service->attach(resources)) {
		OSSafeReleaseNULL(service);
		return;
	}
	if (!service->start(resources)) {
		service->detach(resources);
	}
	service->release();
}

void
MiniAppleAVDStart(void)
{
	IOService * resources = IOService::getResourceService();
	int32_t enabled = 0;

	if (!PE_parse_boot_argn("mfc", &enabled, sizeof(enabled)) || enabled <= 0) {
		return;
	}
	if (resources == NULL) {
		return;
	}
	start_marker(OSTypeAlloc(AppleAVD), resources);
	start_marker(OSTypeAlloc(AppleAVE2Driver), resources);
}
