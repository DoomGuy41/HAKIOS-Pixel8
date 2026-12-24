/*
 * disk0: the storage iOS has, as IOKit names it. On an iPhone the IOStorage family publishes the flash as IOMedia
 * objects, the whole of it as "disk0"; MobileGestalt's DiskUsage (libMobileGestalt, iOS 27.2) takes
 * TotalDiskCapacity from it -- IOServiceGetMatchingService(IOBSDNameMatching("disk0")), its kIOMediaSizeKey ("Size")
 * as a 64-bit number -- and Settings' About shows that as the capacity ("Zero KB" when it is not there: -1).
 *
 * Here iOS's storage is the partition darwin (board/ufs.c, /dev/ufs_darwin): the system volume, the data
 * volume and what the kernel keeps between them all lie in it, so it is iOS's whole disk, and it is published as
 * disk0, with the properties an IOMedia of a whole disk has (no partitions of its own are published).
 *
 * There is no IOStorage family in this kernel: IOMedia is declared here, so that matching by the class
 * (IOServiceMatching("IOMedia")) finds it as well as matching by the BSD name.
 *
 * Around it, what Apple's APFS and storage programs climb (spaceattributiond, for iPhone Storage: TECHNICAL 84):
 *
 *     IOBlockStorageDevice -> IOMedia "disk0" -> AppleAPFSContainer -> AppleAPFSVolume, "Role" = ("System")
 *
 * APFSContainerGetBootDevice() finds the system's volume and takes the name of the disk its container is on; +[SASupport
 * getDiskCapacity] goes from there up to the IOBlockStorageDevice and takes the size of the first IOMedia below. The volume and the
 * container are no IOMedia here (they are on an iPhone): whoever asks for the disk by its class gets the disk.
 */
#include <IOKit/IOLib.h>
#include <IOKit/IOBSD.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <sys/errno.h>

/* (declared for C in board/ufs.c, which the IOKit side's include paths do not reach) */
extern "C" int hakios_media_publish(const char *bsd_name, uint64_t bytes, uint32_t block_size, int major, int minor);

class IOMedia : public IOService
{
	OSDeclareDefaultStructors(IOMedia);
};

OSDefineMetaClassAndStructors(IOMedia, IOService);

class IOBlockStorageDevice : public IOService
{
	OSDeclareDefaultStructors(IOBlockStorageDevice);
};
OSDefineMetaClassAndStructors(IOBlockStorageDevice, IOService);

class AppleAPFSContainer : public IOService
{
	OSDeclareDefaultStructors(AppleAPFSContainer);
};
OSDefineMetaClassAndStructors(AppleAPFSContainer, IOService);

class AppleAPFSVolume : public IOService
{
	OSDeclareDefaultStructors(AppleAPFSVolume);
};
OSDefineMetaClassAndStructors(AppleAPFSVolume, IOService);

/* MADE under PROVIDER, in the registry from now on (which holds it); NULL if not */
static IOService *
media_attach(IOService * made, const char * name, IOService * provider)
{
	if (made == NULL || provider == NULL || !made->init()) {
		OSSafeReleaseNULL(made);
		return NULL;
	}
	made->setName(name);
	if (!made->attach(provider)) {
		made->release();
		return NULL;
	}
	if (!made->start(provider)) {
		made->detach(provider);
		made->release();
		return NULL;
	}
	made->release();
	return made;
}

int
hakios_media_publish(const char *bsd_name, uint64_t bytes, uint32_t block_size, int major, int minor)
{
	IOMedia * made = OSTypeAlloc(IOMedia);
	IOService * platform = media_attach(OSTypeAlloc(IOBlockStorageDevice), "HakiOS UFS", IOService::getPlatform());

	if (made == NULL || platform == NULL || !made->init()) {
		OSSafeReleaseNULL(made);
		return ENOMEM;
	}
	made->setName("HakiOS Media");
	made->setProperty(kIOBSDNameKey, bsd_name);
	made->setProperty(kIOBSDMajorKey, (unsigned long long)major, 32);
	made->setProperty(kIOBSDMinorKey, (unsigned long long)minor, 32);
	made->setProperty(kIOBSDUnitKey, 0ULL, 32);
	made->setProperty("Size", bytes, 64);
	made->setProperty("Preferred Block Size", (unsigned long long)block_size, 64);
	made->setProperty("Whole", true);
	made->setProperty("Leaf", false);
	made->setProperty("Writable", true);
	made->setProperty("Removable", false);
	made->setProperty("Ejectable", false);
	made->setProperty("Open", true);
	made->setProperty("Content", "GUID_partition_scheme");
	made->setProperty("Content Hint", "");
	if (!made->attach(platform)) {
		made->release();
		return ENXIO;
	}
	if (!made->start(platform)) {
		made->detach(platform);
		made->release();
		return ENXIO;
	}
	platform->registerService();
	made->registerService();
	{
		IOService * container = media_attach(OSTypeAlloc(AppleAPFSContainer), "AppleAPFSContainer", made);
		IOService * volume = media_attach(OSTypeAlloc(AppleAPFSVolume), "System", container);
		OSArray * roles = OSArray::withCapacity(1);
		const OSString * system = OSString::withCStringNoCopy("System");

		if (volume != NULL && roles != NULL && system != NULL) {
			roles->setObject(system);
			volume->setProperty("Role", roles);
			volume->setProperty("FullName", "System");
			container->registerService();
			volume->registerService();
		}
		OSSafeReleaseNULL(system);
		OSSafeReleaseNULL(roles);
	}
	made->release();        /* (the registry holds it) */
	IOLog("media: %s, %llu bytes in blocks of %u (MobileGestalt's TotalDiskCapacity)\n", bsd_name, bytes, block_size);
	return 0;
}
