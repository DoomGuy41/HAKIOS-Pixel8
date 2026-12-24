#ifndef HAKIOS_CMBASE_H
#define HAKIOS_CMBASE_H

#include <CoreFoundation/CoreFoundation.h>
#include <os/log.h>

/* CoreMedia's base object (CMBaseObject.h, which this SDK lacks) */
typedef struct OpaqueCMBaseObject *CMBaseObjectRef;
typedef struct OpaqueCMBaseClassID *CMBaseClassID;
typedef struct {
	uintptr_t version;
	size_t derivedStorageSize;
	Boolean (*equal)(CMBaseObjectRef, CMBaseObjectRef);
	OSStatus (*invalidate)(CMBaseObjectRef);
	void (*finalize)(CMBaseObjectRef);
	CFStringRef (*copyDebugDescription)(CMBaseObjectRef);
	OSStatus (*copyProperty)(CMBaseObjectRef, CFStringRef, CFAllocatorRef, void *);
	OSStatus (*setProperty)(CMBaseObjectRef, CFStringRef, CFTypeRef);
	void *rest[4];
} CMBaseClass;
typedef struct { const void *reserved; const CMBaseClass *baseClass; } CMBaseVTable;
extern OSStatus CMDerivedObjectCreate(CFAllocatorRef, const CMBaseVTable *, CMBaseClassID, CMBaseObjectRef *);
extern void *CMBaseObjectGetDerivedStorage(CMBaseObjectRef);

/* the encoders (encoder.c), registered with the decoders */
void hakios_encoders_register(os_log_t log);

#endif /* HAKIOS_CMBASE_H */
