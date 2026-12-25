/* cellsvc [IF]: gives the interface (en1, the modem's) a network service in iOS's settings, after the others (Wi-Fi comes first).
 * Does nothing if it has one. */
#import <Foundation/Foundation.h>
#include <SystemConfiguration/SystemConfiguration.h>
#include <dlfcn.h>
#include <stdio.h>

typedef const void *ref;
static void *sc;
#define F(type, name, ...) type (*name)(__VA_ARGS__) = (type (*)(__VA_ARGS__))dlsym(sc, #name)

int
main(int argc, char **argv)
{
	@autoreleasepool {
		NSString *name = @(argc > 1 ? argv[1] : "en1");

		sc = dlopen("/System/Library/Frameworks/SystemConfiguration.framework/SystemConfiguration", RTLD_NOW);
		F(ref, SCPreferencesCreate, ref, ref, ref);
		F(bool, SCPreferencesCommitChanges, ref);
		F(bool, SCPreferencesApplyChanges, ref);
		F(CFArrayRef, SCNetworkInterfaceCopyAll, void);
		F(ref, SCNetworkInterfaceGetBSDName, ref);
		F(ref, SCNetworkSetCopyCurrent, ref);
		F(CFArrayRef, SCNetworkSetCopyServices, ref);
		F(CFArrayRef, SCNetworkSetGetServiceOrder, ref);
		F(bool, SCNetworkSetSetServiceOrder, ref, CFArrayRef);
		F(bool, SCNetworkSetAddService, ref, ref);
		F(ref, SCNetworkServiceCreate, ref, ref);
		F(ref, SCNetworkServiceGetInterface, ref);
		F(ref, SCNetworkServiceGetServiceID, ref);
		F(ref, SCNetworkServiceGetName, ref);
		F(bool, SCNetworkServiceSetName, ref, ref);
		F(bool, SCNetworkServiceEstablishDefaultConfiguration, ref);
		F(int, SCError, void);

		ref p = SCPreferencesCreate(NULL, CFSTR("hakios-cellsvc"), NULL), set = p ? SCNetworkSetCopyCurrent(p) : NULL, found = NULL;

		if (set == NULL) {
			printf("no settings (%d)\n", SCError());
			return 1;
		}
		for (id s in (__bridge_transfer NSArray *)SCNetworkSetCopyServices(set)) {
			ref i = SCNetworkServiceGetInterface((__bridge ref)s);
			NSString *n = i ? (__bridge NSString *)SCNetworkInterfaceGetBSDName(i) : nil;

			printf("service %s on %s\n", [(__bridge NSString *)SCNetworkServiceGetName((__bridge ref)s) UTF8String], n.UTF8String ?: "-");
			if ([n isEqualToString:name]) {
				printf("it is there\n");
				return 0;
			}
		}
		for (id i in (__bridge_transfer NSArray *)SCNetworkInterfaceCopyAll()) {
			if ([(__bridge NSString *)SCNetworkInterfaceGetBSDName((__bridge ref)i) isEqualToString:name]) {
				found = CFRetain((__bridge CFTypeRef)i);
			}
		}
		/* (en1 has no node in the I/O registry, where that list comes from) */
		F(ref, _SCNetworkInterfaceCreateWithEntity, ref, ref, ref);
		if (found == NULL && _SCNetworkInterfaceCreateWithEntity) {
			found = _SCNetworkInterfaceCreateWithEntity(NULL, (__bridge ref)@{ @"Type": @"Ethernet", @"Hardware": @"Ethernet",
			    @"DeviceName": name, @"UserDefinedName": @"Mobile data" }, NULL);
		}
		if (found == NULL) {
			printf("no interface %s\n", name.UTF8String);
			return 1;
		}
		NSArray *order = [(__bridge NSArray *)SCNetworkSetGetServiceOrder(set) copy] ?: @[];
		ref service = SCNetworkServiceCreate(p, found);

		if (service == NULL || !SCNetworkServiceEstablishDefaultConfiguration(service) || !SCNetworkSetAddService(set, service)) {
			printf("not made (%d)\n", SCError());
			return 1;
		}
		SCNetworkServiceSetName(service, CFSTR("Mobile data"));
		order = [order arrayByAddingObject:(__bridge id)SCNetworkServiceGetServiceID(service)];
		SCNetworkSetSetServiceOrder(set, (__bridge CFArrayRef)order);
		if (!SCPreferencesCommitChanges(p) || !SCPreferencesApplyChanges(p)) {
			printf("not saved (%d)\n", SCError());
			return 1;
		}
		printf("made\n");
	}
	return 0;
}
