/*
 * libhakios-tweakprefs.dylib: the tweaks' own settings in Settings, on iOS 26.
 *
 * A tweak leaves a property list in /var/jb/Library/PreferenceLoader/Preferences, and PreferenceLoader puts a row for each
 * into the first page of Settings: it adds specifiers to PSUIPrefsListController. That page is SwiftUI's now (a
 * NavigationStackHostingController, no list controller), so nothing showed. The pages behind it are Preferences.framework's
 * as before. This puts a button in the first page's bar which opens the rows as a page of their own, made by
 * PreferenceLoader's libprefs (specifiersFromEntry:...), so a tweak's entry, filters and bundle are read as ever.
 * The tweak loader opens it in Settings (inject_tweaks.c); with no entries there is no button.
 */
#import <Foundation/Foundation.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <unistd.h>

#define ENTRIES @"/var/jb/Library/PreferenceLoader/Preferences"
#define LIBPREFS "/var/jb/usr/lib/libprefs.dylib"

#define SEND(type, ...) ((type (*)(id, SEL, ##__VA_ARGS__))objc_msgSend)

static const char button_key;

static void
say(NSString *text)
{
	NSData *line = [[NSString stringWithFormat:@"hakios: tweakprefs: %@\n", text] dataUsingEncoding:NSUTF8StringEncoding];
	int fd = open("/dev/console", O_WRONLY | O_NOCTTY);

	if (fd >= 0) {
		(void)write(fd, line.bytes, line.length);
		close(fd);
	}
}

static NSArray<NSString *> *
entry_files(void)
{
	NSArray *all = [NSFileManager.defaultManager contentsOfDirectoryAtPath:ENTRIES error:NULL];

	return [[all filteredArrayUsingPredicate:[NSPredicate predicateWithFormat:@"self ENDSWITH '.plist'"]]
	    sortedArrayUsingSelector:@selector(localizedCaseInsensitiveCompare:)];
}

/* -[HakiosTweakList specifiers]: every tweak's rows, in the order of their files' names */
static NSArray *
list_specifiers(id self, SEL cmd)
{
	Ivar ivar = class_getInstanceVariable(object_getClass(self), "_specifiers");
	NSArray *made = ivar != NULL ? object_getIvar(self, ivar) : nil;
	Class specifier = objc_getClass("PSSpecifier");
	SEL passes = sel_registerName("environmentPassesPreferenceLoaderFilter:");
	SEL from_entry = sel_registerName("specifiersFromEntry:sourcePreferenceLoaderBundlePath:title:");
	NSMutableArray *rows;

	if (made != nil) {
		return made;
	}
	rows = [NSMutableArray array];
	for (NSString *file in entry_files()) {
		NSDictionary *list = [NSDictionary dictionaryWithContentsOfFile:[ENTRIES stringByAppendingPathComponent:file]];
		NSDictionary *entry = list[@"entry"];
		id filter = list[@"filter"] ?: list[@"pl_filter"];

		if (![entry isKindOfClass:NSDictionary.class]) {
			continue;
		}
		@try {
			if (filter != nil && [specifier respondsToSelector:passes] && !SEND(BOOL, id)(specifier, passes, filter)) {
				continue;
			}
			NSArray *some = SEND(id, id, id, id)(self, from_entry, entry, ENTRIES, file.stringByDeletingPathExtension);

			if (some != nil) {
				[rows addObjectsFromArray:some];
			}
		} @catch (NSException *e) {
			say([NSString stringWithFormat:@"%@: %@", file, e.reason]);
		}
	}
	if (ivar != NULL) {
		object_setIvar(self, ivar, [rows retain]);
	}
	say([NSString stringWithFormat:@"%lu rows", (unsigned long)rows.count]);
	return rows;
}

static NSString *
list_title(id self, SEL cmd)
{
	return @"Tweaks";
}

static void
list_close(id self, SEL cmd)
{
	SEND(void, BOOL, id)(self, sel_registerName("dismissViewControllerAnimated:completion:"), YES, nil);
}

static Class
list_class(void)
{
	static Class made;
	Class list = objc_getClass("PSListController");

	if (made == Nil && list != Nil && dlopen(LIBPREFS, RTLD_NOW | RTLD_GLOBAL) != NULL &&
	    (made = objc_allocateClassPair(list, "HakiosTweakList", 0)) != Nil) {
		class_addMethod(made, sel_registerName("specifiers"), (IMP)list_specifiers, "@@:");
		class_addMethod(made, sel_registerName("navigationTitle"), (IMP)list_title, "@@:");
		class_addMethod(made, sel_registerName("title"), (IMP)list_title, "@@:");
		class_addMethod(made, sel_registerName("hakios_close"), (IMP)list_close, "v@:");
		objc_registerClassPair(made);
	}
	return made;
}

/* the button's action, on the first page's controller */
static void
open_tweaks(id self, SEL cmd)
{
	Class class = list_class();
	id list, item, navigation;

	if (class == Nil) {
		say([NSString stringWithFormat:@"no list: %s", dlerror() ?: "PSListController is not there"]);
		return;
	}
	list = [[[class alloc] init] autorelease];
	navigation = SEND(id, id)([objc_getClass("PSRootController") ?: objc_getClass("UINavigationController") alloc],
	    sel_registerName("initWithRootViewController:"), list);
	if ([list respondsToSelector:sel_registerName("setRootController:")]) {
		SEND(void, id)(list, sel_registerName("setRootController:"), navigation);
	}
	/* 24: UIBarButtonSystemItemClose */
	item = SEND(id, NSInteger, id, SEL)([objc_getClass("UIBarButtonItem") alloc],
	    sel_registerName("initWithBarButtonSystemItem:target:action:"), 24, list, sel_registerName("hakios_close"));
	SEND(void, id)([list valueForKey:@"navigationItem"], sel_registerName("setRightBarButtonItem:"), [item autorelease]);
	SEND(void, id, BOOL, id)(self, sel_registerName("presentViewController:animated:completion:"), [navigation autorelease], YES, nil);
}

static void
put_button(id page)
{
	id bar = [page valueForKey:@"navigationController"], item = [page valueForKey:@"navigationItem"], button;
	NSArray *there;

	if (bar == nil || [[bar valueForKey:@"viewControllers"] firstObject] != page ||
	    strstr(object_getClassName(page), "NavigationStackHostingController") == NULL || entry_files().count == 0) {
		return;
	}
	button = objc_getAssociatedObject(page, &button_key);
	if (button == nil) {
		class_addMethod(object_getClass(page), sel_registerName("hakios_open_tweaks"), (IMP)open_tweaks, "v@:");
		button = [SEND(id, id, NSInteger, id, SEL)([objc_getClass("UIBarButtonItem") alloc],
		    sel_registerName("initWithTitle:style:target:action:"), @"Tweaks", 0, page, sel_registerName("hakios_open_tweaks")) autorelease];
		objc_setAssociatedObject(page, &button_key, button, OBJC_ASSOCIATION_RETAIN);
	}
	there = [item valueForKey:@"rightBarButtonItems"] ?: @[];
	if (![there containsObject:button]) {
		SEND(void, id)(item, sel_registerName("setRightBarButtonItems:"), [there arrayByAddingObject:button]);
	}
}

static void (*did_appear)(id, SEL, BOOL);
static void (*did_layout)(id, SEL);

static void
our_did_appear(id self, SEL cmd, BOOL animated)
{
	did_appear(self, cmd, animated);
	put_button(self);
}

/* (SwiftUI sets the bar's items anew when its own change: put ours back) */
static void
our_did_layout(id self, SEL cmd)
{
	did_layout(self, cmd);
	if (objc_getAssociatedObject(self, &button_key) != nil) {
		put_button(self);
	}
}

__attribute__((constructor))
static void
tweakprefs_init(void)
{
	Class page = objc_getClass("UIViewController");
	Method appear = class_getInstanceMethod(page, sel_registerName("viewDidAppear:"));
	Method layout = class_getInstanceMethod(page, sel_registerName("viewDidLayoutSubviews"));

	if (appear == NULL || layout == NULL) {
		return;
	}
	did_appear = (void (*)(id, SEL, BOOL))method_getImplementation(appear);
	did_layout = (void (*)(id, SEL))method_getImplementation(layout);
	method_setImplementation(appear, (IMP)our_did_appear);
	method_setImplementation(layout, (IMP)our_did_layout);
}
