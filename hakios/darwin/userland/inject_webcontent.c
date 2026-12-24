/*
 * libhakios-webcontent.dylib (com.apple.WebKit.WebContent): focus() on the field that has the focus already, as WebKit 625 does it.
 *
 * iOS 26.6.2 (23G90) has WebKit 624.5.1. There, on iOS, each such call goes WebChromeClient::elementDidRefocus ->
 * WebPage::elementDidFocus -> focusedElementInformation(), which lays the page out at once and tells Safari again, unless
 * the keyboard is up. A script that writes its list anew and calls focus() after each change pays a full style and layout
 * pass each time: Speedometer 3.1's TodoMVC-jQuery took 1080 ms, where its share of the other tests is 230. WebKit 625
 * (iOS 27) only notes the call (WebPage::m_pendingFocusedElementUpdate) and does the work once, with the next frame.
 *
 * The same here, for that one case: the page's own field again, nobody touching the screen, no keyboard shown, no change of
 * the page's visibility under way. The first call is noted and done when the script has returned to the main queue, if
 * the field still has the focus; more calls until then change only its options. Everything else goes Apple's way at once.
 *
 * The call is taken over in WebChromeClient's virtual table, and only if every instruction read for the offsets below is the
 * one of that build.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <dispatch/dispatch.h>
#include <mach/mach.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

extern const void *_dyld_get_shared_cache_range(size_t *length);
extern kern_return_t vm_protect(vm_map_t, vm_address_t, vm_size_t, boolean_t, vm_prot_t);

#define CACHE       0x180000000ULL
#define TABLE       0x1f093b810ULL      /* vtable for WebKit::WebChromeClient */
#define REFOCUS     0x19f854348ULL      /* WebChromeClient::elementDidRefocus(Element &, FocusOptions const &) */
#define DID_FOCUS   0x19f8ec32cULL      /* WebPage::elementDidFocus(Element &, FocusOptions const &) */

/* WebPage: */
#define WRAPPER     0x8                 /* what CFRetain keeps it alive by */
#define CORE_PAGE   0x38                /* m_page: NULL once closed */
#define INTERACTING 0x398               /* m_userIsInteracting */
#define CHANGES     0x39c               /* m_lastActivityStateChanges */
#define FOCUSED     0x3a0               /* m_focusedElement */
#define SHOWN       0x4f8               /* m_isShowingInputViewForFocusedElement */

static const struct { uint64_t at; uint32_t code; } expected[] = {
	{ 0x19f85435cULL, 0xf9400808 },     /* ldr x8, [x0, #0x10]: the client's weak pointer to its page */
	{ 0x19f854374ULL, 0xd10042d5 },     /* sub x21, x22, #0x10 */
	{ 0x19f854378ULL, 0xf85f82c0 },     /* ldur x0, [x22, #-0x8]: WRAPPER */
	{ 0x19f8d2d50ULL, 0xf9401e78 },     /* ldr x24, [x19, #0x38]: CORE_PAGE */
	{ 0x19f8ec32cULL, 0xd503237f },     /* pacibsp */
	{ 0x19f8ec380ULL, 0xf941d268 },     /* ldr x8, [x19, #0x3a0]: FOCUSED */
	{ 0x19f8ec38cULL, 0x3953e268 },     /* ldrb w8, [x19, #0x4f8]: SHOWN */
	{ 0x19f8ec470ULL, 0x394e6264 },     /* ldrb w4, [x19, #0x398]: INTERACTING */
	{ 0x19f8ec4d4ULL, 0x39401688 },     /* ldrb w8, [x20, #0x5]: all it reads of the options */
	{ 0x19f8ec5b8ULL, 0x79473a77 },     /* ldrh w23, [x19, #0x39c]: CHANGES */
};

struct options {
	uint8_t bytes[8];
};

typedef void (*focus_call)(void *self, void *element, const struct options *options);

static focus_call refocus, did_focus;
static struct {                             /* (the main thread's alone, as all of WebPage) */
	uint8_t *page;
	void *element;
	struct options options;
} pending;

static void *
pointer(const uint8_t *at)
{
	void *p;

	memcpy(&p, at, sizeof(p));
	return p;
}

/* the page's own field again, and nothing that could bring the keyboard up */
static bool
idle_again(const uint8_t *page, const void *element)
{
	uint16_t changes;

	memcpy(&changes, page + CHANGES, sizeof(changes));
	return pointer(page + CORE_PAGE) != NULL && pointer(page + FOCUSED) == element && page[INTERACTING] == 0 &&
	       page[SHOWN] == 0 && changes == 0;
}

static void
later(void *unused)
{
	uint8_t *page = pending.page;
	void *element = pending.element;
	const struct options options = pending.options;
	CFTypeRef wrapper = pointer(page + WRAPPER);

	(void)unused;
	pending.page = NULL;
	/* (the page holds its field: the same address is the same field) */
	if (pointer(page + CORE_PAGE) != NULL && pointer(page + FOCUSED) == element) {
		did_focus(page, element, &options);
	}
	CFRelease(wrapper);
}

static void
refocus_later(void *client, void *element, const struct options *options)
{
	uint8_t *weak = pointer((uint8_t *)client + 0x10), *page = weak == NULL ? NULL : pointer(weak + 8);

	if (page == NULL || !idle_again(page -= 0x10, element) || (pending.page != NULL && pending.page != page)) {
		refocus(client, element, options);
		return;
	}
	pending.element = element;
	pending.options = *options;
	if (pending.page == NULL) {
		pending.page = page;
		CFRetain(pointer(page + WRAPPER));
		dispatch_async_f(dispatch_get_main_queue(), NULL, later);
	}
}

__attribute__((constructor)) static void
take_over(void)
{
	size_t length = 0;
	const uint64_t start = (uint64_t)(uintptr_t)_dyld_get_shared_cache_range(&length), slide = start - CACHE;
	uint64_t *table = (uint64_t *)(uintptr_t)(TABLE + slide), *entry = NULL;
	vm_address_t page;

	if (start == 0 || TABLE + 0x2000 > CACHE + length) {
		return;
	}
	for (size_t i = 0; i < sizeof(expected) / sizeof(expected[0]); i++) {
		if (*(const uint32_t *)(uintptr_t)(expected[i].at + slide) != expected[i].code) {
			return;
		}
	}
	for (int i = 2; i < 512 && entry == NULL; i++) {
		if (table[i] == REFOCUS + slide) {
			entry = &table[i];
		}
	}
	if (entry == NULL) {
		return;
	}
	refocus = (focus_call)(uintptr_t)(REFOCUS + slide);
	did_focus = (focus_call)(uintptr_t)(DID_FOCUS + slide);
	page = (vm_address_t)entry & ~(vm_address_t)(vm_page_size - 1);
	/* (the table is shared by every process: a private copy of its page) */
	if (vm_protect(mach_task_self(), page, vm_page_size, FALSE, VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY) == KERN_SUCCESS) {
		*entry = (uint64_t)(uintptr_t)refocus_later & 0x0000ffffffffffffULL;
		vm_protect(mach_task_self(), page, vm_page_size, FALSE, VM_PROT_READ);
	}
}
