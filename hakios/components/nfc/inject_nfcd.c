/*
 * libhakios-nfc.dylib: the phone's own NFC controller for nfcd, in place of the iPhone's.
 *
 * nfcd drives an NXP controller through the functions NFDriver* of /usr/lib/libPN548_API.dylib. They are interposed here, all
 * that nfcd imports but NFDriverCreateErrorCode, and done with the NCI reader of nfc_core.c over the kernel's
 * /dev/hakios-nfc. Tags are read, written and exchanged with. There is no Apple secure element behind this controller, so
 * whatever is for that one (cards, express mode, card emulation) says that it cannot.
 *
 * What nfcd expects was read from it and from libPN548_API (iOS 26.6.2):
 *   - it looks into struct _NFDriver itself: +0x20 the kind of polling, +0x28 the profile, +0x39 the stack is loaded;
 *   - callbacks are called on a queue of their own: 11 with the tags (struct remote_tag), 24 when one is gone;
 *   - a remote tag's type and subtype give NFTag's type: ISO 14443-4 A (1, 2) 3, MIFARE (4) 9, 14443-4 B (2, 2) 6, FeliCa (3) 7,
 *     ISO 15693 (5) 8, which NFDriverRemoteDevGetMiFareInfo makes 13 to 16 of (Classic, Ultralight, Plus, DESFire);
 *   - a type 5 tag's number is as it was received, last byte first: CoreNFC turns it round.
 *
 * The controller is on while nfcd wants to poll, and a few seconds longer.
 */
#include "nfc_core.h"
#include <Block.h>
#include <dispatch/dispatch.h>
#include <errno.h>
#include <fcntl.h>
#include <objc/runtime.h>
#include <os/log.h>
#include <pthread.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <unistd.h>

typedef struct { const uint8_t *bytes; size_t length; void *owner; } NFData;
extern NFData *NFDataCreateWithBytes(const void *bytes, size_t length);
extern bool NFProductHasNFCRadio(void);

struct driver {                                 /* struct _NFDriver */
	int interface;
	char *path, *auxiliary_path;
	void *internals;
	int polling, host, profile;
	struct { int card, host; bool c, d; } emulation;
	bool secondary, loaded, flags[8];
};
_Static_assert(offsetof(struct driver, polling) == 0x20 && offsetof(struct driver, loaded) == 0x39, "struct _NFDriver");

struct remote_tag {                             /* struct _NFDriverRemoteTag */
	struct nfc_tag *handle;
	int type;
	union {
		struct { int subtype; uint8_t sak, atqa[2], history[48], history_length, sfgi; } a;
		struct { int subtype; uint8_t sfgi; } b;
		struct { uint8_t length, idm[10], pmm[8], system[2]; } f;
		struct { uint8_t uid[8], length, dsfid, flags, afi; } v;
	} info;
	uint8_t uid[16], uid_length;
};
_Static_assert(sizeof(struct remote_tag) == 0x60 && offsetof(struct remote_tag, info) == 0xc && offsetof(struct remote_tag, uid) == 0x48,
    "struct _NFDriverRemoteTag");

enum { CB_TAGS = 11, CB_REMOVED = 24, CALLBACKS = 33 };
enum { NO_SE = 4, NOT_SUPPORTED = 0x13 };
#define LINGER_S 5

static struct driver the_driver;
static struct { void *function, *context; } callbacks[CALLBACKS];
static dispatch_queue_t callback_queue, power_queue;
static uint32_t polling_config, power_wish;     /* (the latter on power_queue) */

static os_log_t
logger(void)
{
	static os_log_t log;
	static dispatch_once_t once;

	dispatch_once(&once, ^{ log = os_log_create("com.hakios.nfc", "nfc"); });
	return log;
}
#define say(...) os_log(logger(), __VA_ARGS__)

/* ---- /dev/hakios-nfc ---- */
static int chip = -1, wake[2] = { -1, -1 };

static bool
chip_open(void)
{
	if ((chip = open("/dev/hakios-nfc", O_RDWR | O_CLOEXEC)) < 0) {
		say("/dev/hakios-nfc: errno %d", errno);
		return false;
	}
	if (pipe(wake) != 0) {
		close(chip);
		return false;
	}
	return true;
}

static int
chip_receive(uint8_t packet[258])
{
	fd_set in;

	FD_ZERO(&in);
	FD_SET(chip, &in);
	FD_SET(wake[0], &in);
	if (select((chip > wake[0] ? chip : wake[0]) + 1, &in, NULL, NULL, NULL) <= 0 || FD_ISSET(wake[0], &in)) {
		close(wake[0]);
		close(wake[1]);
		close(chip);                    /* (the thread's last act) */
		return 0;
	}
	return (int)read(chip, packet, 258);
}

static void chip_close(void) { (void)!write(wake[1], "", 1); }
static bool chip_send(const uint8_t *packet, int n) { return write(chip, packet, (size_t)n) == n; }
static void chip_log(const char *line) { say("%{public}s", line); }

/* ---- tags to nfcd ---- */
static void
describe(struct nfc_tag *t, struct remote_tag *r)
{
	memset(r, 0, sizeof(*r));
	r->handle = t;
	r->uid_length = t->uid_length;
	memcpy(r->uid, t->uid, t->uid_length);
	switch (t->technology) {
	case TECH_A:
		r->type = t->protocol == PROTO_ISO_DEP ? 1 : 4;
		r->info.a.subtype = t->protocol == PROTO_ISO_DEP ? 2 : 0;
		r->info.a.sak = t->sak;
		memcpy(r->info.a.atqa, t->atqa, 2);
		memcpy(r->info.a.history, t->history, 48);
		r->info.a.history_length = t->history_length;
		r->info.a.sfgi = t->sfgi;
		break;
	case TECH_B:
		r->type = 2;
		r->info.b.subtype = t->protocol == PROTO_ISO_DEP ? 2 : 1;
		break;
	case TECH_F:
		r->type = 3;
		r->info.f.length = 8;
		memcpy(r->info.f.idm, t->uid, 8);
		memcpy(r->info.f.pmm, t->pmm, 8);
		memcpy(r->info.f.system, t->system, 2);
		break;
	case TECH_V:
		r->type = 5;
		r->info.v.length = 8;
		memcpy(r->info.v.uid, t->uid, 8);
		r->info.v.dsfid = t->dsfid;
		r->info.v.flags = t->flags;
		break;
	}
}

static void
on_tags(struct nfc_tag **tags, int count)
{
	struct nfc_tag **copy = calloc((size_t)count, sizeof(*copy));

	if (copy == NULL) {
		return;
	}
	memcpy(copy, tags, (size_t)count * sizeof(*copy));
	dispatch_async(callback_queue, ^{
		struct remote_tag *r = calloc((size_t)count, sizeof(*r));
		void (*tell)(void *, struct remote_tag *, uint32_t, bool) = (__typeof(tell))callbacks[CB_TAGS].function;

		for (int i = 0; r != NULL && i < count; i++) {
			if (copy[i]->active) {
				nfc_system_code(copy[i]);
			}
			describe(copy[i], &r[i]);
		}
		if (r != NULL && tell != NULL) {
			tell(callbacks[CB_TAGS].context, r, (uint32_t)count, false);
		}
		free(r);
		free(copy);
	});
}

static void
on_lost(void)
{
	dispatch_async(callback_queue, ^{
		void (*tell)(void *) = (__typeof(tell))callbacks[CB_REMOVED].function;

		if (tell != NULL) {
			tell(callbacks[CB_REMOVED].context);
		}
	});
}

/* ---- the driver ---- */
static struct driver *
Open(const uint64_t *config, bool *stack_error)
{
	static const struct nfc_io io = { chip_open, chip_close, chip_send, chip_receive, chip_log };
	static const struct nfc_events events = { on_tags, on_lost };
	static dispatch_once_t once;

	if (stack_error != NULL) {
		*stack_error = false;
	}
	if (config != NULL && (config[3] >> 19 & 1)) {
		return NULL;                    /* a second controller: there is none */
	}
	if (access("/dev/hakios-nfc", F_OK) != 0) {
		say("no /dev/hakios-nfc: errno %d", errno);
		return NULL;
	}
	dispatch_once(&once, ^{
		callback_queue = dispatch_queue_create("com.hakios.nfc.callbacks", NULL);
		power_queue = dispatch_queue_create("com.hakios.nfc.power", NULL);
#ifdef HAKIOS_NFC_SIM
		extern const struct nfc_io *sim_phone(void);
		const struct nfc_io *simulated = sim_phone();

		if (simulated != NULL) {
			nfc_setup(simulated, &events);
			return;
		}
#endif
		nfc_setup(&io, &events);
	});
	memset(&the_driver, 0, sizeof(the_driver));
	the_driver.interface = 1;
	return &the_driver;
}

static void
SetCallback(__unused struct driver *d, uint32_t which, void *function, void *context)
{
	if (which < CALLBACKS) {
		callbacks[which].function = function;
		callbacks[which].context = context;
	}
}

static void
power_down(int seconds)
{
	uint32_t wish = ++power_wish;

	dispatch_after(dispatch_time(DISPATCH_TIME_NOW, seconds * (int64_t)NSEC_PER_SEC), power_queue, ^{
		if (wish == power_wish && nfc_running()) {
			nfc_stop();
			say("off");
		}
	});
}

static uint32_t removal_watch;                  /* (on power_queue) which one is on; another number ends it */

static bool
poll_with(int polling)
{
	__block bool good = true;
	uint32_t config = polling_config;
	/* bits 0 to 3: A, B, F, 15693; none of them: all */
	int which = polling == 0 ? 0 : (config & 15) != 0 ? (int)(config & 15) : NFC_POLL_A | NFC_POLL_B | NFC_POLL_F | NFC_POLL_V;

	dispatch_sync(power_queue, ^{
		removal_watch++;
		if (which != 0) {
			power_wish++;
			good = nfc_start() && nfc_poll(which);
			if (!good) {
				nfc_stop();             /* once more from the start */
				good = nfc_start() && nfc_poll(which);
			}
		} else if (nfc_running()) {
			nfc_poll(0);
			power_down(LINGER_S);
		}
	});
	say("polling %d (technologies %#x): %{public}s", polling, which, good ? "well" : "failed");
	return good;
}

static int
LoadStack(struct driver *d, uint32_t flags)
{
	__block bool good;

	dispatch_sync(power_queue, ^{
		good = nfc_start();
		power_down(LINGER_S);
	});
	d->loaded = good;
	say("stack (flags %#x): %{public}s", flags, good ? "loaded" : "failed");
	return good ? 0 : 0x10;
}

static void
Unload(struct driver *d, __unused bool leave_on)
{
	d->loaded = false;
	d->polling = 0;
	dispatch_sync(power_queue, ^{
		removal_watch++;
		nfc_stop();
	});
}

static void
Close(struct driver *d)
{
	Unload(d, false);
	dispatch_sync(callback_queue, ^{ memset(callbacks, 0, sizeof(callbacks)); });
}

/*
 * What it is, for nfcd's records and its choice of features: type 7 is the last without the low power express mode that
 * needs Apple's secure element.
 */
static bool
GetControllerInfo(__unused struct driver *d, uint32_t info[11])
{
	const uint8_t *v = nfc_version();

	memset(info, 0, 11 * sizeof(*info));
	info[0] = 0xa3;
	info[1] = 7;
	info[2] = v[0];
	info[3] = (uint32_t)v[1] << 8 | v[2];
	info[4] = v[3];
	info[5] = 0x5010435;
	return true;
}

static void
SetPollingConfig(__unused struct driver *d, uint64_t config, __unused uint32_t notify)
{
	polling_config = (uint32_t)config;
}

static bool
SetPollingProfile(struct driver *d, uint32_t profile)
{
	d->profile = (int)profile;
	return true;
}

/* config: +0 tell of fields, +4 the kind of polling, +8 express, +0x10 the secure element reads, +0x18 a frame to send first */
static bool
SetConfiguration(struct driver *d, const uint8_t *config, const int *emulation)
{
	int polling;

	memcpy(&polling, config + 4, sizeof(polling));
	d->polling = polling;
	if (emulation != NULL) {
		d->emulation.card = emulation[0];
	}
	return !d->loaded ? polling == 0 : poll_with(polling);
}

static bool
RestartDiscovery(struct driver *d, __unused bool reconfigure)
{
	return d->polling == 0 || poll_with(d->polling);
}

/* ---- the tags' functions ---- */
static int
Connect(__unused struct driver *d, struct nfc_tag *t, struct remote_tag *update)
{
	int error;

	dispatch_sync(power_queue, ^{ removal_watch++; });
	error = t != NULL ? nfc_connect(t) : 5;
	if (error == 0 && update != NULL) {
		describe(t, update);
	}
	return error == 0 || t == NULL ? error : 1;
}

/* looks every now and then whether the tag is still there; without it: says so and looks for others */
static void
watch_removal(struct driver *d, struct nfc_tag *t, uint32_t watch)
{
	dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 300 * (int64_t)NSEC_PER_MSEC), power_queue, ^{
		if (watch != removal_watch) {
			return;
		}
		if (nfc_present(t) == NFC_OK) {
			watch_removal(d, t, watch);
			return;
		}
		say("the tag is gone");
		on_lost();
		if (d->loaded && d->polling != 0) {
			nfc_repoll();
		}
	});
}

/* watch: not to report this tag again before it has been taken away */
static int
Disconnect(struct driver *d, struct nfc_tag *t, int watch)
{
	if (t == NULL) {
		return 5;
	}
	if (watch == 0) {
		return nfc_release(t);
	}
	if (nfc_present(t) != NFC_OK) {
		return RestartDiscovery(d, false) ? 0 : 1;
	}
	dispatch_sync(power_queue, ^{ watch_removal(d, t, ++removal_watch); });
	return 0;
}

static int CheckPresence(__unused struct driver *d, struct nfc_tag *t) { return t != NULL ? nfc_present(t) : 5; }

struct ndef_ability { uint64_t length, max; bool there, writable; };
static int
CheckNdef(__unused struct driver *d, struct nfc_tag *t, struct ndef_ability *out)
{
	int error;

	memset(out, 0, sizeof(*out));
	if (t == NULL) {
		return 5;
	}
	if ((error = nfc_ndef_check(t)) == 0) {
		*out = (struct ndef_ability){ t->ndef.length, t->ndef.max, true, t->ndef.writable };
	}
	return error == NFC_RF_ERROR ? NFC_LOST : error;
}

static int
ReadNdef(__unused struct driver *d, struct nfc_tag *t, const NFData *into, uint32_t *got)
{
	int error;

	if (t == NULL || into == NULL || into->bytes == NULL) {
		return 5;
	}
	error = nfc_ndef_read(t, (uint8_t *)(uintptr_t)into->bytes, (uint32_t)into->length, got);
	return error == NFC_RF_ERROR ? NFC_LOST : error;
}

static int
WriteNdef(__unused struct driver *d, struct nfc_tag *t, const NFData *message, __unused bool flag)
{
	int error = t != NULL && message != NULL ? nfc_ndef_write(t, message->bytes, (uint32_t)message->length) : 5;

	return error == NFC_RF_ERROR ? NFC_LOST : error;
}

static int
WriteLockNdef(__unused struct driver *d, struct nfc_tag *t)
{
	int error = t != NULL ? nfc_ndef_lock(t) : 5;

	return error == NFC_RF_ERROR ? NFC_LOST : error;
}

static int FormatNdef(__unused struct driver *d, __unused struct nfc_tag *t, __unused const NFData *key) { return NOT_SUPPORTED; }

static int
GetMiFareInfo(__unused struct driver *d, struct nfc_tag *t, uint32_t *info)
{
	if (t == NULL || info == NULL) {
		return 5;
	}
	info[0] = (uint32_t)nfc_mifare(t);
	return 0;
}

static int
Transceive(double seconds, __unused struct driver *d, struct nfc_tag *t, const NFData *command, NFData **answer)
{
	uint8_t *b;
	int got = 0, error;

	if (answer == NULL || command == NULL || t == NULL) {
		return 5;
	}
	*answer = NULL;
	if (command->length > 0xffff || (b = malloc(4096)) == NULL) {
		return 8;
	}
	if (!(seconds > 0)) {
		seconds = 2;
	}
	error = nfc_exchange(t, command->bytes, (int)command->length, b, 4096, seconds > 60 ? 60000 : (int)(seconds * 1000) + 50, &got);
	if (error == 0) {
		*answer = NFDataCreateWithBytes(b, (size_t)got);
	}
	free(b);
	return error == 0 ? 0 : NFC_RF_ERROR;
}

/* (Send and Receive: this phone as a card, for a reader) */
static bool Send(void) { return false; }
static NFData *Receive(__unused struct driver *d, __unused void *t, int *error) { if (error != NULL) { *error = 1; } return NULL; }
static void ReceiveAsync(__unused struct driver *d, __unused void *t, void (^done)(int, NFData *)) { done(1, NULL); }

/* ---- what this controller has not got ---- */
static void nothing(void) { }
static bool no(void) { return false; }
static bool yes(void) { return true; }
static int well(void) { return 0; }
static int not_supported(void) { return NOT_SUPPORTED; }
static int no_element(void) { return NO_SE; }
static void *none(void) { return NULL; }

static void *
UniqueKey(__unused struct driver *d, int *error)
{
	if (error != NULL) {
		*error = NO_SE;
	}
	return NULL;
}

static NFData *
ElementTransceive(__unused struct driver *d, __unused uint64_t element, __unused uint64_t flags, __unused const NFData *command, int *error)
{
	if (error != NULL) {
		*error = NO_SE;
	}
	return NULL;
}

static bool
HeadlessFlags(__unused struct driver *d, uint32_t *error)
{
	*error = NOT_SUPPORTED;
	return false;
}

static void SimulateCrash(__unused struct driver *d, uint32_t code, const char *why) { say("nfcd: %#x %{public}s", code, why ? why : ""); }

#define STAND_INS(X) \
	X(Open, Open) X(SetCallback, SetCallback) X(LoadStack, LoadStack) X(UnloadStackAndLeaveHWEnabled, Unload) X(Close, Close) \
	X(GetControllerInfo, GetControllerInfo) X(SetPollingConfig, SetPollingConfig) X(SetPollingProfile, SetPollingProfile) \
	X(SetConfiguration, SetConfiguration) X(RestartDiscovery, RestartDiscovery) \
	X(RemoteDevConnect, Connect) X(RemoteDevDisconnect, Disconnect) X(RemoteDevCheckPresence, CheckPresence) \
	X(RemoteDevCheckNdef, CheckNdef) X(RemoteDevReadNdef, ReadNdef) X(RemoteDevWriteNdef, WriteNdef) \
	X(RemoteDevWriteLockNdef, WriteLockNdef) X(RemoteDevFormatNdef, FormatNdef) X(RemoteDevGetMiFareInfo, GetMiFareInfo) \
	X(RemoteDeviceIso14443Transceive, Transceive) X(RemoteDeviceIso15693Transceive, Transceive) \
	X(RemoteDeviceFelicaTransceive, Transceive) \
	X(RemoteDevSend, Send) X(RemoteDevReceive, Receive) X(RemoteDevReceiveAsync, ReceiveAsync) \
	X(SimulateCrash, SimulateCrash) X(GetUniqueFDRKey, UniqueKey) X(GetHeadlessModeFlags, HeadlessFlags) \
	/* rates and periods: the controller chooses them */ \
	X(ISO15693SetDataRate, well) X(SetTypeATagDataRate, well) X(SetTemporaryPollingPeriod, nothing) \
	X(SetExpressConfig, nothing) X(SetFelicaSystemCode, yes) X(EnableFelicaTxEndPatternV2, yes) \
	X(ConfigureExpressFelicaEntry, yes) X(EnableGreenCarThreshold, yes) X(EnableAutomaticRFOverride, well) \
	X(EnableAntiRelay, well) X(ConfigureReaderModeRFForTransitPartner, yes) X(RFSettingsPushSetting, yes) X(RFSettingsCopy, no) X(RFSettingsReadSetting, none) \
	X(PreventReset, nothing) X(RedactLogging, nothing) X(SetHeadlessMode, no) X(EnableHeadlessModeMiniNV, no) \
	X(DisableHeadlessModeMiniNV, yes) X(EnableHeadlessTestMode, no) X(IsHostWakeCapable, no) X(SupportsSecureTimersInOFF, no) \
	X(ConfigureAutomaticMultiTagPolling, no) X(ClearAutomaticMultiTagPollingState, no) X(GetMultiTagState, not_supported) \
	/* the secure element's */ \
	X(GetSecureElementInfo, no) X(SetSecureElementAlwaysOn, no) X(SetSecureElementPower, no) X(HCISoftReset, no_element) \
	X(SecureElementTransceive, ElementTransceive) X(SecureElementGetAttackCounterLog, no) \
	X(SecureElementGetPresenceOfAttackLog, no) X(CopySEIDFromFDR, none) X(GetOSUpdateLog, none) X(GetUnlockRequestInfo, none) \
	/* measurements and tests of the iPhone's controller */ \
	X(GetPowerCounter, not_supported) X(GetFlashWriteCounter, not_supported) X(ReadPageEraseCounter, not_supported) \
	X(PrintPageEraseCounter, nothing) X(GetSWIOTemperature, not_supported) X(ReadDieID, no) X(ReadATETrimVersion, not_supported) \
	X(CopyAndClearAssertion, none) X(CopySMBLog, none) X(EnableSMBLogging, no) X(SetChipscope, not_supported) \
	X(ContinuousWave, not_supported) X(CrashNFCC, no) X(TriggerCoreDump, not_supported) X(TriggerDelayedWake, no) \
	X(ToggleGPIO, no) X(SendMFGCommand, not_supported) X(DumpLPMDebugLog, nothing)

/*
 * -[_NFHardwareManager refreshSecureElementInfo] fails without a secure element, and nfcd then calls the controller broken
 * and would have it restored. Succeeding with the info left nil, which it handles, is what this phone is: a reader without one.
 */
static bool refresh_no_element(__unused void *self, __unused void *cmd) { return true; }

__attribute__((constructor)) static void
no_element_is_no_failure(void)
{
	Method m = class_getInstanceMethod(objc_getClass("_NFHardwareManager"), sel_registerName("refreshSecureElementInfo"));

	if (m != NULL) {
		method_setImplementation(m, (IMP)refresh_no_element);
	} else {
		say("no -[_NFHardwareManager refreshSecureElementInfo]");
	}
}

#define DECLARE(name, function) extern void NFDriver##name(void);
#define PAIR(name, function) { (const void *)function, (const void *)NFDriver##name },
STAND_INS(DECLARE)

__attribute__((used)) static const struct { const void *replacement, *replacee; } interposed[]
	__attribute__((section("__DATA,__interpose"))) = {
	STAND_INS(PAIR)
	{ (const void *)yes, (const void *)NFProductHasNFCRadio },
};
