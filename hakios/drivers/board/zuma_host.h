/*
 * The USB-C port as a source and a host (boot-arg zhost=1; 2: the roles found and said in the log, never any power out;
 * 0, the default: a sink alone, as before). Included by zuma_battery.c, whose thread runs this between its own work;
 * the USB side is zuma_usbmux.c (zuma_usb_host()) and zuma_xhci.c.
 *
 * With nothing plugged in the TCPC looks for either kind of partner by itself (TCPCI's Look4Connection: Rd and Rp in
 * turn, as Google's tcpci_max77759.c start_toggling). A source (a computer, a charger) is found as always and the rest
 * of zuma_battery.c goes on as before: device mode, charging. Rd on exactly one line is a thing that wants 5 V.
 *
 * The computer's cable is the only way to this phone, so a computer is never to be taken for an accessory: a partner that
 * can be both (a laptop's USB-C port) is first given 300 ms of Rd alone in which to turn up as the source (Try.SNK), and
 * a partner on which no USB device shows up within 5 s is given a second look the same way, once.
 *
 * 5 V out (max77759_usecase.c, gs101_standby_to_otg(), with shiba's `ext-otg-only`): the charger off (CHG_CNFG_00 mode 0),
 * the external boost on by the MAX77759's MaxQ GPIO5, then the load switch to the port by the TCPC's EXTBST_CTRL. Never
 * while VBUS is above 0.8 V or the charger sees an input; off at once when the partner's Rd goes, VBUS sags (a short) or
 * rises over 5.8 V, or the battery gets low. A partner given up on gets nothing more until it is unplugged.
 */
#define TC_ROLE                 0x1A
#define TC_COMMAND              0x23
#define TC_BC_CTRL1             0x8F            /* bit 0: BC1.2 detection */
#define TC_EXTBST               0x92            /* bit 0: the load switch from the external boost to VBUS */
#define TC_USBSW                0x93            /* 9: D+ and D- through to the SoC */
#define ROLE_RD                 0x0A            /* Rd on both lines */
#define ROLE_RP                 0x05            /* Rp on both lines, "default USB power" */
#define ROLE_TOGGLE             0x4A            /* both in turn, Rd first */

#define ZH_MIN_PERCENT          1000            /* hundredths: 5 V out not begun below 10 %, ended below 5 % */
#define ZH_END_PERCENT          500
#define ZH_MIN_MV               3500
#define ZH_END_MV               3300

enum { ZH_OFF, ZH_SEEN, ZH_TRY, ZH_AGAIN, ZH_ON, ZH_HELD };
static const char *const zh_names[] = { "off", "seen", "trying to be a sink", "asked again", "host", "held" };
static uint32_t zh_mode, zh_state = ZH_OFF, zh_low, zh_starts;
static uint64_t zh_next;                        /* when zh_step() is due */
static uint64_t zh_t, zh_toggle_at, zh_rd_since, zh_check_at;
static bool zh_boosted, zh_looked;
static uint32_t zh_vbus_mv;
static uint8_t zh_was_mode, zh_was_c4, zh_was_cb, zh_was_sw, zh_was_bc;
static uint8_t zh_maxq_last;

extern bool zuma_usb_host(bool on);
extern int zuma_usb_host_state(void);
void hakios_zuma_host_quiesce(void);

static bool zh_sourcing(void) { return zh_boosted; }
static bool zh_one_rd(uint8_t cc) { return !(cc & 0x30) && ((cc & 3) == 2) != (((cc >> 2) & 3) == 2); }

static void
zh_to(uint32_t state, uint64_t now)
{
	zh_state = state;
	zh_next = 0;
	zh_t = now;
	zh_rd_since = 0;
	zh_low = 0;
}

/* VBUS in mV from the TCPC's meter; -1 not read */
static int
zh_vbus(void)
{
	uint8_t b[2] = { 0, 0 };
	uint32_t v;

	if (!rd8(TCPC, 0x70, b, 2)) {
		return -1;
	}
	v = b[0] | (uint32_t)b[1] << 8;
	return (int)(zh_vbus_mv = ((v & 0x3FF) * 25) << ((v >> 10) & 3));
}

/*
 * One exchange with the MaxQ (max77759_maxq.c): OP and ARG written, the answer's second byte in *VALUE. The answer is
 * known by its opcode, so one asked twice in a row is given its time first (Linux waits for an interrupt).
 */
static bool
zh_maxq(uint8_t op, uint8_t arg, uint8_t *value)
{
	uint8_t w1[17] = { 0x81, op, arg }, w2[17] = { 0x91 }, trig[2] = { 0xA1, 0 }, r[2] = { 0, 0 }, reg = 0xB1;

	if (!xfer(&bus11, MAXQ, w1, sizeof(w1), NULL, 0) || !xfer(&bus11, MAXQ, w2, sizeof(w2), NULL, 0) ||
	    !xfer(&bus11, MAXQ, trig, sizeof(trig), NULL, 0)) {
		return false;
	}
	IOSleep(zh_maxq_last == op ? 60 : 2);
	zh_maxq_last = op;
	for (unsigned t = 0; t < 100; t++) {
		if (xfer(&bus11, MAXQ, &reg, 1, r, 2) && r[0] == op) {
			if (value != NULL) {
				*value = r[1];
			}
			return true;
		}
		IOSleep(2);
	}
	printf("zhost: the MaxQ does not answer opcode %#x (%#x)\n", op, r[0]);
	return false;
}

/* the external boost by GPIO5: bit 3 its level, bit 2 set when it is an output (which the MaxQ's firmware made it) */
static bool
zh_boost(bool on)
{
	uint8_t v = 0, now = 0;

	if (!zh_maxq(0x23, 0, &v)) {
		return false;
	}
	if (!(v & (1u << 2))) {
		printf("zhost: GPIO5 is no output (%#x): left alone\n", v);
		return !on;
	}
	if (((v >> 3) & 1) == on) {
		return true;
	}
	return zh_maxq(0x24, (uint8_t)((v & ~(1u << 3)) | (on ? 1u << 3 : 0)), NULL) && zh_maxq(0x23, 0, &now) && ((now >> 3) & 1) == on;
}

/* 5 V off the port: the load switch, then the boost; both tried whatever the other says */
static void
zh_power_off(void)
{
	bool sw = false;

	for (unsigned t = 0; t < 5 && !(sw = w8(TCPC, TC_EXTBST, 0)); t++) {
		IOSleep(2);
	}
	if (!zh_boost(false) || !sw) {
		printf("zhost: 5 V NOT known to be off (load switch %s)\n", sw ? "open" : "not written");
	}
}

/* look for a partner of either kind, in MS */
static void
zh_toggle_in(uint32_t ms)
{
	if (zh_mode != 0) {
		zh_toggle_at = mach_absolute_time() + ms_abs(ms);
		zh_next = 0;
	}
}

static void
zh_toggle(void)
{
	uint8_t c = 0;

	zh_toggle_at = 0;
	if (rd8(TCPC, 0x19, &c, 1)) {
		w8(TCPC, 0x19, (uint8_t)(c | 1u << 6));         /* an alert when a partner is found */
	}
	w8(TCPC, TC_ROLE, ROLE_TOGGLE);
	w8(TCPC, TC_COMMAND, 0x99);                             /* Look4Connection */
}

/* why no 5 V now; NULL: nothing against it */
static const char *
zh_refusal(void)
{
	uint8_t d2 = 0;
	const int mv = zh_vbus();

	if (zh_mode != 1) {
		return "zhost=2: only looking";
	}
	if (zpps_owns()) {
		return "the charge pump has the port";
	}
	if (zc_reads == 0 || zc_last.percent_hundredths < ZH_MIN_PERCENT || zc_last.voltage_uv < ZH_MIN_MV * 1000) {
		return "the battery is low, or not known";
	}
	if (zc_last.temperature_hundredths < 0 || zc_last.temperature_hundredths > 4500) {
		return "the battery's temperature";
	}
	if (!rd8(CHG, 0xB7, &d2, 1) || (d2 & 0x30) || mv < 0 || mv > 800) {
		return "something feeds the port";
	}
	return NULL;
}

/* 5 V out; false: nothing is, and what was changed is put back by zh_end() */
static bool
zh_power_on(void)
{
	uint8_t v = 0;
	int mv = 0;

	if (!rd8(CHG, 0xB9, &zh_was_mode, 1) || !rd8(CHG, 0xC4, &zh_was_c4, 1) || !rd8(CHG, 0xCB, &zh_was_cb, 1) ||
	    !rd8(TCPC, TC_USBSW, &zh_was_sw, 1) || !rd8(TCPC, TC_BC_CTRL1, &zh_was_bc, 1)) {
		return false;
	}
	if ((zh_was_mode & 0xF) != 4 && (zh_was_mode & 0xF) != 5) {
		printf("zhost: the charger is in mode %#x: left alone\n", zh_was_mode & 0xF);
		return false;
	}
	zh_boosted = true;                                      /* (from here on zh_end() has something to undo) */
	w8(TCPC, 0x2F, 0);                                      /* no PD as a source: nothing is answered */
	w8(TCPC, TC_BC_CTRL1, (uint8_t)(zh_was_bc & ~1u));
	if (!w8(CHG, 0xB9, (uint8_t)(zh_was_mode & ~0xFu)) || !rd8(CHG, 0xB9, &v, 1) || (v & 0xF) != 0) {
		printf("zhost: the charger does not switch off (%#x)\n", v);
		return false;
	}
	chg_regs[9] = v;
	w8(CHG, 0xC4, 0);                                       /* VBYPSET 5.0 V, and OTG_V_PGM: gs101_otg_bypass_enable() */
	w8(CHG, 0xCB, (uint8_t)(zh_was_cb | 1u << 3));
	if (!zh_boost(true)) {
		return false;
	}
	IOSleep(5);
	if (!w8(TCPC, TC_EXTBST, 1)) {
		return false;
	}
	for (unsigned t = 0; t < 12; t++) {
		IOSleep(20);
		if ((mv = zh_vbus()) >= 4600 && t >= 1) {
			break;
		}
	}
	if (mv < 4500 || mv > 5800) {
		printf("zhost: VBUS is %d mV: off again\n", mv);
		return false;
	}
	w8(TCPC, TC_USBSW, 9);
	printf("zhost: 5 V out (%d mV)\n", mv);
	return true;
}

/* the end of 5 V out, the charger and the port as they were; what the lines show next is the caller's */
static void
zh_end(const char *why)
{
	const bool was_on = zh_boosted;

	if (was_on) {
		zh_power_off();                                 /* first */
	}
	(void)zuma_usb_host(false);
	if (!was_on) {
		return;
	}
	for (unsigned t = 0; t < 40; t++) {
		const int mv = zh_vbus();
		if (mv >= 0 && mv < 800 && t >= 5) {            /* (100 ms at least before the charger looks at its input again) */
			break;
		}
		IOSleep(20);
	}
	w8(TCPC, TC_USBSW, zh_was_sw);
	w8(TCPC, TC_BC_CTRL1, zh_was_bc);
	w8(CHG, 0xCB, zh_was_cb);
	w8(CHG, 0xC4, zh_was_c4);
	if (w8(CHG, 0xB9, zh_was_mode)) {
		chg_regs[9] = zh_was_mode;
	}
	pd_listen(0);
	zh_boosted = false;
	zc_kick = 1;
	printf("zhost: 5 V off: %s (VBUS now %u mV)\n", why, zh_vbus_mv);
}

/*
 * CC_STATUS changed (pd_service()): true when that is this file's business; false: a source came, or went, as ever.
 */
static bool
zh_cc(uint8_t cc, uint64_t now)
{
	const bool source = (cc & 0x10) && (cc & 0xF);

	if (zh_mode == 0) {
		return false;
	}
	if (pd_state != PD_DETACHED) {
		return false;
	}
	if (cc & 0x20) {
		return true;                                    /* still looking */
	}
	if (source && !zh_boosted) {
		if (zh_state != ZH_OFF) {
			printf("zhost: the partner is a source (%s)\n", zh_names[zh_state]);
		}
		zh_to(ZH_OFF, now);
		zh_toggle_at = 0;
		zh_looked = false;
		w8(TCPC, TC_ROLE, ROLE_RD);
		return false;
	}
	switch (zh_state) {
	case ZH_OFF:
		if (zh_one_rd(cc)) {
			w8(TCPC, TC_ROLE, ROLE_RP);
			zh_to(ZH_SEEN, now);
		} else {
			zh_toggle_in(500);
		}
		break;
	case ZH_ON:
		if (!zh_one_rd(cc)) {
			zh_end("unplugged");
			zh_to(ZH_OFF, now);
			zh_looked = false;
			w8(TCPC, TC_ROLE, ROLE_RD);
			zh_toggle_in(100);
		}
		break;
	}
	return true;
}

static void
zh_give_up(const char *why, uint64_t now)
{
	printf("zhost: no 5 V for what is plugged in: %s\n", why);
	zh_end(why);
	w8(TCPC, TC_ROLE, ROLE_RP);                             /* (its Rd is watched, to see it go) */
	zh_to(ZH_HELD, now);
}

static void
zh_open(uint64_t now)
{
	zh_to(ZH_OFF, now);
	zh_looked = false;
	w8(TCPC, TC_ROLE, ROLE_RD);
	zh_toggle_in(100);
}

/* this file's timers; when it wants to be called next */
static uint64_t
zh_step(uint64_t now)
{
	uint8_t cc = 0;
	bool rd;
	int mv;

	if (zh_mode == 0) {
		return UINT64_MAX;
	}
	if (zh_state == ZH_OFF) {
		if (pd_state != PD_DETACHED) {
			zh_toggle_at = 0;
			return UINT64_MAX;
		}
		if (zh_toggle_at != 0) {
			if (now < zh_toggle_at) {
				return zh_toggle_at;
			}
			zh_toggle();
			zh_check_at = now + ms_abs(5000);
		} else if (now >= zh_check_at) {                /* (it should be looking: started again if it is not) */
			zh_check_at = now + ms_abs(5000);
			if (rd8(TCPC, 0x1D, &cc, 1) && !(cc & 0x2F)) {
				zh_toggle();
			} else if (zh_one_rd(cc)) {
				(void)zh_cc(cc, now);
				return now + ms_abs(20);
			}
		}
		return zh_check_at;
	}
	if (!rd8(TCPC, 0x1D, &cc, 1)) {
		if (zh_state == ZH_ON && ++zh_low >= 3) {
			zh_give_up("the port's controller does not answer", now);
		}
		return now + ms_abs(50);
	}
	rd = zh_one_rd(cc);
	switch (zh_state) {
	case ZH_SEEN:                                           /* tCCDebounce */
		if (!rd) {
			zh_open(now);
		} else if (now - zh_t >= ms_abs(120)) {
			printf("zhost: something wants power (cc %#x)\n", cc);
			w8(TCPC, TC_ROLE, ROLE_RD);
			zh_to(ZH_TRY, now);
		}
		return now + ms_abs(20);
	case ZH_TRY:                                            /* (a source turning up is zh_cc()'s) */
		if (now - zh_t >= ms_abs(zh_looked ? 1000 : 300)) {
			w8(TCPC, TC_ROLE, ROLE_RP);
			zh_to(ZH_AGAIN, now);
		}
		return now + ms_abs(20);
	case ZH_AGAIN:
		if (!rd) {
			zh_rd_since = 0;
			if (now - zh_t >= ms_abs(700)) {
				zh_open(now);
				return now + ms_abs(20);
			}
		} else if (zh_rd_since == 0) {
			zh_rd_since = now;
		} else if (now - zh_rd_since >= ms_abs(120)) {
			const char *why = zh_refusal();

			if (why == NULL && !zh_power_on()) {
				why = "the boost";
			} else if (why == NULL && !zuma_usb_host(true)) {
				why = "the USB controller's driver does not run (zusb=3?)";
			}
			now = mach_absolute_time();
			if (why != NULL) {
				zh_give_up(why, now);
			} else {
				zh_starts++;
				zh_to(ZH_ON, now);
			}
			return now + ms_abs(50);
		}
		return now + ms_abs(10);
	case ZH_ON:
		if (!rd) {
			zh_end("unplugged");
			zh_open(mach_absolute_time());
			return mach_absolute_time() + ms_abs(20);
		}
		mv = zh_vbus();
		if (mv > 5800) {
			zh_give_up("VBUS is too high: something feeds it", now);
		} else if (mv >= 0 && mv < 4000) {
			if (++zh_low >= 2) {
				zh_give_up("VBUS sags: too much current", now);
			}
			return now + ms_abs(10);
		} else if (zc_last.percent_hundredths < ZH_END_PERCENT || zc_last.voltage_uv < ZH_END_MV * 1000 ||
		    zc_last.temperature_hundredths > 5000) {
			zh_give_up("the battery is low or hot", now);
		} else if (zuma_usb_host_state() < 0) {
			zh_give_up("the USB host failed", now);
		} else if (!zh_looked && now - zh_t >= ms_abs(5000)) {
			zh_looked = true;
			if (zuma_usb_host_state() < 2) {
				/* a computer that only takes power? a second look, once: it may turn up as a source */
				zh_end("no USB device there: is it a source after all?");
				w8(TCPC, TC_ROLE, ROLE_RD);
				zh_to(ZH_TRY, mach_absolute_time());
				return mach_absolute_time() + ms_abs(20);
			}
		}
		zh_low = 0;
		return now + ms_abs(100);
	case ZH_HELD:
		if (rd) {
			zh_rd_since = 0;
		} else if (zh_rd_since == 0) {
			zh_rd_since = now;                      /* (here: gone since) */
		} else if (now - zh_rd_since >= ms_abs(100)) {
			zh_open(now);
		}
		return now + ms_abs(zh_rd_since != 0 ? 20 : 250);
	}
	return now + ms_abs(100);
}

/* at the start: no 5 V left over from a run that ended badly; then, if asked for, the looking begins */
static void
zh_init(void)
{
	uint8_t v = 0;

	if (rd8(TCPC, TC_EXTBST, &v, 1) && (v & 1)) {
		printf("zhost: the port was left with 5 V out: off\n");
		zh_power_off();
	}
	if (zh_mode != 0) {
		printf("zhost: %s\n", zh_mode == 1 ? "a host for what is plugged in" : "looking only, no 5 V");
		if (pd_state == PD_DETACHED) {
			zh_toggle_in(100);
		}
	}
}

/* the phone restarts or goes off (zuma_reboot.c): no 5 V out, and a charger that charges */
void
hakios_zuma_host_quiesce(void)
{
	if (zh_boosted) {
		zh_power_off();
		w8(CHG, 0xB9, zh_was_mode);
	}
}

static int
zh_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char s[160];

	snprintf(s, sizeof(s), "mode %u state %s (%u), 5 V %s, VBUS %u mV, cc %#x, host %d, started %u times\n", zh_mode, zh_names[zh_state],
	    zh_state, zh_boosted ? "out" : "off", zh_vbus_mv, tc_cc, zuma_usb_host_state(), zh_starts);
	return SYSCTL_OUT(req, s, strlen(s) + 1);
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, usb_host, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, zh_sysctl, "A",
    "the USB-C port as a host (boot-arg zhost)");
