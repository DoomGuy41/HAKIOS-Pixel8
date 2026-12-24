/*
 * An NCI reader for an NFC controller that carries NCI packets (the NFC Forum's protocol): discovery, tags, their exchanges
 * and the NDEF messages in them. No Apple interfaces in here, so that it can be tested on a PC against a simulated
 * controller (test/); inject_nfcd.c is what gives it to iOS.
 */
#ifndef HAKIOS_NFC_CORE_H
#define HAKIOS_NFC_CORE_H
#include <stdbool.h>
#include <stdint.h>

enum { NFC_OK = 0, NFC_FAILED = 1, NFC_LOST = 6, NFC_NOT_NDEF = 0xc, NFC_RF_ERROR = 0x14 };      /* (libPN548_API's codes) */
enum { NFC_POLL_A = 1, NFC_POLL_B = 2, NFC_POLL_F = 4, NFC_POLL_V = 8 };
enum { PROTO_T1T = 1, PROTO_T2T = 2, PROTO_T3T = 3, PROTO_ISO_DEP = 4, PROTO_T5T = 6 };
enum { TECH_A = 0, TECH_B = 1, TECH_F = 2, TECH_V = 6 };

/* how the packets travel */
struct nfc_io {
	bool (*open)(void);                     /* the controller powered and reset */
	void (*close)(void);                    /* ends a receive() that waits */
	bool (*send)(const uint8_t *packet, int length);
	int (*receive)(uint8_t packet[258]);    /* waits; <= 0: closed */
	void (*log)(const char *line);
};

struct nfc_ndef {
	bool known, writable;
	uint32_t length, max;                   /* of the message; the longest there is room for */
	uint32_t at, end;                       /* types 2 and 5: the message's TLV and the end of the data area */
	uint32_t base;                          /* ... and where the data area starts */
	uint32_t block;                         /* type 5: bytes in a block */
	uint32_t read_size, write_size;         /* types 3 (blocks) and 4 (bytes): in one command */
	uint8_t attribute[16];                  /* type 3 */
	uint8_t idm[8];
	uint8_t file[2];                        /* type 4 */
};

struct nfc_tag {
	bool used, active, asleep;              /* active: the controller talks to it now */
	uint8_t id, protocol, technology;       /* id: the controller's number of it */
	uint8_t uid[12], uid_length;            /* as received: a type 5 tag's starts with its last byte */
	uint8_t atqa[2], sak;
	uint8_t history[48], history_length, sfgi;
	uint8_t pmm[8], system[2];
	uint8_t dsfid, flags;
	struct nfc_ndef ndef;
};

struct nfc_events {
	void (*tags)(struct nfc_tag **tags, int count);         /* from the controller's own thread: no call back in from here */
	void (*lost)(void);
};

void nfc_setup(const struct nfc_io *io, const struct nfc_events *events);
bool nfc_start(void);                           /* the controller up and configured */
void nfc_stop(void);
bool nfc_running(void);
bool nfc_poll(int technologies);                /* (from any state) look for tags; 0: stop looking */
bool nfc_repoll(void);                          /* let go of what there is and look again */
const uint8_t *nfc_version(void);               /* what its maker says in CORE_RESET_NTF (16 bytes; the ST54L: hardware, firmware) */

int nfc_connect(struct nfc_tag *t);
int nfc_release(struct nfc_tag *t);             /* it stays selectable */
int nfc_present(struct nfc_tag *t);
int nfc_exchange(struct nfc_tag *t, const uint8_t *command, int length, uint8_t *answer, int room, int ms, int *got);
void nfc_system_code(struct nfc_tag *t);        /* type 3: asks for it */

int nfc_ndef_check(struct nfc_tag *t);
int nfc_ndef_read(struct nfc_tag *t, uint8_t *message, uint32_t room, uint32_t *got);
int nfc_ndef_write(struct nfc_tag *t, const uint8_t *message, uint32_t length);
int nfc_ndef_lock(struct nfc_tag *t);

enum { MIFARE_NONE = 0, MIFARE_CLASSIC, MIFARE_ULTRALIGHT, MIFARE_PLUS, MIFARE_DESFIRE, MIFARE_NOT };
int nfc_mifare(struct nfc_tag *t);
#endif
