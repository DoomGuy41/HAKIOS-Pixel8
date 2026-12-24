/*
 * HakiOS: SAE (WPA3-Personal's key exchange, IEEE 802.11-2020 12.4), the station's side of it, over group 19 (P-256).
 * For radios whose firmware leaves the exchange to the host. It makes and reads the bodies of the authentication frames;
 * sending them is the radio driver's. Nothing here says a word to the log.
 */
#ifndef _SYS_HAKIOS_SAE_H_
#define _SYS_HAKIOS_SAE_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HAKIOS_SAE_BODY_MOST           (6 + 2 + 96 + 3 + 256)  /* the longest body made here: a commit with a token */

struct hakios_sae {
	uint64_t pwe[3][4];                     /* the password's point */
	uint8_t rand[32];
	uint8_t scalar[32], element[64];        /* ours */
	uint8_t peer_scalar[32], peer_element[64];
	uint8_t kck[32];
	uint8_t token[256];
	uint16_t token_length;
	uint16_t confirms;
	bool h2e, committed;                    /* committed: the peer's commit was taken, the keys are there */
	uint8_t pmk[32], pmkid[16];             /* good once hakios_sae_confirm_heard() gave 0 */
};

/* The password's point and our commit's numbers. RANDOM: 64 bytes nobody can guess. 0 or an errno. */
int      hakios_sae_begin(struct hakios_sae *sae, const uint8_t own[6], const uint8_t peer[6], const uint8_t *ssid,
    size_t ssid_length, const uint8_t *password, size_t password_length, bool h2e, const uint8_t random[64]);
/* The body of our commit / confirm (algorithm, sequence, status, ...); its length */
size_t   hakios_sae_commit(const struct hakios_sae *sae, uint8_t body[HAKIOS_SAE_BODY_MOST]);
size_t   hakios_sae_confirm(struct hakios_sae *sae, uint8_t body[HAKIOS_SAE_BODY_MOST]);
/* The peer's: 0 good; EAGAIN: it wants our commit again with a token (kept); EAUTH: the password; else it cannot be */
int      hakios_sae_commit_heard(struct hakios_sae *sae, const uint8_t *body, size_t length);
int      hakios_sae_confirm_heard(struct hakios_sae *sae, const uint8_t *body, size_t length);

#endif
