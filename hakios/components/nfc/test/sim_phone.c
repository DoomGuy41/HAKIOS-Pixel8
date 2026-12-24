/*
 * The simulated tags in nfcd on the phone (inj26.sh NFC_SIM=1; never in a flashed image): with a file /private/var/tmp/nfc-sim
 * the controller is simulated, and the number in the file says which tags are at it (sim.h; 0: none).
 */
#include "sim.h"
#include <fcntl.h>
#include <pthread.h>
#include <stddef.h>
#include <stdlib.h>
#include <unistd.h>

#define SWITCH "/private/var/tmp/nfc-sim"

static void *
watch(void *arg)
{
	static const uint8_t message[] = { 0xd1, 1, 12, 'U', 4, 'e', 'x', 'a', 'm', 'p', 'l', 'e', '.', 'c', 'o', 'm' };
	int before = -1;

	sim_message(message, sizeof(message));
	for (;;) {
		char text[16] = "";
		int fd = open(SWITCH, O_RDONLY), now = 0;

		if (fd >= 0) {
			now = read(fd, text, sizeof(text) - 1) > 0 ? atoi(text) : 0;
			close(fd);
		}
		if (now != before) {
			sim_place(before = now);
		}
		usleep(200000);
	}
	return arg;
}

const struct nfc_io *
sim_phone(void)
{
	pthread_t t;

	if (access(SWITCH, F_OK) != 0) {
		return NULL;
	}
	pthread_create(&t, NULL, watch, NULL);
	return &sim_io;
}
