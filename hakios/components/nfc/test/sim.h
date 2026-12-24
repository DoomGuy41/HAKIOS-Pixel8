#include "../nfc_core.h"
/* a simulated controller and the tags at it (sim.c) */
enum { SIM_NTAG = 1, SIM_DESFIRE = 2, SIM_VICINITY = 4, SIM_FELICA = 8, SIM_PLAIN4 = 16 };
extern const struct nfc_io sim_io;
void sim_place(int tags);               /* what is on the antenna now */
void sim_message(const uint8_t *ndef, int length);      /* written into all of them */
extern void (*sim_log)(const char *line);
