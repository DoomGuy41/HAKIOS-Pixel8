/*
 * rb [fastboot]: restart the phone now, for real (the kernel's /dev/hakios-reboot, drivers/board/zuma_reboot.c):
 * plain, it boots boot_a again; "fastboot", it stops in fastboot (reboot mode 0xFC), so a computer can flash or
 * RAM-boot it with nobody at the phone. reboot(2) alone stops the kernel but does not reset the Pixel 8.
 */
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#define RB_AUTOBOOT 0
int reboot(int howto);

int
main(int argc, char **argv)
{
	const char *how = argc > 1 && (strcmp(argv[1], "fastboot") == 0 || strcmp(argv[1], "bootloader") == 0) ?
	    "fastboot" : "normal";
	int fd;
	pid_t p = fork();
	if (p == 0) {
		sync();
		_exit(0);
	} else if (p > 0) {
		for (int i = 0; i < 60; i++) {
			if (waitpid(p, NULL, WNOHANG) == p) break;
			usleep(100000);
		}
	}
	if ((fd = open("/dev/hakios-reboot", O_WRONLY)) >= 0) {
		write(fd, how, strlen(how));    /* (does not come back when it works) */
		perror("rb: /dev/hakios-reboot");
		close(fd);
	} else {
		perror("rb: /dev/hakios-reboot");
	}
	if (strcmp(how, "normal") == 0 && reboot(RB_AUTOBOOT) != 0) {
		perror("rb: reboot");
	}
	return 1;
}
