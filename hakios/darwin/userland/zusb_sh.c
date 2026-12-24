/*
 * zusb_sh.c: bridge /dev/zusb to /hakios/bin/sh -i in its own process group, translating
 * Ctrl-C (0x03) to SIGINT and Ctrl-\ (0x1c) to SIGKILL on the foreground command group so
 * a blocking command can never wedge the USB debug bridge.
 */
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

static int g_zfd = -1;
static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static pid_t g_child = -1;
static int g_in_fd = -1;

static void
write_all(int fd, const uint8_t *buf, ssize_t n)
{
	while (n > 0) {
		ssize_t w = write(fd, buf, (size_t)n);
		if (w <= 0) {
			if (w < 0 && errno == EINTR) continue;
			break;
		}
		buf += w;
		n -= w;
	}
}

static void *
rx_thread(void *arg)
{
	(void)arg;
	uint8_t buf[4096], out[4096];

	for (;;) {
		ssize_t n = read(g_zfd, buf, sizeof(buf));
		if (n <= 0) {
			if (n < 0 && errno == EINTR) continue;
			usleep(50000);
			continue;
		}
		pthread_mutex_lock(&g_lock);
		pid_t pid = g_child;
		int fd = g_in_fd;
		pthread_mutex_unlock(&g_lock);

		ssize_t keep = 0;
		for (ssize_t i = 0; i < n; i++) {
			if (buf[i] == 0x03) {           /* Ctrl-C: interrupt foreground group */
				if (pid > 0) kill(-pid, SIGINT);
			} else if (buf[i] == 0x1c) {    /* Ctrl-\: hard-kill and respawn shell */
				if (pid > 0) kill(-pid, SIGKILL);
			} else {
				out[keep++] = buf[i];
			}
		}
		if (keep > 0 && fd >= 0) {
			write_all(fd, out, keep);
		}
	}
	return NULL;
}

int
main(void)
{
	signal(SIGPIPE, SIG_IGN);
	g_zfd = open("/dev/zusb", O_RDWR);
	if (g_zfd < 0) {
		return 0;
	}
	pthread_t th;
	if (pthread_create(&th, NULL, rx_thread, NULL) != 0) {
		return 1;
	}
	pthread_detach(th);

	for (;;) {
		int in_p[2], out_p[2];
		if (pipe(in_p) != 0) {
			sleep(1);
			continue;
		}
		if (pipe(out_p) != 0) {
			close(in_p[0]);
			close(in_p[1]);
			sleep(1);
			continue;
		}
		pid_t pid = fork();
		if (pid < 0) {
			close(in_p[0]); close(in_p[1]);
			close(out_p[0]); close(out_p[1]);
			sleep(1);
			continue;
		}
		if (pid == 0) {
			setpgid(0, 0);
			dup2(in_p[0], 0);
			dup2(out_p[1], 1);
			dup2(out_p[1], 2);
			close(in_p[0]); close(in_p[1]);
			close(out_p[0]); close(out_p[1]);
			close(g_zfd);
			execl("/hakios/bin/sh", "sh", "-i", (char *)NULL);
			_exit(127);
		}
		setpgid(pid, pid);
		close(in_p[0]);
		close(out_p[1]);

		pthread_mutex_lock(&g_lock);
		g_child = pid;
		g_in_fd = in_p[1];
		pthread_mutex_unlock(&g_lock);

		uint8_t buf[4096];
		for (;;) {
			ssize_t n = read(out_p[0], buf, sizeof(buf));
			if (n <= 0) {
				if (n < 0 && errno == EINTR) continue;
				break;
			}
			write_all(g_zfd, buf, n);
		}

		pthread_mutex_lock(&g_lock);
		g_child = -1;
		g_in_fd = -1;
		pthread_mutex_unlock(&g_lock);

		close(in_p[1]);
		close(out_p[0]);
		kill(-pid, SIGKILL);
		waitpid(pid, NULL, 0);
	}
}
