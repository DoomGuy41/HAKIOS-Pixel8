/* ifget IF URL: a download through one interface; its size, time and speed */
#import <Foundation/Foundation.h>
#include <arpa/inet.h>
#include <net/if.h>
#include <netdb.h>
#include <netinet/in.h>
#include <stdio.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

static double now(void) { struct timeval t; gettimeofday(&t, NULL); return t.tv_sec + t.tv_usec / 1e6; }

int
main(int argc, char **argv)
{
	setvbuf(stdout, NULL, _IONBF, 0);
	NSURL *u = [NSURL URLWithString:@(argv[2])];
	struct addrinfo hint = { .ai_family = AF_INET, .ai_socktype = SOCK_STREAM }, *a = NULL;
	unsigned index = if_nametoindex(argv[1]);
	struct timeval limit = { 15, 0 };
	static char b[1 << 17];
	double t0 = now(), t1 = 0;
	size_t all = 0;
	ssize_t n;
	int e = getaddrinfo(u.host.UTF8String, [NSString stringWithFormat:@"%@", u.port ?: @80].UTF8String, &hint, &a), s;

	if (e != 0) { printf("name: %s\n", gai_strerror(e)); return 1; }
	s = socket(AF_INET, SOCK_STREAM, 0);
	setsockopt(s, IPPROTO_IP, IP_BOUND_IF, &index, sizeof(index));
	setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &limit, sizeof(limit));
	if (connect(s, a->ai_addr, a->ai_addrlen) != 0) { perror("connect"); return 1; }
	printf("connected after %.0f ms\n", (now() - t0) * 1000);
	NSString *q = [NSString stringWithFormat:@"GET %@ HTTP/1.1\r\nHost: %@\r\nConnection: close\r\n\r\n", u.path.length ? u.path : @"/", u.host];
	write(s, q.UTF8String, q.length);
	while ((n = read(s, b, sizeof(b))) > 0) {
		if (t1 == 0) { t1 = now(); printf("%.*s\n", 15, b); }
		all += (size_t)n;
		if (now() - t1 > 15) break;
	}
	printf("%zu bytes in %.1f s: %.1f Mbit/s\n", all, now() - t1, all * 8 / (now() - t1) / 1e6);
	return 0;
}
