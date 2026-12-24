/*
 * en0: a network interface that is Ethernet as far as the rest of the kernel and Darwin can tell.
 *
 * Darwin expects its interfaces from IONetworkingFamily, which this kernel does not have; the BSD
 * half of the kernel does not need it. The interface is made with the kernel's own interface
 * KPI, the way bsd/net/if_fake.c makes its "feth": family Ethernet, the stock Ethernet framing
 * and demultiplexing, one function that is given a frame to send and one call to hand a frame
 * that has arrived to the stack. What Darwin's user space makes of an interface that has no
 * IOKit object behind it is another matter: see userland/src/net_test.m.
 *
 * What carries the frames is a link driver's business; sys/board/net.h is all that the two
 * know of each other. The first link is QEMU's virtio network device (board/virtio_net.c).
 * There can be two interfaces: en0 for the Wi-Fi (or virtio), en1 for the modem's packets
 * through the IPA (board/cell.c); each has its link, its state and its thread.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <net/bpf.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <net/if_ether.h>
#include <net/if_media.h>
#include <net/if_types.h>
#include <net/kpi_interface.h>
#include <netinet/in.h>
#include <netinet/in_systm.h>
#include <netinet/ip.h>
#include <netinet/ip6.h>
#include <netinet/tcp.h>
#include <pexpert/pexpert.h>
#include <sys/kern_event.h>
#include <sys/kpi_mbuf.h>
#include <sys/mbuf.h>
#include <sys/sysctl.h>
#include <sys/proc.h>
#include <sys/board/net.h>
#include <sys/sockio.h>
#include <sys/systm.h>

extern void HakiosWLANStart(const char *interface, const uint8_t *address);  /* iokit/Kernel/BoardWLAN.cpp */

#include "tx_split.h"

static LCK_GRP_DECLARE(net_lck_grp, "hakios-net");

/* large TCP packets from the stack, cut here (kern.hakios.txsplit: 0 none, for connections made from then on) */
#define SPLIT_MOST      32768                   /* a packet's bytes at most: 23 full frames */
#define SPLIT_ROOM      24                      /* frames there must be room for before one is taken */
static int split_on = 1;
static unsigned split_packets, split_frames;
static int split_sysctl SYSCTL_HANDLER_ARGS;
SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, txsplit, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, 0, 0, split_sysctl, "I", "large TCP packets cut by the driver");
SYSCTL_UINT(_kern_hakios, OID_AUTO, txsplit_packets, CTLFLAG_RW | CTLFLAG_LOCKED, &split_packets, 0, "large packets");
SYSCTL_UINT(_kern_hakios, OID_AUTO, txsplit_frames, CTLFLAG_RW | CTLFLAG_LOCKED, &split_frames, 0, "frames they became");

/*
 * Merging what arrives (2026-12-22, TECHNICAL §61). One look at the Wi-Fi chip brings ~100 frames of a download, and each went
 * through the whole of TCP by itself, woke the reader and came to it as a piece of its own: 1.3 processors in the kernel and
 * one in Safari's network process at 930 Mbit/s. TCP takes several segments as one packet (rx_seg_cnt says how many, for its
 * acknowledgements); Apple's drivers merge in Skywalk's flow switch, which this interface is not on. So here, within one look
 * (nothing is ever held back for later), by the same rules: the same connection, the next sequence number, right checksums,
 * the same header but for the length and PSH, options (the timestamp) the same.
 */
#define MERGE_FLOWS     16
struct merge_flow {
	struct mbuf     *head, *tail;   /* the packet that grows, and its last buffer */
	uint8_t         *ip;            /* its headers, in the first buffer */
	struct tcphdr   *th;
	uint32_t        next;           /* the sequence number that may follow */
	uint32_t        l3;             /* the length from the IP header on */
};
static int merge_on = 1;
static unsigned merge_frames, merge_packets;    /* data segments seen, and the packets they went up as */
SYSCTL_DECL(_kern_hakios);
SYSCTL_INT(_kern_hakios, OID_AUTO, rxmerge, CTLFLAG_RW | CTLFLAG_LOCKED, &merge_on, 0, "merge TCP segments that arrive together");
SYSCTL_UINT(_kern_hakios, OID_AUTO, rxmerge_frames, CTLFLAG_RW | CTLFLAG_LOCKED, &merge_frames, 0, "data segments");
SYSCTL_UINT(_kern_hakios, OID_AUTO, rxmerge_packets, CTLFLAG_RW | CTLFLAG_LOCKED, &merge_packets, 0, "packets they became");

extern uint32_t os_cpu_in_cksum(const void *__sized_by(len), uint32_t len, uint32_t);
extern int ipforwarding, ip6_forwarding;

/* One interface: enN on its link. */
struct net_if {
	unsigned        unit;
	const struct hakios_net_link *link;
	bool            up;             /* the link says frames can pass */
	ifnet_t         ifp;
	lck_mtx_t       tx_lock;        /* one frame at a time to the link */
	/* What has gone through: said once a minute while anything moves. */
	struct {
		uint64_t sent, received, sent_bytes, received_bytes, dropped_out, dropped_in;
	} count;
	/* The frames of one look at the link, handed to the stack together after it (and outside the link's lock). */
	thread_t        batching;       /* the interface's thread, inside poll() */
	mbuf_t          rx_head, rx_tail;
	struct ifnet_stat_increment_param rx_stats;
	struct merge_flow merge[MERGE_FLOWS];
	unsigned        merge_used, merge_next;
	volatile bool   tx_waits;       /* the stack's queue may hold frames the link had no room for */
};
static struct net_if net_ifs[HAKIOS_NET_UNITS];

static inline struct net_if *
net_if_of(ifnet_t ifp)
{
	return ifnet_softc(ifp);
}

/* The interface on unit `unit`, once attached; NULL before. */
static struct net_if *
net_if_unit(unsigned unit)
{
	return unit < HAKIOS_NET_UNITS && net_ifs[unit].ifp != NULL ? &net_ifs[unit] : NULL;
}

/*
 * Boot-arg net_trace=N: a line in the log for each of the first N frames, either way.
 * Boot-arg net_names=1: a line for every name asked of a DNS server and for every TCP connection
 * begun from here -- which is how to see what a system that has just been given a network does
 * with it (up to NAMES_MAX lines).
 */
#define NAMES_MAX       3000
static uint32_t net_trace, net_names;

static void
trace_frame(const char *way, const uint8_t *frame, size_t length, size_t whole)
{
	static uint32_t said, names;
	const uint8_t *end = frame + length, *ip = frame + ETHER_HDR_LEN, *l4;
	uint16_t type;
	bool ports;

	if (length < ETHER_HDR_LEN + 28 || (said >= net_trace && (!net_names || names >= NAMES_MAX))) {
		return;
	}
	type = (uint16_t)(frame[12] << 8 | frame[13]);
	l4 = ip + 4 * (ip[0] & 0xf);
	ports = type == ETHERTYPE_IP && (ip[9] == IPPROTO_TCP || ip[9] == IPPROTO_UDP) && l4 + 4 <= end;
	if (net_names && names < NAMES_MAX && ports && way[0] == 'o') {
		if (ip[9] == IPPROTO_UDP && (l4[2] << 8 | l4[3]) == 53 && l4 + 8 + 12 < end) {
			char name[128];
			const uint8_t *label = l4 + 8 + 12;
			size_t n = 0;

			/* the question: lengths and labels, up to a zero */
			while (label < end && *label != 0 && *label < 64 && label + 1 + *label < end && n + *label + 2 < sizeof(name)) {
				memcpy(name + n, label + 1, *label);
				n += *label;
				name[n++] = '.';
				label += 1 + *label;
			}
			name[n ? n - 1 : 0] = 0;
			names++;
			printf("net: asks for the name %s (type %u)\n", name, label + 2 < end ? label[1] << 8 | label[2] : 0);
		} else if (ip[9] == IPPROTO_TCP && l4 + 14 <= end && (l4[13] & 0x12) == 0x02) {
			names++;
			printf("net: connects to %u.%u.%u.%u port %u\n", ip[16], ip[17], ip[18], ip[19], l4[2] << 8 | l4[3]);
		}
	}
	if (said >= net_trace) {
		return;
	}
	said++;
	if (type == ETHERTYPE_IP) {
		printf("net: %s %zu bytes: IPv4 %s %u.%u.%u.%u:%u -> %u.%u.%u.%u:%u%s\n", way, whole, ip[9] == IPPROTO_TCP ? "TCP" :
		    ip[9] == IPPROTO_UDP ? "UDP" : ip[9] == IPPROTO_ICMP ? "ICMP" : "protocol?", ip[12], ip[13], ip[14], ip[15],
		    ports ? l4[0] << 8 | l4[1] : 0, ip[16], ip[17], ip[18], ip[19], ports ? l4[2] << 8 | l4[3] : 0,
		    ip[9] == IPPROTO_TCP && ports && l4 + 14 <= end ? (l4[13] & 2 ? " SYN" : l4[13] & 1 ? " FIN" : l4[13] & 4 ? " RST" : "") : "");
	} else {
		printf("net: %s %zu bytes: %s (type %#x) to %02x:%02x:%02x:%02x:%02x:%02x\n", way, whole, type == ETHERTYPE_ARP ? "ARP" :
		    type == ETHERTYPE_IPV6 ? "IPv6" : "?", type, frame[0], frame[1], frame[2], frame[3], frame[4], frame[5]);
	}
}

/* ... of a frame on its way out: the start of it is enough */
static void
trace_packet(mbuf_t packet, size_t length)
{
	uint8_t start[192];
	size_t have = length < sizeof(start) ? length : sizeof(start);

	if ((net_trace || net_names) && mbuf_copydata(packet, 0, have, start) == 0) {
		trace_frame("out", start, have, length);
	}
}

/* ---- the interface -------------------------------------------------------------------------------- */

/* A frame written into the link's send buffer: a whole packet, or one piece of a large one. */
struct fill_frame {
	mbuf_t                  packet;
	uint32_t                length;         /* (a whole packet's) */
	bool                    ip_sum, tcp_sum;
	const struct tx_split   *split;         /* NULL: a whole packet */
	uint32_t                index;
	const uint8_t           *head;
};

static void
fill_frame(void *what, uint8_t *to)
{
	const struct fill_frame *f = what;
	uint32_t from, data;

	if (f->split == NULL) {
		m_copydata(f->packet, 0, (int)f->length, to);
		if (f->ip_sum || f->tcp_sum) {
			tx_sums(to, f->length, f->ip_sum, f->tcp_sum);
		}
		return;
	}
	data = tx_split_data(f->split, f->index, &from);
	memcpy(to, f->head, f->split->hdr);
	m_copydata(f->packet, (int)from, (int)data, to + f->split->hdr);
	tx_split_head(f->split, f->index, to);
}

/* To a link with transmit_fill: the checksums the stack left to us made, a large packet cut. The frames sent. */
static unsigned
net_send(struct net_if *n, mbuf_t packet, size_t length, uint64_t *bytes, unsigned *lost)
{
	const uint32_t flags = packet->m_pkthdr.csum_flags;
	struct fill_frame f = { .packet = packet, .length = (uint32_t)length };
	unsigned sent = 0;

	if (flags & (CSUM_TSO_IPV4 | CSUM_TSO_IPV6)) {
		uint8_t head[14 + 60 + 60];
		const uint32_t have = length < sizeof(head) ? (uint32_t)length : (uint32_t)sizeof(head);
		struct tx_split split;

		m_copydata(packet, 0, (int)have, head);
		if (!tx_split_begin(&split, head, have, (uint32_t)length, packet->m_pkthdr.tso_segsz) ||
		    split.hdr + split.segsz > HAKIOS_NET_FRAME_MAX) {
			*lost = 1;
			return 0;
		}
		f.split = &split;
		f.head = head;
		const uint32_t count = tx_split_count(&split);

		for (f.index = 0; f.index < count; f.index++) {
			uint32_t from;
			const uint32_t whole = split.hdr + tx_split_data(&split, f.index, &from);

			if (!n->link->transmit_fill(fill_frame, &f, whole)) {
				*lost = count - f.index;        /* (TCP sends them again) */
				break;
			}
			*bytes += whole;
			sent++;
		}
		split_packets++;
		split_frames += sent;
		return sent;
	}
	f.ip_sum = (flags & CSUM_IP) != 0;
	f.tcp_sum = (flags & (CSUM_TCP | CSUM_TCPIPV6)) != 0;
	if (length > HAKIOS_NET_FRAME_MAX || !n->link->transmit_fill(fill_frame, &f, length)) {
		*lost = 1;
		return 0;
	}
	*bytes += length;
	return 1;
}

/* What the interface says it can do, by the switch; TCP looks when a connection is made or its route changes. */
static void
split_tell(struct net_if *n)
{
	if (n->ifp == NULL || n->link->transmit_fill == NULL || n->link->room == NULL) {
		return;
	}
	/*
	 * The checksums stay ours either way: a packet queued before a change is still sent right, and one with "cut me" on
	 * it is refused by dlil_output() once the switch is off (TCP then stops using it for that connection).
	 */
	ifnet_set_offload(n->ifp, IFNET_CSUM_IP | IFNET_CSUM_TCP | IFNET_CSUM_TCPIPV6 |
	    (split_on ? IFNET_TSO_IPV4 | IFNET_TSO_IPV6 : 0));
	if (split_on) {
		ifnet_set_tso_mtu(n->ifp, AF_INET, SPLIT_MOST);
		ifnet_set_tso_mtu(n->ifp, AF_INET6, SPLIT_MOST);
	}
}

static int
split_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
	int value = split_on, changed = 0;
	const int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error == 0 && changed) {
		split_on = value != 0;
		for (unsigned i = 0; i < HAKIOS_NET_UNITS; i++) {
			if (net_ifs[i].link != NULL) {
				split_tell(&net_ifs[i]);
			}
		}
	}
	return error;
}

/* The stack has a frame to send (a chain of mbufs that starts with the Ethernet header). */
static errno_t
net_output(ifnet_t ifp, mbuf_t packet)
{
	struct net_if *n = net_if_of(ifp);
	size_t length = mbuf_pkthdr_len(packet);
	uint64_t bytes = 0;
	unsigned sent = 0, lost = 1;

	if (n->up && n->link->transmit_fill != NULL) {
		lost = 0;
		bpf_tap_out(ifp, DLT_EN10MB, packet, NULL, 0);
		trace_packet(packet, length);
		lck_mtx_lock(&n->tx_lock);
		sent = net_send(n, packet, length, &bytes, &lost);
		lck_mtx_unlock(&n->tx_lock);
	} else if (length <= HAKIOS_NET_FRAME_MAX && n->up) {
		bpf_tap_out(ifp, DLT_EN10MB, packet, NULL, 0);
		trace_packet(packet, length);
		lck_mtx_lock(&n->tx_lock);
		if (n->link->transmit(packet, length)) {
			sent = 1;
			lost = 0;
			bytes = length;
		}
		lck_mtx_unlock(&n->tx_lock);
	}
	n->count.sent += sent;
	n->count.sent_bytes += bytes;
	n->count.dropped_out += lost;
	ifnet_stat_increment_out(ifp, sent, (uint32_t)bytes, lost);
	mbuf_freem(packet);
	return 0;
}

/* The stack's queue has frames (a link with room()): the interface's own sending thread. */
static void
net_start(ifnet_t ifp)
{
	struct net_if *n = net_if_of(ifp);

	for (;;) {
		unsigned room = n->link->room();
		mbuf_t chain = NULL;
		/* (any of them may be a large one) */
		const unsigned each = n->link->transmit_fill != NULL ? SPLIT_ROOM : 1;

		if (room < each) {
			n->tx_waits = true;
			os_atomic_thread_fence(seq_cst);
			if (n->link->room() < each) {
				return;                         /* (net_look() starts this again) */
			}
			continue;
		}
		if (ifnet_dequeue_multi(ifp, room / each < 32 ? room / each : 32, &chain, NULL, NULL, NULL) != 0 || chain == NULL) {
			return;
		}
		while (chain != NULL) {
			mbuf_t next = mbuf_nextpkt(chain);

			mbuf_setnextpkt(chain, NULL);
			(void)net_output(ifp, chain);
			chain = next;
		}
	}
}

/* a frame's place in the merging */
struct merge_frame {
	const uint8_t *ip;
	const struct tcphdr *th;
	uint32_t l3, hdr, data;         /* lengths: from the IP header on; both headers; what they carry */
	struct merge_flow *flow;        /* its connection's packet of this look, if there is one */
	bool tcp, fit;                  /* TCP at all; plain data with right checksums */
};

static uint16_t
merge_sum(const void *data, uint32_t length, uint32_t sum)
{
	sum = os_cpu_in_cksum(data, length, sum);
	sum = (sum >> 16) + (sum & 0xffff);
	return (uint16_t)((sum >> 16) + sum);
}

static void
merge_look(struct net_if *n, const uint8_t *frame, size_t length, struct merge_frame *f)
{
	const uint8_t *ip = frame + ETHER_HDR_LEN;
	const uint16_t type = (uint16_t)(frame[12] << 8 | frame[13]);
	uint32_t l3, iphl, addrs, addrs_len, hl, sum;
	bool plain;

	bzero(f, sizeof(*f));
	if (type == ETHERTYPE_IP && length >= ETHER_HDR_LEN + 40 && ip[0] == 0x45 && ip[9] == IPPROTO_TCP) {
		iphl = 20;
		addrs = 12;
		addrs_len = 8;
		l3 = (uint32_t)(ip[2] << 8 | ip[3]);
		plain = (ip[6] & 0xbf) == 0 && ip[7] == 0;      /* (no fragment) */
	} else if (type == ETHERTYPE_IPV6 && length >= ETHER_HDR_LEN + 60 && (ip[0] >> 4) == 6 && ip[6] == IPPROTO_TCP) {
		iphl = 40;
		addrs = 8;
		addrs_len = 32;
		l3 = 40 + (uint32_t)(ip[4] << 8 | ip[5]);
		plain = true;
	} else {
		return;
	}
	f->tcp = true;
	f->ip = ip;
	f->th = (const struct tcphdr *)(const void *)(ip + iphl);
	for (unsigned i = 0; i < n->merge_used; i++) {
		struct merge_flow *w = &n->merge[i];

		if (w->head != NULL && (w->ip[0] >> 4) == (ip[0] >> 4) && memcmp(&w->th->th_sport, &f->th->th_sport, 4) == 0 &&
		    memcmp(w->ip + addrs, ip + addrs, addrs_len) == 0) {
			f->flow = w;
			break;
		}
	}
	hl = (uint32_t)f->th->th_off << 2;
	if (!plain || hl < sizeof(struct tcphdr) || l3 != length - ETHER_HDR_LEN || iphl + hl >= l3 || f->th->th_x2 != 0 ||
	    (f->th->th_flags & ~TH_PUSH) != TH_ACK) {
		return;
	}
	/* (the pseudo header: the addresses, the length, the protocol) */
	sum = merge_sum(ip + addrs, addrs_len, 0) + htons((uint16_t)(l3 - iphl)) + htons(IPPROTO_TCP);
	if (merge_sum(f->th, l3 - iphl, sum) != 0xffff || (iphl == 20 && merge_sum(ip, 20, 0) != 0xffff)) {
		return;
	}
	f->l3 = l3;
	f->hdr = iphl + hl;
	f->data = l3 - f->hdr;
	f->fit = true;
}

/* The frame's data behind its connection's packet of this look, if it may go there. */
static bool
merge_append(struct net_if *n, const struct merge_frame *f, size_t length)
{
	struct merge_flow *w = f->flow;
	const uint32_t iphl = (uint32_t)((const uint8_t *)f->th - f->ip), opts = f->hdr - iphl - (uint32_t)sizeof(struct tcphdr);
	const uint8_t *data = f->ip + f->hdr;
	struct mbuf *more = NULL;
	uint32_t room, first;

	if (w == NULL || ntohl(f->th->th_seq) != w->next || w->l3 + f->data > IP_MAXPACKET - 64 ||
	    w->head->m_pkthdr.rx_seg_cnt >= 250 || f->th->th_ack != w->th->th_ack || f->th->th_win != w->th->th_win ||
	    f->th->th_off != w->th->th_off || memcmp(f->th + 1, w->th + 1, opts) != 0 ||
	    (iphl == 20 ? f->ip[1] != w->ip[1] || f->ip[6] != w->ip[6] || f->ip[8] != w->ip[8] :
	    memcmp(f->ip, w->ip, 4) != 0 || f->ip[7] != w->ip[7])) {
		return false;
	}
	room = (uint32_t)M_TRAILINGSPACE(w->tail);
	first = f->data < room ? f->data : room;
	if (first < f->data) {
		/* (the data is copied out of the chip's buffer in any case: into full 4 KiB ones, fewer pieces for the reader) */
		more = m_get(M_DONTWAIT, MT_DATA);
		if (more != NULL) {
			more = m_mbigget(more, M_DONTWAIT);
		}
		if (more == NULL || (uint32_t)M_TRAILINGSPACE(more) < f->data - first) {
			m_freem(more);
			return false;
		}
	}
	memcpy(mtod(w->tail, uint8_t *) + w->tail->m_len, data, first);
	w->tail->m_len += (int)first;
	if (more != NULL) {
		memcpy(mtod(more, uint8_t *), data + first, f->data - first);
		more->m_len = (int)(f->data - first);
		w->tail->m_next = more;
		w->tail = more;
	}
	w->next += f->data;
	w->l3 += f->data;
	w->th->th_flags |= f->th->th_flags & TH_PUSH;
	if (iphl == 20) {
		const uint16_t l3 = htons((uint16_t)w->l3), zero = 0;
		uint16_t sum;

		memcpy(w->ip + 2, &l3, 2);
		memcpy(w->ip + 10, &zero, 2);
		sum = (uint16_t)~merge_sum(w->ip, 20, 0);
		memcpy(w->ip + 10, &sum, 2);
	} else {
		const uint16_t payload = htons((uint16_t)(w->l3 - 40));

		memcpy(w->ip + 4, &payload, 2);
	}
	w->head->m_pkthdr.len += (int)f->data;
	w->head->m_pkthdr.rx_seg_cnt = (uint8_t)((w->head->m_pkthdr.rx_seg_cnt ? w->head->m_pkthdr.rx_seg_cnt : 1) + 1);
	n->count.received++;
	n->count.received_bytes += length;
	n->rx_stats.bytes_in += f->data;
	return true;
}

/* A packet of its own went into the look's chain: the next segments of its connection may go behind it (or behind nothing). */
static void
merge_begin(struct net_if *n, const struct merge_frame *f, struct mbuf *packet)
{
	struct merge_flow *w = f->flow;

	if (f->fit && (uint32_t)packet->m_len == f->l3 && packet->m_next == NULL) {
		mbuf_set_csum_performed(packet, MBUF_CSUM_DID_IP | MBUF_CSUM_IP_GOOD | MBUF_CSUM_DID_DATA | MBUF_CSUM_PSEUDO_HDR, 0xffff);
		if (w == NULL) {
			w = n->merge_used < MERGE_FLOWS ? &n->merge[n->merge_used++] : &n->merge[n->merge_next++ % MERGE_FLOWS];
		}
		w->head = w->tail = packet;
		w->ip = mtod(packet, uint8_t *);
		w->th = (struct tcphdr *)(void *)(w->ip + ((const uint8_t *)f->th - f->ip));
		w->next = ntohl(f->th->th_seq) + f->data;
		w->l3 = f->l3;
		merge_packets++;
	} else if (w != NULL) {
		w->head = NULL;                         /* (nothing may pass it) */
	}
}

/* A frame has arrived on unit `unit`. */
void
hakios_net_input_unit(unsigned unit, const uint8_t *frame, size_t length)
{
	struct net_if *n = net_if_unit(unit);
	struct ifnet_stat_increment_param stats = { .packets_in = 1, .bytes_in = (uint32_t)length };
	unsigned int chunks = 1;
	mbuf_t packet = NULL;
	char *header;
	struct merge_frame place = { .tcp = false };

	if (n == NULL) {
		return;
	}
	trace_frame("in ", frame, length, length);
	if (merge_on && n->batching == current_thread() && length >= ETHER_HDR_LEN && length <= HAKIOS_NET_FRAME_MAX &&
	    !ipforwarding && !ip6_forwarding && n->ifp->if_bpf == NULL) {
		merge_look(n, frame, length, &place);
		if (place.fit) {
			merge_frames++;
			if (merge_append(n, &place, length)) {
				return;
			}
		}
	}
	if (length < ETHER_HDR_LEN || length > HAKIOS_NET_FRAME_MAX || mbuf_allocpacket(MBUF_DONTWAIT, length, &chunks, &packet) != 0) {
		n->count.dropped_in++;
		return;
	}
	if (mbuf_copyback(packet, 0, length, frame, MBUF_DONTWAIT) != 0) {
		mbuf_freem(packet);
		n->count.dropped_in++;
		return;
	}
	/* as every Ethernet driver hands a frame up: the header noted and stepped over */
	header = mbuf_data(packet);
	mbuf_pkthdr_setrcvif(packet, n->ifp);
	mbuf_pkthdr_setheader(packet, header);
	mbuf_pkthdr_adjustlen(packet, -ETHER_HDR_LEN);
	mbuf_setdata(packet, header + ETHER_HDR_LEN, length - ETHER_HDR_LEN);
	bpf_tap_in(n->ifp, DLT_EN10MB, packet, header, ETHER_HDR_LEN);
	n->count.received++;
	n->count.received_bytes += length;
	if (n->batching == current_thread()) {
		if (n->rx_tail != NULL) {
			mbuf_setnextpkt(n->rx_tail, packet);
		} else {
			n->rx_head = packet;
		}
		n->rx_tail = packet;
		if (place.tcp) {
			merge_begin(n, &place, packet);
		}
		n->rx_stats.packets_in++;
		n->rx_stats.bytes_in += (uint32_t)length;
		return;
	}
	ifnet_input(n->ifp, packet, &stats);
}

/* One look at the link; what it brought goes up as one chain. */
static unsigned
net_look(struct net_if *n)
{
	struct ifnet_stat_increment_param stats;
	unsigned got;
	mbuf_t chain;

	if (n->link->poll == NULL) {
		return 0;
	}
	n->merge_used = n->merge_next = 0;
	n->batching = current_thread();
	got = n->link->poll();
	n->batching = THREAD_NULL;
	chain = n->rx_head;
	if (chain != NULL) {
		stats = n->rx_stats;
		n->rx_head = n->rx_tail = NULL;
		bzero(&n->rx_stats, sizeof(n->rx_stats));
		ifnet_input(n->ifp, chain, &stats);
	}
	if (n->tx_waits && n->link->room() >= 32) {
		n->tx_waits = false;
		ifnet_start(n->ifp);
	}
	return got;
}

void
hakios_net_input(const uint8_t *frame, size_t length)
{
	hakios_net_input_unit(0, frame, length);
}

static unsigned net_ioctls_said;

static errno_t
net_ioctl(ifnet_t ifp, u_long command, void *data)
{
	struct net_if *n = net_if_of(ifp);
	/* (a radio says it is one here too: IO80211.framework lists the interfaces whose media is 802.11) */
	const int media[] = { (n->link->wireless ? IFM_IEEE80211 : IFM_ETHER) | IFM_AUTO };
	struct ifreq *request = data;
	struct ifmediareq *media_request = data;
	user_addr_t list;
	errno_t error = 0;

	if (n->link->wireless && net_ioctls_said < 80) {
		char who[32] = "?";

		/* (while Darwin's Wi-Fi side is being got to talk to this: who asks the interface what) */
		proc_selfname(who, sizeof(who));
		if (strcmp(who, "configd") != 0) {
			net_ioctls_said++;
			printf("net: en0 is asked %#lx by %s\n", command, who);
		}
	}
	switch (command) {
	case SIOCSIFADDR:
		ifnet_set_flags(ifp, IFF_UP, IFF_UP);
		break;
	case SIOCSIFFLAGS:
		/* running whenever it is up: the link is there or it is not, nothing is switched on */
		ifnet_set_flags(ifp, (ifnet_flags(ifp) & IFF_UP) ? IFF_RUNNING : 0, IFF_RUNNING);
		break;
	case SIOCGIFMEDIA32:
	case SIOCGIFMEDIA64:
		/* what configd asks to learn whether the cable is in */
		list = command == SIOCGIFMEDIA64 ? ((struct ifmediareq64 *)media_request)->ifmu_ulist :
		    CAST_USER_ADDR_T(((struct ifmediareq32 *)media_request)->ifmu_ulist);
		media_request->ifm_active = media_request->ifm_current = media[0];
		media_request->ifm_mask = 0;
		media_request->ifm_status = IFM_AVALID | (n->up ? IFM_ACTIVE : 0);
		if (list != USER_ADDR_NULL && media_request->ifm_count > 0) {
			error = copyout(media, list, sizeof(media));
		}
		media_request->ifm_count = 1;
		break;
	case SIOCGIFDEVMTU:
		request->ifr_devmtu.ifdm_current = ifnet_mtu(ifp);
		request->ifr_devmtu.ifdm_max = ETHERMTU;
		request->ifr_devmtu.ifdm_min = IF_MINMTU;
		break;
	case SIOCSIFMTU:
		error = request->ifr_mtu > ETHERMTU || request->ifr_mtu < IF_MINMTU ? EINVAL : ifnet_set_mtu(ifp, request->ifr_mtu);
		break;
	case SIOCADDMULTI:
	case SIOCDELMULTI:
		break;                          /* the link hands us everything anyway */
	default:
		/* what Darwin's Wi-Fi side asks of a radio's interface: bsd/dev/board/apple80211.c */
		error = n->link->wireless ? hakios_apple80211_ioctl(command, data) : EOPNOTSUPP;
		break;
	}
	return error;
}

/* Tell whoever listens for kernel events (configd does) that the link is up, or down. */
static void
net_link_event(ifnet_t ifp, uint32_t code)
{
	_Alignas(struct kern_event_msg) char message[sizeof(struct kern_event_msg) + sizeof(struct net_event_data)] = { 0 };
	struct kern_event_msg *header = (struct kern_event_msg *)message;
	struct net_event_data *about = (struct net_event_data *)(header + 1);

	header->total_size = sizeof(message);
	header->vendor_code = KEV_VENDOR_APPLE;
	header->kev_class = KEV_NETWORK_CLASS;
	header->kev_subclass = KEV_DL_SUBCLASS;
	header->event_code = code;
	about->if_family = ifnet_family(ifp);
	about->if_unit = ifnet_unit(ifp);
	strlcpy(about->if_name, ifnet_name(ifp), IFNAMSIZ);
	ifnet_event(ifp, header);
}

void
hakios_net_link_state_unit(unsigned unit, bool up)
{
	struct net_if *n = net_if_unit(unit);

	if (n == NULL || up == n->up) {
		return;
	}
	n->up = up;
	printf("net: en%u's link (%s) is %s\n", n->unit, n->link->name, up ? "up" : "down");
	net_link_event(n->ifp, up ? KEV_DL_LINK_ON : KEV_DL_LINK_OFF);
}

void
hakios_net_link_state(bool up)
{
	hakios_net_link_state_unit(0, up);
}

/* The interface's own thread: for a link that wants to be asked, and for the minute's line in the log. */
static void
net_thread(void *parameter, __unused wait_result_t result)
{
	struct net_if *n = parameter;
	uint64_t said = 0, total;
	unsigned quiet = 0;

	for (unsigned tick = 1;; tick++) {
		quiet = net_look(n) != 0 ? 0 : quiet + 1;
		/* about once a minute, if anything has moved since */
		total = n->count.sent + n->count.received + n->count.dropped_out + n->count.dropped_in;
		if (tick % 8192 == 0 && total != said) {
			said = total;
			printf("net: en%u so far %llu frames sent (%llu bytes), %llu received (%llu bytes); dropped: %llu out, %llu in\n",
			    n->unit, n->count.sent, n->count.sent_bytes, n->count.received, n->count.received_bytes,
			    n->count.dropped_out, n->count.dropped_in);
		}
		/*
		 * Something came: look again at once, there is more while a stream runs. Nothing: sleep until the link's interrupt
		 * (at most a millisecond while frames are on their way out, should one be missed). A fixed 200 us between
		 * looks, about a millisecond with the timer's slack, let 16 frames out each time: 190 Mbit/s at most.
		 * A link without an interrupt is asked every 200 us while frames come, then every 2 ms, then every 10.
		 */
		if (quiet == 0 && tick % 64 != 0) {
			continue;
		}
		if (n->link->wait == NULL || !n->link->wait(1000)) {
			delay_for_interval(quiet < 20 ? 200 : quiet < 100 ? 2000 : 10000, NSEC_PER_USEC);
		}
	}
}

bool
hakios_net_attach(const struct hakios_net_link *link)
{
	unsigned unit = link->unit;
	struct net_if *n = unit < HAKIOS_NET_UNITS ? &net_ifs[unit] : NULL;
	char uniqueid[16];
	const bool queued = link->room != NULL && link->poll != NULL;
	struct ifnet_init_eparams init = {
		.ver = IFNET_INIT_CURRENT_VERSION,
		.len = sizeof(init),
		/*
		 * A link that says its room: the stack's queue, emptied by net_start(). Otherwise the simple model, every
		 * frame straight to net_output(). And no Skywalk "nexus" made for the interface by itself: sockets are
		 * all that is asked of it so far.
		 */
		.flags = (queued ? 0 : IFNET_INIT_LEGACY) | IFNET_INIT_NX_NOAUTO,
		.start = queued ? net_start : NULL,
		.sndq_maxlen = queued ? 1024 : 0,
		.uniqueid = uniqueid,
		.uniqueid_len = 11,
		.name = "en",
		.unit = unit,
		.softc = n,
		.family = IFNET_FAMILY_ETHERNET,
		.subfamily = link->wireless ? IFNET_SUBFAMILY_WIFI : IFNET_SUBFAMILY_ANY,
		.type = IFT_ETHER,
		.output = queued ? NULL : net_output,
		.demux = ether_demux,
		.add_proto = ether_add_proto,
		.del_proto = ether_del_proto,
		.check_multi = ether_check_multi,
		.framer_extended = ether_frameout_extended,
		.ioctl = net_ioctl,
		.broadcast_addr = etherbroadcastaddr,
		.broadcast_len = ETHER_ADDR_LEN,
	};
	const uint8_t *address = link->address;
	ifnet_t ifp = NULL;
	thread_t thread;
	errno_t error;

	if (n == NULL) {
		printf("net: there is no unit %u for %s\n", unit, link->name);
		return false;
	}
	if (n->link != NULL) {
		printf("net: en%u is on %s already; %s is not attached\n", unit, n->link->name, link->name);
		return false;
	}
	snprintf(uniqueid, sizeof(uniqueid), "hakios-en%u", unit);
	n->unit = unit;
	n->link = link;
	n->up = link->up;
	lck_mtx_init(&n->tx_lock, &net_lck_grp, LCK_ATTR_NULL);
	error = ifnet_allocate_extended(&init, &ifp);
	if (error != 0) {
		printf("net: the interface en%u cannot be made: error %d\n", unit, error);
		lck_mtx_destroy(&n->tx_lock, &net_lck_grp);     /* (made again by the next attach) */
		n->link = NULL;
		return false;
	}
	ifnet_set_capabilities_enabled(ifp, 0, -1);
	ifnet_set_addrlen(ifp, ETHER_ADDR_LEN);
	ifnet_set_baudrate(ifp, 2400ull * 1000 * 1000);
	ifnet_set_mtu(ifp, ETHERMTU);
	ifnet_set_flags(ifp, IFF_BROADCAST | IFF_MULTICAST | IFF_SIMPLEX, 0xffff);
	ifnet_set_hdrlen(ifp, ETHER_HDR_LEN);
	ifnet_set_offload(ifp, 0);
	error = ifnet_attach(ifp, NULL);
	if (error != 0) {
		printf("net: the interface en%u cannot be attached: error %d\n", unit, error);
		ifnet_release(ifp);
		lck_mtx_destroy(&n->tx_lock, &net_lck_grp);
		n->link = NULL;
		return false;
	}
	ifnet_set_lladdr(ifp, address, ETHER_ADDR_LEN);
	bpfattach(ifp, DLT_EN10MB, ETHER_HDR_LEN);
	n->ifp = ifp;
	split_tell(n);
	if (n->up) {
		net_link_event(ifp, KEV_DL_LINK_ON);
	}
	if (link->wireless) {
		/* (a radio's address is the phone's own: not for the log; and Darwin's Wi-Fi side finds the interface by a service) */
		printf("net: en%u attached on %s (a radio), link %s\n", unit, link->name, n->up ? "up" : "down");
		HakiosWLANStart(uniqueid + 7, address);
	} else {
		printf("net: en%u attached on %s, address %02x:%02x:%02x:%02x:%02x:%02x, link %s\n", unit, link->name, address[0],
		    address[1], address[2], address[3], address[4], address[5], n->up ? "up" : "down");
	}
	if (kernel_thread_start(net_thread, n, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		/* (the interface stays, as Darwin has it; but nothing will ever be received on it: said, and its link down) */
		printf("net: en%u's thread cannot be started: NOTHING WILL BE RECEIVED ON IT; its link is taken down\n", unit);
		hakios_net_link_state_unit(unit, false);
	}
	return true;
}

void
hakios_net_init(void)
{
	PE_parse_boot_argn("net_trace", &net_trace, sizeof(net_trace));
	PE_parse_boot_argn("net_names", &net_names, sizeof(net_names));
	hakios_virtio_net_init();
}
