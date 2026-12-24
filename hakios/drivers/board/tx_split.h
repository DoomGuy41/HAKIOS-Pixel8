/*
 * A large TCP packet cut into frames (2026-12-22, TECHNICAL §70): the stack makes one packet of up to 32 KB, checks, queues and
 * hands it over once, and here each frame gets its own headers and checksums, as "TSO" hardware does. Flat memory only, no
 * mbufs, so that the same code is tested on the PC.
 */
#ifndef _BOARD_TX_SPLIT_H_
#define _BOARD_TX_SPLIT_H_

extern uint32_t os_cpu_in_cksum(const void *data, uint32_t length, uint32_t initial);

struct tx_split {
	uint32_t l3, l4, hdr;           /* where the IP and TCP headers start; all three headers' length */
	uint32_t segsz, total;          /* the data of a frame; the packet's length, headers included */
	uint32_t seq;
	uint16_t id;
	bool     v6;
};

static inline uint16_t
tx_sum_fold(uint32_t sum)
{
	sum = (sum >> 16) + (sum & 0xffff);
	sum = (sum >> 16) + (sum & 0xffff);
	return (uint16_t)sum;
}

/* the first HAVE bytes of a packet of TOTAL; false: not one that can be cut (IPv4 or IPv6 without extensions, TCP) */
static inline bool
tx_split_begin(struct tx_split *s, const uint8_t *head, uint32_t have, uint32_t total, uint32_t segsz)
{
	const uint8_t *ip = head + 14, *tcp;
	uint32_t iphl, tcphl;

	if (have < 14 + 20 || have > total || segsz == 0) {
		return false;
	}
	if (head[12] == 0x08 && head[13] == 0x00) {
		iphl = (ip[0] & 0xfu) * 4;
		if ((ip[0] >> 4) != 4 || iphl < 20 || ip[9] != 6 || (ip[6] & 0x3f) != 0 || ip[7] != 0) {
			return false;
		}
		s->v6 = false;
	} else if (head[12] == 0x86 && head[13] == 0xdd) {
		if (have < 14 + 40 || (ip[0] >> 4) != 6 || ip[6] != 6) {
			return false;
		}
		iphl = 40;
		s->v6 = true;
	} else {
		return false;
	}
	if (have < 14 + iphl + 20) {
		return false;
	}
	tcp = ip + iphl;
	tcphl = (uint32_t)(tcp[12] >> 4) * 4;
	s->l3 = 14;
	s->l4 = 14 + iphl;
	s->hdr = s->l4 + tcphl;
	if (tcphl < 20 || have < s->hdr || total <= s->hdr) {
		return false;
	}
	s->segsz = segsz;
	s->total = total;
	s->seq = (uint32_t)tcp[4] << 24 | (uint32_t)tcp[5] << 16 | (uint32_t)tcp[6] << 8 | tcp[7];
	s->id = s->v6 ? 0 : (uint16_t)(ip[4] << 8 | ip[5]);
	return true;
}

static inline uint32_t
tx_split_count(const struct tx_split *s)
{
	return (s->total - s->hdr + s->segsz - 1) / s->segsz;
}

/* frame I's data: how much, and from where in the packet */
static inline uint32_t
tx_split_data(const struct tx_split *s, uint32_t i, uint32_t *from)
{
	const uint32_t at = s->hdr + i * s->segsz, left = s->total - at;

	*from = at;
	return left < s->segsz ? left : s->segsz;
}

/* a whole frame's checksums, from nothing: the IPv4 header's, TCP's */
static inline void
tx_sums(uint8_t *frame, uint32_t length, bool ip_sum, bool tcp_sum)
{
	uint8_t *ip = frame + 14, *tcp;
	const bool v6 = frame[12] == 0x86;
	uint32_t iphl, l4len, sum;
	uint16_t v;

	if (length < 14 + 20) {
		return;
	}
	iphl = v6 ? 40 : (ip[0] & 0xfu) * 4;
	if (iphl < 20 || length < 14 + iphl) {
		return;
	}
	if (ip_sum && !v6) {
		ip[10] = ip[11] = 0;
		v = (uint16_t)~tx_sum_fold(os_cpu_in_cksum(ip, iphl, 0));
		memcpy(ip + 10, &v, 2);
	}
	if (tcp_sum) {
		/* (the length IP gives: a short frame may have been padded) */
		l4len = v6 ? (uint32_t)(ip[4] << 8 | ip[5]) : (uint32_t)(ip[2] << 8 | ip[3]) - iphl;
		if (l4len < 20 || l4len > length - 14 - iphl) {
			return;
		}
		tcp = ip + iphl;
		tcp[16] = tcp[17] = 0;
		sum = tx_sum_fold(os_cpu_in_cksum(ip + (v6 ? 8 : 12), v6 ? 32 : 8, 0));
		sum += (uint32_t)(6 << 8) + (uint32_t)((l4len >> 8 & 0xff) | (l4len & 0xff) << 8);
		sum += tx_sum_fold(os_cpu_in_cksum(tcp, l4len, 0));
		v = (uint16_t)~tx_sum_fold(sum);
		memcpy(tcp + 16, &v, 2);
	}
}

/* FRAME holds the packet's headers and frame I's data: the headers made this frame's own */
static inline void
tx_split_head(const struct tx_split *s, uint32_t i, uint8_t *frame)
{
	uint8_t *ip = frame + s->l3, *tcp = frame + s->l4;
	const uint32_t seq = s->seq + i * s->segsz;
	uint32_t from;
	const uint32_t length = s->hdr + tx_split_data(s, i, &from), l3 = length - s->l3;

	if (s->v6) {
		ip[4] = (uint8_t)((l3 - 40) >> 8);
		ip[5] = (uint8_t)(l3 - 40);
	} else {
		const uint16_t id = s->id == 0 ? 0 : (uint16_t)(s->id + i);

		ip[2] = (uint8_t)(l3 >> 8);
		ip[3] = (uint8_t)l3;
		ip[4] = (uint8_t)(id >> 8);
		ip[5] = (uint8_t)id;
	}
	tcp[4] = (uint8_t)(seq >> 24);
	tcp[5] = (uint8_t)(seq >> 16);
	tcp[6] = (uint8_t)(seq >> 8);
	tcp[7] = (uint8_t)seq;
	if (from + s->segsz < s->total) {
		tcp[13] &= (uint8_t)~0x09;      /* FIN and PSH: the last frame's (CWR stays: with accurate ECN it is part of a counter) */
	}
	tx_sums(frame, length, true, true);
}
#endif
