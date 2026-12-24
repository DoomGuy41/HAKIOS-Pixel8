/*
 * HakiOS: SAE, the station's side (IEEE 802.11-2020 12.4), group 19. See bsd/sys/board/sae.h.
 *
 * The password's point is made both ways: hash-to-element (12.4.4.2.3: SSWU; the only one allowed on 6 GHz) and hunting and
 * pecking (12.4.4.2.2: 40 rounds whatever the password, as the standard asks). Numbers are four 64-bit limbs, the least
 * first, in Montgomery form for the curve's prime. Neither a branch nor an address depends on a secret: additions are the
 * complete formulas (Renes, Costello, Batina 2016, algorithm 4, a = -3), so doubling and the point at infinity need no
 * cases, and every selection is a mask.
 */
#ifdef KERNEL
#include <libkern/crypto/sha2.h>
#include <string.h>
#include <sys/errno.h>
#define wipe(p, n)      memset_s(p, n, 0, n)
#else
#include "host.h"
#endif
#include <sys/board/sae.h>

typedef uint64_t num[4];
typedef uint64_t point[3][4];                   /* X, Y, Z: projective */
typedef unsigned __int128 wide;

struct modulus {
	num m, rr;                              /* rr: 2^512 mod m */
	uint64_t inv;                           /* -1/m mod 2^64 */
};

static const struct modulus P = {
	{ 0xffffffffffffffffull, 0x00000000ffffffffull, 0, 0xffffffff00000001ull },
	{ 0x0000000000000003ull, 0xfffffffbffffffffull, 0xfffffffffffffffeull, 0x00000004fffffffdull }, 1
};
static const struct modulus Q = {               /* the group's order */
	{ 0xf3b9cac2fc632551ull, 0xbce6faada7179e84ull, 0xffffffffffffffffull, 0xffffffff00000000ull },
	{ 0x83244c95be79eea2ull, 0x4699799c49bd6fa6ull, 0x2845b2392b6bec59ull, 0x66e12d94f3d95620ull }, 0xccd1c8aaee00bc4full
};
static const num B_plain = { 0x3bce3c3e27d2604bull, 0x651d06b0cc53b0f6ull, 0xb3ebbd55769886bcull, 0x5ac635d8aa3a93e7ull };
static const num ONE = { 1, 0, 0, 0 };

/* ---- numbers ---- */

static void
load(num r, const uint8_t b[32])
{
	for (int i = 0; i < 4; i++) {
		r[3 - i] = 0;
		for (int k = 0; k < 8; k++) {
			r[3 - i] = r[3 - i] << 8 | b[8 * i + k];
		}
	}
}

static void
store(uint8_t b[32], const num a)
{
	for (int i = 0; i < 32; i++) {
		b[i] = (uint8_t)(a[3 - i / 8] >> (56 - 8 * (i % 8)));
	}
}

/* a mask: all ones if a is 0 */
static uint64_t
zero(const num a)
{
	uint64_t x = a[0] | a[1] | a[2] | a[3];

	return ((x | (0 - x)) >> 63) - 1;
}

static uint64_t
same(const num a, const num b)
{
	num d = { a[0] ^ b[0], a[1] ^ b[1], a[2] ^ b[2], a[3] ^ b[3] };

	return zero(d);
}

/* r = mask ? a : b */
static void
pick(num r, uint64_t mask, const num a, const num b)
{
	for (int i = 0; i < 4; i++) {
		r[i] = (a[i] & mask) | (b[i] & ~mask);
	}
}

/* r = a - b; the borrow (1: a < b) */
static uint64_t
sub_raw(num r, const num a, const num b)
{
	uint64_t borrow = 0;

	for (int i = 0; i < 4; i++) {
		wide t = (wide)a[i] - b[i] - borrow;

		r[i] = (uint64_t)t;
		borrow = (uint64_t)(t >> 64) & 1;
	}
	return borrow;
}

static uint64_t
add_raw(num r, const num a, const num b)
{
	wide t = 0;

	for (int i = 0; i < 4; i++) {
		t += (wide)a[i] + b[i];
		r[i] = (uint64_t)t;
		t >>= 64;
	}
	return (uint64_t)t;
}

/* top:a, less than 2m, brought below m */
static void
reduce(num r, uint64_t top, const num a, const struct modulus *m)
{
	num d;
	uint64_t borrow = sub_raw(d, a, m->m);

	pick(r, 0 - (borrow & (top ^ 1)), a, d);
}

static void
add(num r, const num a, const num b, const struct modulus *m)
{
	num s;
	uint64_t top = add_raw(s, a, b);

	reduce(r, top, s, m);
}

static void
sub(num r, const num a, const num b, const struct modulus *m)
{
	num d, f;
	uint64_t mask = 0 - sub_raw(d, a, b);

	for (int i = 0; i < 4; i++) {
		f[i] = m->m[i] & mask;
	}
	(void)add_raw(r, d, f);
}

/* r = a b / 2^256 mod m */
static void
mul(num r, const num a, const num b, const struct modulus *m)
{
	uint64_t t[6] = { 0 };

	for (int i = 0; i < 4; i++) {
		wide c = 0;

		for (int k = 0; k < 4; k++) {
			c += (wide)a[k] * b[i] + t[k];
			t[k] = (uint64_t)c;
			c >>= 64;
		}
		c += t[4];
		t[4] = (uint64_t)c;
		t[5] = (uint64_t)(c >> 64);

		uint64_t f = t[0] * m->inv;

		c = (wide)f * m->m[0] + t[0];
		c >>= 64;
		for (int k = 1; k < 4; k++) {
			c += (wide)f * m->m[k] + t[k];
			t[k - 1] = (uint64_t)c;
			c >>= 64;
		}
		c += t[4];
		t[3] = (uint64_t)c;
		t[4] = t[5] + (uint64_t)(c >> 64);
	}
	reduce(r, t[4], t, m);
}

/* r = a^e; e is public (an exponent of the curve's) */
static void
power(num r, const num a, const num e, const struct modulus *m)
{
	num x, base;

	mul(x, m->rr, ONE, m);                  /* 1 */
	memcpy(base, a, sizeof(base));
	for (int i = 255; i >= 0; i--) {
		mul(x, x, x, m);
		if (e[i / 64] >> (i % 64) & 1) {
			mul(x, x, base, m);
		}
	}
	memcpy(r, x, sizeof(x));
}

/* a number of LENGTH bytes (up to 64), any size, mod m; not in Montgomery form */
static void
residue(num r, const uint8_t *b, size_t length, const struct modulus *m)
{
	uint8_t padded[64] = { 0 };
	num high, low;

	memcpy(padded + 64 - length, b, length);
	load(high, padded);
	load(low, padded + 32);
	mul(high, high, m->rr, m);              /* high 2^256 mod m (mul takes any high below 2^256) */
	reduce(low, 0, low, m);                 /* (both moduli are above 2^255: one subtraction is enough) */
	add(r, high, low, m);
	wipe(padded, sizeof(padded));
}

/* ---- the curve ---- */

static void to_mont(num r, const num a) { mul(r, a, P.rr, &P); }
static void from_mont(num r, const num a) { mul(r, a, ONE, &P); }

#define MUL(r, a, b)    mul(r, a, b, &P)
#define ADD(r, a, b)    add(r, a, b, &P)
#define SUB(r, a, b)    sub(r, a, b, &P)

/* r = x^3 - 3x + b */
static void
curve(num r, const num x)
{
	num t, b;

	to_mont(b, B_plain);
	MUL(t, x, x);
	MUL(t, t, x);
	SUB(t, t, x);
	SUB(t, t, x);
	SUB(t, t, x);
	ADD(r, t, b);
}

/* a square root of a (p = 3 mod 4), whether it is one: a mask */
static uint64_t
root(num r, const num a)
{
	static const num e = { 0, 0x0000000040000000ull, 0x4000000000000000ull, 0x3fffffffc0000000ull };   /* (p + 1) / 4 */
	num x, check;

	power(x, a, e, &P);
	MUL(check, x, x);
	memcpy(r, x, sizeof(x));
	return same(check, a);
}

static void
invert(num r, const num a)
{
	static const num e = { 0xfffffffffffffffdull, 0x00000000ffffffffull, 0, 0xffffffff00000001ull };    /* p - 2 */

	power(r, a, e, &P);
}

/* r = a + b, any two points of the curve */
static void
point_add(point r, const point a, const point b)
{
	num t0, t1, t2, t3, t4, x3, y3, z3, k;

	to_mont(k, B_plain);
	MUL(t0, a[0], b[0]);
	MUL(t1, a[1], b[1]);
	MUL(t2, a[2], b[2]);
	ADD(t3, a[0], a[1]);
	ADD(t4, b[0], b[1]);
	MUL(t3, t3, t4);
	ADD(t4, t0, t1);
	SUB(t3, t3, t4);
	ADD(t4, a[1], a[2]);
	ADD(x3, b[1], b[2]);
	MUL(t4, t4, x3);
	ADD(x3, t1, t2);
	SUB(t4, t4, x3);
	ADD(x3, a[0], a[2]);
	ADD(y3, b[0], b[2]);
	MUL(x3, x3, y3);
	ADD(y3, t0, t2);
	SUB(y3, x3, y3);
	MUL(z3, k, t2);
	SUB(x3, y3, z3);
	ADD(z3, x3, x3);
	ADD(x3, x3, z3);
	SUB(z3, t1, x3);
	ADD(x3, t1, x3);
	MUL(y3, k, y3);
	ADD(t1, t2, t2);
	ADD(t2, t1, t2);
	SUB(y3, y3, t2);
	SUB(y3, y3, t0);
	ADD(t1, y3, y3);
	ADD(y3, t1, y3);
	ADD(t1, t0, t0);
	ADD(t0, t1, t0);
	SUB(t0, t0, t2);
	MUL(t1, t4, y3);
	MUL(t2, t0, y3);
	MUL(y3, x3, z3);
	ADD(y3, y3, t2);
	MUL(x3, t3, x3);
	SUB(x3, x3, t1);
	MUL(z3, t4, z3);
	MUL(t1, t3, t0);
	ADD(z3, z3, t1);
	memcpy(r[0], x3, sizeof(num));
	memcpy(r[1], y3, sizeof(num));
	memcpy(r[2], z3, sizeof(num));
}

/* r = k a */
static void
point_mul(point r, const num k, const point a)
{
	point sum, more;

	bzero(sum, sizeof(sum));
	to_mont(sum[1], ONE);                   /* infinity: 0 : 1 : 0 */
	for (int i = 255; i >= 0; i--) {
		uint64_t mask = 0 - (k[i / 64] >> (i % 64) & 1);

		point_add(sum, sum, sum);
		point_add(more, sum, a);
		for (int c = 0; c < 3; c++) {
			pick(sum[c], mask, more[c], sum[c]);
		}
	}
	memcpy(r, sum, sizeof(sum));
	wipe(sum, sizeof(sum));
	wipe(more, sizeof(more));
}

/* the point as x and y, 32 bytes each; false: infinity */
static bool
point_store(uint8_t out[64], const point a)
{
	num z, c;

	if (zero(a[2])) {
		return false;
	}
	invert(z, a[2]);
	MUL(c, a[0], z);
	from_mont(c, c);
	store(out, c);
	MUL(c, a[1], z);
	from_mont(c, c);
	store(out + 32, c);
	return true;
}

/* false: not a point of the curve */
static bool
point_load(point r, const uint8_t in[64])
{
	num x, y, d, yy, xx;

	load(x, in);
	load(y, in + 32);
	if (sub_raw(d, x, P.m) == 0 || sub_raw(d, y, P.m) == 0) {
		return false;
	}
	to_mont(r[0], x);
	to_mont(r[1], y);
	to_mont(r[2], ONE);
	MUL(yy, r[1], r[1]);
	curve(xx, r[0]);
	return same(yy, xx) != 0;
}

/* ---- hashes ---- */

struct piece { const void *data; size_t length; };

static void
hmac(uint8_t out[32], const uint8_t *key, size_t key_length, const struct piece *pieces, unsigned count)
{
	uint8_t pad[64] = { 0 }, inner[32];
	SHA256_CTX c;

	if (key_length > sizeof(pad)) {
		SHA256_Init(&c);
		SHA256_Update(&c, key, key_length);
		SHA256_Final(pad, &c);
	} else {
		memcpy(pad, key, key_length);
	}
	for (int i = 0; i < 64; i++) {
		pad[i] ^= 0x36;
	}
	SHA256_Init(&c);
	SHA256_Update(&c, pad, sizeof(pad));
	for (unsigned i = 0; i < count; i++) {
		SHA256_Update(&c, pieces[i].data, pieces[i].length);
	}
	SHA256_Final(inner, &c);
	for (int i = 0; i < 64; i++) {
		pad[i] ^= 0x36 ^ 0x5c;
	}
	SHA256_Init(&c);
	SHA256_Update(&c, pad, sizeof(pad));
	SHA256_Update(&c, inner, sizeof(inner));
	SHA256_Final(out, &c);
	wipe(pad, sizeof(pad));
	wipe(inner, sizeof(inner));
	wipe(&c, sizeof(c));
}

/* KDF-SHA-256-Length (12.7.1.7.2), LENGTH in bytes: 32 or 64 */
static void
kdf(uint8_t *out, size_t length, const uint8_t key[32], const char *label, const uint8_t context[32])
{
	uint8_t bits[2] = { (uint8_t)(length * 8), (uint8_t)(length * 8 >> 8) };

	for (unsigned i = 1; (i - 1) * 32 < length; i++) {
		uint8_t n[2] = { (uint8_t)i, 0 };
		const struct piece p[] = { { n, 2 }, { label, strlen(label) }, { context, 32 }, { bits, 2 } };

		hmac(out + (i - 1) * 32, key, 32, p, 4);
	}
}

/* ---- the password's point ---- */

/* hash-to-element's map (12.4.4.2.3): a number to a point, the simplified SWU map with Z = -10 */
static void
sswu(point r, const num u_plain)
{
	static const num z_plain = { 10, 0, 0, 0 }, three = { 3, 0, 0, 0 };
	num u, z, a, b, one, zu2, m, t, x1, x2, g1, g2, x, v, y, flipped, nought = { 0 };
	uint64_t mask;

	to_mont(one, ONE);
	to_mont(b, B_plain);
	to_mont(z, z_plain);
	SUB(z, nought, z);
	to_mont(a, three);
	SUB(a, nought, a);
	to_mont(u, u_plain);

	MUL(zu2, u, u);
	MUL(zu2, z, zu2);
	MUL(m, zu2, zu2);
	ADD(m, m, zu2);                         /* z^2 u^4 + z u^2 */
	invert(t, m);                           /* (0 for 0) */
	ADD(t, t, one);
	MUL(x1, b, t);
	invert(x2, a);
	MUL(x1, x1, x2);
	SUB(x1, nought, x1);                    /* -b/a (1 + t) */
	MUL(t, z, a);
	invert(t, t);
	MUL(t, b, t);                           /* b / (z a), for m = 0 */
	pick(x1, zero(m), t, x1);
	curve(g1, x1);
	MUL(x2, zu2, x1);
	curve(g2, x2);
	mask = root(v, g1);
	pick(x, mask, x1, x2);
	pick(v, mask, g1, g2);
	(void)root(y, v);
	from_mont(t, y);
	SUB(flipped, nought, y);
	pick(y, 0 - ((t[0] ^ u_plain[0]) & 1), flipped, y);
	memcpy(r[0], x, sizeof(num));
	memcpy(r[1], y, sizeof(num));
	memcpy(r[2], one, sizeof(num));
}

static void
password_point_h2e(point r, const uint8_t *ssid, size_t ssid_length, const uint8_t *password, size_t password_length,
    const uint8_t max[6], const uint8_t min[6])
{
	static const char *const labels[2] = { "SAE Hash to Element u1 P1", "SAE Hash to Element u2 P2" };
	static const uint8_t nothing[32];
	uint8_t seed[32], value[64];
	const struct piece pw = { password, password_length }, macs[2] = { { max, 6 }, { min, 6 } };
	point part[2];
	num u, one_less;

	hmac(seed, ssid, ssid_length, &pw, 1);          /* HKDF-Extract */
	for (int i = 0; i < 2; i++) {
		uint8_t n = 1;                          /* HKDF-Expand, 48 bytes */
		const struct piece first[] = { { labels[i], strlen(labels[i]) }, { &n, 1 } };
		const struct piece second[] = { { value, 32 }, { labels[i], strlen(labels[i]) }, { &n, 1 } };

		hmac(value, seed, 32, first, 2);
		n = 2;
		hmac(value + 32, seed, 32, second, 3);
		residue(u, value, 48, &P);
		sswu(part[i], u);
	}
	point_add(part[0], part[0], part[1]);
	/* val = H(0, MAX || MIN) mod (q - 1) + 1 */
	hmac(value, nothing, 32, macs, 2);
	load(u, value);
	memcpy(one_less, Q.m, sizeof(num));
	one_less[0]--;
	{
		num d;
		uint64_t borrow = sub_raw(d, u, one_less);

		pick(u, 0 - borrow, u, d);
	}
	(void)add_raw(u, u, ONE);
	point_mul(r, u, part[0]);
	wipe(seed, sizeof(seed));
	wipe(value, sizeof(value));
	wipe(part, sizeof(part));
	wipe(u, sizeof(u));
}

static bool
password_point_hunt(point r, const uint8_t *password, size_t password_length, const uint8_t max[6], const uint8_t min[6])
{
	uint8_t key[12], seed[32], value[32], prime[32];
	num x, x_found = { 0 }, d, y, g, flipped, nought = { 0 };
	uint64_t found = 0, odd = 0;

	memcpy(key, max, 6);
	memcpy(key + 6, min, 6);
	store(prime, P.m);
	for (unsigned n = 1; n <= 40; n++) {
		const uint8_t counter = (uint8_t)n;
		const struct piece p[] = { { password, password_length }, { &counter, 1 } };
		uint64_t good;

		hmac(seed, key, sizeof(key), p, 2);
		kdf(value, 32, seed, "SAE Hunting and Pecking", prime);
		load(x, value);
		good = 0 - sub_raw(d, x, P.m);          /* below the prime */
		to_mont(x, x);
		curve(g, x);
		good &= root(y, g) & ~found;
		pick(x_found, good, x, x_found);
		odd |= good & (seed[31] & 1);
		found |= good;
	}
	curve(g, x_found);
	(void)root(y, g);
	from_mont(d, y);
	SUB(flipped, nought, y);
	pick(y, 0 - ((d[0] ^ odd) & 1), flipped, y);
	memcpy(r[0], x_found, sizeof(num));
	memcpy(r[1], y, sizeof(num));
	to_mont(r[2], ONE);
	wipe(seed, sizeof(seed));
	wipe(value, sizeof(value));
	wipe(x_found, sizeof(x_found));
	wipe(x, sizeof(x));
	wipe(y, sizeof(y));
	return found != 0;                      /* (not once in 2^40 passwords) */
}

/* ---- the exchange ---- */

static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }

static void
put_le16(uint8_t *p, unsigned v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

/* the two compared whole, whatever they hold */
static bool
equal(const uint8_t *a, const uint8_t *b, size_t length)
{
	uint8_t x = 0;

	for (size_t i = 0; i < length; i++) {
		x |= a[i] ^ b[i];
	}
	return x == 0;
}

/* 2 .. q - 1, of 32 random bytes; false: once in 2^32 */
static bool
scalar_good(const num a)
{
	num d;

	return sub_raw(d, a, Q.m) != 0 && (a[3] | a[2] | a[1] | (a[0] >> 1)) != 0;
}

int
hakios_sae_begin(struct hakios_sae *sae, const uint8_t own[6], const uint8_t peer[6], const uint8_t *ssid, size_t ssid_length,
    const uint8_t *password, size_t password_length, bool h2e, const uint8_t random[64])
{
	const bool higher = memcmp(own, peer, 6) > 0;
	const uint8_t *max = higher ? own : peer, *min = higher ? peer : own;
	num r, mask, s;
	point e;
	int error = 0;

	wipe(sae, sizeof(*sae));
	if (ssid_length == 0 || ssid_length > 32 || password_length == 0 || password_length > 128) {
		return EINVAL;
	}
	sae->h2e = h2e;
	if (h2e) {
		password_point_h2e(sae->pwe, ssid, ssid_length, password, password_length, max, min);
	} else if (!password_point_hunt(sae->pwe, password, password_length, max, min)) {
		return EINVAL;
	}
	load(r, random);
	load(mask, random + 32);
	add(s, r, mask, &Q);
	if (!scalar_good(r) || !scalar_good(mask) || !scalar_good(s)) {
		error = EINTR;                  /* (other random bytes, please) */
	} else {
		num nought = { 0 };

		store(sae->rand, r);
		store(sae->scalar, s);
		point_mul(e, mask, sae->pwe);
		SUB(e[1], nought, e[1]);
		if (!point_store(sae->element, e)) {
			error = EINVAL;
		}
	}
	wipe(r, sizeof(r));
	wipe(mask, sizeof(mask));
	return error;
}

size_t
hakios_sae_commit(const struct hakios_sae *sae, uint8_t body[HAKIOS_SAE_BODY_MOST])
{
	size_t at = 8;

	put_le16(body, 3);                      /* SAE */
	put_le16(body + 2, 1);
	put_le16(body + 4, sae->h2e ? 126 : 0);
	put_le16(body + 6, 19);
	if (sae->token_length != 0 && !sae->h2e) {
		memcpy(body + at, sae->token, sae->token_length);
		at += sae->token_length;
	}
	memcpy(body + at, sae->scalar, 32);
	memcpy(body + at + 32, sae->element, 64);
	at += 96;
	if (sae->token_length != 0 && sae->h2e) {       /* the Anti-Clogging Token Container element */
		body[at] = 255;
		body[at + 1] = (uint8_t)(sae->token_length + 1);
		body[at + 2] = 93;
		memcpy(body + at + 3, sae->token, sae->token_length);
		at += 3 + sae->token_length;
	}
	return at;
}

int
hakios_sae_commit_heard(struct hakios_sae *sae, const uint8_t *body, size_t length)
{
	static const uint8_t nothing[32];
	unsigned status;
	uint8_t shared[64], seed[32], keys[64], context[32];
	num s, own, r;
	point e, k;
	const struct piece x = { shared, 32 };
	int error = 0;

	if (length < 6 || le16(body) != 3 || le16(body + 2) != 1) {
		return EBADMSG;
	}
	status = le16(body + 4);
	if (status == 76) {                     /* a token wanted: the group, then the token (H2E: in its element) */
		const uint8_t *token = body + 8;
		size_t n = length > 8 ? length - 8 : 0;

		if (n >= 3 && sae->h2e && token[0] == 255 && token[1] >= 1 && token[2] == 93 && 2u + token[1] <= n) {
			n = token[1] - 1u;
			token += 3;
		}
		if (n == 0 || n > sizeof(sae->token) - 2 || sae->committed) {
			return EBADMSG;
		}
		memcpy(sae->token, token, n);
		sae->token_length = (uint16_t)n;
		return EAGAIN;
	}
	if (status != (sae->h2e ? 126u : 0u)) {
		return status == 77 ? EPROTONOSUPPORT : ECONNREFUSED;
	}
	if (length < 8 + 96 || le16(body + 6) != 19) {
		return EBADMSG;
	}
	if (sae->committed) {
		return equal(sae->peer_scalar, body + 8, 32) && equal(sae->peer_element, body + 40, 64) ? EALREADY : EBADMSG;
	}
	load(s, body + 8);
	if (!scalar_good(s) || !point_load(e, body + 40) ||
	    (equal(body + 8, sae->scalar, 32) && equal(body + 40, sae->element, 64))) {
		return EBADMSG;                 /* (out of range, off the curve, or our own sent back) */
	}
	memcpy(sae->peer_scalar, body + 8, 32);
	memcpy(sae->peer_element, body + 40, 64);
	/* K = rand (peer's scalar PWE + peer's element); the keys of its x */
	point_mul(k, s, sae->pwe);
	point_add(k, k, e);
	load(r, sae->rand);
	point_mul(k, r, k);
	if (!point_store(shared, k)) {
		error = EBADMSG;
	} else {
		load(own, sae->scalar);
		add(s, s, own, &Q);
		store(context, s);
		hmac(seed, nothing, 32, &x, 1);         /* (no groups were rejected: the salt is 32 zeros either way) */
		kdf(keys, 64, seed, "SAE KCK and PMK", context);
		memcpy(sae->kck, keys, 32);
		memcpy(sae->pmk, keys + 32, 32);
		memcpy(sae->pmkid, context, 16);
		sae->committed = true;
	}
	wipe(shared, sizeof(shared));
	wipe(seed, sizeof(seed));
	wipe(keys, sizeof(keys));
	wipe(r, sizeof(r));
	wipe(k, sizeof(k));
	return error;
}

size_t
hakios_sae_confirm(struct hakios_sae *sae, uint8_t body[HAKIOS_SAE_BODY_MOST])
{
	const struct piece p[] = { { body + 6, 2 }, { sae->scalar, 32 }, { sae->element, 64 }, { sae->peer_scalar, 32 },
		                   { sae->peer_element, 64 } };

	put_le16(body, 3);
	put_le16(body + 2, 2);
	put_le16(body + 4, 0);
	put_le16(body + 6, ++sae->confirms);
	hmac(body + 8, sae->kck, 32, p, 5);
	return 40;
}

int
hakios_sae_confirm_heard(struct hakios_sae *sae, const uint8_t *body, size_t length)
{
	uint8_t want[32];
	const struct piece p[] = { { body + 6, 2 }, { sae->peer_scalar, 32 }, { sae->peer_element, 64 }, { sae->scalar, 32 },
		                   { sae->element, 64 } };

	if (length < 6 || le16(body) != 3 || le16(body + 2) != 2 || !sae->committed) {
		return EBADMSG;
	}
	if (le16(body + 4) != 0) {
		return EAUTH;                   /* (what an access point says to a confirm made with another password) */
	}
	if (length < 40) {
		return EBADMSG;
	}
	hmac(want, sae->kck, 32, p, 5);
	return equal(want, body + 8, 32) ? 0 : EAUTH;
}
