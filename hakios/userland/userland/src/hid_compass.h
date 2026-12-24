/*
 * hid_compass.h: the compass's calibration. The Pixel's magnetometer sits by the phone's own magnets, which add about ten times the
 * Earth's field to it, and its sensor hub never takes that off (its fusion's accuracy stays -1): north was wherever the phone leaned.
 *
 * What turns with the phone is the phone's, what stays is the Earth's: with R the hub's fusion of gyroscope and accelerometer (device
 * to world, its north anywhere but steady) every sample m says R m = earth + R bias. Least squares over the samples of the last turns
 * gives both. A sample goes in only when the phone has turned since the last one, so that lying still outweighs nothing. The bias found
 * is kept in a file for the next boot.
 *
 * Plain C, no state but struct compass_cal: tools/check/compass_sim.c runs it on the PC.
 */
#include <math.h>
#include <stdbool.h>
#include <string.h>

#define COMPASS_FORGET          0.985   /* each new sample's: the last ~65 count, some 400 degrees of turning */
#define COMPASS_TURN            0.0019f /* 1 - |q.q'| of 7 degrees */
#define COMPASS_SPREAD          0.04    /* least knowledge of the worst known direction, 0 none, 1 best */

struct compass_cal {
	double n, sum_r[3][3], sum_w[3], sum_m[3], sum_mm;
	float last[4];
	float bias[3], strength;        /* uT */
	bool known;                     /* BIAS holds */
	bool changed;                   /* ... and is new since the caller last cleared this */
	float north[2];                 /* where magnetic north is on the fusion's ground: x, y, smoothed */
	unsigned followed;
	bool disturbed;                 /* the field now is not the Earth's */
};

static inline void
compass_matrix(const float q[4], double r[3][3])
{
	const double x = q[0], y = q[1], z = q[2], w = q[3];

	r[0][0] = 1 - 2 * (y * y + z * z); r[0][1] = 2 * (x * y - z * w); r[0][2] = 2 * (x * z + y * w);
	r[1][0] = 2 * (x * y + z * w); r[1][1] = 1 - 2 * (x * x + z * z); r[1][2] = 2 * (y * z - x * w);
	r[2][0] = 2 * (x * z - y * w); r[2][1] = 2 * (y * z + x * w); r[2][2] = 1 - 2 * (x * x + y * y);
}

/* the smallest eigenvalue of a symmetric matrix */
static inline double
compass_least(const double a[3][3])
{
	const double mean = (a[0][0] + a[1][1] + a[2][2]) / 3;
	const double off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
	const double d0 = a[0][0] - mean, d1 = a[1][1] - mean, d2 = a[2][2] - mean;
	const double p = sqrt((d0 * d0 + d1 * d1 + d2 * d2 + 2 * off) / 6);
	double half;

	if (p < 1e-12) {
		return mean;
	}
	half = (d0 * (d1 * d2 - a[1][2] * a[1][2]) - a[0][1] * (a[0][1] * d2 - a[1][2] * a[0][2]) +
	    a[0][2] * (a[0][1] * a[1][2] - d1 * a[0][2])) / (2 * p * p * p);
	half = half < -1 ? -1 : half > 1 ? 1 : half;
	return mean + 2 * p * cos(acos(half) / 3 + 2.0943951023931953);
}

static inline void
compass_solve(struct compass_cal *c)
{
	double s[3][3], v[3], inv[3][3], b[3], e[3], det, rss, size;

	for (int i = 0; i < 3; i++) {
		v[i] = c->sum_m[i];
		for (int k = 0; k < 3; k++) {
			v[i] -= c->sum_r[k][i] * c->sum_w[k] / c->n;
			s[i][k] = i == k ? c->n : 0;
			for (int l = 0; l < 3; l++) {
				s[i][k] -= c->sum_r[l][i] * c->sum_r[l][k] / c->n;
			}
		}
	}
	if (c->n < 12 || compass_least(s) < COMPASS_SPREAD * c->n) {
		return;
	}
	for (int i = 0; i < 3; i++) {
		for (int k = 0; k < 3; k++) {
			const int a = (k + 1) % 3, d = (k + 2) % 3, f = (i + 1) % 3, g = (i + 2) % 3;

			inv[i][k] = s[a][f] * s[d][g] - s[a][g] * s[d][f];
		}
	}
	det = s[0][0] * inv[0][0] + s[0][1] * inv[1][0] + s[0][2] * inv[2][0];
	rss = c->sum_mm;
	for (int i = 0; i < 3; i++) {
		b[i] = (inv[i][0] * v[0] + inv[i][1] * v[1] + inv[i][2] * v[2]) / det;
	}
	for (int i = 0; i < 3; i++) {
		e[i] = (c->sum_w[i] - c->sum_r[i][0] * b[0] - c->sum_r[i][1] * b[1] - c->sum_r[i][2] * b[2]) / c->n;
	}
	for (int i = 0; i < 3; i++) {
		rss -= b[i] * c->sum_m[i] + e[i] * c->sum_w[i];
	}
	size = sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]);
	/* (what is left over must be small, and what stays must look like the Earth's field: 25 to 65 uT, pointing down or up by its dip) */
	if (rss > 3 * c->n * 6 * 6 || size < 18 || size > 80 || hypot(e[0], e[1]) < 5) {
		return;
	}
	c->changed = c->changed || !c->known || fabs(b[0] - c->bias[0]) + fabs(b[1] - c->bias[1]) + fabs(b[2] - c->bias[2]) > 3;
	if (!c->known) {
		c->followed = 0;
	}
	for (int i = 0; i < 3; i++) {
		c->bias[i] = (float)b[i];
	}
	c->strength = (float)size;
	c->known = true;
}

/* one sample M (uT, on the phone's axes), the phone lying as Q says (device to world) and turning at RATE rad/s */
static inline void
compass_feed(struct compass_cal *c, const float m[3], const float q[4], float rate)
{
	double r[3][3], w[3], size;
	float dot = q[0] * c->last[0] + q[1] * c->last[1] + q[2] * c->last[2] + q[3] * c->last[3];

	compass_matrix(q, r);
	if (1 - fabsf(dot) > COMPASS_TURN && rate < 3) {
		memcpy(c->last, q, sizeof(c->last));
		c->n = c->n * COMPASS_FORGET + 1;
		c->sum_mm *= COMPASS_FORGET;
		for (int i = 0; i < 3; i++) {
			c->sum_mm += m[i] * m[i];
			c->sum_m[i] = c->sum_m[i] * COMPASS_FORGET + m[i];
			c->sum_w[i] = c->sum_w[i] * COMPASS_FORGET + r[i][0] * m[0] + r[i][1] * m[1] + r[i][2] * m[2];
			for (int k = 0; k < 3; k++) {
				c->sum_r[i][k] = c->sum_r[i][k] * COMPASS_FORGET + r[i][k];
			}
		}
		compass_solve(c);
	}
	if (!c->known) {
		return;
	}
	for (int i = 0; i < 3; i++) {
		w[i] = r[i][0] * (m[0] - c->bias[0]) + r[i][1] * (m[1] - c->bias[1]) + r[i][2] * (m[2] - c->bias[2]);
	}
	size = sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
	c->disturbed = size < 0.6 * c->strength || size > 1.5 * c->strength || hypot(w[0], w[1]) < 4;
	if (!c->disturbed) {
		const float share = c->followed < 20 ? 1.0f / (c->followed + 1) : 0.05f, flat = (float)hypot(w[0], w[1]);

		c->followed++;
		c->north[0] += share * ((float)w[0] / flat - c->north[0]);
		c->north[1] += share * ((float)w[1] / flat - c->north[1]);
	}
}

/* Q turned so that the world's y is magnetic north; false: north is not known yet */
static inline bool
compass_turn(const struct compass_cal *c, const float q[4], float out[4])
{
	const float half = 0.5f * atan2f(c->north[0], c->north[1]), s = sinf(half), k = cosf(half);

	if (!c->known || c->followed == 0) {
		return false;
	}
	out[0] = k * q[0] - s * q[1];
	out[1] = k * q[1] + s * q[0];
	out[2] = k * q[2] + s * q[3];
	out[3] = k * q[3] - s * q[2];
	return true;
}
