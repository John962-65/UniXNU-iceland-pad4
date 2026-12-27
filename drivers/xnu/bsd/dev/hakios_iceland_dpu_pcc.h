/*
 * hakios_iceland_dpu_pcc.h — SM8850P (Kaanapali) DPU 13.0 DSPP PCC math (pure integer, zero FP).
 *
 * Implements gamma-2.2 PCC encoding (neutral-axis Jacobian, yzddmr6/onepluspad-2pro-macos PR #821
 * BSD-2-Clause-Patent method), S31.32 IOMFB color matrix decode, linear gamma-table white-point fit,
 * and Qualcomm DPU PCC v4/v6 S3.15 18-bit two's-complement word conversion.
 */
#ifndef _HAKIOS_ICELAND_DPU_PCC_H_
#define _HAKIOS_ICELAND_DPU_PCC_H_

#include <stdint.h>
#include <stdbool.h>

#define ICE_PCC_Q16_ONE         (1 << 16)       /* Q16.16 1.0 */
#define ICE_PCC_S3132_LIMIT     (4ULL << 32)    /* +-4.0 hardware PCC range */
#define ICE_PCC_WORD_MASK       0x3ffffu        /* 18-bit two's complement S3.15 */
#define ICE_PCC_GAMMA_ENTRIES   256u
#define ICE_PCC_GAMMA_STRIDE    257u            /* 1 header word + 256 entries per channel */

struct ice_pcc_mat {
	int32_t m[3][3];        /* [output][input], Q16.16 */
};

struct ice_pcc_words {
	uint32_t w[3][3];       /* [output][input], S3.15 masked to 18 bits */
	uint32_t clamped_neg;
	uint32_t saturated;
};

/* x^(1/2.2) for x = i/256, Q16.16: round((i / 256) ** (1 / 2.2) * 65536), i = 0..256 */
static const uint32_t ice_pcc_enc_lut[257] = {
	0, 5270, 7222, 8684, 9897, 10953, 11900, 12763, 13562, 14308, 15010, 15674,
	16307, 16911, 17490, 18047, 18585, 19104, 19607, 20094, 20569, 21030, 21479, 21918,
	22346, 22764, 23174, 23575, 23968, 24353, 24731, 25103, 25467, 25826, 26179, 26526,
	26868, 27205, 27537, 27864, 28186, 28504, 28818, 29128, 29434, 29736, 30035, 30330,
	30621, 30910, 31195, 31477, 31756, 32032, 32306, 32576, 32844, 33109, 33372, 33632,
	33890, 34146, 34399, 34650, 34899, 35146, 35391, 35634, 35874, 36113, 36350, 36585,
	36819, 37050, 37280, 37508, 37735, 37960, 38183, 38405, 38625, 38844, 39061, 39277,
	39491, 39704, 39916, 40126, 40335, 40543, 40749, 40954, 41158, 41361, 41563, 41763,
	41962, 42160, 42357, 42553, 42748, 42942, 43135, 43326, 43517, 43707, 43895, 44083,
	44270, 44456, 44641, 44825, 45008, 45190, 45371, 45552, 45731, 45910, 46088, 46265,
	46442, 46617, 46792, 46966, 47139, 47311, 47483, 47654, 47824, 47994, 48162, 48331,
	48498, 48665, 48831, 48996, 49160, 49324, 49488, 49650, 49812, 49974, 50135, 50295,
	50454, 50613, 50772, 50930, 51087, 51243, 51399, 51555, 51710, 51864, 52018, 52171,
	52324, 52476, 52628, 52779, 52930, 53080, 53229, 53378, 53527, 53675, 53823, 53970,
	54116, 54263, 54408, 54554, 54698, 54843, 54987, 55130, 55273, 55416, 55558, 55699,
	55840, 55981, 56122, 56262, 56401, 56540, 56679, 56817, 56955, 57093, 57230, 57367,
	57503, 57639, 57774, 57910, 58044, 58179, 58313, 58447, 58580, 58713, 58845, 58978,
	59110, 59241, 59372, 59503, 59634, 59764, 59893, 60023, 60152, 60281, 60409, 60538,
	60665, 60793, 60920, 61047, 61173, 61300, 61426, 61551, 61677, 61802, 61926, 62051,
	62175, 62299, 62422, 62545, 62668, 62791, 62913, 63035, 63157, 63279, 63400, 63521,
	63641, 63762, 63882, 64002, 64121, 64241, 64360, 64478, 64597, 64715, 64833, 64951,
	65069, 65186, 65303, 65420, 65536,
};

static inline struct ice_pcc_mat
ice_pcc_identity(void)
{
	struct ice_pcc_mat r = {{{ ICE_PCC_Q16_ONE, 0, 0 }, { 0, ICE_PCC_Q16_ONE, 0 }, { 0, 0, ICE_PCC_Q16_ONE }}};
	return r;
}

static inline struct ice_pcc_mat
ice_pcc_diag(int32_t r, int32_t g, int32_t b)
{
	struct ice_pcc_mat m = {{{ r, 0, 0 }, { 0, g, 0 }, { 0, 0, b }}};
	return m;
}

static inline int32_t
ice_pcc_from_milli(int32_t m)
{
	return (int32_t)(((int64_t)m * ICE_PCC_Q16_ONE + (m >= 0 ? 500 : -500)) / 1000);
}

static inline int32_t
ice_pcc_to_milli(int32_t q16)
{
	return (int32_t)(((int64_t)q16 * 1000 + (q16 >= 0 ? ICE_PCC_Q16_ONE / 2 : -ICE_PCC_Q16_ONE / 2)) / ICE_PCC_Q16_ONE);
}

static inline bool
ice_pcc_same(const struct ice_pcc_mat *a, const struct ice_pcc_mat *b)
{
	for (unsigned o = 0; o < 3; o++) {
		for (unsigned i = 0; i < 3; i++) {
			if (a->m[o][i] != b->m[o][i]) {
				return false;
			}
		}
	}
	return true;
}

static inline bool
ice_pcc_is_identity(const struct ice_pcc_mat *a)
{
	const struct ice_pcc_mat id = ice_pcc_identity();
	return ice_pcc_same(a, &id);
}

static inline int32_t
ice_pcc_encode_gain(int32_t d)
{
	if (d <= 0) {
		return 0;
	}
	if (d >= ICE_PCC_Q16_ONE) {
		return d;
	}
	const uint32_t u = (uint32_t)d;
	const uint32_t idx = u >> 8;
	const uint32_t frac = u & 0xffu;
	const uint32_t y0 = ice_pcc_enc_lut[idx];
	const uint32_t y1 = ice_pcc_enc_lut[idx + 1];
	return (int32_t)(y0 + (((y1 - y0) * frac + 128u) >> 8));
}

/*
 * Convert linear-light 3x3 matrix into gamma-2.2 PCC space:
 * - For each row with row-sum w in (0, 1), scale row entries by encodeGain(w) / w
 *   when all scaled entries remain within +-4.0, so neutral greys emit exact physical light w * x^2.2.
 */
static inline struct ice_pcc_mat
ice_pcc_encode(const struct ice_pcc_mat *lin)
{
	struct ice_pcc_mat out = *lin;
	const int32_t lim = 4 * ICE_PCC_Q16_ONE;

	for (unsigned o = 0; o < 3; o++) {
		const int64_t w = (int64_t)lin->m[o][0] + (int64_t)lin->m[o][1] + (int64_t)lin->m[o][2];
		if (w <= 0 || w >= ICE_PCC_Q16_ONE) {
			continue;
		}
		const int64_t ew = (int64_t)ice_pcc_encode_gain((int32_t)w);
		int32_t row[3];
		bool fits = true;
		for (unsigned i = 0; i < 3; i++) {
			const int64_t num = (int64_t)lin->m[o][i] * ew;
			const int64_t q = num >= 0 ? (num + w / 2) / w : -((-num + w / 2) / w);
			if (q > lim || q < -lim) {
				fits = false;
				break;
			}
			row[i] = (int32_t)q;
		}
		if (fits) {
			out.m[o][0] = row[0];
			out.m[o][1] = row[1];
			out.m[o][2] = row[2];
		}
	}
	return out;
}

static inline struct ice_pcc_mat
ice_pcc_mul(const struct ice_pcc_mat *a, const struct ice_pcc_mat *b)
{
	struct ice_pcc_mat r;
	const int64_t lim = 4LL * ICE_PCC_Q16_ONE;

	for (unsigned o = 0; o < 3; o++) {
		for (unsigned i = 0; i < 3; i++) {
			int64_t acc = 0;
			for (unsigned k = 0; k < 3; k++) {
				acc += (int64_t)a->m[o][k] * (int64_t)b->m[k][i];
			}
			int64_t q = acc >= 0 ? (acc + (ICE_PCC_Q16_ONE / 2)) / ICE_PCC_Q16_ONE
			                     : -((-acc + (ICE_PCC_Q16_ONE / 2)) / ICE_PCC_Q16_ONE);
			if (q > lim) {
				q = lim;
			} else if (q < -lim) {
				q = -lim;
			}
			r.m[o][i] = (int32_t)q;
		}
	}
	return r;
}

static inline bool
ice_pcc_decode_s3132(const uint64_t raw[9], struct ice_pcc_mat *out)
{
	for (unsigned k = 0; k < 9; k++) {
		const uint64_t v = raw[k];
		uint64_t mag;
		bool neg = false;

		if ((v >> 63) == 0) {
			mag = v;
		} else if ((~v + 1ULL) <= ICE_PCC_S3132_LIMIT) {
			mag = ~v + 1ULL;
			neg = true;
		} else if ((v & ~(1ULL << 63)) <= ICE_PCC_S3132_LIMIT) {
			mag = v & ~(1ULL << 63);
			neg = true;
		} else {
			return false;
		}
		if (mag > ICE_PCC_S3132_LIMIT) {
			return false;
		}
		const int32_t q16 = (int32_t)((mag + 0x8000ULL) >> 16);
		out->m[k / 3][k % 3] = neg ? -q16 : q16;
	}
	return true;
}

/*
 * Fit a macOS IOMFBGammaTable (3 channels x (1 count word + 256 32-bit entries)) as a white-point
 * diagonal matrix if all 3 ramps are scaled copies of the brightest ramp within 2% (20 milli).
 */
static inline bool
ice_pcc_fit_gamma_table(const uint32_t *words, struct ice_pcc_mat *out)
{
	const uint32_t *ch[3] = {
		words + 1,
		words + 1 + ICE_PCC_GAMMA_STRIDE,
		words + 1 + 2 * ICE_PCC_GAMMA_STRIDE,
	};
	uint32_t top = 0;
	unsigned best = 0;

	for (unsigned c = 0; c < 3; c++) {
		if (ch[c][ICE_PCC_GAMMA_ENTRIES - 1] > top) {
			top = ch[c][ICE_PCC_GAMMA_ENTRIES - 1];
			best = c;
		}
	}
	if (top == 0) {
		return false;
	}
	const uint32_t *ref = ch[best];
	int32_t gain[3] = { ICE_PCC_Q16_ONE, ICE_PCC_Q16_ONE, ICE_PCC_Q16_ONE };

	for (unsigned c = 0; c < 3; c++) {
		uint64_t sc = 0, sr = 0;
		for (unsigned k = 0; k < ICE_PCC_GAMMA_ENTRIES; k++) {
			sc += ch[c][k];
			sr += ref[k];
		}
		gain[c] = sr ? (int32_t)((sc * ICE_PCC_Q16_ONE + sr / 2) / sr) : 0;
		for (unsigned k = 0; k < ICE_PCC_GAMMA_ENTRIES; k++) {
			const int64_t want = ((int64_t)ref[k] * gain[c] + ICE_PCC_Q16_ONE / 2) / ICE_PCC_Q16_ONE;
			const int64_t dev = (int64_t)ch[c][k] - want;
			const uint64_t mag = (uint64_t)(dev < 0 ? -dev : dev);
			const uint32_t milli = (uint32_t)((mag * 1000ULL + top / 2) / top);
			if (milli > 20u) {
				return false;
			}
		}
	}
	*out = ice_pcc_diag(gain[0], gain[1], gain[2]);
	return true;
}

static inline struct ice_pcc_words
ice_pcc_to_words(const struct ice_pcc_mat *m, bool allow_neg)
{
	struct ice_pcc_words r = { .clamped_neg = 0, .saturated = 0 };

	for (unsigned o = 0; o < 3; o++) {
		for (unsigned i = 0; i < 3; i++) {
			int64_t q = m->m[o][i];
			if (q < 0 && !allow_neg) {
				q = 0;
				r.clamped_neg++;
			}
			int64_t v = q >= 0 ? (q + 1) / 2 : -((-q + 1) / 2);
			if (v > 0x1ffff) {
				v = 0x1ffff;
				r.saturated++;
			} else if (v < -0x20000) {
				v = -0x20000;
				r.saturated++;
			}
			r.w[o][i] = (uint32_t)v & ICE_PCC_WORD_MASK;
		}
	}
	return r;
}

#endif /* _HAKIOS_ICELAND_DPU_PCC_H_ */
