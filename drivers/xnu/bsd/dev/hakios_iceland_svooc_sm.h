/*
 * Wave 7.30: OnePlus Pad 4 (OPD2513 / SM8850P) Dual-SC8547D SuperVOOC 2.0 Stage-2 state machine
 * and hardware safety invariants (pure C, zero kernel deps, ASan+UBSan host-tested).
 *
 * Strictly opt-in via boot-arg icesvooc=2 (default 0 = off; 1 = read-only telemetry probe).
 * Register values and safety bounds verified against OPD2513 live.dts and UniXNU-iceland
 * IcelandSuperVooc.cpp (BSD-2-Clause-Patent).
 */
#ifndef HAKIOS_ICELAND_SVOOC_SM_H
#define HAKIOS_ICELAND_SVOOC_SM_H

#include <stdbool.h>
#include <stdint.h>

/* SC8547D registers (I2C 0x6a on master i2c_hub_0 & slave i2c12) */
#define SC8547_REG_VBAT_OVP     0x00u   /* 0x36 = 4.64 V */
#define SC8547_REG_VBAT_OCP     0x01u   /* 0xbf */
#define SC8547_REG_AC_OVP       0x02u   /* 0x01 */
#define SC8547_REG_VBUS_OVP     0x04u   /* 0x5a = 12 V */
#define SC8547_REG_IBUS_OCP     0x05u   /* master 0x2f, slave 0x2e */
#define SC8547_REG_CHG_CTRL     0x07u   /* bit 7 = CP_EN, bit 6 = REG_RST */
#define SC8547_REG_WD_CTRL      0x09u   /* 0x13 = watchdog enabled */
#define SC8547_REG_ADC_CTRL     0x11u   /* bit 7 = ADC_EN, bit 5 = ADC_FREEZE */
#define SC8547_REG_ADC_START    0x13u   /* 10 bytes: IBUS, VBUS, VAC, VOUT, VBAT */
#define SC8547_REG_VOOC_21      0x21u
#define SC8547_REG_VOOC_22      0x22u
#define SC8547_REG_VOOC_CTRL    0x2bu
#define SC8547_REG_VOOC_TX_HI   0x2cu
#define SC8547_REG_VOOC_TX_LO   0x2du
#define SC8547_REG_VOOC_RX_DATA 0x2eu
#define SC8547_REG_VOOC_RX_FLAG 0x2fu   /* bit3 RX_DONE, bit2 TX_DONE, bit1 HS_DONE */
#define SC8547_REG_VOOC_IMASK   0x30u   /* 0x7f mask all, 0x05 active */
#define SC8547_REG_VOOC_PRE_HI  0x31u
#define SC8547_REG_VOOC_PRE_LO  0x32u
#define SC8547_REG_VOOC_TIMING  0x33u   /* 0xd1 */
#define SC8547_REG_VOOC_CTRL2   0x34u   /* 0x60 */
#define SC8547_REG_DEV_ID       0x36u   /* 0x49 / 0x4a = SC8547D */

/* OPD2513 hard safety bounds */
#define SVOOC_SOC_MAX_PCT       90
#define SVOOC_VBAT_MIN_MV       3200
#define SVOOC_VBAT_MAX_MV       4480
#define SVOOC_VBUS_MIN_MV       7500
#define SVOOC_VBUS_MAX_MV       11400
#define SVOOC_TEMP_MIN_C        12
#define SVOOC_TEMP_MAX_C        45
#define SVOOC_SINGLE_MAX_MA     4000u   /* ~40-44 W single SC8547D */
#define SVOOC_DUAL_MAX_MA       6100u   /* ~65-67 W dual SC8547D */

enum svooc_stage {
	SVOOC_STAGE_IDLE       = 0,
	SVOOC_STAGE_HANDSHAKE  = 1,
	SVOOC_STAGE_NEGOTIATE  = 2,
	SVOOC_STAGE_VBUS_RAMP  = 3,
	SVOOC_STAGE_SINGLE_CP  = 4,
	SVOOC_STAGE_DUAL_CP    = 5,
	SVOOC_STAGE_GUARD_HOLD = 6,
	SVOOC_STAGE_FAULT_EXIT = 7,
};

struct svooc_adc {
	uint32_t ibus_ma;
	uint32_t vbus_mv;
	uint32_t vac_mv;
	uint32_t vout_mv;
	uint32_t vbat_mv;
};

static inline bool
svooc_id_valid(uint8_t id)
{
	return id == 0x49u || id == 0x4au;
}

static inline void
svooc_decode_adc(const uint8_t raw[10], struct svooc_adc *out)
{
	const uint32_t ibus = ((uint32_t)(raw[0] & 0x0fu) << 8) | raw[1];
	const uint32_t vbus = ((uint32_t)(raw[2] & 0x0fu) << 8) | raw[3];
	const uint32_t vac  = ((uint32_t)(raw[4] & 0x0fu) << 8) | raw[5];
	const uint32_t vout = ((uint32_t)(raw[6] & 0x0fu) << 8) | raw[7];
	const uint32_t vbat = ((uint32_t)(raw[8] & 0x0fu) << 8) | raw[9];
	out->ibus_ma = (ibus * 1875u) / 1000u;
	out->vbus_mv = (vbus * 375u) / 100u;
	out->vac_mv  = vac * 5u;
	out->vout_mv = (vout * 125u) / 100u;
	out->vbat_mv = (vbat * 125u) / 100u;
}

/* Bit-exact 7-bit VOOC v5 payload packer (reverses v[6:0] into {tx0[3..7], tx1[0..1]}) */
static inline void
svooc_pack_7bit(uint8_t head, uint8_t v, uint8_t *tx0, uint8_t *tx1)
{
	const uint8_t hi5 = (uint8_t)(
	    ((v >> 6) & 1u) |
	    (((v >> 5) & 1u) << 1) |
	    (((v >> 4) & 1u) << 2) |
	    (((v >> 3) & 1u) << 3) |
	    (((v >> 2) & 1u) << 4));
	*tx0 = (uint8_t)((head & 0x07u) | (hi5 << 3));
	*tx1 = (uint8_t)(((v >> 1) & 1u) | ((v & 1u) << 1));
}

/* Fail-closed safety gate for enabling or sustaining 2:1 charge-pump switching */
static inline bool
svooc_guard_ok(int soc_pct, int vbat_mv, int vbus_mv, int temp_c, bool usb_host, bool sleeping, bool stop_req)
{
	if (usb_host || sleeping || stop_req) {
		return false;
	}
	if (soc_pct < 0 || soc_pct >= SVOOC_SOC_MAX_PCT) {
		return false;
	}
	if (vbat_mv < SVOOC_VBAT_MIN_MV || vbat_mv >= SVOOC_VBAT_MAX_MV) {
		return false;
	}
	if (vbus_mv != 0 && (vbus_mv < SVOOC_VBUS_MIN_MV || vbus_mv > SVOOC_VBUS_MAX_MV)) {
		return false;
	}
	if (temp_c < SVOOC_TEMP_MIN_C || temp_c > SVOOC_TEMP_MAX_C) {
		return false;
	}
	return true;
}

/* Thermal & voltage tapered target current (mA) */
static inline uint32_t
svooc_target_current_ma(bool dual_ready, int vbat_mv, int temp_c)
{
	uint32_t max_ma = dual_ready ? SVOOC_DUAL_MAX_MA : SVOOC_SINGLE_MAX_MA;
	if (temp_c >= 42) {
		max_ma = 2500u;
	} else if (temp_c >= 39 && max_ma > 4000u) {
		max_ma = 4000u;
	}
	if (vbat_mv >= 4400 && max_ma > 2000u) {
		max_ma = 2000u;
	} else if (vbat_mv >= 4300 && max_ma > 3500u) {
		max_ma = 3500u;
	}
	return max_ma;
}

#endif /* HAKIOS_ICELAND_SVOOC_SM_H */
