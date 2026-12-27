/*
 * Wave 7.31: Closed-Loop 6-PA TFA9865/TFA9866 ADSP SpeakerBoost 7.0 (OPD2513 / SM8850P)
 * Pure-C, zero-dependency AudioReach builders & compact ACDB ('OSB1') parser for OPD2513's
 * 6-amp SpeakerBoost 7.0 topology (libtfadsp_rx_6pa_sb7_0.so + libtfadsp_tx_6pa_sb7_0.so + IMCL).
 *
 * Strictly opt-in via boot-arg iceamp_sboost:
 *   0 (default): Wave 7.29 open-loop 6-amp woofer/tweeter bias + 5-stage bass DSP (icesnd_tone=2)
 *   1: Stage 1 safe probe (AudioPD FastRPC + AMDB register + TFA_PROBE_RX/TX/IMCL load check)
 *   2: Stage 2 live closed-loop 6-PA TFA_RX + VI_TX + IMCL + 74 OPD2513 ACDB params (fail-closed)
 */
#ifndef HAKIOS_ICELAND_ADSP_SB_H
#define HAKIOS_ICELAND_ADSP_SB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define TFA_CNT_MIN_BYTES               46u
#define TFA_CNT_MAX_BYTES               (256u * 1024u)
#define TFA_R0_MIN_MOHM                 5900
#define TFA_R0_MAX_MOHM                 8100
#define TFA_R0_DEFAULT_MOHM             6800
#define TFA_OPD2513_AMPS                6u

/* Compact pre-extracted OPD2513 ACDB binary header ("OSB1") */
#define SBOOST_ACDB_MAGIC               0x3142534fu /* "OSB1" */
#define SBOOST_ACDB_VERSION             1u
#define SBOOST_ACDB_MAX_BYTES           (64u * 1024u)

/* Exact OPD2513 AudioReach SpeakerBoost 7.0 Module IDs, IIDs, Subgraphs & IMCL */
#define AR_AMDB_IID                     0x00000003u
#define AR_OP_AMDB_REGISTER             0x0100101eu
#define AR_OP_APM_GET_CFG               0x01001007u

#define AR_MOD_TFA_RX                   0x1700b911u
#define AR_MOD_TFA_TX                   0x1700b912u
#define AR_MOD_TDM_SRC                  0x0700100fu

#define AR_IID_TFA_RX                   0x000040ccu
#define AR_IID_TFA_TX                   0x00004032u
#define AR_IID_TFA_VI_TDM_SRC           0x00004a62u
#define AR_IID_ACDB_MFC                 0x000040c2u

#define AR_SG_SBOOST_VI                 0x00004007u
#define AR_CONT_SBOOST_VI               0x00004007u
#define AR_SG_TFA_PROBE_RX              0x000040f1u
#define AR_SG_TFA_PROBE_TX              0x000040f2u
#define AR_IID_TFA_PROBE_RX             0x000060f1u
#define AR_IID_TFA_PROBE_TX             0x000060f2u

#define AR_PARAM_MODULE_CTRL_LINK       0x08001061u
#define AR_PROP_CTRL_LINK_INTENT        0x08001062u
#define AR_PROP_CTRL_LINK_TYPE          0x0800136Fu
#define AR_IMCL_PORT_CTRL0              0x80000000u
#define AR_IMCL_INTENT_TFA_FB           0x08001231u

#define AR_TFA_PARAM_ENABLE             0x1800b920u
#define AR_TFA_PARAM_CMD                0x1800b921u
#define AR_TFA_PARAM_RESP               0x1800b922u
#define AR_TFA_RESP_MIN_BYTES           52u

/* AudioPD FastRPC & QCOM SCM MP_ASSIGN constants (verified against SM8850P DT) */
#define FRPC_PD_AUDIO                   1u
#define FRPC_SESSION_AUDIO              4u
#define FRPC_CID_AUDIO                  2u
#define FRPC_RMID_CREATE_STATIC         8u
#define SBOOST_HEAP_SIZE                0x00800000u /* 8 MiB */
#define SBOOST_HEAP_ALIGN               0x00400000u /* 4 MiB */

#define QCOM_SCM_SVC_MP                 0x0cu
#define QCOM_SCM_MP_ASSIGN              0x16u
#define QCOM_SCM_VMID_HLOS              0x03u
#define QCOM_SCM_VMID_LPASS             0x16u
#define QCOM_SCM_VMID_ADSP_HEAP         0x25u
#define QCOM_SCM_PERM_RWX               0x07u
#define QCOM_SCM_RO                     1u

struct sboost_writer {
	uint8_t *buf;
	uint32_t pos;
	uint32_t cap;
	bool bad;
};

static inline uint32_t
sb_align4(uint32_t v)
{
	return (v + 3u) & ~3u;
}

static inline uint32_t
sb_align8(uint32_t v)
{
	return (v + 7u) & ~7u;
}

static inline uint32_t
sb_rd32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void
sb_put8(struct sboost_writer *w, uint8_t v)
{
	if (w->bad || w->pos + 1u > w->cap) {
		w->bad = true;
		return;
	}
	w->buf[w->pos++] = v;
}

static inline void
sb_put16(struct sboost_writer *w, uint16_t v)
{
	if (w->bad || w->pos + 2u > w->cap) {
		w->bad = true;
		return;
	}
	w->buf[w->pos++] = (uint8_t)(v & 0xffu);
	w->buf[w->pos++] = (uint8_t)((v >> 8) & 0xffu);
}

static inline void
sb_put32(struct sboost_writer *w, uint32_t v)
{
	if (w->bad || w->pos + 4u > w->cap) {
		w->bad = true;
		return;
	}
	w->buf[w->pos++] = (uint8_t)(v & 0xffu);
	w->buf[w->pos++] = (uint8_t)((v >> 8) & 0xffu);
	w->buf[w->pos++] = (uint8_t)((v >> 16) & 0xffu);
	w->buf[w->pos++] = (uint8_t)((v >> 24) & 0xffu);
}

static inline void
sb_put_bytes(struct sboost_writer *w, const void *src, uint32_t len)
{
	if (w->bad || len > w->cap - w->pos) {
		w->bad = true;
		return;
	}
	if (len != 0u) {
		memcpy(w->buf + w->pos, src, len);
		w->pos += len;
	}
}

static inline void
sb_pad_to(struct sboost_writer *w, uint32_t target)
{
	if (w->bad || target < w->pos || target > w->cap) {
		w->bad = true;
		return;
	}
	while (w->pos < target) {
		w->buf[w->pos++] = 0u;
	}
}

static inline uint32_t
sb_param_begin(struct sboost_writer *w, uint32_t iid, uint32_t pid)
{
	uint32_t at = w->pos;
	sb_put32(w, iid);
	sb_put32(w, pid);
	sb_put32(w, 0u);
	sb_put32(w, 0u);
	return at;
}

static inline void
sb_param_end(struct sboost_writer *w, uint32_t at)
{
	if (w->bad || w->pos < at + 16u) {
		w->bad = true;
		return;
	}
	uint32_t plen = w->pos - (at + 16u);
	uint32_t padded = sb_align8(plen);
	w->buf[at + 8u]  = (uint8_t)(padded & 0xffu);
	w->buf[at + 9u]  = (uint8_t)((padded >> 8) & 0xffu);
	w->buf[at + 10u] = (uint8_t)((padded >> 16) & 0xffu);
	w->buf[at + 11u] = (uint8_t)((padded >> 24) & 0xffu);
	sb_pad_to(w, at + 16u + padded);
}

/* Build OOB AMDB_CMD_REGISTER_MODULES payload for OPD2513 6-PA SpeakerBoost 7.0 */
static inline uint32_t
sboost_build_amdb_payload(uint8_t *buf, uint32_t cap)
{
	static const char rx_fn[]  = "libtfadsp_rx_6pa_sb7_0.so";
	static const char rx_tag[] = "capi_tfadsp_rx";
	static const char tx_fn[]  = "libtfadsp_tx_6pa_sb7_0.so";
	static const char tx_tag[] = "capi_tfadsp_tx";
	struct sboost_writer w = { buf, 0u, cap, false };

	sb_put32(&w, 2u); /* proc_id = ADSP (2) */
	sb_put32(&w, 2u); /* num_modules = 2 */
	sb_put32(&w, 1u); /* effect = 1 (register) */

	/* Entry 0: TFA_RX (0x1700b911) */
	sb_put16(&w, 2u); /* mtype = CAPI */
	sb_put16(&w, 3u); /* itype = CAPI_V2 */
	sb_put32(&w, 2u); /* flags = ON_DEMAND */
	sb_put32(&w, AR_MOD_TFA_RX);
	sb_put16(&w, (uint16_t)(sizeof(rx_fn) - 1u));
	sb_put16(&w, (uint16_t)(sizeof(rx_tag) - 1u));
	sb_put32(&w, 0u);
	sb_put_bytes(&w, rx_fn, (uint32_t)(sizeof(rx_fn) - 1u));
	sb_put_bytes(&w, rx_tag, (uint32_t)(sizeof(rx_tag) - 1u));
	sb_pad_to(&w, sb_align4(w.pos));

	/* Entry 1: TFA_TX (0x1700b912) */
	sb_put16(&w, 2u); /* mtype = CAPI */
	sb_put16(&w, 3u); /* itype = CAPI_V2 */
	sb_put32(&w, 2u); /* flags = ON_DEMAND */
	sb_put32(&w, AR_MOD_TFA_TX);
	sb_put16(&w, (uint16_t)(sizeof(tx_fn) - 1u));
	sb_put16(&w, (uint16_t)(sizeof(tx_tag) - 1u));
	sb_put32(&w, 0u);
	sb_put_bytes(&w, tx_fn, (uint32_t)(sizeof(tx_fn) - 1u));
	sb_put_bytes(&w, tx_tag, (uint32_t)(sizeof(tx_tag) - 1u));
	sb_pad_to(&w, sb_align4(w.pos));

	return w.bad ? 0u : w.pos;
}

/* Pack one APM param into an OOB shared-memory slot (4B aligned param_size, 8B aligned block) */
static inline uint32_t
sboost_pack_param_oob(uint8_t *buf, uint32_t cap, uint32_t iid, uint32_t pid,
    const uint8_t *data, uint32_t data_len)
{
	uint32_t padded = sb_align4(data_len);
	uint32_t total = 16u + sb_align8(padded);
	struct sboost_writer w = { buf, 0u, cap, false };

	if (buf == NULL || total > cap) {
		return 0u;
	}
	sb_put32(&w, iid);
	sb_put32(&w, pid);
	sb_put32(&w, padded);
	sb_put32(&w, 0u);
	if (data != NULL && data_len != 0u) {
		sb_put_bytes(&w, data, data_len);
	} else {
		sb_pad_to(&w, 16u + data_len);
	}
	sb_pad_to(&w, total);
	return w.bad ? 0u : w.pos;
}

/*
 * Build APM_CMD_GRAPH_OPEN payload for OPD2513 6-PA SpeakerBoost RX back-end:
 *   Sub-graph AU_SG (0x4006) -> MFC (0x6062) -> TFA_RX (0x1700b911, 0x40cc) -> TDM_SINK (0x6061)
 * Matches our working AU_SG topology with TFA_RX replacing DATA_LOGGING.
 */
static inline uint32_t
sboost_build_rx_graph(uint8_t *buf, uint32_t cap, uint32_t sg, uint32_t cont,
    uint32_t iid_mfc, uint32_t iid_tdm, uint32_t fe_log_iid, bool fe_conn)
{
	struct sboost_writer w = { buf, 0u, cap, false };
	uint32_t at;

	/* 1. Sub-graph config (0x08001001) */
	at = sb_param_begin(&w, 1u, 0x08001001u);
	sb_put32(&w, 1u);
	sb_put32(&w, sg); sb_put32(&w, 3u);
	sb_put32(&w, 0x0800100eu); sb_put32(&w, 4u); sb_put32(&w, 2u); /* PERF_LOW_LATENCY */
	sb_put32(&w, 0x0800100fu); sb_put32(&w, 4u); sb_put32(&w, 2u); /* DIR_RX playback */
	sb_put32(&w, 0x08001010u); sb_put32(&w, 4u); sb_put32(&w, 1u); /* SCENARIO_PLAYBACK */
	sb_param_end(&w, at);

	/* 2. Container config (0x08001000) — stack 16384 for 6-PA SpeakerBoost CAPIv2 */
	at = sb_param_begin(&w, 1u, 0x08001000u);
	sb_put32(&w, 1u);
	sb_put32(&w, cont); sb_put32(&w, 4u);
	sb_put32(&w, 0x08001011u); sb_put32(&w, 8u); sb_put32(&w, 1u); sb_put32(&w, 0x0b001001u); /* GC */
	sb_put32(&w, 0x08001012u); sb_put32(&w, 4u); sb_put32(&w, 4u); /* POS_GLOBAL_DEV */
	sb_put32(&w, 0x08001013u); sb_put32(&w, 4u); sb_put32(&w, 16384u);
	sb_put32(&w, 0x08001014u); sb_put32(&w, 4u); sb_put32(&w, 2u); /* DOMAIN_ADSP */
	sb_param_end(&w, at);

	/* 3. Module list (0x08001002): MFC, TFA_RX, TDM_SINK */
	at = sb_param_begin(&w, 1u, 0x08001002u);
	sb_put32(&w, 1u);
	sb_put32(&w, sg); sb_put32(&w, cont); sb_put32(&w, 3u);
	sb_put32(&w, 0x07001015u); sb_put32(&w, iid_mfc);
	sb_put32(&w, AR_MOD_TFA_RX); sb_put32(&w, AR_IID_TFA_RX);
	sb_put32(&w, 0x0700100eu); sb_put32(&w, iid_tdm);
	sb_param_end(&w, at);

	/* 4. Module properties (0x08001003) */
	at = sb_param_begin(&w, 1u, 0x08001003u);
	sb_put32(&w, 3u);
	sb_put32(&w, iid_mfc);       sb_put32(&w, 1u); sb_put32(&w, 0x08001015u); sb_put32(&w, 8u); sb_put32(&w, 1u); sb_put32(&w, 1u);
	sb_put32(&w, AR_IID_TFA_RX); sb_put32(&w, 1u); sb_put32(&w, 0x08001015u); sb_put32(&w, 8u); sb_put32(&w, 1u); sb_put32(&w, 1u);
	sb_put32(&w, iid_tdm);       sb_put32(&w, 1u); sb_put32(&w, 0x08001015u); sb_put32(&w, 8u); sb_put32(&w, 1u); sb_put32(&w, 0u);
	sb_param_end(&w, at);

	/* 5. Module connections (0x08001004) */
	at = sb_param_begin(&w, 1u, 0x08001004u);
	sb_put32(&w, fe_conn ? 3u : 2u);
	if (fe_conn) {
		sb_put32(&w, fe_log_iid); sb_put32(&w, 1u); sb_put32(&w, iid_mfc); sb_put32(&w, 2u);
	}
	sb_put32(&w, iid_mfc);       sb_put32(&w, 1u); sb_put32(&w, AR_IID_TFA_RX); sb_put32(&w, 2u);
	sb_put32(&w, AR_IID_TFA_RX); sb_put32(&w, 1u); sb_put32(&w, iid_tdm);       sb_put32(&w, 2u);
	sb_param_end(&w, at);

	return w.bad ? 0u : w.pos;
}

/*
 * Build APM_CMD_GRAPH_OPEN payload for OPD2513 6-PA VI-feedback TX subgraph + IMCL link:
 *   Sub-graph AU_SG_VI (0x4007): TDM_SRC (0x4a62) -> TFA_TX (0x4032)
 *   IMCL link: TFA_TX (0x4032):0x80000000 -> TFA_RX (0x40cc):0x80000000 (intent 0x08001231, type 1)
 */
static inline uint32_t
sboost_build_vi_tx_graph(uint8_t *buf, uint32_t cap)
{
	struct sboost_writer w = { buf, 0u, cap, false };
	uint32_t at;

	/* 1. Sub-graph config (0x08001001) */
	at = sb_param_begin(&w, 1u, 0x08001001u);
	sb_put32(&w, 1u);
	sb_put32(&w, AR_SG_SBOOST_VI); sb_put32(&w, 3u);
	sb_put32(&w, 0x0800100eu); sb_put32(&w, 4u); sb_put32(&w, 2u); /* PERF_LOW_LATENCY */
	sb_put32(&w, 0x0800100fu); sb_put32(&w, 4u); sb_put32(&w, 1u); /* DIR_TX */
	sb_put32(&w, 0x08001010u); sb_put32(&w, 4u); sb_put32(&w, 2u); /* SCENARIO_RECORD */
	sb_param_end(&w, at);

	/* 2. Container config (0x08001000) */
	at = sb_param_begin(&w, 1u, 0x08001000u);
	sb_put32(&w, 1u);
	sb_put32(&w, AR_CONT_SBOOST_VI); sb_put32(&w, 4u);
	sb_put32(&w, 0x08001011u); sb_put32(&w, 8u); sb_put32(&w, 1u); sb_put32(&w, 0x0b001001u); /* GC */
	sb_put32(&w, 0x08001012u); sb_put32(&w, 4u); sb_put32(&w, 4u); /* POS_GLOBAL_DEV */
	sb_put32(&w, 0x08001013u); sb_put32(&w, 4u); sb_put32(&w, 8192u);
	sb_put32(&w, 0x08001014u); sb_put32(&w, 4u); sb_put32(&w, 2u); /* DOMAIN_ADSP */
	sb_param_end(&w, at);

	/* 3. Module list (0x08001002): TDM_SRC, TFA_TX */
	at = sb_param_begin(&w, 1u, 0x08001002u);
	sb_put32(&w, 1u);
	sb_put32(&w, AR_SG_SBOOST_VI); sb_put32(&w, AR_CONT_SBOOST_VI); sb_put32(&w, 2u);
	sb_put32(&w, AR_MOD_TDM_SRC); sb_put32(&w, AR_IID_TFA_VI_TDM_SRC);
	sb_put32(&w, AR_MOD_TFA_TX);  sb_put32(&w, AR_IID_TFA_TX);
	sb_param_end(&w, at);

	/* 4. Module properties (0x08001003) */
	at = sb_param_begin(&w, 1u, 0x08001003u);
	sb_put32(&w, 2u);
	sb_put32(&w, AR_IID_TFA_VI_TDM_SRC); sb_put32(&w, 1u); sb_put32(&w, 0x08001015u); sb_put32(&w, 8u); sb_put32(&w, 0u); sb_put32(&w, 1u);
	sb_put32(&w, AR_IID_TFA_TX);         sb_put32(&w, 1u); sb_put32(&w, 0x08001015u); sb_put32(&w, 8u); sb_put32(&w, 1u); sb_put32(&w, 0u);
	sb_param_end(&w, at);

	/* 5. Data connection (0x08001004): TDM_SRC:1 -> TFA_TX:2 */
	at = sb_param_begin(&w, 1u, 0x08001004u);
	sb_put32(&w, 1u);
	sb_put32(&w, AR_IID_TFA_VI_TDM_SRC); sb_put32(&w, 1u); sb_put32(&w, AR_IID_TFA_TX); sb_put32(&w, 2u);
	sb_param_end(&w, at);

	/* 6. IMCL control link (0x08001061): TFA_TX(0x4032):0x80000000 -> TFA_RX(0x40cc):0x80000000 */
	at = sb_param_begin(&w, 1u, AR_PARAM_MODULE_CTRL_LINK);
	sb_put32(&w, 1u);
	sb_put32(&w, AR_IID_TFA_TX); sb_put32(&w, AR_IMCL_PORT_CTRL0);
	sb_put32(&w, AR_IID_TFA_RX); sb_put32(&w, AR_IMCL_PORT_CTRL0);
	sb_put32(&w, 2u);
	sb_put32(&w, AR_PROP_CTRL_LINK_INTENT); sb_put32(&w, 8u); sb_put32(&w, 1u); sb_put32(&w, AR_IMCL_INTENT_TFA_FB);
	sb_put32(&w, AR_PROP_CTRL_LINK_TYPE);   sb_put32(&w, 4u); sb_put32(&w, 1u);
	sb_param_end(&w, at);

	return w.bad ? 0u : w.pos;
}

/* Stage-1 safe probe graphs: open isolated TFA_RX & TFA_TX + IMCL to prove dynamic .so loading */
static inline uint32_t
sboost_build_probe_rx_graph(uint8_t *buf, uint32_t cap)
{
	struct sboost_writer w = { buf, 0u, cap, false };
	uint32_t at;

	at = sb_param_begin(&w, 1u, 0x08001001u);
	sb_put32(&w, 1u);
	sb_put32(&w, AR_SG_TFA_PROBE_RX); sb_put32(&w, 3u);
	sb_put32(&w, 0x0800100eu); sb_put32(&w, 4u); sb_put32(&w, 2u);
	sb_put32(&w, 0x0800100fu); sb_put32(&w, 4u); sb_put32(&w, 2u); /* DIR_RX */
	sb_put32(&w, 0x08001010u); sb_put32(&w, 4u); sb_put32(&w, 1u);
	sb_param_end(&w, at);

	at = sb_param_begin(&w, 1u, 0x08001000u);
	sb_put32(&w, 1u);
	sb_put32(&w, AR_SG_TFA_PROBE_RX); sb_put32(&w, 4u);
	sb_put32(&w, 0x08001011u); sb_put32(&w, 8u); sb_put32(&w, 1u); sb_put32(&w, 0x0b001001u);
	sb_put32(&w, 0x08001012u); sb_put32(&w, 4u); sb_put32(&w, 4u);
	sb_put32(&w, 0x08001013u); sb_put32(&w, 4u); sb_put32(&w, 16384u);
	sb_put32(&w, 0x08001014u); sb_put32(&w, 4u); sb_put32(&w, 2u);
	sb_param_end(&w, at);

	at = sb_param_begin(&w, 1u, 0x08001002u);
	sb_put32(&w, 1u);
	sb_put32(&w, AR_SG_TFA_PROBE_RX); sb_put32(&w, AR_SG_TFA_PROBE_RX); sb_put32(&w, 1u);
	sb_put32(&w, AR_MOD_TFA_RX); sb_put32(&w, AR_IID_TFA_PROBE_RX);
	sb_param_end(&w, at);

	at = sb_param_begin(&w, 1u, 0x08001003u);
	sb_put32(&w, 1u);
	sb_put32(&w, AR_IID_TFA_PROBE_RX); sb_put32(&w, 1u); sb_put32(&w, 0x08001015u); sb_put32(&w, 8u); sb_put32(&w, 1u); sb_put32(&w, 1u);
	sb_param_end(&w, at);

	return w.bad ? 0u : w.pos;
}

static inline uint32_t
sboost_build_probe_tx_graph(uint8_t *buf, uint32_t cap)
{
	struct sboost_writer w = { buf, 0u, cap, false };
	uint32_t at;

	at = sb_param_begin(&w, 1u, 0x08001001u);
	sb_put32(&w, 1u);
	sb_put32(&w, AR_SG_TFA_PROBE_TX); sb_put32(&w, 3u);
	sb_put32(&w, 0x0800100eu); sb_put32(&w, 4u); sb_put32(&w, 2u);
	sb_put32(&w, 0x0800100fu); sb_put32(&w, 4u); sb_put32(&w, 1u); /* DIR_TX */
	sb_put32(&w, 0x08001010u); sb_put32(&w, 4u); sb_put32(&w, 2u);
	sb_param_end(&w, at);

	at = sb_param_begin(&w, 1u, 0x08001000u);
	sb_put32(&w, 1u);
	sb_put32(&w, AR_SG_TFA_PROBE_TX); sb_put32(&w, 4u);
	sb_put32(&w, 0x08001011u); sb_put32(&w, 8u); sb_put32(&w, 1u); sb_put32(&w, 0x0b001001u);
	sb_put32(&w, 0x08001012u); sb_put32(&w, 4u); sb_put32(&w, 4u);
	sb_put32(&w, 0x08001013u); sb_put32(&w, 4u); sb_put32(&w, 8192u);
	sb_put32(&w, 0x08001014u); sb_put32(&w, 4u); sb_put32(&w, 2u);
	sb_param_end(&w, at);

	at = sb_param_begin(&w, 1u, 0x08001002u);
	sb_put32(&w, 1u);
	sb_put32(&w, AR_SG_TFA_PROBE_TX); sb_put32(&w, AR_SG_TFA_PROBE_TX); sb_put32(&w, 1u);
	sb_put32(&w, AR_MOD_TFA_TX); sb_put32(&w, AR_IID_TFA_PROBE_TX);
	sb_param_end(&w, at);

	at = sb_param_begin(&w, 1u, 0x08001003u);
	sb_put32(&w, 1u);
	sb_put32(&w, AR_IID_TFA_PROBE_TX); sb_put32(&w, 1u); sb_put32(&w, 0x08001015u); sb_put32(&w, 8u); sb_put32(&w, 1u); sb_put32(&w, 0u);
	sb_param_end(&w, at);

	at = sb_param_begin(&w, 1u, AR_PARAM_MODULE_CTRL_LINK);
	sb_put32(&w, 1u);
	sb_put32(&w, AR_IID_TFA_PROBE_TX); sb_put32(&w, AR_IMCL_PORT_CTRL0);
	sb_put32(&w, AR_IID_TFA_PROBE_RX); sb_put32(&w, AR_IMCL_PORT_CTRL0);
	sb_put32(&w, 2u);
	sb_put32(&w, AR_PROP_CTRL_LINK_INTENT); sb_put32(&w, 8u); sb_put32(&w, 1u); sb_put32(&w, AR_IMCL_INTENT_TFA_FB);
	sb_put32(&w, AR_PROP_CTRL_LINK_TYPE);   sb_put32(&w, 4u); sb_put32(&w, 1u);
	sb_param_end(&w, at);

	return w.bad ? 0u : w.pos;
}

/* Compact OSB1 ACDB record descriptor */
struct sboost_acdb_rec {
	uint32_t iid;
	uint32_t param_id;
	uint32_t data_len;
	const uint8_t *data;
};

static inline bool
sboost_acdb_validate(const uint8_t *buf, uint32_t len, uint32_t *out_nrec)
{
	if (buf == NULL || len < 16u || len > SBOOST_ACDB_MAX_BYTES) {
		return false;
	}
	if (sb_rd32(buf + 0u) != SBOOST_ACDB_MAGIC || sb_rd32(buf + 4u) != SBOOST_ACDB_VERSION) {
		return false;
	}
	uint32_t nrec = sb_rd32(buf + 8u);
	uint32_t total = sb_rd32(buf + 12u);
	if (nrec == 0u || nrec > 256u || total != len) {
		return false;
	}
	uint32_t pos = 16u;
	for (uint32_t i = 0u; i < nrec; i++) {
		if (pos + 16u > len) {
			return false;
		}
		uint32_t dlen = sb_rd32(buf + pos + 8u);
		uint32_t step = 16u + sb_align4(dlen);
		if (dlen > 4000u || pos + step > len) {
			return false;
		}
		pos += step;
	}
	if (pos != len) {
		return false;
	}
	if (out_nrec != NULL) {
		*out_nrec = nrec;
	}
	return true;
}

static inline bool
sboost_acdb_next(const uint8_t *buf, uint32_t len, uint32_t *cursor, struct sboost_acdb_rec *out)
{
	if (buf == NULL || cursor == NULL || out == NULL || *cursor + 16u > len) {
		return false;
	}
	uint32_t pos = *cursor;
	uint32_t dlen = sb_rd32(buf + pos + 8u);
	uint32_t step = 16u + sb_align4(dlen);
	if (pos + step > len) {
		return false;
	}
	out->iid = sb_rd32(buf + pos + 0u);
	out->param_id = sb_rd32(buf + pos + 4u);
	out->data_len = dlen;
	out->data = buf + pos + 16u;
	*cursor = pos + step;
	return true;
}

/* Parse TFA9866 GetApiVersion (00 80 fe) reply: 3x 24-bit big-endian ints after 3-byte status header */
static inline bool
sboost_parse_api_version(const uint8_t *resp, uint32_t len, uint32_t *maj, uint32_t *min, uint32_t *rev)
{
	if (resp == NULL || len < 12u) {
		return false;
	}
	/* First 3 bytes are status (00 00 00 = OK), next 3x 24-bit BE words are major, minor, rev */
	uint32_t st = ((uint32_t)resp[0] << 16) | ((uint32_t)resp[1] << 8) | resp[2];
	if (st != 0u) {
		return false;
	}
	*maj = ((uint32_t)resp[3] << 16) | ((uint32_t)resp[4] << 8) | resp[5];
	*min = ((uint32_t)resp[6] << 16) | ((uint32_t)resp[7] << 8) | resp[8];
	*rev = ((uint32_t)resp[9] << 16) | ((uint32_t)resp[10] << 8) | resp[11];
	return *maj < 100u && *min < 100u && *rev < 1000u;
}

#endif /* HAKIOS_ICELAND_ADSP_SB_H */
