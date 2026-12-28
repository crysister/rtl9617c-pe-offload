// SPDX-License-Identifier: GPL-2.0-only
/*
 * Realtek RTL9617C (Taurus) dual Taroko MIPS32 PE (PE0 / PE1) base driver.
 *
 * Provides safe ATU mapping, SRAM/reset/clock power-gating, firmware loading,
 * live feature_mask control, CP0 Count utilization telemetry, ring log export,
 * watchdog recovery, and warm-reboot cleanup.
 */

#include <linux/capability.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/firmware.h>
#include <linux/hex.h>
#include <linux/hrtimer.h>
#include <linux/if_ether.h>
#include <linux/inet.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kobject.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/random.h>
#include <linux/rcupdate.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/siphash.h>
#include <linux/sizes.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/version.h>
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 12, 0)
#include <linux/unaligned.h>
#else
#include <asm/unaligned.h>
#endif
#include <linux/workqueue.h>

#include <linux/soc/realtek/rtl9617c-pe-abi.h>
#if defined(RTL9617C_PE_HAS_NI_TX_HOOK) || defined(RTL9617C_PE_HAS_QM_RX)
#include "rtl9617c_ni.h"
#endif
#ifdef RTL9617C_PE_HAS_CRYPTO_HANDOVER
#include <linux/soc/realtek/rtl9617c-crypto.h>
#endif

#define RTL_PE_NUM_CORES		2
#define RTL_PE_ENC_HIST_MAX		64
#define RTL_PE_DEFAULT_FW		"rtl9617c/pe-offload.bin"
#define RTL_PE_WDT_INTERVAL_MS		2000
#define RTL_PE_WDT_STALL_LIMIT		3

/* Taurus fixed physical register addresses (used as fallback when DT absent) */
#define TAURUS_GLB_BASE			0xf4320000UL
#define TAURUS_GLB_SIZE			0x300UL
#define TAURUS_GLB_BIST_OFF		0x004
#define TAURUS_GLB_RST_OFF		0x098
#define TAURUS_GLB_CFG_OFF		0x0c0
#define TAURUS_GLB_PEDIV_OFF		0x210
#define TAURUS_GLB_CPLL0_OFF		0x230
#define TAURUS_GLB_FPLL0_OFF		0x240

#define TAURUS_DMA_LSO_BASE		0x4f7001000ULL
#define TAURUS_DMA_LSO_SIZE		0x1000UL
#define TAURUS_DMA_CTRL			0x000
#define TAURUS_DMA_CTRL_ENABLE		BIT(0)
#define TAURUS_DMA_VP(n)		(0x100 + (n) * 0xa0)
#define TAURUS_DMA_VP_ENABLE		0x00
#define TAURUS_DMA_VP_ENABLE_ALL	0xffU
#define TAURUS_DMA_VP_BASE_ACCESS	0x04
#define TAURUS_DMA_VP_BASE_ACCESS_BUSY	BIT(31)
#define TAURUS_DMA_VP_BASE_ACCESS_WRITE	BIT(30)
#define TAURUS_DMA_VP_BASE_HIGH		0x08
#define TAURUS_DMA_VP_BASE_HIGH_INIT	2U
#define TAURUS_DMA_VP_BASE_LOW		0x0c
#define TAURUS_DMA_VP_WRITE		0x18
#define TAURUS_DMA_VP_READ		0x1c
#define TAURUS_DMA_VP_IRQ_ENABLE	0x64
#define TAURUS_DMA_VP_HEADER_A		0x78
#define TAURUS_DMA_VP_HEADER_A_VAL	((16U << 3) | BIT(9))
#define TAURUS_DMA_SS_CTRL		0x900
#define TAURUS_DMA_SS_CTRL_EN		BIT(31)

#define TAURUS_DMA_DESC_CTRL		0x61000002U
#define TAURUS_DMA_DESC_CTRL_OAM	0x61000000U
#define TAURUS_DMA_VP_PE(c)		(4U + (c))
#define TAURUS_NI_HDR_PKT_SIZE_MASK	0x1fff8000U
#define TAURUS_NI_HDR_OAM_LDPID		15U

#define TAURUS_ATU0_BASE		0x90300000UL
#define TAURUS_ATU_STRIDE		0x100UL
#define TAURUS_ATU_SIZE			0x20UL
#define TAURUS_SRAM_BASE		0x90303068UL
#define TAURUS_SRAM_SIZE		0x18UL
#define TAURUS_SRAM_CORE_OFF(c)		(0x04 + (c) * 8)

#define TAURUS_BIST_PE_SRAM_BIT		BIT(18)
#define TAURUS_CFG_PD_OFFLOAD(c)	BIT(28 + (c))
#define TAURUS_RST_PE_BIT(c)		BIT(18 + (c))
#define TAURUS_RST_RCPU_BIT(c)		BIT(20 + (c))
#define TAURUS_RST_ALL_RCPU_MASK	(TAURUS_RST_RCPU_BIT(0) | TAURUS_RST_RCPU_BIT(1))
#define TAURUS_PEDIV_FPLL_DIV_MASK	0x3fU
#define TAURUS_PEDIV_FPLL_DIV_DEF	0x04U
#define TAURUS_PEDIV_OFFLOAD_SEL_BIT	BIT(6)
#define TAURUS_FPLL_RSTB_MASK		(0x3U << 10)
#define TAURUS_SRAM_ISO_BIT		BIT(5)

enum rtl_pe_state {
	RTL_PE_STOPPED = 0,
	RTL_PE_RUNNING = 1,
	RTL_PE_FAULT = 2,
};

struct rtl_pe_ctrl;
struct rtl_pe_core;

struct rtl_pe_kobj {
	struct kobject kobj;
	struct rtl_pe_core *pe;
};

struct rtl_pe_core {
	struct rtl_pe_ctrl *ctrl;
	unsigned int id;
	struct rtl_pe_kobj *pk;

	void __iomem *atu;
	void __iomem *sram;

	void *mem;
	dma_addr_t dma;
	void *pool;
	dma_addr_t pool_dma;
	void *rx_pool;
	dma_addr_t rx_pool_dma;
	bool hw_saved;
	bool configured;
	bool clk_gated;
	bool rx_ready;
	bool crypto_owned;

	u32 reset_saved;
	u32 sram_saved;
	u32 glb_saved;
	u32 atu_staging[8];
	u32 atu_entries[8][7];

	enum rtl_pe_state state;
	u32 mode;
	u32 feature_mask;
	u32 cmd_seq;
	u32 dp_seq;
	u32 test_seq;
	u32 last_hb;
	unsigned int hb_stalls;
	u32 last_exc_cause;
	u32 last_exc_epc;
	char fw_name[96];

	/* Data-plane TX hook state protected by dp_lock */
	spinlock_t dp_lock;
	struct hrtimer dp_reclaim_timer;
	bool dp_enabled;
	bool dp_timer_armed;
	bool dma_vp_ready;
	u32 dma_vp_id;
	u32 dma_vp_rd_init;
	u32 tx_prod;
	u32 free_cons;
	struct sk_buff *slot_skb[RTL_PE_POOL_SLOTS];
	u16 free_stack[RTL_PE_POOL_SLOTS];
	u16 free_cnt;
	u64 dp_tx_enq;
	u64 dp_tx_bypass;

	/* User-tunable AQM / shaper / direct-RX settings */
	u32 fq_rate_kbps;
	u32 fq_target_us;
	u32 fq_interval_us;
	u32 fq_quantum;
	u32 fq_limit;
	u32 fq_ecn;
	u32 mcast_rate_kbps;
	u32 direct_rx_ldpid;

	/* Persistent shadow tables synced into coherent PE SHM */
	struct rtl_pe_ipsec_sa ipsec_sas[RTL_PE_IPSEC_SA_MAX];
	struct rtl_pe_srv6_rule srv6_rules[RTL_PE_SRV6_RULE_MAX];
	struct rtl_pe_m2u_rule m2u_rules[RTL_PE_M2U_RULE_MAX];
};

struct rtl_pe_enc_fp {
	u64 h0;
	u64 h1;
};

struct rtl_pe_ctrl {
	struct device *dev;
	struct regmap *glb_regmap;
	void __iomem *glb;
	void __iomem *dma_base;
	struct clk *pe_clk;
	struct clk *peaxi_clk;
	struct mutex lock;
	struct kobject *root_kobj;
	struct delayed_work wdt_work;
	struct work_struct dma_reset_work;
	struct notifier_block reboot_nb;
	siphash_key_t enc_fp_key0;
	siphash_key_t enc_fp_key1;
	struct rtl_pe_enc_fp enc_hist[RTL_PE_ENC_HIST_MAX];
	unsigned int enc_hist_count;
	unsigned int enc_hist_next;
	struct rtl_pe_core cores[RTL_PE_NUM_CORES];
};

static struct rtl_pe_ctrl *g_pe_ctrl;
static struct platform_device *g_fallback_pdev;
static struct rtl_pe_core __rcu *g_pe_fq_core;
static struct rtl_pe_core __rcu *g_pe_mcast_core;

static inline struct rtl_pe_shm *pe_shm(struct rtl_pe_core *pe)
{
	return pe->mem ? (struct rtl_pe_shm *)((u8 *)pe->mem + RTL_PE_MAILBOX_OFF) : NULL;
}

static inline struct rtl_pe_tx_desc *pe_tx_ring(struct rtl_pe_core *pe)
{
	return pe->mem ? (struct rtl_pe_tx_desc *)((u8 *)pe->mem + RTL_PE_TX_RING_OFF) : NULL;
}

static inline u32 *pe_free_ring(struct rtl_pe_core *pe)
{
	return pe->mem ? (u32 *)((u8 *)pe->mem + RTL_PE_FREE_RING_OFF) : NULL;
}

static inline struct rtl_pe_dma_desc *pe_dma_ring(struct rtl_pe_core *pe)
{
	return pe->mem ? (struct rtl_pe_dma_desc *)((u8 *)pe->mem + RTL_PE_DMA_DESC_OFF) : NULL;
}

static inline const char *pe_log_buf(struct rtl_pe_core *pe)
{
	return pe->mem ? (const char *)((u8 *)pe->mem + RTL_PE_LOG_OFF) : NULL;
}

static inline struct rtl_pe_ipsec_sa *pe_ipsec_sas(struct rtl_pe_core *pe)
{
	return pe->mem ? (struct rtl_pe_ipsec_sa *)((u8 *)pe->mem + RTL_PE_IPSEC_SA_OFF) : NULL;
}

static inline struct rtl_pe_srv6_rule *pe_srv6_rules(struct rtl_pe_core *pe)
{
	return pe->mem ? (struct rtl_pe_srv6_rule *)((u8 *)pe->mem + RTL_PE_SRV6_TBL_OFF) : NULL;
}

static inline struct rtl_pe_m2u_rule *pe_m2u_rules(struct rtl_pe_core *pe)
{
	return pe->mem ? (struct rtl_pe_m2u_rule *)((u8 *)pe->mem + RTL_PE_M2U_TBL_OFF) : NULL;
}

static inline u32 *pe_rx_track(struct rtl_pe_core *pe)
{
	return pe->mem ? (u32 *)((u8 *)pe->mem + RTL_PE_RX_TRACK_OFF) : NULL;
}

static inline void *pe_epp_ring(struct rtl_pe_core *pe)
{
	return pe->mem ? (void *)((u8 *)pe->mem + RTL_PE_EPP_RING_OFF) : NULL;
}

static u32 rtl_pe_glb_read(struct rtl_pe_ctrl *ctrl, u32 off)
{
	u32 val = 0;

	if (ctrl->glb_regmap) {
		regmap_read(ctrl->glb_regmap, off, &val);
		return val;
	}
	return readl(ctrl->glb + off);
}

static void rtl_pe_glb_rmw(struct rtl_pe_ctrl *ctrl, u32 off, u32 mask, u32 val)
{
	u32 cur;

	if (ctrl->glb_regmap) {
		regmap_update_bits(ctrl->glb_regmap, off, mask, val);
		regmap_read(ctrl->glb_regmap, off, &cur);
		return;
	}
	cur = (readl(ctrl->glb + off) & ~mask) | (val & mask);
	writel(cur, ctrl->glb + off);
	readl(ctrl->glb + off);
}

static void rtl_pe_read_clks(struct rtl_pe_ctrl *ctrl, u32 *pe_hz, u32 *peaxi_hz)
{
	u32 ref = 25000000U;
	u32 cpll0, fpll0, pediv, cpll, fpll, pclk, aclk;

	if (ctrl->pe_clk && ctrl->peaxi_clk) {
		*pe_hz = (u32)clk_get_rate(ctrl->pe_clk);
		*peaxi_hz = (u32)clk_get_rate(ctrl->peaxi_clk);
		return;
	}

	cpll0 = rtl_pe_glb_read(ctrl, TAURUS_GLB_CPLL0_OFF);
	fpll0 = rtl_pe_glb_read(ctrl, TAURUS_GLB_FPLL0_OFF);
	pediv = rtl_pe_glb_read(ctrl, TAURUS_GLB_PEDIV_OFF);

	if (cpll0 & BIT(14))
		cpll = ref * ((cpll0 & 0xff) + 3);
	else
		cpll = ref / (((cpll0 >> 12) & 0x3) + 2) * ((cpll0 & 0xff) + 3);

	if (fpll0 & BIT(14))
		fpll = ref * ((fpll0 & 0xff) + 3);
	else
		fpll = ref / (((fpll0 >> 12) & 0x3) + 2) * ((fpll0 & 0xff) + 3);

	if (pediv & BIT(6)) {
		u32 div = (pediv >> 8) & 0x3f;
		pclk = div ? (cpll * 2 / div) : cpll;
	} else {
		u32 div = pediv & 0x3f;
		pclk = div ? (fpll * 2 / div) : fpll;
	}

	aclk = (pediv & BIT(22)) ? pclk : (pclk / 2);
	*pe_hz = pclk;
	*peaxi_hz = aclk;
}

static int rtl_pe_atu_cmd(struct rtl_pe_core *pe, u32 cmd)
{
	u32 st;

	writel(cmd, pe->atu);
	return readl_poll_timeout(pe->atu, st, !(st & (BIT(30) | BIT(31))), 1, 10000);
}

static void rtl_pe_set_reset(struct rtl_pe_core *pe, u32 bits)
{
	u32 mask = TAURUS_RST_PE_BIT(pe->id) | TAURUS_RST_RCPU_BIT(pe->id);

	rtl_pe_glb_rmw(pe->ctrl, TAURUS_GLB_RST_OFF, mask, bits);
}

static void rtl_pe_set_clk_pd(struct rtl_pe_core *pe, bool power_down)
{
	u32 bit = TAURUS_CFG_PD_OFFLOAD(pe->id);

	rtl_pe_glb_rmw(pe->ctrl, TAURUS_GLB_CFG_OFF, bit,
		       power_down ? bit : 0);
	pe->clk_gated = power_down;
}

static void rtl_pe_ensure_fpll_clk(struct rtl_pe_core *pe)
{
	u32 pediv, fpll0, rst, mask, val;

	pediv = rtl_pe_glb_read(pe->ctrl, TAURUS_GLB_PEDIV_OFF);
	if (!(pediv & TAURUS_PEDIV_OFFLOAD_SEL_BIT))
		return;

	/*
	 * Switch shared mux_pe from CPLL (div_c2f) back to FPLL (div_fpll)
	 * only when FPLL is active and both Taroko RCPU cores are held in
	 * reset so an active sibling core or WFO engine is never glitched.
	 */
	fpll0 = rtl_pe_glb_read(pe->ctrl, TAURUS_GLB_FPLL0_OFF);
	if (!(fpll0 & TAURUS_FPLL_RSTB_MASK)) {
		dev_warn(pe->ctrl->dev,
			 "pe%u: PEDIV.offload_sel=1 (CPLL) but FPLL0=0x%08x not ready; keeping CPLL\n",
			 pe->id, fpll0);
		return;
	}

	rst = rtl_pe_glb_read(pe->ctrl, TAURUS_GLB_RST_OFF);
	if ((rst & TAURUS_RST_ALL_RCPU_MASK) != TAURUS_RST_ALL_RCPU_MASK) {
		dev_warn(pe->ctrl->dev,
			 "pe%u: PEDIV.offload_sel=1 (CPLL) while sibling PE active (rst=0x%08x); keeping CPLL\n",
			 pe->id, rst);
		return;
	}

	mask = TAURUS_PEDIV_OFFLOAD_SEL_BIT;
	val = 0;
	if (!(pediv & TAURUS_PEDIV_FPLL_DIV_MASK)) {
		mask |= TAURUS_PEDIV_FPLL_DIV_MASK;
		val |= TAURUS_PEDIV_FPLL_DIV_DEF;
	}
	rtl_pe_glb_rmw(pe->ctrl, TAURUS_GLB_PEDIV_OFF, mask, val);
	udelay(20);

	dev_info(pe->ctrl->dev,
		 "pe%u: switched PE clock mux from CPLL to FPLL (PEDIV=0x%08x) so CPU DVFS stays independent\n",
		 pe->id, rtl_pe_glb_read(pe->ctrl, TAURUS_GLB_PEDIV_OFF));
}

static int rtl_pe_hw_save_once(struct rtl_pe_core *pe)
{
	u32 rst_val;
	unsigned int idx, i;
	int ret;

	if (pe->hw_saved)
		return 0;

	pe->glb_saved = rtl_pe_glb_read(pe->ctrl, TAURUS_GLB_CFG_OFF);
	rst_val = rtl_pe_glb_read(pe->ctrl, TAURUS_GLB_RST_OFF);
	pe->reset_saved = rst_val;
	pe->sram_saved = readl(pe->sram);

	/* Ensure PE clock is enabled briefly while reading ATU staging/entries */
	rtl_pe_set_clk_pd(pe, false);
	udelay(20);

	for (i = 0; i < 8; i++)
		pe->atu_staging[i] = readl(pe->atu + i * 4);

	if (!(rst_val & TAURUS_RST_RCPU_BIT(pe->id)) || (pe->atu_staging[0] & 0x0e)) {
		dev_warn(pe->ctrl->dev, "pe%u appears busy (rst=0x%08x atu0=0x%08x)\n",
			 pe->id, rst_val, pe->atu_staging[0]);
		return -EBUSY;
	}

	for (idx = 0; idx < 8; idx++) {
		ret = rtl_pe_atu_cmd(pe, (pe->atu_staging[0] & 0xff) | (idx << 24) | BIT(30));
		if (ret)
			return ret;
		for (i = 0; i < 7; i++)
			pe->atu_entries[idx][i] = readl(pe->atu + 4 + i * 4);
	}

	pe->hw_saved = true;
	return 0;
}

static void rtl_pe_drain_skb_list(struct sk_buff_head *q, bool drop)
{
	struct sk_buff *skb;

	while ((skb = __skb_dequeue(q)) != NULL) {
		if (drop)
			dev_kfree_skb_any(skb);
		else
			dev_consume_skb_any(skb);
	}
}

static void rtl_pe_reclaim_free_locked(struct rtl_pe_core *pe,
				       struct sk_buff_head *free_q)
{
	struct rtl_pe_shm *shm = pe_shm(pe);
	u32 *free_ring = pe_free_ring(pe);
	u32 fprod, pending;
	unsigned int budget = RTL_PE_POOL_SLOTS;

	if (!shm || !free_ring)
		return;

	fprod = READ_ONCE(shm->free_prod);
	dma_rmb();
	pending = fprod - pe->free_cons;
	if (unlikely(pending > RTL_PE_POOL_SLOTS)) {
		dev_err_ratelimited(pe->ctrl->dev,
				    "pe%u corrupt free_prod=%u (free_cons=%u, pending=%u); capping reclaim\n",
				    pe->id, fprod, pe->free_cons, pending);
	}
	while (pe->free_cons != fprod && budget--) {
		u32 sid = READ_ONCE(free_ring[pe->free_cons & RTL_PE_FREE_RING_MASK]);

		pe->free_cons++;
		if (likely(sid < RTL_PE_POOL_SLOTS)) {
			if (likely(pe->slot_skb[sid])) {
				__skb_queue_tail(free_q, pe->slot_skb[sid]);
				pe->slot_skb[sid] = NULL;
				if (likely(pe->free_cnt < RTL_PE_POOL_SLOTS))
					pe->free_stack[pe->free_cnt++] = (u16)sid;
			} else {
				dev_warn_ratelimited(pe->ctrl->dev,
						     "pe%u duplicate/unowned free slot %u ignored\n",
						     pe->id, sid);
			}
		} else {
			dev_warn_ratelimited(pe->ctrl->dev,
					     "pe%u out-of-range free slot %u ignored\n",
					     pe->id, sid);
		}
	}
	WRITE_ONCE(shm->free_cons, pe->free_cons);
}

static enum hrtimer_restart rtl_pe_reclaim_timer_fn(struct hrtimer *timer)
{
	struct rtl_pe_core *pe = container_of(timer, struct rtl_pe_core,
					      dp_reclaim_timer);
	struct sk_buff_head free_q;
	unsigned long flags;
	bool need_rearm = false;

	__skb_queue_head_init(&free_q);
	spin_lock_irqsave(&pe->dp_lock, flags);
	if (READ_ONCE(pe->dp_enabled)) {
		rtl_pe_reclaim_free_locked(pe, &free_q);
		need_rearm = (pe->free_cnt < RTL_PE_POOL_SLOTS);
	}
	pe->dp_timer_armed = need_rearm;
	spin_unlock_irqrestore(&pe->dp_lock, flags);

	rtl_pe_drain_skb_list(&free_q, false);
	if (need_rearm) {
		hrtimer_forward_now(timer, ns_to_ktime(1500000ULL));
		return HRTIMER_RESTART;
	}
	return HRTIMER_NORESTART;
}

static void rtl_pe_dp_reset_host_rings(struct rtl_pe_core *pe)
{
	struct sk_buff_head drop_q;
	unsigned long flags;
	u32 i;

	__skb_queue_head_init(&drop_q);
	spin_lock_irqsave(&pe->dp_lock, flags);
	pe->dp_timer_armed = false;
	pe->tx_prod = 0;
	pe->free_cons = 0;
	pe->free_cnt = RTL_PE_POOL_SLOTS;
	for (i = 0; i < RTL_PE_POOL_SLOTS; i++) {
		if (pe->slot_skb[i]) {
			__skb_queue_tail(&drop_q, pe->slot_skb[i]);
			pe->slot_skb[i] = NULL;
		}
		pe->free_stack[i] = (u16)((RTL_PE_POOL_SLOTS - 1U) - i);
	}
	if (pe->mem) {
		struct rtl_pe_shm *shm = pe_shm(pe);

		WRITE_ONCE(shm->tx_prod, 0);
		WRITE_ONCE(shm->free_cons, 0);
	}
	spin_unlock_irqrestore(&pe->dp_lock, flags);
	rtl_pe_drain_skb_list(&drop_q, true);
}

static bool rtl_pe_dma_vp_arm_locked(struct rtl_pe_core *pe)
{
	void __iomem *dma = pe->ctrl->dma_base;
	void __iomem *vp;
	dma_addr_t desc_dma;
	u32 vp_id = TAURUS_DMA_VP_PE(pe->id);
	u32 val, rd;
	int ret;

	pe->dma_vp_id = vp_id;
	pe->dma_vp_rd_init = 0;
	pe->dma_vp_ready = false;

	if (!dma || !pe->mem || !pe->pool || pe->mode != RTL_PE_MODE_OFFLOAD)
		return false;
	if (!(readl(dma + TAURUS_DMA_CTRL) & TAURUS_DMA_CTRL_ENABLE))
		return false;

	vp = dma + TAURUS_DMA_VP(vp_id);
	desc_dma = pe->dma + RTL_PE_DMA_DESC_OFF;

	writel(0, vp + TAURUS_DMA_VP_ENABLE);
	writel(0, vp + TAURUS_DMA_VP_IRQ_ENABLE);
	writel(readl(dma + TAURUS_DMA_SS_CTRL) & ~BIT(vp_id),
	       dma + TAURUS_DMA_SS_CTRL);
	memset(pe_dma_ring(pe), 0,
	       RTL_PE_DMA_ENTRIES * sizeof(struct rtl_pe_dma_desc));
	dma_wmb();

	writel(lower_32_bits(desc_dma) | RTL_PE_DMA_ORDER,
	       vp + TAURUS_DMA_VP_BASE_LOW);
	writel(TAURUS_DMA_VP_BASE_HIGH_INIT, vp + TAURUS_DMA_VP_BASE_HIGH);
	writel(TAURUS_DMA_VP_BASE_ACCESS_BUSY | TAURUS_DMA_VP_BASE_ACCESS_WRITE,
	       vp + TAURUS_DMA_VP_BASE_ACCESS);
	ret = readl_poll_timeout_atomic(vp + TAURUS_DMA_VP_BASE_ACCESS, val,
					!(val & TAURUS_DMA_VP_BASE_ACCESS_BUSY),
					1, 100000);
	if (ret) {
		dev_err(pe->ctrl->dev, "pe%u DMA VP%u BASE_ACCESS timeout\n",
			pe->id, vp_id);
		return false;
	}

	/*
	 * Taurus DMA_LSO VP_READ is hardware read-only and only resets to 0 on
	 * a global DMA_CTRL_RESET (not on per-VP disable or BASE_ACCESS).
	 * Sync VP_WRITE to the live VP_READ cursor before enabling the VP,
	 * otherwise DMA_LSO immediately fetches zeroed descriptors and wedges
	 * TX across all VPs when re-enabling a PE after power-saving stop.
	 */
	rd = readl(vp + TAURUS_DMA_VP_READ) & RTL_PE_DMA_MASK;
	writel(rd, vp + TAURUS_DMA_VP_WRITE);
	readl(vp + TAURUS_DMA_VP_WRITE);

	writel(TAURUS_DMA_VP_HEADER_A_VAL, vp + TAURUS_DMA_VP_HEADER_A);
	writel(TAURUS_DMA_VP_ENABLE_ALL, vp + TAURUS_DMA_VP_ENABLE);
	writel(readl(dma + TAURUS_DMA_SS_CTRL) | TAURUS_DMA_SS_CTRL_EN | BIT(vp_id),
	       dma + TAURUS_DMA_SS_CTRL);
	pe->dma_vp_rd_init = rd;
	pe->dma_vp_ready = true;
	return true;
}

static void rtl_pe_dma_vp_disarm_locked(struct rtl_pe_core *pe)
{
	void __iomem *dma = pe->ctrl->dma_base;
	void __iomem *vp;
	u32 vp_id = TAURUS_DMA_VP_PE(pe->id);
	u32 wr, rd;

	if (!dma || !pe->dma_vp_ready) {
		pe->dma_vp_ready = false;
		return;
	}

	pe->dma_vp_ready = false;
	vp = dma + TAURUS_DMA_VP(vp_id);
	wr = readl(vp + TAURUS_DMA_VP_WRITE) & RTL_PE_DMA_MASK;
	if (readl_poll_timeout(vp + TAURUS_DMA_VP_READ, rd,
			       (rd & RTL_PE_DMA_MASK) == wr, 50, 50000))
		dev_warn(pe->ctrl->dev,
			 "pe%u DMA VP%u drain timeout (wr=%u rd=0x%x)\n",
			 pe->id, vp_id, wr, rd);

	writel(0, vp + TAURUS_DMA_VP_ENABLE);
	writel(readl(dma + TAURUS_DMA_SS_CTRL) & ~BIT(vp_id),
	       dma + TAURUS_DMA_SS_CTRL);
}

static int rtl_pe_rx_arm_locked(struct rtl_pe_core *pe)
{
#ifdef RTL9617C_PE_HAS_QM_RX
	int ret;

	if (pe->mode != RTL_PE_MODE_OFFLOAD || !pe->mem) {
		pe->rx_ready = false;
		return 0;
	}

	if (!pe->rx_pool) {
		pe->rx_pool = dma_alloc_coherent(pe->ctrl->dev,
						 RTL_PE_RX_POOL_BYTES,
						 &pe->rx_pool_dma, GFP_KERNEL);
		if (!pe->rx_pool)
			return -ENOMEM;
		if (upper_32_bits(pe->rx_pool_dma) ||
		    !IS_ALIGNED(pe->rx_pool_dma, RTL_PE_RX_POOL_BYTES)) {
			dev_err(pe->ctrl->dev,
				"pe%u RX pool DMA %pad invalid 32-bit/1M align\n",
				pe->id, &pe->rx_pool_dma);
			dma_free_coherent(pe->ctrl->dev, RTL_PE_RX_POOL_BYTES,
					  pe->rx_pool, pe->rx_pool_dma);
			pe->rx_pool = NULL;
			pe->rx_pool_dma = 0;
			return -EINVAL;
		}
	}

	memset(pe_rx_track(pe), 0, RTL_PE_DMA_ENTRIES * sizeof(u32));
	memset(pe_epp_ring(pe), 0, RTL_PE_EPP_RING_BYTES);
	dma_wmb();

	ret = rtl9617c_ni_pe_rx_setup(pe->id, pe->rx_pool_dma,
				      RTL_PE_RX_POOL_BYTES,
				      pe->dma + RTL_PE_EPP_RING_OFF);
	if (ret) {
		dev_warn(pe->ctrl->dev,
			 "pe%u L3QM direct-RX setup deferred/failed: %d\n",
			 pe->id, ret);
		pe->rx_ready = false;
		return ret;
	}
	pe->rx_ready = true;
	return 0;
#else
	pe->rx_ready = false;
	return 0;
#endif
}

static void rtl_pe_rx_disarm_locked(struct rtl_pe_core *pe)
{
#ifdef RTL9617C_PE_HAS_QM_RX
	if (pe->rx_ready) {
		rtl9617c_ni_pe_rx_teardown(pe->id);
		pe->rx_ready = false;
	}
#else
	pe->rx_ready = false;
#endif
}

static int rtl_pe_crypto_acquire_locked(struct rtl_pe_core *pe)
{
#ifdef RTL9617C_PE_HAS_CRYPTO_HANDOVER
	struct rtl_pe_core *other = &pe->ctrl->cores[pe->id ^ 1U];
	unsigned long clk_hz = 0;
	u32 rev = 0;
	int ret;

	if (pe->crypto_owned)
		return 0;
	if (other->crypto_owned)
		return -EBUSY;

	ret = rtk_crypto_pe_acquire(&rev, &clk_hz);
	if (ret) {
		dev_warn(pe->ctrl->dev, "pe%u crypto acquire failed: %d\n",
			 pe->id, ret);
		return ret;
	}
	pe->crypto_owned = true;
	dev_info(pe->ctrl->dev,
		 "pe%u acquired HW crypto engine 0x90500000 (rev=0x%08x clk=%lu MHz)\n",
		 pe->id, rev, clk_hz / 1000000UL);
	return 0;
#else
	return -EOPNOTSUPP;
#endif
}

static void rtl_pe_crypto_release_locked(struct rtl_pe_core *pe)
{
#ifdef RTL9617C_PE_HAS_CRYPTO_HANDOVER
	if (pe->crypto_owned) {
		rtk_crypto_pe_release();
		pe->crypto_owned = false;
		dev_info(pe->ctrl->dev,
			 "pe%u released HW crypto engine back to ARM Linux\n",
			 pe->id);
	}
#else
	pe->crypto_owned = false;
#endif
}

static void rtl_pe_update_routes_locked(struct rtl_pe_ctrl *ctrl)
{
	struct rtl_pe_core *fq = NULL, *mc = NULL;
	unsigned int i;

	for (i = 0; i < RTL_PE_NUM_CORES; i++) {
		struct rtl_pe_core *pe = &ctrl->cores[i];

		if (pe->state != RTL_PE_RUNNING || !pe->dp_enabled ||
		    !pe->dma_vp_ready || pe->mode != RTL_PE_MODE_OFFLOAD)
			continue;
		if (!fq && (pe->feature_mask & RTL_PE_FEAT_FQ_CODEL))
			fq = pe;
		if (!mc && (pe->feature_mask & RTL_PE_FEAT_MCAST))
			mc = pe;
	}

	rcu_assign_pointer(g_pe_fq_core, fq);
	rcu_assign_pointer(g_pe_mcast_core, mc);
}

#ifdef RTL9617C_PE_HAS_NI_TX_HOOK
static int rtl_pe_ni_tx_hook(struct net_device *owner, struct sk_buff *skb,
			     u32 header_high, u32 header_low,
			     const u8 *prefix, unsigned int prefix_len,
			     bool oam)
{
	struct sk_buff_head free_q;
	const struct ethhdr *eth;
	struct rtl_pe_core *pe;
	struct rtl_pe_shm *shm;
	struct rtl_pe_tx_desc *tx_ring;
	u32 *free_ring;
	u32 ldpid = (header_low >> 3) & 0x3fU;
	u32 low_val;
	unsigned int pad_len, wire_len;
	unsigned long flags;
	bool is_mcast, is_wan;
	u64 header_a;
	u16 feat_id, slot_id;
	u8 *buf;

	(void)owner;

	if (unlikely(!skb || skb_is_gso(skb) || skb_has_frag_list(skb) ||
		     skb->ip_summed == CHECKSUM_PARTIAL ||
		     prefix_len > 64U || ldpid == TAURUS_NI_HDR_OAM_LDPID ||
		     skb->protocol == htons(ETH_P_SLOW) ||
		     skb->len < ETH_HLEN || skb_headlen(skb) < ETH_HLEN))
		return -ENOENT;

	pad_len = max_t(unsigned int, skb->len, 60U);
	wire_len = pad_len + prefix_len;
	if (unlikely(wire_len + RTL_PE_DMA_HDR_LEN > RTL_PE_SLOT_SIZE))
		return -ENOENT;

	eth = (const struct ethhdr *)skb->data;
	is_mcast = is_multicast_ether_addr(eth->h_dest);
	is_wan = (prefix_len > 0U) || (ldpid >= 32U);
	if (is_mcast) {
		pe = rcu_dereference(g_pe_mcast_core);
		feat_id = RTL_PE_FEAT_MCAST_BIT;
	} else {
		pe = rcu_dereference(g_pe_fq_core);
		feat_id = RTL_PE_FEAT_FQ_CODEL_BIT;
	}
	if (!pe)
		return -ENOENT;

	__skb_queue_head_init(&free_q);
	spin_lock_irqsave(&pe->dp_lock, flags);
	shm = pe_shm(pe);
	tx_ring = pe_tx_ring(pe);
	free_ring = pe_free_ring(pe);
	if (unlikely(!READ_ONCE(pe->dp_enabled) || !shm || !tx_ring || !free_ring || !pe->pool)) {
		spin_unlock_irqrestore(&pe->dp_lock, flags);
		return -ENOENT;
	}

	rtl_pe_reclaim_free_locked(pe, &free_q);

	if (unlikely(!pe->free_cnt ||
		     (u32)(pe->tx_prod - READ_ONCE(shm->tx_cons)) >= RTL_PE_TX_RING_SIZE)) {
		pe->dp_tx_bypass++;
		spin_unlock_irqrestore(&pe->dp_lock, flags);
		rtl_pe_drain_skb_list(&free_q, false);
		return -ENOENT;
	}

	slot_id = pe->free_stack[--pe->free_cnt];
	pe->slot_skb[slot_id] = skb;
	buf = (u8 *)pe->pool + ((size_t)slot_id * RTL_PE_SLOT_SIZE);

	low_val = header_low;
	if (!(low_val & TAURUS_NI_HDR_PKT_SIZE_MASK))
		low_val |= (wire_len & 0x3fffU) << 15;
	header_a = ((u64)low_val << 32) | header_high;

	put_unaligned_le32(0, buf + 0);
	put_unaligned_le32(wire_len & 0xffffU, buf + 4);
	put_unaligned_le64(header_a, buf + 8);
	if (prefix_len)
		memcpy(buf + RTL_PE_DMA_HDR_LEN, prefix, prefix_len);
	if (unlikely(skb_copy_bits(skb, 0,
				   buf + RTL_PE_DMA_HDR_LEN + prefix_len,
				   skb->len))) {
		pe->slot_skb[slot_id] = NULL;
		pe->free_stack[pe->free_cnt++] = slot_id;
		pe->dp_tx_bypass++;
		spin_unlock_irqrestore(&pe->dp_lock, flags);
		rtl_pe_drain_skb_list(&free_q, false);
		return -ENOENT;
	}
	if (unlikely(pad_len > skb->len))
		memset(buf + RTL_PE_DMA_HDR_LEN + prefix_len + skb->len, 0,
		       pad_len - skb->len);

	{
		struct rtl_pe_tx_desc *td = &tx_ring[pe->tx_prod & RTL_PE_TX_RING_MASK];

		td->slot_id = slot_id;
		td->wire_len = wire_len;
		td->hdr_low = low_val;
		td->hdr_high = header_high;
		td->desc_ctrl = (oam ? TAURUS_DMA_DESC_CTRL_OAM : TAURUS_DMA_DESC_CTRL) |
				((wire_len + RTL_PE_DMA_HDR_LEN) << 8);
		td->feat_id = feat_id;
		td->prefix_len = (u16)prefix_len;
		td->flow_hint = skb_get_hash(skb);
		td->flags = (oam ? RTL_PE_TX_FLAG_OAM : 0U) |
			    (is_mcast ? RTL_PE_TX_FLAG_MCAST : 0U) |
			    (is_wan ? RTL_PE_TX_FLAG_WAN : 0U);
	}

	dma_wmb();
	pe->tx_prod++;
	WRITE_ONCE(shm->tx_prod, pe->tx_prod);
	dma_wmb();
	pe->dp_tx_enq++;

	if (!pe->dp_timer_armed) {
		pe->dp_timer_armed = true;
		hrtimer_start(&pe->dp_reclaim_timer, ns_to_ktime(1500000ULL),
			      HRTIMER_MODE_REL_SOFT);
	}
	spin_unlock_irqrestore(&pe->dp_lock, flags);

	rtl_pe_drain_skb_list(&free_q, false);
	return 0;
}

static void rtl_pe_hw_stop_locked(struct rtl_pe_core *pe, bool power_down_clk);
static int rtl_pe_table_quiesce_begin_locked(struct rtl_pe_core *pe);
static int rtl_pe_table_quiesce_end_locked(struct rtl_pe_core *pe);

static int rtl_pe_push_dp_reset_locked(struct rtl_pe_core *pe)
{
	struct rtl_pe_shm *shm = pe_shm(pe);
	u32 seq, ack;
	int qret;

	if (pe->state != RTL_PE_RUNNING || !shm)
		return 0;

	WRITE_ONCE(pe->dp_enabled, false);
	rtl_pe_update_routes_locked(pe->ctrl);
	synchronize_rcu();
	hrtimer_cancel(&pe->dp_reclaim_timer);

	/* Pause PE before zeroing pe_dma_ring() and re-arming the DMA VP so the
	 * firmware cannot commit descriptors against zeroed entries. On release,
	 * PE restarts its main loop and consumes dp_seq before touching DMA. */
	qret = rtl_pe_table_quiesce_begin_locked(pe);
	if (qret)
		return qret;

	rtl_pe_dp_reset_host_rings(pe);
	rtl_pe_dma_vp_arm_locked(pe);
	if (!pe->rx_ready && pe->rx_pool && pe->mode == RTL_PE_MODE_OFFLOAD)
		rtl_pe_rx_arm_locked(pe);

	seq = ++pe->dp_seq;
	WRITE_ONCE(shm->dma_vp_id, pe->dma_vp_id);
	WRITE_ONCE(shm->dma_vp_ready, pe->dma_vp_ready ? 1U : 0U);
	WRITE_ONCE(shm->pool_dma, lower_32_bits(pe->pool_dma));
	WRITE_ONCE(shm->pool_slots, pe->pool ? RTL_PE_POOL_SLOTS : 0U);
	WRITE_ONCE(shm->rx_pool_dma, lower_32_bits(pe->rx_pool_dma));
	WRITE_ONCE(shm->rx_ready, pe->rx_ready ? 1U : 0U);
	WRITE_ONCE(shm->direct_rx_ldpid, pe->direct_rx_ldpid);
	dma_wmb();
	WRITE_ONCE(shm->dp_seq, seq);
	dma_wmb();

	qret = rtl_pe_table_quiesce_end_locked(pe);
	if (qret || pe->state != RTL_PE_RUNNING)
		return qret ? qret : -ETIMEDOUT;

	if (read_poll_timeout(READ_ONCE, ack, ack == seq, 100, 50000, false,
			      shm->dp_ack_seq)) {
		dev_err(pe->ctrl->dev,
			"pe%u dp_seq ack timeout (%u); halting PE to prevent stale ring DMA\n",
			pe->id, seq);
		pe->state = RTL_PE_FAULT;
		rtl_pe_hw_stop_locked(pe, true);
		return -ETIMEDOUT;
	}

	if (pe->dma_vp_ready && pe->mode == RTL_PE_MODE_OFFLOAD)
		WRITE_ONCE(pe->dp_enabled, true);
	rtl_pe_update_routes_locked(pe->ctrl);
	return 0;
}

static void rtl_pe_dma_reset_work_fn(struct work_struct *work)
{
	struct rtl_pe_ctrl *ctrl = container_of(work, struct rtl_pe_ctrl,
						dma_reset_work);
	unsigned int i;

	mutex_lock(&ctrl->lock);
	for (i = 0; i < RTL_PE_NUM_CORES; i++) {
		struct rtl_pe_core *pe = &ctrl->cores[i];

		if (pe->state == RTL_PE_RUNNING && pe->mode == RTL_PE_MODE_OFFLOAD)
			rtl_pe_push_dp_reset_locked(pe);
	}
	mutex_unlock(&ctrl->lock);
}

static void rtl_pe_on_dma_reset(void)
{
	struct rtl_pe_ctrl *ctrl = READ_ONCE(g_pe_ctrl);

	if (ctrl)
		schedule_work(&ctrl->dma_reset_work);
}

static inline int rtl_pe_attach_ni_hook(struct device *dev)
{
	int ret = rtl9617c_ni_register_tx_hook(rtl_pe_ni_tx_hook,
					       rtl_pe_on_dma_reset);

	if (ret)
		dev_err(dev, "failed to register NI TX hook: %d\n", ret);
	return ret;
}

static inline void rtl_pe_detach_ni_hook(void)
{
	rtl9617c_ni_unregister_tx_hook(rtl_pe_ni_tx_hook);
}
#else
static inline int rtl_pe_attach_ni_hook(struct device *dev)
{
	dev_warn(dev, "NI TX hook unavailable in kernel tree; PE datapath TX offload inactive\n");
	return 0;
}

static inline void rtl_pe_detach_ni_hook(void) { }
#endif

static void rtl_pe_zero_crypto_dma_locked(struct rtl_pe_core *pe)
{
	if (pe->mem) {
		memzero_explicit(pe_ipsec_sas(pe), sizeof(pe->ipsec_sas));
		memzero_explicit((u8 *)pe->mem + RTL_PE_CRYPTO_SCRATCH_OFF, 2048);
		memzero_explicit((u8 *)pe->mem + RTL_PE_CRYPTO_TMP_OFF, 2048);
		dma_wmb();
	}
	if (pe->rx_pool) {
		memzero_explicit(pe->rx_pool, RTL_PE_RX_POOL_BYTES);
		dma_wmb();
	}
}

static void rtl_pe_enc_sa_digest(struct rtl_pe_ctrl *ctrl,
				 const struct rtl_pe_ipsec_sa *sa,
				 struct rtl_pe_enc_fp *out)
{
	u8 buf[4 + sizeof(sa->key) + sizeof(sa->salt)];
	u32 klen = min_t(u32, sa->keylen, sizeof(sa->key));

	memset(buf, 0, sizeof(buf));
	put_unaligned_le32(klen, buf);
	memcpy(buf + 4, sa->key, klen);
	memcpy(buf + 4 + sizeof(sa->key), sa->salt, sizeof(sa->salt));
	out->h0 = siphash(buf, sizeof(buf), &ctrl->enc_fp_key0);
	out->h1 = siphash(buf, sizeof(buf), &ctrl->enc_fp_key1);
	memzero_explicit(buf, sizeof(buf));
}

static bool rtl_pe_enc_sa_seen_locked(struct rtl_pe_ctrl *ctrl,
				      const struct rtl_pe_ipsec_sa *sa)
{
	struct rtl_pe_enc_fp fp;
	unsigned int i, limit = min_t(unsigned int, ctrl->enc_hist_count,
				      RTL_PE_ENC_HIST_MAX);

	rtl_pe_enc_sa_digest(ctrl, sa, &fp);
	for (i = 0; i < limit; i++) {
		if (ctrl->enc_hist[i].h0 == fp.h0 &&
		    ctrl->enc_hist[i].h1 == fp.h1)
			return true;
	}
	return false;
}

static void rtl_pe_enc_sa_record_locked(struct rtl_pe_ctrl *ctrl,
					const struct rtl_pe_ipsec_sa *sa)
{
	struct rtl_pe_enc_fp fp;

	rtl_pe_enc_sa_digest(ctrl, sa, &fp);
	ctrl->enc_hist[ctrl->enc_hist_next] = fp;
	ctrl->enc_hist_next = (ctrl->enc_hist_next + 1U) % RTL_PE_ENC_HIST_MAX;
	if (ctrl->enc_hist_count < RTL_PE_ENC_HIST_MAX)
		ctrl->enc_hist_count++;
}

static int rtl_pe_table_quiesce_begin_locked(struct rtl_pe_core *pe)
{
	struct rtl_pe_shm *shm = pe_shm(pe);
	u32 ack = 0;
	int ret;

	if (pe->state != RTL_PE_RUNNING || !shm)
		return 0;

	WRITE_ONCE(shm->tbl_quiesce_req, 1U);
	dma_wmb();
	ret = read_poll_timeout(READ_ONCE, ack, ack != 0U, 50, 50000, false,
				shm->tbl_quiesce_ack);
	if (ret) {
		dev_err(pe->ctrl->dev,
			"pe%u table quiesce timeout; halting PE to prevent live DMA tearing\n",
			pe->id);
		pe->state = RTL_PE_FAULT;
		rtl_pe_hw_stop_locked(pe, true);
		return -ETIMEDOUT;
	}
	dma_rmb();
	return 0;
}

static int rtl_pe_table_quiesce_end_locked(struct rtl_pe_core *pe)
{
	struct rtl_pe_shm *shm = pe_shm(pe);
	u32 ack = 0;

	if (pe->state != RTL_PE_RUNNING || !shm)
		return 0;

	dma_wmb();
	WRITE_ONCE(shm->tbl_quiesce_req, 0U);
	dma_wmb();
	if (read_poll_timeout(READ_ONCE, ack, ack == 0U, 50, 50000, false,
			      shm->tbl_quiesce_ack)) {
		dev_err(pe->ctrl->dev,
			"pe%u table quiesce release ack timeout; halting PE to prevent stale ack\n",
			pe->id);
		pe->state = RTL_PE_FAULT;
		rtl_pe_hw_stop_locked(pe, true);
		return -ETIMEDOUT;
	}
	return 0;
}

static void rtl_pe_ipsec_on_stop_locked(struct rtl_pe_core *pe, bool clean_stop)
{
	struct rtl_pe_ipsec_sa *hw = pe_ipsec_sas(pe);
	unsigned int i;

	if (hw)
		dma_rmb();

	for (i = 0; i < RTL_PE_IPSEC_SA_MAX; i++) {
		struct rtl_pe_ipsec_sa *sa = &pe->ipsec_sas[i];

		if (!(sa->flags & RTL_PE_SA_F_ACTIVE)) {
			memzero_explicit(sa, sizeof(*sa));
			continue;
		}

		if (sa->flags & RTL_PE_SA_F_ENCRYPT) {
			/*
			 * Never replay an AES-GCM encrypt SA across a PE stop/restart:
			 * reusing the same (key, salt) with a reset/stale sequence
			 * number causes catastrophic GCM nonce reuse.
			 */
			dev_warn(pe->ctrl->dev,
				 "pe%u: invalidated IPsec encrypt SA[%u] (spi=0x%08x) on PE stop to prevent AES-GCM nonce reuse; rekey required\n",
				 pe->id, i, sa->spi);
			memzero_explicit(sa, sizeof(*sa));
		} else if (clean_stop && hw) {
			/* Preserve monotonic anti-replay window across clean stop/restart */
			sa->seq = READ_ONCE(hw[i].seq);
			sa->packets = READ_ONCE(hw[i].packets);
			sa->replay_hi = READ_ONCE(hw[i].replay_hi);
			sa->replay_win_lo = READ_ONCE(hw[i].replay_win_lo);
			sa->replay_win_hi = READ_ONCE(hw[i].replay_win_hi);
		} else {
			/* Unclean stop / PE fault: fail closed so anti-replay never rewinds */
			dev_warn(pe->ctrl->dev,
				 "pe%u: invalidated IPsec decrypt SA[%u] (spi=0x%08x) after PE fault/unclean stop\n",
				 pe->id, i, sa->spi);
			memzero_explicit(sa, sizeof(*sa));
		}
	}

	if (hw) {
		memzero_explicit(hw, sizeof(pe->ipsec_sas));
		dma_wmb();
	}
}

static void rtl_pe_hw_stop_locked(struct rtl_pe_core *pe, bool power_down_clk)
{
	struct rtl_pe_shm *shm = pe_shm(pe);
	bool was_configured = pe->configured;
	bool clean_stop = false;
	u32 ack = 0;

	WRITE_ONCE(pe->dp_enabled, false);
	rtl_pe_update_routes_locked(pe->ctrl);
	synchronize_rcu();
	hrtimer_cancel(&pe->dp_reclaim_timer);

	if (pe->state == RTL_PE_RUNNING && shm) {
		shm->stop_req = 1;
		dma_wmb();
		if (read_poll_timeout(READ_ONCE, ack, ack != 0, 100, 50000, false,
				      shm->stopped_ack) == 0 && ack != 0)
			clean_stop = true;
	}

	rtl_pe_dma_vp_disarm_locked(pe);
	rtl_pe_dp_reset_host_rings(pe);

	if (pe->configured) {
		rtl_pe_set_reset(pe, TAURUS_RST_PE_BIT(pe->id) | TAURUS_RST_RCPU_BIT(pe->id));
		writel(readl(pe->sram) | TAURUS_SRAM_ISO_BIT, pe->sram);
		readl(pe->sram);
		udelay(1000);
		pe->configured = false;
	}

	if (was_configured)
		rtl_pe_ipsec_on_stop_locked(pe, clean_stop && pe->state != RTL_PE_FAULT);
	rtl_pe_zero_crypto_dma_locked(pe);

	rtl_pe_rx_disarm_locked(pe);
	rtl_pe_crypto_release_locked(pe);

	if (power_down_clk && pe->hw_saved)
		rtl_pe_set_clk_pd(pe, true);

	if (pe->state != RTL_PE_FAULT)
		pe->state = RTL_PE_STOPPED;
	pe->hb_stalls = 0;
}

static void rtl_pe_hw_restore_locked(struct rtl_pe_core *pe)
{
	unsigned int idx, i;

	rtl_pe_hw_stop_locked(pe, false);
	if (!pe->hw_saved)
		return;

	rtl_pe_set_clk_pd(pe, false);
	udelay(20);

	for (idx = 0; idx < 8; idx++) {
		for (i = 0; i < 7; i++)
			writel(pe->atu_entries[idx][i], pe->atu + 4 + i * 4);
		rtl_pe_atu_cmd(pe, (pe->atu_staging[0] & 0xff) | (idx << 24) | BIT(31));
	}
	for (i = 1; i < 8; i++)
		writel(pe->atu_staging[i], pe->atu + i * 4);
	writel(pe->atu_staging[0] & ~(BIT(30) | BIT(31)), pe->atu);

	writel(pe->sram_saved, pe->sram);
	rtl_pe_set_reset(pe, pe->reset_saved);

	/* Restore original clock power-down bit */
	rtl_pe_set_clk_pd(pe, !!(pe->glb_saved & TAURUS_CFG_PD_OFFLOAD(pe->id)));
	pe->hw_saved = false;
}

static bool rtl_pe_fw_name_valid(const char *name)
{
	if (!name || !name[0] || strlen(name) >= 90)
		return false;
	if (name[0] == '/' || strstr(name, ".."))
		return false;
	return true;
}

static int rtl_pe_start_locked(struct rtl_pe_core *pe)
{
	static const u32 atu_in[8]      = { 0x1fc0, 0x1000, 0x1100, 0x1200, 0x1300, 0x0fc0, 0x1400, 0x1500 };
	static const u32 atu_out_wfo[8] = { 0, 0xf430, 0xa040, 0xb040, 0xf700, 0, 0, 0 };
	const struct firmware *fw = NULL;
	struct rtl_pe_shm *shm;
	u32 mbox_va, pe_hz, peaxi_hz, magic, w0, w1, e0, e1, atu_en;
	unsigned int idx, i, atu_cnt;
	int ret;

	if (pe->state == RTL_PE_RUNNING)
		return 0;

	if (!rtl_pe_fw_name_valid(pe->fw_name))
		return -EINVAL;

	ret = rtl_pe_hw_save_once(pe);
	if (ret)
		return ret;

	if (!pe->mem) {
		pe->mem = dma_alloc_coherent(pe->ctrl->dev, RTL_PE_MEM_SIZE,
					     &pe->dma, GFP_KERNEL);
		if (!pe->mem)
			return -ENOMEM;
		if (upper_32_bits(pe->dma) || !IS_ALIGNED(pe->dma, RTL_PE_MEM_SIZE)) {
			dev_err(pe->ctrl->dev, "pe%u DMA %pad invalid 32-bit/128K align\n",
				pe->id, &pe->dma);
			dma_free_coherent(pe->ctrl->dev, RTL_PE_MEM_SIZE,
					  pe->mem, pe->dma);
			pe->mem = NULL;
			return -EINVAL;
		}
	}

	if (pe->mode == RTL_PE_MODE_WIFI_WFO &&
	    (u64)pe->dma + RTL_PE_MEM_SIZE > 0x20000000ULL) {
		dev_err(pe->ctrl->dev, "pe%u WFO DMA %pad exceeds 512M kseg1\n",
			pe->id, &pe->dma);
		return -EINVAL;
	}

	if (pe->mode != RTL_PE_MODE_WIFI_WFO && !pe->pool) {
		pe->pool = dma_alloc_coherent(pe->ctrl->dev, RTL_PE_POOL_BYTES,
					      &pe->pool_dma, GFP_KERNEL);
		if (!pe->pool)
			return -ENOMEM;
		if (upper_32_bits(pe->pool_dma) || !IS_ALIGNED(pe->pool_dma, RTL_PE_POOL_BYTES)) {
			dev_err(pe->ctrl->dev, "pe%u pool DMA %pad invalid align\n",
				pe->id, &pe->pool_dma);
			dma_free_coherent(pe->ctrl->dev, RTL_PE_POOL_BYTES,
					  pe->pool, pe->pool_dma);
			pe->pool = NULL;
			return -EINVAL;
		}
	}

	/* Acquire exclusive HW crypto engine if IPsec feature is requested */
	if (pe->mode != RTL_PE_MODE_WIFI_WFO &&
	    (pe->feature_mask & RTL_PE_FEAT_IPSEC)) {
		ret = rtl_pe_crypto_acquire_locked(pe);
		if (ret && ret != -EOPNOTSUPP)
			return ret;
	}

	ret = request_firmware(&fw, pe->fw_name, pe->ctrl->dev);
	if (ret) {
		dev_err(pe->ctrl->dev, "pe%u firmware '%s' load failed: %d\n",
			pe->id, pe->fw_name, ret);
		rtl_pe_crypto_release_locked(pe);
		return ret;
	}
	if (fw->size < 0x404 || fw->size > RTL_PE_IMEM_MAX) {
		dev_err(pe->ctrl->dev, "pe%u firmware size %zu invalid (0x404..0x%x)\n",
			pe->id, fw->size, RTL_PE_IMEM_MAX);
		release_firmware(fw);
		rtl_pe_crypto_release_locked(pe);
		return -EINVAL;
	}

	/* Hold reset + isolate SRAM + ungate PE clock + exit PE SRAM BIST */
	rtl_pe_set_clk_pd(pe, false);
	rtl_pe_set_reset(pe, TAURUS_RST_PE_BIT(pe->id) | TAURUS_RST_RCPU_BIT(pe->id));
	writel(readl(pe->sram) | TAURUS_SRAM_ISO_BIT, pe->sram);
	readl(pe->sram);
	udelay(1000);

	/* Ensure PE runs on independent FPLL (800 MHz) instead of sharing CPLL */
	rtl_pe_ensure_fpll_clk(pe);

	rtl_pe_glb_rmw(pe->ctrl, TAURUS_GLB_BIST_OFF, TAURUS_BIST_PE_SRAM_BIT, 0);

	/* Prepare coherent memory: zero full 128 KiB, copy IMEM firmware & shadow tables */
	memset(pe->mem, 0, RTL_PE_MEM_SIZE);
	memcpy(pe->mem, fw->data, fw->size);
	release_firmware(fw);
	memcpy(pe_ipsec_sas(pe), pe->ipsec_sas, sizeof(pe->ipsec_sas));
	memcpy(pe_srv6_rules(pe), pe->srv6_rules, sizeof(pe->srv6_rules));
	memcpy(pe_m2u_rules(pe), pe->m2u_rules, sizeof(pe->m2u_rules));

	/*
	 * Patch the 4 mailbox immediate instructions (lui/ori $a0 at 0x00/0x04
	 * and lui/ori $t0 at 0x380/0x384) with uncached kseg1 mailbox VA.
	 * Offload mode uses ATU[3] (0xb2000000) so PE works anywhere in 0..1 GiB DRAM.
	 */
	if (pe->mode == RTL_PE_MODE_WIFI_WFO)
		mbox_va = (u32)(pe->dma + RTL_PE_MAILBOX_OFF) | 0xa0000000U;
	else
		mbox_va = 0xb2000000U | ((u32)(pe->dma + RTL_PE_MAILBOX_OFF) & 0xfffffU);

	w0 = get_unaligned_le32((u8 *)pe->mem + 0x000) & 0xffff0000U;
	w1 = get_unaligned_le32((u8 *)pe->mem + 0x004) & 0xffff0000U;
	e0 = get_unaligned_le32((u8 *)pe->mem + 0x380) & 0xffff0000U;
	e1 = get_unaligned_le32((u8 *)pe->mem + 0x384) & 0xffff0000U;
	put_unaligned_le32(w0 | (mbox_va >> 16), (u8 *)pe->mem + 0x000);
	put_unaligned_le32(w1 | (mbox_va & 0xffffU), (u8 *)pe->mem + 0x004);
	put_unaligned_le32(e0 | (mbox_va >> 16), (u8 *)pe->mem + 0x380);
	put_unaligned_le32(e1 | (mbox_va & 0xffffU), (u8 *)pe->mem + 0x384);

	rtl_pe_dp_reset_host_rings(pe);
	if (pe->mode != RTL_PE_MODE_WIFI_WFO) {
		rtl_pe_dma_vp_arm_locked(pe);
		(void)rtl_pe_rx_arm_locked(pe);
	} else {
		pe->dma_vp_id = 0xffU;
		pe->dma_vp_ready = false;
		pe->rx_ready = false;
	}

	rtl_pe_read_clks(pe->ctrl, &pe_hz, &peaxi_hz);
	shm = pe_shm(pe);
	shm->core_id = pe->id;
	shm->pe_clk_hz = pe_hz;
	shm->feature_mask = pe->feature_mask;
	shm->mode = pe->mode ? pe->mode : RTL_PE_MODE_OFFLOAD;
	shm->cmd_seq = ++pe->cmd_seq;
	shm->dp_seq = ++pe->dp_seq;
	shm->stop_req = 0;
	shm->tbl_quiesce_req = 0;
	shm->tbl_quiesce_ack = 0;
	shm->pe_dma = lower_32_bits(pe->dma);
	shm->dma_vp_id = pe->dma_vp_id;
	shm->dma_vp_ready = pe->dma_vp_ready ? 1U : 0U;
	shm->pool_dma = lower_32_bits(pe->pool_dma);
	shm->pool_slots = pe->pool ? RTL_PE_POOL_SLOTS : 0U;
	shm->fq_rate_kbps = pe->fq_rate_kbps;
	shm->fq_target_us = pe->fq_target_us;
	shm->fq_interval_us = pe->fq_interval_us;
	shm->fq_quantum = pe->fq_quantum;
	shm->fq_limit = pe->fq_limit;
	shm->fq_ecn = pe->fq_ecn;
	shm->mcast_rate_kbps = pe->mcast_rate_kbps;
	shm->rx_pool_dma = lower_32_bits(pe->rx_pool_dma);
	shm->rx_ready = pe->rx_ready ? 1U : 0U;
	shm->direct_rx_ldpid = pe->direct_rx_ldpid;
	shm->crypto_armed = pe->crypto_owned ? 1U : 0U;
	dma_wmb();

	/* Program ATU translation windows (6 for WFO, 8 for Offload: +RX pool & Crypto) */
	atu_cnt = (pe->mode == RTL_PE_MODE_WIFI_WFO) ? 6U : 8U;
	atu_en = (pe->mode == RTL_PE_MODE_WIFI_WFO) ? 0x3fU :
		 (pe->rx_pool ? 0xffU : 0xbfU);
	for (idx = 0; idx < atu_cnt; idx++) {
		bool is_code = (idx == 0 || idx == 5);
		u32 mask = (is_code || idx == 7) ? 0xffffU : 0xfff0U;
		u32 out;

		if (is_code)
			out = (u32)pe->dma >> 16;
		else if (pe->mode != RTL_PE_MODE_WIFI_WFO && idx == 2)
			out = ((u32)pe->pool_dma >> 16) & 0xfff0U;
		else if (pe->mode != RTL_PE_MODE_WIFI_WFO && idx == 3)
			out = ((u32)pe->dma >> 16) & 0xfff0U;
		else if (idx == 6)
			out = pe->rx_pool ? (((u32)pe->rx_pool_dma >> 16) & 0xfff0U) : 0U;
		else if (idx == 7)
			out = 0x9050U;
		else
			out = atu_out_wfo[idx];

		writel(atu_in[idx], pe->atu + 4);
		writel(mask, pe->atu + 8);
		writel(out, pe->atu + 12);
		for (i = 3; i < 7; i++)
			writel(pe->atu_entries[0][i], pe->atu + 4 + i * 4);
		ret = rtl_pe_atu_cmd(pe, (pe->atu_staging[0] & 0xff) | atu_en |
				     (idx << 24) | BIT(31));
		if (ret) {
			dev_err(pe->ctrl->dev, "pe%u ATU[%u] write timeout\n", pe->id, idx);
			rtl_pe_zero_crypto_dma_locked(pe);
			rtl_pe_dma_vp_disarm_locked(pe);
			rtl_pe_rx_disarm_locked(pe);
			rtl_pe_crypto_release_locked(pe);
			rtl_pe_set_clk_pd(pe, true);
			return ret;
		}
	}

	pe->configured = true;

	/* Release SRAM isolation -> PE wrapper reset -> RCPU reset */
	writel(readl(pe->sram) & ~TAURUS_SRAM_ISO_BIT, pe->sram);
	readl(pe->sram);
	rtl_pe_set_reset(pe, TAURUS_RST_RCPU_BIT(pe->id));
	udelay(1000);
	rtl_pe_set_reset(pe, 0);

	/* Wait up to 150 ms for PE magic handshake */
	ret = read_poll_timeout(READ_ONCE, magic, magic == RTL_PE_SHM_MAGIC,
				100, 150000, false, shm->magic);
	if (ret) {
		pe->last_exc_cause = READ_ONCE(shm->exc_cause);
		pe->last_exc_epc = READ_ONCE(shm->exc_epc);
		dev_err(pe->ctrl->dev,
			"pe%u boot timeout (magic=0x%08x state=%u cause=0x%08x epc=0x%08x cctl=0x%08x/0x%08x)\n",
			pe->id, magic, READ_ONCE(shm->state),
			pe->last_exc_cause, pe->last_exc_epc,
			READ_ONCE(shm->cp0_cctl_init), READ_ONCE(shm->cp0_cctl_run));
		pe->state = RTL_PE_FAULT;
		rtl_pe_hw_stop_locked(pe, true);
		return -ETIMEDOUT;
	}

	pe->state = RTL_PE_RUNNING;
	pe->last_hb = READ_ONCE(shm->heartbeat);
	pe->hb_stalls = 0;
	pe->last_exc_cause = 0;
	pe->last_exc_epc = 0;
	if (pe->dma_vp_ready && pe->mode == RTL_PE_MODE_OFFLOAD)
		WRITE_ONCE(pe->dp_enabled, true);
	rtl_pe_update_routes_locked(pe->ctrl);

	dev_info(pe->ctrl->dev,
		 "pe%u online: fw=%s prid=0x%08x clk=%u MHz axi=%u MHz dma=%pad pool=%pad rx=%pad(%s) vp=%u(%s,rd=%u) crypto=%u mask=0x%x\n",
		 pe->id, pe->fw_name, READ_ONCE(shm->cp0_prid),
		 pe_hz / 1000000U, peaxi_hz / 1000000U, &pe->dma, &pe->pool_dma,
		 &pe->rx_pool_dma, pe->rx_ready ? "ready" : "off",
		 pe->dma_vp_id, pe->dma_vp_ready ? "ready" : "wait-ni",
		 pe->dma_vp_rd_init, pe->crypto_owned ? 1U : 0U, pe->feature_mask);

	schedule_delayed_work(&pe->ctrl->wdt_work,
			      msecs_to_jiffies(RTL_PE_WDT_INTERVAL_MS));
	return 0;
}

static int rtl_pe_push_config_locked(struct rtl_pe_core *pe)
{
	struct rtl_pe_shm *shm = pe_shm(pe);
	u32 seq, ack;
	int ret;

	if (pe->state != RTL_PE_RUNNING || !shm)
		return 0;

	seq = ++pe->cmd_seq;
	shm->feature_mask = pe->feature_mask;
	shm->mode = pe->mode;
	shm->fq_rate_kbps = pe->fq_rate_kbps;
	shm->fq_target_us = pe->fq_target_us;
	shm->fq_interval_us = pe->fq_interval_us;
	shm->fq_quantum = pe->fq_quantum;
	shm->fq_limit = pe->fq_limit;
	shm->fq_ecn = pe->fq_ecn;
	shm->mcast_rate_kbps = pe->mcast_rate_kbps;
	shm->direct_rx_ldpid = pe->direct_rx_ldpid;
	shm->crypto_armed = (pe->crypto_owned &&
			     (pe->feature_mask & RTL_PE_FEAT_IPSEC)) ? 1U : 0U;
	shm->rx_ready = pe->rx_ready ? 1U : 0U;
	dma_wmb();
	shm->cmd_seq = seq;
	dma_wmb();

	ret = read_poll_timeout(READ_ONCE, ack, ack == seq, 100, 50000, false,
				shm->ack_seq);
	rtl_pe_update_routes_locked(pe->ctrl);
	return ret;
}

static void rtl_pe_wdt_fn(struct work_struct *work)
{
	struct rtl_pe_ctrl *ctrl = container_of(to_delayed_work(work),
						struct rtl_pe_ctrl, wdt_work);
	bool any_running = false;
	unsigned int i;

	mutex_lock(&ctrl->lock);
	for (i = 0; i < RTL_PE_NUM_CORES; i++) {
		struct rtl_pe_core *pe = &ctrl->cores[i];
		struct rtl_pe_shm *shm = pe_shm(pe);
		u32 hb, st;

		if (pe->state != RTL_PE_RUNNING || !shm)
			continue;

		st = READ_ONCE(shm->state);
		hb = READ_ONCE(shm->heartbeat);
		if (st == 3) {
			pe->last_exc_cause = READ_ONCE(shm->exc_cause);
			pe->last_exc_epc = READ_ONCE(shm->exc_epc);
			dev_err(ctrl->dev, "pe%u fault exception cause=0x%08x epc=0x%08x, stopping\n",
				pe->id, pe->last_exc_cause, pe->last_exc_epc);
			pe->state = RTL_PE_FAULT;
			rtl_pe_hw_stop_locked(pe, true);
			continue;
		}
		if (hb == pe->last_hb) {
			if (++pe->hb_stalls >= RTL_PE_WDT_STALL_LIMIT) {
				dev_err(ctrl->dev, "pe%u heartbeat stalled at %u, stopping\n",
					pe->id, hb);
				pe->state = RTL_PE_FAULT;
				rtl_pe_hw_stop_locked(pe, true);
				continue;
			}
		} else {
			pe->last_hb = hb;
			pe->hb_stalls = 0;
		}
		any_running = true;
	}
	mutex_unlock(&ctrl->lock);

	if (any_running)
		schedule_delayed_work(&ctrl->wdt_work,
				      msecs_to_jiffies(RTL_PE_WDT_INTERVAL_MS));
}

/* ===================== Sysfs Interface ===================== */

struct pe_core_attr {
	struct attribute attr;
	ssize_t (*show)(struct rtl_pe_core *pe, char *buf);
	ssize_t (*store)(struct rtl_pe_core *pe, const char *buf, size_t count);
};

static ssize_t pe_core_attr_show(struct kobject *kobj, struct attribute *attr, char *buf)
{
	struct rtl_pe_kobj *pk = container_of(kobj, struct rtl_pe_kobj, kobj);
	struct rtl_pe_core *pe = READ_ONCE(pk->pe);
	struct pe_core_attr *pa = container_of(attr, struct pe_core_attr, attr);

	if (!pe)
		return -ENODEV;
	if (!pa->show)
		return -EIO;
	return pa->show(pe, buf);
}

static ssize_t pe_core_attr_store(struct kobject *kobj, struct attribute *attr,
				  const char *buf, size_t count)
{
	struct rtl_pe_kobj *pk = container_of(kobj, struct rtl_pe_kobj, kobj);
	struct rtl_pe_core *pe = READ_ONCE(pk->pe);
	struct pe_core_attr *pa = container_of(attr, struct pe_core_attr, attr);

	if (!pe)
		return -ENODEV;
	if (!pa->store)
		return -EIO;
	return pa->store(pe, buf, count);
}

static const struct sysfs_ops pe_core_sysfs_ops = {
	.show = pe_core_attr_show,
	.store = pe_core_attr_store,
};

static const char *rtl_pe_state_name(enum rtl_pe_state st)
{
	switch (st) {
	case RTL_PE_RUNNING: return "running";
	case RTL_PE_FAULT:   return "fault";
	default:             return "stopped";
	}
}

static const char *rtl_pe_mode_name(u32 mode)
{
	switch (mode) {
	case RTL_PE_MODE_OFFLOAD:  return "offload";
	case RTL_PE_MODE_WIFI_WFO: return "wifi_wfo";
	default:                   return "off";
	}
}

static ssize_t state_show(struct rtl_pe_core *pe, char *buf)
{
	ssize_t n;

	mutex_lock(&pe->ctrl->lock);
	n = sysfs_emit(buf, "%s\n", rtl_pe_state_name(pe->state));
	mutex_unlock(&pe->ctrl->lock);
	return n;
}

static ssize_t enable_show(struct rtl_pe_core *pe, char *buf)
{
	ssize_t n;

	mutex_lock(&pe->ctrl->lock);
	n = sysfs_emit(buf, "%u\n", pe->state == RTL_PE_RUNNING ? 1U : 0U);
	mutex_unlock(&pe->ctrl->lock);
	return n;
}

static ssize_t enable_store(struct rtl_pe_core *pe, const char *buf, size_t count)
{
	bool en;
	int ret;

	ret = kstrtobool(buf, &en);
	if (ret)
		return ret;

	mutex_lock(&pe->ctrl->lock);
	if (en) {
		if (pe->mode == RTL_PE_MODE_OFF)
			pe->mode = RTL_PE_MODE_OFFLOAD;
		ret = rtl_pe_start_locked(pe);
	} else {
		rtl_pe_hw_stop_locked(pe, true);
		pe->state = RTL_PE_STOPPED;
		ret = 0;
	}
	mutex_unlock(&pe->ctrl->lock);
	return ret ? ret : count;
}

static ssize_t mode_show(struct rtl_pe_core *pe, char *buf)
{
	ssize_t n;

	mutex_lock(&pe->ctrl->lock);
	n = sysfs_emit(buf, "%s\n", rtl_pe_mode_name(pe->mode));
	mutex_unlock(&pe->ctrl->lock);
	return n;
}

static ssize_t mode_store(struct rtl_pe_core *pe, const char *buf, size_t count)
{
	u32 mode;
	int ret = 0;

	if (sysfs_streq(buf, "off"))
		mode = RTL_PE_MODE_OFF;
	else if (sysfs_streq(buf, "offload"))
		mode = RTL_PE_MODE_OFFLOAD;
	else if (sysfs_streq(buf, "wifi_wfo"))
		return -EOPNOTSUPP;
	else
		return -EINVAL;

	mutex_lock(&pe->ctrl->lock);
	pe->mode = mode;
	if (mode == RTL_PE_MODE_OFF) {
		pe->feature_mask = 0;
		rtl_pe_hw_stop_locked(pe, true);
		pe->state = RTL_PE_STOPPED;
	} else if (pe->state == RTL_PE_RUNNING) {
		ret = rtl_pe_push_config_locked(pe);
	}
	mutex_unlock(&pe->ctrl->lock);
	return ret ? ret : count;
}

static ssize_t firmware_show(struct rtl_pe_core *pe, char *buf)
{
	ssize_t n;

	mutex_lock(&pe->ctrl->lock);
	n = sysfs_emit(buf, "%s\n", pe->fw_name);
	mutex_unlock(&pe->ctrl->lock);
	return n;
}

static ssize_t firmware_store(struct rtl_pe_core *pe, const char *buf, size_t count)
{
	char tmp[96];
	size_t len;

	len = min(count, sizeof(tmp) - 1);
	memcpy(tmp, buf, len);
	tmp[len] = '\0';
	strim(tmp);

	if (!rtl_pe_fw_name_valid(tmp))
		return -EINVAL;

	mutex_lock(&pe->ctrl->lock);
	strscpy(pe->fw_name, tmp, sizeof(pe->fw_name));
	mutex_unlock(&pe->ctrl->lock);
	return count;
}

static ssize_t feature_mask_show(struct rtl_pe_core *pe, char *buf)
{
	ssize_t n;

	mutex_lock(&pe->ctrl->lock);
	n = sysfs_emit(buf, "0x%x\n", pe->feature_mask);
	mutex_unlock(&pe->ctrl->lock);
	return n;
}

static ssize_t feature_mask_store(struct rtl_pe_core *pe, const char *buf, size_t count)
{
	u32 mask;
	bool want_crypto, acquired_crypto = false, release_after = false;
	int ret;

	ret = kstrtou32(buf, 0, &mask);
	if (ret)
		return ret;
	if (mask & ~RTL_PE_FEAT_VALID_MASK)
		return -EINVAL;

	mutex_lock(&pe->ctrl->lock);
	want_crypto = (pe->mode == RTL_PE_MODE_OFFLOAD) &&
		      !!(mask & RTL_PE_FEAT_IPSEC);

	if (pe->state == RTL_PE_RUNNING) {
		if (want_crypto && !pe->crypto_owned) {
			ret = rtl_pe_crypto_acquire_locked(pe);
			if (ret && ret != -EOPNOTSUPP) {
				mutex_unlock(&pe->ctrl->lock);
				return ret;
			}
			if (!ret)
				acquired_crypto = true;
		} else if (!want_crypto && pe->crypto_owned) {
			release_after = true;
		}
	}

	pe->feature_mask = mask;
	if (pe->state == RTL_PE_RUNNING)
		ret = rtl_pe_push_config_locked(pe);
	else
		ret = 0;

	if (acquired_crypto && ret) {
		dev_err(pe->ctrl->dev,
			"pe%u config ack timeout acquiring crypto; halting PE to release HW engine\n",
			pe->id);
		pe->state = RTL_PE_FAULT;
		rtl_pe_hw_stop_locked(pe, true);
	} else if (release_after) {
		if (ret) {
			dev_err(pe->ctrl->dev,
				"pe%u config ack timeout releasing crypto; halting PE first\n",
				pe->id);
			pe->state = RTL_PE_FAULT;
			rtl_pe_hw_stop_locked(pe, true);
		} else {
			/* Wipe plaintext SA keys & crypto scratch buffers even when PE stays up */
			ret = rtl_pe_table_quiesce_begin_locked(pe);
			if (!ret) {
				if (pe->mem) {
					memzero_explicit(pe_ipsec_sas(pe), sizeof(pe->ipsec_sas));
					memzero_explicit((u8 *)pe->mem + RTL_PE_CRYPTO_SCRATCH_OFF, 2048);
					memzero_explicit((u8 *)pe->mem + RTL_PE_CRYPTO_TMP_OFF, 2048);
					dma_wmb();
				}
				ret = rtl_pe_table_quiesce_end_locked(pe);
			}
			memzero_explicit(pe->ipsec_sas, sizeof(pe->ipsec_sas));
			if (pe->crypto_owned)
				rtl_pe_crypto_release_locked(pe);
		}
	}
	mutex_unlock(&pe->ctrl->lock);
	return ret ? ret : count;
}

static ssize_t stats_show(struct rtl_pe_core *pe, char *buf)
{
	struct rtl_pe_shm *shm;
	u32 pe_hz, peaxi_hz;
	int len = 0;
	unsigned int i;

	mutex_lock(&pe->ctrl->lock);
	rtl_pe_read_clks(pe->ctrl, &pe_hz, &peaxi_hz);
	shm = pe_shm(pe);

	len += sysfs_emit_at(buf, len, "core=%u\n", pe->id);
	len += sysfs_emit_at(buf, len, "state=%s\n", rtl_pe_state_name(pe->state));
	len += sysfs_emit_at(buf, len, "mode=%s\n", rtl_pe_mode_name(pe->mode));
	len += sysfs_emit_at(buf, len, "feature_mask=0x%x\n", pe->feature_mask);
	len += sysfs_emit_at(buf, len, "pe_clk_hz=%u\n", pe_hz);
	len += sysfs_emit_at(buf, len, "peaxi_clk_hz=%u\n", peaxi_hz);
	len += sysfs_emit_at(buf, len, "clk_gated=%u\n", pe->clk_gated ? 1U : 0U);
	len += sysfs_emit_at(buf, len, "exc_cause=0x%08x\n", pe->last_exc_cause);
	len += sysfs_emit_at(buf, len, "exc_epc=0x%08x\n", pe->last_exc_epc);
	len += sysfs_emit_at(buf, len, "dma_vp_id=%u\n", pe->dma_vp_id);
	len += sysfs_emit_at(buf, len, "dma_vp_ready=%u\n", pe->dma_vp_ready ? 1U : 0U);
	len += sysfs_emit_at(buf, len, "dp_enq=%llu\n", pe->dp_tx_enq);
	len += sysfs_emit_at(buf, len, "dp_bypass=%llu\n", pe->dp_tx_bypass);
	len += sysfs_emit_at(buf, len, "fq_rate_kbps=%u\n", pe->fq_rate_kbps);
	len += sysfs_emit_at(buf, len, "fq_target_us=%u\n", pe->fq_target_us);
	len += sysfs_emit_at(buf, len, "fq_interval_us=%u\n", pe->fq_interval_us);
	len += sysfs_emit_at(buf, len, "fq_quantum=%u\n", pe->fq_quantum);
	len += sysfs_emit_at(buf, len, "fq_limit=%u\n", pe->fq_limit);
	len += sysfs_emit_at(buf, len, "fq_ecn=%u\n", pe->fq_ecn);
	len += sysfs_emit_at(buf, len, "mcast_rate_kbps=%u\n", pe->mcast_rate_kbps);
	len += sysfs_emit_at(buf, len, "rx_ready=%u\n", pe->rx_ready ? 1U : 0U);
	len += sysfs_emit_at(buf, len, "rx_pool_dma=0x%08x\n",
			     capable(CAP_SYS_ADMIN) ? lower_32_bits(pe->rx_pool_dma) : 0U);
	len += sysfs_emit_at(buf, len, "direct_rx_ldpid=%u\n", pe->direct_rx_ldpid);
	len += sysfs_emit_at(buf, len, "crypto_owned=%u\n", pe->crypto_owned ? 1U : 0U);

	if (shm && pe->state == RTL_PE_RUNNING) {
		dma_rmb();
		len += sysfs_emit_at(buf, len, "abi_version=%u\n", READ_ONCE(shm->abi_version));
		len += sysfs_emit_at(buf, len, "fw_version=0x%08x\n", READ_ONCE(shm->fw_version));
		len += sysfs_emit_at(buf, len, "cp0_prid=0x%08x\n", READ_ONCE(shm->cp0_prid));
		len += sysfs_emit_at(buf, len, "cp0_cctl_init=0x%08x\n", READ_ONCE(shm->cp0_cctl_init));
		len += sysfs_emit_at(buf, len, "cp0_cctl_run=0x%08x\n", READ_ONCE(shm->cp0_cctl_run));
		len += sysfs_emit_at(buf, len, "heartbeat=%u\n", READ_ONCE(shm->heartbeat));
		len += sysfs_emit_at(buf, len, "uptime_ms=%u\n", READ_ONCE(shm->uptime_ms));
		len += sysfs_emit_at(buf, len, "count_now=%u\n", READ_ONCE(shm->count_now));
		len += sysfs_emit_at(buf, len, "count_rate_hz=%u\n", READ_ONCE(shm->count_rate_hz));
		len += sysfs_emit_at(buf, len, "window_cycles=%u\n", READ_ONCE(shm->window_cycles));
		len += sysfs_emit_at(buf, len, "busy_cycles=%u\n", READ_ONCE(shm->busy_cycles));
		len += sysfs_emit_at(buf, len, "util_permille=%u\n", READ_ONCE(shm->util_permille));
		len += sysfs_emit_at(buf, len, "dma_tx_head=%u\n", READ_ONCE(shm->dma_tx_head));
		len += sysfs_emit_at(buf, len, "dma_tx_tail=%u\n", READ_ONCE(shm->dma_tx_tail));
		len += sysfs_emit_at(buf, len, "direct_rx_recycled=%u\n", READ_ONCE(shm->direct_rx_recycled));
		len += sysfs_emit_at(buf, len, "crypto_armed=%u\n", READ_ONCE(shm->crypto_armed));
		len += sysfs_emit_at(buf, len, "crypto_rev=0x%08x\n", READ_ONCE(shm->crypto_rev));
		len += sysfs_emit_at(buf, len, "crypto_ops=%u\n", READ_ONCE(shm->crypto_ops));
		len += sysfs_emit_at(buf, len, "crypto_errs=%u\n", READ_ONCE(shm->crypto_errs));
		len += sysfs_emit_at(buf, len, "test_crc=0x%08x\n", READ_ONCE(shm->test_crc));
		len += sysfs_emit_at(buf, len, "test_cycles=%u\n", READ_ONCE(shm->test_cycles));

		for (i = 0; i < RTL_PE_FEAT_MAX; i++) {
			len += sysfs_emit_at(buf, len,
					     "feat%u=%u %u %llu %llu %u 0x%x %llu %llu\n",
					     i,
					     READ_ONCE(shm->feat[i].util_permille),
					     READ_ONCE(shm->feat[i].cycles),
					     READ_ONCE(shm->feat[i].packets),
					     READ_ONCE(shm->feat[i].bytes),
					     READ_ONCE(shm->feat[i].qdepth),
					     READ_ONCE(shm->feat[i].flags),
					     READ_ONCE(shm->feat[i].drops),
					     READ_ONCE(shm->feat[i].ecn_marks));
		}
	} else {
		len += sysfs_emit_at(buf, len, "util_permille=0\n");
		len += sysfs_emit_at(buf, len, "heartbeat=0\n");
		len += sysfs_emit_at(buf, len, "uptime_ms=0\n");
	}
	mutex_unlock(&pe->ctrl->lock);
	return len;
}

static ssize_t log_show(struct rtl_pe_core *pe, char *buf)
{
	struct rtl_pe_shm *shm;
	const char *ring;
	u32 wr, avail, take, start, first, second;

	mutex_lock(&pe->ctrl->lock);
	shm = pe_shm(pe);
	ring = pe_log_buf(pe);
	if (!shm || !ring) {
		mutex_unlock(&pe->ctrl->lock);
		return 0;
	}

	dma_rmb();
	wr = READ_ONCE(shm->log_wr);
	avail = min_t(u32, wr, RTL_PE_LOG_SIZE);
	take = min_t(u32, avail, PAGE_SIZE - 1);
	if (!take) {
		mutex_unlock(&pe->ctrl->lock);
		return 0;
	}

	start = (wr - take) & (RTL_PE_LOG_SIZE - 1);
	first = min_t(u32, take, RTL_PE_LOG_SIZE - start);
	second = take - first;
	memcpy(buf, ring + start, first);
	if (second)
		memcpy(buf + first, ring, second);
	buf[take] = '\0';
	mutex_unlock(&pe->ctrl->lock);
	return take;
}

static u32 rtl_pe_fnv1a(const u8 *data, u32 len, u32 iter)
{
	u32 h = 0x811c9dc5U;
	u32 r, i;

	for (r = 0; r < iter; r++) {
		for (i = 0; i < len; i++) {
			h ^= data[i];
			h *= 0x01000193U;
		}
	}
	return h;
}

static ssize_t selftest_store(struct rtl_pe_core *pe, const char *buf, size_t count)
{
	struct rtl_pe_shm *shm;
	u32 iter, seq, ack, got_crc, expect_crc, cyc, rev;
	unsigned int i;
	bool temp_crypto = false;
	int ret;

	if (sysfs_streq(buf, "crypto")) {
		mutex_lock(&pe->ctrl->lock);
		shm = pe_shm(pe);
		if (pe->state != RTL_PE_RUNNING || !shm ||
		    pe->mode != RTL_PE_MODE_OFFLOAD) {
			mutex_unlock(&pe->ctrl->lock);
			return -ENODEV;
		}
		if (!pe->crypto_owned) {
			ret = rtl_pe_crypto_acquire_locked(pe);
			if (ret) {
				mutex_unlock(&pe->ctrl->lock);
				return ret;
			}
			temp_crypto = true;
		}

		seq = ++pe->test_seq;
		shm->crypto_armed = 1U;
		shm->test_cmd = RTL_PE_TEST_CRYPTO_KAT;
		shm->test_len = 0;
		shm->test_iter = 1;
		dma_wmb();
		shm->test_seq = seq;
		dma_wmb();

		ret = read_poll_timeout(READ_ONCE, ack, ack == seq, 200,
					2000000, false, shm->test_ack_seq);
		dma_rmb();
		got_crc = READ_ONCE(shm->test_crc);
		rev = READ_ONCE(shm->crypto_rev);
		cyc = READ_ONCE(shm->test_cycles);

		if (temp_crypto) {
			int rel_ret;

			if (ret) {
				dev_err(pe->ctrl->dev,
					"pe%u crypto KAT timeout; halting PE before releasing crypto engine\n",
					pe->id);
				pe->state = RTL_PE_FAULT;
				rtl_pe_hw_stop_locked(pe, true);
			} else {
				shm->crypto_armed = 0U;
				dma_wmb();
				rel_ret = rtl_pe_push_config_locked(pe);
				if (rel_ret) {
					dev_err(pe->ctrl->dev,
						"pe%u crypto release ack timeout; halting PE first\n",
						pe->id);
					pe->state = RTL_PE_FAULT;
					rtl_pe_hw_stop_locked(pe, true);
					ret = rel_ret;
				} else {
					rtl_pe_crypto_release_locked(pe);
				}
			}
		}
		mutex_unlock(&pe->ctrl->lock);

		if (ret) {
			dev_err(pe->ctrl->dev, "pe%u crypto KAT timeout\n", pe->id);
			return -ETIMEDOUT;
		}
		if (got_crc != 1U || rev != 0x20200104U) {
			dev_err(pe->ctrl->dev,
				"pe%u crypto KAT FAIL: res=%u rev=0x%08x\n",
				pe->id, got_crc, rev);
			return -EIO;
		}
		dev_info(pe->ctrl->dev,
			 "pe%u crypto KAT PASS: rev=0x%08x cycles=%u ns\n",
			 pe->id, rev, cyc);
		return count;
	}

	ret = kstrtou32(buf, 0, &iter);
	if (ret || iter == 0 || iter > 50000)
		return ret ? ret : -EINVAL;

	mutex_lock(&pe->ctrl->lock);
	shm = pe_shm(pe);
	if (pe->state != RTL_PE_RUNNING || !shm) {
		mutex_unlock(&pe->ctrl->lock);
		return -ENODEV;
	}

	for (i = 0; i < 256; i++)
		shm->test_buf[i] = (u8)((i * 37U + pe->id * 13U + iter) & 0xffU);
	expect_crc = rtl_pe_fnv1a(shm->test_buf, 256, iter);

	seq = ++pe->test_seq;
	shm->test_cmd = RTL_PE_TEST_PING_CRC;
	shm->test_len = 256;
	shm->test_iter = iter;
	dma_wmb();
	shm->test_seq = seq;
	dma_wmb();

	ret = read_poll_timeout(READ_ONCE, ack, ack == seq, 200, 2000000, false,
				shm->test_ack_seq);
	if (ret) {
		dev_err(pe->ctrl->dev, "pe%u selftest timeout (iter=%u)\n", pe->id, iter);
		mutex_unlock(&pe->ctrl->lock);
		return -ETIMEDOUT;
	}

	dma_rmb();
	got_crc = READ_ONCE(shm->test_crc);
	cyc = READ_ONCE(shm->test_cycles);
	mutex_unlock(&pe->ctrl->lock);

	if (got_crc != expect_crc) {
		dev_err(pe->ctrl->dev, "pe%u selftest CRC mismatch: got=0x%08x expect=0x%08x\n",
			pe->id, got_crc, expect_crc);
		return -EIO;
	}

	dev_info(pe->ctrl->dev, "pe%u selftest PASS: iter=%u len=256 crc=0x%08x cycles=%u\n",
		 pe->id, iter, got_crc, cyc);
	return count;
}

static int rtl_pe_split_tokens(char *s, char **tok, int max_tok)
{
	int n = 0;
	char *p;

	while (n < max_tok) {
		while (*s == ' ' || *s == '\t' || *s == '\n' || *s == '\r')
			s++;
		if (!*s)
			break;
		p = s;
		while (*s && *s != ' ' && *s != '\t' && *s != '\n' && *s != '\r')
			s++;
		if (*s)
			*s++ = '\0';
		tok[n++] = p;
	}
	while (*s == ' ' || *s == '\t' || *s == '\n' || *s == '\r')
		s++;
	if (*s)
		return -E2BIG;
	return n;
}

static ssize_t ipsec_sa_show(struct rtl_pe_core *pe, char *buf)
{
	struct rtl_pe_ipsec_sa *hw;
	unsigned int i;
	int len = 0;

	mutex_lock(&pe->ctrl->lock);
	hw = pe_ipsec_sas(pe);
	for (i = 0; i < RTL_PE_IPSEC_SA_MAX; i++) {
		struct rtl_pe_ipsec_sa *sa = &pe->ipsec_sas[i];
		u32 pkts, seq;

		if (!(sa->flags & RTL_PE_SA_F_ACTIVE))
			continue;
		if (hw && pe->state == RTL_PE_RUNNING) {
			dma_rmb();
			pkts = READ_ONCE(hw[i].packets);
			seq = READ_ONCE(hw[i].seq);
		} else {
			pkts = sa->packets;
			seq = sa->seq;
		}
		len += sysfs_emit_at(buf, len,
				     "sa[%u] dir=%s mode=%s spi=0x%08x seq=%u src=%pI4 dst=%pI4 ldpid=%u keybits=%u pkts=%u dmac=%pM smac=%pM\n",
				     i,
				     (sa->flags & RTL_PE_SA_F_ENCRYPT) ? "enc" : "dec",
				     (sa->flags & RTL_PE_SA_F_GCM) ? "gcm" : "cbc",
				     sa->spi, seq, &sa->src_ip, &sa->dst_ip,
				     sa->out_ldpid, sa->keylen * 8U, pkts,
				     sa->outer_dmac, sa->outer_smac);
	}
	mutex_unlock(&pe->ctrl->lock);
	return len;
}

static ssize_t ipsec_sa_store(struct rtl_pe_core *pe, const char *buf, size_t count)
{
	char tmp[320];
	char *tok[12];
	struct rtl_pe_ipsec_sa sa;
	struct rtl_pe_ipsec_sa *hw;
	const char *end;
	size_t len, klen;
	u32 idx, spi, ldpid, final_flags;
	u8 ip_b[4];
	int n, err;
	ssize_t ret = -EINVAL;

	memset(&sa, 0, sizeof(sa));
	if (count >= sizeof(tmp))
		return -EINVAL;
	len = count;
	memcpy(tmp, buf, len);
	tmp[len] = '\0';
	n = rtl_pe_split_tokens(tmp, tok, ARRAY_SIZE(tok));
	if (n < 1)
		goto out;

	if (!strcmp(tok[0], "flush")) {
		if (n != 1)
			goto out;
		mutex_lock(&pe->ctrl->lock);
		err = rtl_pe_table_quiesce_begin_locked(pe);
		if (err) {
			mutex_unlock(&pe->ctrl->lock);
			ret = err;
			goto out;
		}
		hw = (pe->state == RTL_PE_RUNNING) ? pe_ipsec_sas(pe) : NULL;
		if (hw) {
			unsigned int i;

			for (i = 0; i < RTL_PE_IPSEC_SA_MAX; i++)
				WRITE_ONCE(hw[i].flags, 0U);
			dma_wmb();
			memzero_explicit(hw, sizeof(pe->ipsec_sas));
			dma_wmb();
		}
		memzero_explicit(pe->ipsec_sas, sizeof(pe->ipsec_sas));
		err = rtl_pe_table_quiesce_end_locked(pe);
		mutex_unlock(&pe->ctrl->lock);
		ret = err ? err : count;
		goto out;
	}

	if (!strcmp(tok[0], "del")) {
		if (n != 2 || kstrtou32(tok[1], 0, &idx) ||
		    idx >= RTL_PE_IPSEC_SA_MAX)
			goto out;
		mutex_lock(&pe->ctrl->lock);
		err = rtl_pe_table_quiesce_begin_locked(pe);
		if (err) {
			mutex_unlock(&pe->ctrl->lock);
			ret = err;
			goto out;
		}
		hw = (pe->state == RTL_PE_RUNNING) ? pe_ipsec_sas(pe) : NULL;
		if (hw) {
			WRITE_ONCE(hw[idx].flags, 0U);
			dma_wmb();
			memzero_explicit(&hw[idx], sizeof(sa));
			dma_wmb();
		}
		memzero_explicit(&pe->ipsec_sas[idx], sizeof(sa));
		err = rtl_pe_table_quiesce_end_locked(pe);
		mutex_unlock(&pe->ctrl->lock);
		ret = err ? err : count;
		goto out;
	}

	/* add <idx> <enc|dec> <gcm> <spi_hex> <src_v4> <dst_v4> <ldpid> <key_hex> [salt_hex] [dmac] [smac] */
	if (strcmp(tok[0], "add") || n < 9)
		goto out;
	if (kstrtou32(tok[1], 0, &idx) || idx >= RTL_PE_IPSEC_SA_MAX)
		goto out;

	sa.flags = RTL_PE_SA_F_ACTIVE;
	if (!strcmp(tok[2], "enc")) {
		sa.flags |= RTL_PE_SA_F_ENCRYPT;
		sa.seq = 1U;
	} else if (!strcmp(tok[2], "dec")) {
		sa.seq = 0U;
	} else {
		goto out;
	}

	if (!strcmp(tok[3], "gcm")) {
		sa.flags |= RTL_PE_SA_F_GCM;
	} else if (!strcmp(tok[3], "cbc")) {
		dev_warn(pe->ctrl->dev,
			 "pe%u: refusing unauthenticated AES-CBC SA (use AEAD gcm)\n",
			 pe->id);
		ret = -EOPNOTSUPP;
		goto out;
	} else {
		goto out;
	}

	err = kstrtou32(tok[4], 16, &spi);
	if (err || !spi)
		goto out;
	sa.spi = spi;

	if (!in4_pton(tok[5], -1, ip_b, -1, &end) || !end || *end != '\0')
		goto out;
	memcpy(&sa.src_ip, ip_b, 4);
	if (!in4_pton(tok[6], -1, ip_b, -1, &end) || !end || *end != '\0')
		goto out;
	memcpy(&sa.dst_ip, ip_b, 4);

	if (kstrtou32(tok[7], 0, &ldpid) || ldpid > 63U)
		goto out;
	sa.out_ldpid = ldpid;

	klen = strlen(tok[8]);
	if (klen != 32 && klen != 48 && klen != 64)
		goto out;
	if (hex2bin(sa.key, tok[8], klen / 2))
		goto out;
	sa.keylen = (u32)(klen / 2);

	if (n >= 10 && strcmp(tok[9], "-")) {
		if (strlen(tok[9]) != 8 || hex2bin(sa.salt, tok[9], 4))
			goto out;
	}
	if (n >= 11 && strcmp(tok[10], "-")) {
		if (!mac_pton(tok[10], sa.outer_dmac))
			goto out;
	}
	if (n >= 12 && strcmp(tok[11], "-")) {
		if (!mac_pton(tok[11], sa.outer_smac))
			goto out;
	}

	final_flags = sa.flags;
	mutex_lock(&pe->ctrl->lock);
	if (final_flags & RTL_PE_SA_F_ENCRYPT) {
		unsigned int i;

		/*
		 * Single tunnel encrypt SA per PE core (no SPD selector yet):
		 * refuse adding a second active encrypt SA in another slot so
		 * unreachable shadow SAs cannot be silently installed.
		 */
		for (i = 0; i < RTL_PE_IPSEC_SA_MAX; i++) {
			if (i != idx &&
			    (pe->ipsec_sas[i].flags &
			     (RTL_PE_SA_F_ACTIVE | RTL_PE_SA_F_ENCRYPT)) ==
			    (RTL_PE_SA_F_ACTIVE | RTL_PE_SA_F_ENCRYPT)) {
				dev_warn(pe->ctrl->dev,
					 "pe%u: refusing second encrypt SA[%u] while SA[%u] is active\n",
					 pe->id, idx, i);
				mutex_unlock(&pe->ctrl->lock);
				ret = -EBUSY;
				goto out;
			}
		}
		if (rtl_pe_enc_sa_seen_locked(pe->ctrl, &sa)) {
			dev_warn(pe->ctrl->dev,
				 "pe%u: refusing encrypt SA[%u] with previously used AES-GCM (key, salt); rekey required\n",
				 pe->id, idx);
			mutex_unlock(&pe->ctrl->lock);
			ret = -EEXIST;
			goto out;
		}
	}

	err = rtl_pe_table_quiesce_begin_locked(pe);
	if (err) {
		mutex_unlock(&pe->ctrl->lock);
		ret = err;
		goto out;
	}

	pe->ipsec_sas[idx] = sa;
	if (final_flags & RTL_PE_SA_F_ENCRYPT)
		rtl_pe_enc_sa_record_locked(pe->ctrl, &sa);

	hw = (pe->state == RTL_PE_RUNNING) ? pe_ipsec_sas(pe) : NULL;
	if (hw) {
		sa.flags = 0U;
		WRITE_ONCE(hw[idx].flags, 0U);
		dma_wmb();
		memcpy(&hw[idx], &sa, sizeof(sa));
		dma_wmb();
		WRITE_ONCE(hw[idx].flags, final_flags);
		dma_wmb();
	}
	err = rtl_pe_table_quiesce_end_locked(pe);
	mutex_unlock(&pe->ctrl->lock);
	ret = err ? err : count;

out:
	memzero_explicit(tmp, sizeof(tmp));
	memzero_explicit(&sa, sizeof(sa));
	return ret;
}

static const char *rtl_pe_srv6_act_name(u32 act)
{
	switch (act) {
	case RTL_PE_SRV6_ACT_END:   return "end";
	case RTL_PE_SRV6_ACT_ENCAP: return "encap";
	case RTL_PE_SRV6_ACT_DECAP: return "decap";
	default:                    return "none";
	}
}

static ssize_t srv6_rule_show(struct rtl_pe_core *pe, char *buf)
{
	struct rtl_pe_srv6_rule *hw;
	unsigned int i;
	int len = 0;

	mutex_lock(&pe->ctrl->lock);
	hw = pe_srv6_rules(pe);
	for (i = 0; i < RTL_PE_SRV6_RULE_MAX; i++) {
		struct rtl_pe_srv6_rule *r = &pe->srv6_rules[i];
		u32 pkts;

		if (!r->active)
			continue;
		if (hw && pe->state == RTL_PE_RUNNING) {
			dma_rmb();
			pkts = READ_ONCE(hw[i].packets);
		} else {
			pkts = r->packets;
		}
		len += sysfs_emit_at(buf, len,
				     "rule[%u] act=%s dst=%pI6c/%u ldpid=%u sids=%u pkts=%u src=%pI6c sid0=%pI6c sid1=%pI6c dmac=%pM smac=%pM\n",
				     i, rtl_pe_srv6_act_name(r->action),
				     r->match_dst, r->prefix_len, r->out_ldpid,
				     r->sid_count, pkts, r->outer_src,
				     r->sid[0], r->sid[1],
				     r->outer_dmac, r->outer_smac);
	}
	mutex_unlock(&pe->ctrl->lock);
	return len;
}

static ssize_t srv6_rule_store(struct rtl_pe_core *pe, const char *buf, size_t count)
{
	char tmp[384];
	char *tok[10];
	char *slash;
	const char *end;
	struct rtl_pe_srv6_rule r;
	struct rtl_pe_srv6_rule *hw;
	size_t len;
	u32 idx, plen = 128U, ldpid;
	int n, err;

	if (count >= sizeof(tmp))
		return -EINVAL;
	len = count;
	memcpy(tmp, buf, len);
	tmp[len] = '\0';
	n = rtl_pe_split_tokens(tmp, tok, ARRAY_SIZE(tok));
	if (n < 1)
		return -EINVAL;

	if (!strcmp(tok[0], "flush")) {
		if (n != 1)
			return -EINVAL;
		mutex_lock(&pe->ctrl->lock);
		err = rtl_pe_table_quiesce_begin_locked(pe);
		if (err) {
			mutex_unlock(&pe->ctrl->lock);
			return err;
		}
		memset(pe->srv6_rules, 0, sizeof(pe->srv6_rules));
		hw = (pe->state == RTL_PE_RUNNING) ? pe_srv6_rules(pe) : NULL;
		if (hw) {
			unsigned int i;

			for (i = 0; i < RTL_PE_SRV6_RULE_MAX; i++)
				WRITE_ONCE(hw[i].active, 0U);
			dma_wmb();
			memset(hw, 0, sizeof(pe->srv6_rules));
			dma_wmb();
		}
		err = rtl_pe_table_quiesce_end_locked(pe);
		mutex_unlock(&pe->ctrl->lock);
		return err ? err : count;
	}

	if (!strcmp(tok[0], "del")) {
		if (n != 2 || kstrtou32(tok[1], 0, &idx) ||
		    idx >= RTL_PE_SRV6_RULE_MAX)
			return -EINVAL;
		mutex_lock(&pe->ctrl->lock);
		err = rtl_pe_table_quiesce_begin_locked(pe);
		if (err) {
			mutex_unlock(&pe->ctrl->lock);
			return err;
		}
		memset(&pe->srv6_rules[idx], 0, sizeof(r));
		hw = (pe->state == RTL_PE_RUNNING) ? pe_srv6_rules(pe) : NULL;
		if (hw) {
			WRITE_ONCE(hw[idx].active, 0U);
			dma_wmb();
			memset(&hw[idx], 0, sizeof(r));
			dma_wmb();
		}
		err = rtl_pe_table_quiesce_end_locked(pe);
		mutex_unlock(&pe->ctrl->lock);
		return err ? err : count;
	}

	/* add <idx> <end|encap|decap> <dst_v6>[/<plen>] <ldpid> [src_v6] [sid0] [sid1] [dmac] [smac] */
	if (strcmp(tok[0], "add") || n < 5)
		return -EINVAL;
	if (kstrtou32(tok[1], 0, &idx) || idx >= RTL_PE_SRV6_RULE_MAX)
		return -EINVAL;

	memset(&r, 0, sizeof(r));
	r.active = 1U;
	if (!strcmp(tok[2], "end"))
		r.action = RTL_PE_SRV6_ACT_END;
	else if (!strcmp(tok[2], "encap"))
		r.action = RTL_PE_SRV6_ACT_ENCAP;
	else if (!strcmp(tok[2], "decap"))
		r.action = RTL_PE_SRV6_ACT_DECAP;
	else
		return -EINVAL;

	slash = strchr(tok[3], '/');
	if (slash) {
		*slash++ = '\0';
		if (kstrtou32(slash, 10, &plen) || plen > 128U)
			return -EINVAL;
	}
	if (!in6_pton(tok[3], -1, r.match_dst, -1, &end) || !end || *end != '\0')
		return -EINVAL;
	r.prefix_len = plen;

	if (kstrtou32(tok[4], 0, &ldpid) || ldpid > 63U)
		return -EINVAL;
	r.out_ldpid = ldpid;

	if (n >= 6 && strcmp(tok[5], "-")) {
		if (!in6_pton(tok[5], -1, r.outer_src, -1, &end) || !end || *end != '\0')
			return -EINVAL;
	}
	if (n >= 7 && strcmp(tok[6], "-")) {
		if (!in6_pton(tok[6], -1, r.sid[0], -1, &end) || !end || *end != '\0')
			return -EINVAL;
		r.sid_count = 1U;
	}
	if (n >= 8 && strcmp(tok[7], "-")) {
		if (r.sid_count == 0U)
			return -EINVAL;
		if (!in6_pton(tok[7], -1, r.sid[1], -1, &end) || !end || *end != '\0')
			return -EINVAL;
		r.sid_count = 2U;
	}
	if (n >= 9 && strcmp(tok[8], "-")) {
		if (!mac_pton(tok[8], r.outer_dmac))
			return -EINVAL;
	}
	if (n >= 10 && strcmp(tok[9], "-")) {
		if (!mac_pton(tok[9], r.outer_smac))
			return -EINVAL;
	}
	if (r.action == RTL_PE_SRV6_ACT_ENCAP && !r.sid_count)
		return -EINVAL;

	mutex_lock(&pe->ctrl->lock);
	err = rtl_pe_table_quiesce_begin_locked(pe);
	if (err) {
		mutex_unlock(&pe->ctrl->lock);
		return err;
	}
	pe->srv6_rules[idx] = r;
	hw = (pe->state == RTL_PE_RUNNING) ? pe_srv6_rules(pe) : NULL;
	if (hw) {
		r.active = 0U;
		WRITE_ONCE(hw[idx].active, 0U);
		dma_wmb();
		memcpy(&hw[idx], &r, sizeof(r));
		dma_wmb();
		WRITE_ONCE(hw[idx].active, 1U);
		dma_wmb();
	}
	err = rtl_pe_table_quiesce_end_locked(pe);
	mutex_unlock(&pe->ctrl->lock);
	return err ? err : count;
}

static ssize_t m2u_rule_show(struct rtl_pe_core *pe, char *buf)
{
	struct rtl_pe_m2u_rule *hw;
	unsigned int i;
	int len = 0;

	mutex_lock(&pe->ctrl->lock);
	hw = pe_m2u_rules(pe);
	for (i = 0; i < RTL_PE_M2U_RULE_MAX; i++) {
		struct rtl_pe_m2u_rule *r = &pe->m2u_rules[i];
		__be32 gip, dip;
		u64 pkts, bytes;
		u32 drops;

		if (!r->active)
			continue;
		if (hw && pe->state == RTL_PE_RUNNING) {
			dma_rmb();
			pkts = READ_ONCE(hw[i].packets);
			bytes = READ_ONCE(hw[i].bytes);
			drops = READ_ONCE(hw[i].drops);
		} else {
			pkts = r->packets;
			bytes = r->bytes;
			drops = r->drops;
		}
		gip = htonl(r->group_ip);
		dip = htonl(r->dst_ip);
		len += sysfs_emit_at(buf, len,
				     "rule[%u] group=%pI4:%u dst=%pI4:%u dmac=%pM smac=%pM ldpid=%u strip_rtp=%u vid=%u out_vid=%u pkts=%llu bytes=%llu drops=%u\n",
				     i, &gip, r->group_port, &dip, r->dst_port,
				     r->dst_mac, r->src_mac, r->out_ldpid,
				     (r->flags & RTL_PE_M2U_F_STRIP_RTP) ? 1U : 0U,
				     r->vid, r->out_vid, pkts, bytes, drops);
	}
	mutex_unlock(&pe->ctrl->lock);
	return len;
}

static ssize_t m2u_rule_store(struct rtl_pe_core *pe, const char *buf, size_t count)
{
	char tmp[384];
	char *tok[12];
	const char *end;
	u8 graw[4], draw[4];
	struct rtl_pe_m2u_rule r;
	struct rtl_pe_m2u_rule *hw;
	size_t len;
	u32 idx, gport, dport, ldpid, strip = 0U, vid = 0U, out_vid = 0U;
	int n, err;

	if (count >= sizeof(tmp))
		return -EINVAL;
	len = count;
	memcpy(tmp, buf, len);
	tmp[len] = '\0';
	n = rtl_pe_split_tokens(tmp, tok, ARRAY_SIZE(tok));
	if (n < 1)
		return -EINVAL;

	if (!strcmp(tok[0], "flush")) {
		if (n != 1)
			return -EINVAL;
		mutex_lock(&pe->ctrl->lock);
		err = rtl_pe_table_quiesce_begin_locked(pe);
		if (err) {
			mutex_unlock(&pe->ctrl->lock);
			return err;
		}
		memset(pe->m2u_rules, 0, sizeof(pe->m2u_rules));
		hw = (pe->state == RTL_PE_RUNNING) ? pe_m2u_rules(pe) : NULL;
		if (hw) {
			unsigned int i;

			for (i = 0; i < RTL_PE_M2U_RULE_MAX; i++)
				WRITE_ONCE(hw[i].active, 0U);
			dma_wmb();
			memset(hw, 0, sizeof(pe->m2u_rules));
			dma_wmb();
		}
		err = rtl_pe_table_quiesce_end_locked(pe);
		mutex_unlock(&pe->ctrl->lock);
		return err ? err : count;
	}

	if (!strcmp(tok[0], "del")) {
		if (n != 2 || kstrtou32(tok[1], 0, &idx) ||
		    idx >= RTL_PE_M2U_RULE_MAX)
			return -EINVAL;
		mutex_lock(&pe->ctrl->lock);
		err = rtl_pe_table_quiesce_begin_locked(pe);
		if (err) {
			mutex_unlock(&pe->ctrl->lock);
			return err;
		}
		memset(&pe->m2u_rules[idx], 0, sizeof(r));
		hw = (pe->state == RTL_PE_RUNNING) ? pe_m2u_rules(pe) : NULL;
		if (hw) {
			WRITE_ONCE(hw[idx].active, 0U);
			dma_wmb();
			memset(&hw[idx], 0, sizeof(r));
			dma_wmb();
		}
		err = rtl_pe_table_quiesce_end_locked(pe);
		mutex_unlock(&pe->ctrl->lock);
		return err ? err : count;
	}

	/* add <idx> <group_ip> <group_port> <dst_ip> <dst_port> <dmac> <smac> <ldpid> [strip_rtp] [vid] [out_vid] */
	if (strcmp(tok[0], "add") || n < 9 || n > 12)
		return -EINVAL;
	if (kstrtou32(tok[1], 0, &idx) || idx >= RTL_PE_M2U_RULE_MAX)
		return -EINVAL;
	if (!in4_pton(tok[2], -1, graw, -1, &end) || !end || *end != '\0')
		return -EINVAL;
	if (kstrtou32(tok[3], 0, &gport) || gport > 65535U)
		return -EINVAL;
	if (!in4_pton(tok[4], -1, draw, -1, &end) || !end || *end != '\0')
		return -EINVAL;
	if (kstrtou32(tok[5], 0, &dport) || dport > 65535U)
		return -EINVAL;

	memset(&r, 0, sizeof(r));
	r.active = 1U;
	r.group_ip = ((u32)graw[0] << 24) | ((u32)graw[1] << 16) |
		     ((u32)graw[2] << 8) | graw[3];
	r.dst_ip = ((u32)draw[0] << 24) | ((u32)draw[1] << 16) |
		   ((u32)draw[2] << 8) | draw[3];
	/* Require IPv4 multicast 224.0.0.0/4 for group_ip and valid unicast for dst_ip */
	if ((r.group_ip & 0xf0000000U) != 0xe0000000U)
		return -EINVAL;
	if (r.dst_ip == 0U || r.dst_ip == 0xffffffffU ||
	    (r.dst_ip & 0xf0000000U) == 0xe0000000U)
		return -EINVAL;
	r.group_port = (u16)gport;
	r.dst_port = (u16)(dport ? dport : gport);
	if (dport && dport != gport)
		r.flags |= RTL_PE_M2U_F_REWRITE_PORT;

	if (!mac_pton(tok[6], r.dst_mac) || is_zero_ether_addr(r.dst_mac))
		return -EINVAL;
	if (!mac_pton(tok[7], r.src_mac) || is_zero_ether_addr(r.src_mac))
		return -EINVAL;
	if (kstrtou32(tok[8], 0, &ldpid) || ldpid > 63U)
		return -EINVAL;
	r.out_ldpid = ldpid;

	if (n >= 10) {
		if (kstrtou32(tok[9], 0, &strip) || strip > 1U)
			return -EINVAL;
		if (strip)
			r.flags |= RTL_PE_M2U_F_STRIP_RTP;
	}
	if (n >= 11) {
		if (kstrtou32(tok[10], 0, &vid) || vid > 4094U)
			return -EINVAL;
		r.vid = (u16)vid;
	}
	if (n >= 12) {
		if (kstrtou32(tok[11], 0, &out_vid) || out_vid > 4094U)
			return -EINVAL;
		r.out_vid = (u16)out_vid;
	}

	mutex_lock(&pe->ctrl->lock);
	err = rtl_pe_table_quiesce_begin_locked(pe);
	if (err) {
		mutex_unlock(&pe->ctrl->lock);
		return err;
	}
	pe->m2u_rules[idx] = r;
	hw = (pe->state == RTL_PE_RUNNING) ? pe_m2u_rules(pe) : NULL;
	if (hw) {
		r.active = 0U;
		WRITE_ONCE(hw[idx].active, 0U);
		dma_wmb();
		memcpy(&hw[idx], &r, sizeof(r));
		dma_wmb();
		WRITE_ONCE(hw[idx].active, 1U);
		dma_wmb();
	}
	err = rtl_pe_table_quiesce_end_locked(pe);
	mutex_unlock(&pe->ctrl->lock);
	return err ? err : count;
}

#define PE_ATTR_RO(_name) \
	static struct pe_core_attr pe_attr_##_name = { \
		.attr = { .name = __stringify(_name), .mode = 0444 }, \
		.show = _name##_show, \
	}

#define PE_ATTR_RW(_name) \
	static struct pe_core_attr pe_attr_##_name = { \
		.attr = { .name = __stringify(_name), .mode = 0644 }, \
		.show = _name##_show, \
		.store = _name##_store, \
	}

#define PE_ATTR_RO_PRIV(_name) \
	static struct pe_core_attr pe_attr_##_name = { \
		.attr = { .name = __stringify(_name), .mode = 0400 }, \
		.show = _name##_show, \
	}

#define PE_ATTR_RW_PRIV(_name) \
	static struct pe_core_attr pe_attr_##_name = { \
		.attr = { .name = __stringify(_name), .mode = 0600 }, \
		.show = _name##_show, \
		.store = _name##_store, \
	}

#define PE_ATTR_WO(_name) \
	static struct pe_core_attr pe_attr_##_name = { \
		.attr = { .name = __stringify(_name), .mode = 0200 }, \
		.store = _name##_store, \
	}

#define PE_U32_ATTR(_name, _field, _min, _max) \
static ssize_t _name##_show(struct rtl_pe_core *pe, char *buf) \
{ \
	ssize_t n; \
	mutex_lock(&pe->ctrl->lock); \
	n = sysfs_emit(buf, "%u\n", pe->_field); \
	mutex_unlock(&pe->ctrl->lock); \
	return n; \
} \
static ssize_t _name##_store(struct rtl_pe_core *pe, const char *buf, size_t count) \
{ \
	u32 v; \
	int ret = kstrtou32(buf, 0, &v); \
	if (ret) \
		return ret; \
	if (v < (_min) || v > (_max)) \
		return -EINVAL; \
	mutex_lock(&pe->ctrl->lock); \
	if (pe->_field == v) { \
		mutex_unlock(&pe->ctrl->lock); \
		return count; \
	} \
	pe->_field = v; \
	if (pe->state == RTL_PE_RUNNING) \
		ret = rtl_pe_push_config_locked(pe); \
	mutex_unlock(&pe->ctrl->lock); \
	return ret ? ret : count; \
} \
PE_ATTR_RW(_name)

PE_ATTR_RO(state);
PE_ATTR_RW(enable);
PE_ATTR_RW(mode);
PE_ATTR_RW(firmware);
PE_ATTR_RW(feature_mask);
PE_ATTR_RO(stats);
PE_ATTR_RO_PRIV(log);
PE_ATTR_WO(selftest);
PE_ATTR_RW_PRIV(ipsec_sa);
PE_ATTR_RW_PRIV(srv6_rule);
PE_ATTR_RW_PRIV(m2u_rule);
PE_U32_ATTR(fq_rate_kbps, fq_rate_kbps, 0U, 10000000U);
PE_U32_ATTR(fq_target_us, fq_target_us, 100U, 100000U);
PE_U32_ATTR(fq_interval_us, fq_interval_us, 1000U, 400000U);
PE_U32_ATTR(fq_quantum, fq_quantum, 256U, 9000U);
PE_U32_ATTR(fq_limit, fq_limit, 16U, 224U);
PE_U32_ATTR(fq_ecn, fq_ecn, 0U, 1U);
PE_U32_ATTR(mcast_rate_kbps, mcast_rate_kbps, 0U, 10000000U);
PE_U32_ATTR(direct_rx_ldpid, direct_rx_ldpid, 0U, 63U);

static struct attribute *pe_core_attrs[] = {
	&pe_attr_state.attr,
	&pe_attr_enable.attr,
	&pe_attr_mode.attr,
	&pe_attr_firmware.attr,
	&pe_attr_feature_mask.attr,
	&pe_attr_stats.attr,
	&pe_attr_log.attr,
	&pe_attr_selftest.attr,
	&pe_attr_ipsec_sa.attr,
	&pe_attr_srv6_rule.attr,
	&pe_attr_m2u_rule.attr,
	&pe_attr_fq_rate_kbps.attr,
	&pe_attr_fq_target_us.attr,
	&pe_attr_fq_interval_us.attr,
	&pe_attr_fq_quantum.attr,
	&pe_attr_fq_limit.attr,
	&pe_attr_fq_ecn.attr,
	&pe_attr_mcast_rate_kbps.attr,
	&pe_attr_direct_rx_ldpid.attr,
	NULL,
};
ATTRIBUTE_GROUPS(pe_core);

static void pe_core_release(struct kobject *kobj)
{
	struct rtl_pe_kobj *pk = container_of(kobj, struct rtl_pe_kobj, kobj);

	kfree(pk);
}

static const struct kobj_type pe_core_ktype = {
	.sysfs_ops = &pe_core_sysfs_ops,
	.release = pe_core_release,
	.default_groups = pe_core_groups,
};

static ssize_t pe_clk_hz_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	struct rtl_pe_ctrl *ctrl = READ_ONCE(g_pe_ctrl);
	u32 pe_hz = 0, peaxi_hz = 0;

	if (ctrl)
		rtl_pe_read_clks(ctrl, &pe_hz, &peaxi_hz);
	return sysfs_emit(buf, "%u\n", pe_hz);
}

static ssize_t peaxi_clk_hz_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	struct rtl_pe_ctrl *ctrl = READ_ONCE(g_pe_ctrl);
	u32 pe_hz = 0, peaxi_hz = 0;

	if (ctrl)
		rtl_pe_read_clks(ctrl, &pe_hz, &peaxi_hz);
	return sysfs_emit(buf, "%u\n", peaxi_hz);
}

static struct kobj_attribute pe_clk_hz_attr = __ATTR_RO(pe_clk_hz);
static struct kobj_attribute peaxi_clk_hz_attr = __ATTR_RO(peaxi_clk_hz);

static struct attribute *pe_root_attrs[] = {
	&pe_clk_hz_attr.attr,
	&peaxi_clk_hz_attr.attr,
	NULL,
};

static const struct attribute_group pe_root_group = {
	.attrs = pe_root_attrs,
};

static void rtl_pe_quiesce_all(struct rtl_pe_ctrl *ctrl)
{
	unsigned int i;

	rtl_pe_detach_ni_hook();
	cancel_work_sync(&ctrl->dma_reset_work);
	cancel_delayed_work_sync(&ctrl->wdt_work);
	mutex_lock(&ctrl->lock);
	for (i = 0; i < RTL_PE_NUM_CORES; i++)
		rtl_pe_hw_restore_locked(&ctrl->cores[i]);
	mutex_unlock(&ctrl->lock);
}

static int rtl_pe_reboot_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	struct rtl_pe_ctrl *ctrl = container_of(nb, struct rtl_pe_ctrl, reboot_nb);

	rtl_pe_quiesce_all(ctrl);
	return NOTIFY_DONE;
}

static int rtl_pe_probe(struct platform_device *pdev)
{
	struct rtl_pe_ctrl *ctrl;
	void __iomem *sram_base;
	u32 pe_hz, peaxi_hz;
	unsigned int i;
	int ret;

	ctrl = devm_kzalloc(&pdev->dev, sizeof(*ctrl), GFP_KERNEL);
	if (!ctrl)
		return -ENOMEM;

	ctrl->dev = &pdev->dev;
	mutex_init(&ctrl->lock);
	INIT_DELAYED_WORK(&ctrl->wdt_work, rtl_pe_wdt_fn);

	ret = dma_coerce_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ctrl->glb_regmap = syscon_regmap_lookup_by_compatible("realtek,taurus-soc");
	if (IS_ERR(ctrl->glb_regmap)) {
		ctrl->glb_regmap = NULL;
		ctrl->glb = devm_ioremap(&pdev->dev, TAURUS_GLB_BASE, TAURUS_GLB_SIZE);
	}
	ctrl->dma_base = devm_ioremap(&pdev->dev, TAURUS_DMA_LSO_BASE,
				      TAURUS_DMA_LSO_SIZE);
	sram_base = devm_ioremap(&pdev->dev, TAURUS_SRAM_BASE, TAURUS_SRAM_SIZE);
	if ((!ctrl->glb_regmap && !ctrl->glb) || !ctrl->dma_base || !sram_base)
		return -ENOMEM;

	ctrl->pe_clk = devm_clk_get_optional(&pdev->dev, "pe");
	if (IS_ERR(ctrl->pe_clk))
		ctrl->pe_clk = NULL;
	ctrl->peaxi_clk = devm_clk_get_optional(&pdev->dev, "peaxi");
	if (IS_ERR(ctrl->peaxi_clk))
		ctrl->peaxi_clk = NULL;

	INIT_WORK(&ctrl->dma_reset_work, rtl_pe_dma_reset_work_fn);
	get_random_bytes(&ctrl->enc_fp_key0, sizeof(ctrl->enc_fp_key0));
	get_random_bytes(&ctrl->enc_fp_key1, sizeof(ctrl->enc_fp_key1));

	for (i = 0; i < RTL_PE_NUM_CORES; i++) {
		struct rtl_pe_core *pe = &ctrl->cores[i];

		pe->ctrl = ctrl;
		pe->id = i;
		pe->state = RTL_PE_STOPPED;
		pe->mode = RTL_PE_MODE_OFF;
		pe->dma_vp_id = 0xffU;
		spin_lock_init(&pe->dp_lock);
		hrtimer_setup(&pe->dp_reclaim_timer, rtl_pe_reclaim_timer_fn,
			      CLOCK_MONOTONIC, HRTIMER_MODE_REL_SOFT);
		pe->fq_target_us = 5000U;
		pe->fq_interval_us = 100000U;
		pe->fq_quantum = 1514U;
		pe->fq_limit = 224U;
		pe->fq_ecn = 1U;
		pe->direct_rx_ldpid = 0x19U; /* default: re-inject into L3FE */
		strscpy(pe->fw_name, RTL_PE_DEFAULT_FW, sizeof(pe->fw_name));

		pe->atu = devm_ioremap(&pdev->dev,
				       TAURUS_ATU0_BASE + i * TAURUS_ATU_STRIDE,
				       TAURUS_ATU_SIZE);
		if (!pe->atu)
			return -ENOMEM;
		pe->sram = sram_base + TAURUS_SRAM_CORE_OFF(i);
		pe->clk_gated = !!(rtl_pe_glb_read(ctrl, TAURUS_GLB_CFG_OFF) &
				   TAURUS_CFG_PD_OFFLOAD(i));
	}

	WRITE_ONCE(g_pe_ctrl, ctrl);
	platform_set_drvdata(pdev, ctrl);

	ctrl->reboot_nb.notifier_call = rtl_pe_reboot_notify;
	register_reboot_notifier(&ctrl->reboot_nb);

	ret = rtl_pe_attach_ni_hook(&pdev->dev);
	if (ret)
		goto err_hook;

	ctrl->root_kobj = kobject_create_and_add("rtl9617c_pe", kernel_kobj);
	if (!ctrl->root_kobj) {
		ret = -ENOMEM;
		goto err_root_create;
	}

	ret = sysfs_create_group(ctrl->root_kobj, &pe_root_group);
	if (ret)
		goto err_root;

	for (i = 0; i < RTL_PE_NUM_CORES; i++) {
		struct rtl_pe_core *pe = &ctrl->cores[i];
		struct rtl_pe_kobj *pk;

		pk = kzalloc(sizeof(*pk), GFP_KERNEL);
		if (!pk) {
			ret = -ENOMEM;
			goto err_cores;
		}
		pk->pe = pe;
		ret = kobject_init_and_add(&pk->kobj, &pe_core_ktype,
					   ctrl->root_kobj, "pe%u", i);
		if (ret) {
			pk->pe = NULL;
			kobject_put(&pk->kobj);
			goto err_cores;
		}
		pe->pk = pk;
	}

	rtl_pe_read_clks(ctrl, &pe_hz, &peaxi_hz);
	dev_info(&pdev->dev, "RTL9617C dual Taroko MIPS32 PE data-plane driver ready (PE %u MHz, AXI %u MHz)\n",
		 pe_hz / 1000000U, peaxi_hz / 1000000U);
	return 0;

err_cores:
	while (i--) {
		if (ctrl->cores[i].pk) {
			kobject_del(&ctrl->cores[i].pk->kobj);
			WRITE_ONCE(ctrl->cores[i].pk->pe, NULL);
			kobject_put(&ctrl->cores[i].pk->kobj);
			ctrl->cores[i].pk = NULL;
		}
	}
	sysfs_remove_group(ctrl->root_kobj, &pe_root_group);
err_root:
	kobject_put(ctrl->root_kobj);
err_root_create:
	rtl_pe_quiesce_all(ctrl);
err_hook:
	unregister_reboot_notifier(&ctrl->reboot_nb);
	WRITE_ONCE(g_pe_ctrl, NULL);
	return ret;
}

static void rtl_pe_remove(struct platform_device *pdev)
{
	struct rtl_pe_ctrl *ctrl = platform_get_drvdata(pdev);
	unsigned int i;

	for (i = 0; i < RTL_PE_NUM_CORES; i++) {
		if (ctrl->cores[i].pk) {
			kobject_del(&ctrl->cores[i].pk->kobj);
			WRITE_ONCE(ctrl->cores[i].pk->pe, NULL);
			kobject_put(&ctrl->cores[i].pk->kobj);
			ctrl->cores[i].pk = NULL;
		}
	}
	sysfs_remove_group(ctrl->root_kobj, &pe_root_group);
	kobject_put(ctrl->root_kobj);

	unregister_reboot_notifier(&ctrl->reboot_nb);
	rtl_pe_quiesce_all(ctrl);
	WRITE_ONCE(g_pe_ctrl, NULL);

	for (i = 0; i < RTL_PE_NUM_CORES; i++) {
		rtl_pe_zero_crypto_dma_locked(&ctrl->cores[i]);
		if (ctrl->cores[i].rx_pool) {
			dma_free_coherent(ctrl->dev, RTL_PE_RX_POOL_BYTES,
					  ctrl->cores[i].rx_pool,
					  ctrl->cores[i].rx_pool_dma);
			ctrl->cores[i].rx_pool = NULL;
		}
		if (ctrl->cores[i].pool) {
			memzero_explicit(ctrl->cores[i].pool, RTL_PE_POOL_BYTES);
			dma_wmb();
			dma_free_coherent(ctrl->dev, RTL_PE_POOL_BYTES,
					  ctrl->cores[i].pool, ctrl->cores[i].pool_dma);
			ctrl->cores[i].pool = NULL;
		}
		if (ctrl->cores[i].mem) {
			dma_free_coherent(ctrl->dev, RTL_PE_MEM_SIZE,
					  ctrl->cores[i].mem, ctrl->cores[i].dma);
			ctrl->cores[i].mem = NULL;
		}
		memzero_explicit(ctrl->cores[i].ipsec_sas,
				 sizeof(ctrl->cores[i].ipsec_sas));
	}
}

static void rtl_pe_shutdown(struct platform_device *pdev)
{
	struct rtl_pe_ctrl *ctrl = platform_get_drvdata(pdev);

	if (ctrl)
		rtl_pe_quiesce_all(ctrl);
}

static const struct of_device_id rtl_pe_of_match[] = {
	{ .compatible = "realtek,taurus-pe" },
	{ }
};
MODULE_DEVICE_TABLE(of, rtl_pe_of_match);

static struct platform_driver rtl_pe_driver = {
	.probe = rtl_pe_probe,
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 11, 0)
	.remove = rtl_pe_remove,
#else
	.remove_new = rtl_pe_remove,
#endif
	.shutdown = rtl_pe_shutdown,
	.driver = {
		.name = "rtl9617c-pe",
		.of_match_table = rtl_pe_of_match,
	},
};

static int __init rtl_pe_init(void)
{
	int ret;

	ret = platform_driver_register(&rtl_pe_driver);
	if (ret)
		return ret;

	/* Allow live insmod on existing RTL9617C DTBs lacking realtek,taurus-pe */
	if (!g_pe_ctrl && of_machine_is_compatible("realtek,rtl9617c")) {
		g_fallback_pdev = platform_device_register_simple("rtl9617c-pe", -1, NULL, 0);
		if (IS_ERR(g_fallback_pdev)) {
			ret = PTR_ERR(g_fallback_pdev);
			g_fallback_pdev = NULL;
			platform_driver_unregister(&rtl_pe_driver);
			return ret;
		}
	}
	return 0;
}

static void __exit rtl_pe_exit(void)
{
	if (g_fallback_pdev) {
		platform_device_unregister(g_fallback_pdev);
		g_fallback_pdev = NULL;
	}
	platform_driver_unregister(&rtl_pe_driver);
}

module_init(rtl_pe_init);
module_exit(rtl_pe_exit);

MODULE_AUTHOR("crysister");
MODULE_DESCRIPTION("Realtek RTL9617C (Taurus) dual Taroko MIPS32 PE base driver");
MODULE_LICENSE("GPL");
