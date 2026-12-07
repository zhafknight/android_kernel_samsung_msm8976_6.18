// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2018, The Linux Foundation. All rights reserved.

#include <linux/kernel.h>
#include <linux/export.h>
#include <linux/regmap.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/clk-provider.h>
#include <linux/spinlock.h>

#include "clk-regmap.h"
#include "clk-hfpll.h"

#define PLL_OUTCTRL		BIT(0)
#define PLL_BYPASSNL		BIT(1)
#define PLL_RESET_N		BIT(2)
#define SPM_FORCE_EVENT_OFF	0x4

/*
 * Force/release L2 or CCI SPM lock event bits (stock 3.10 clock-pll.c).
 * When a CPU/CCI PLL is turned off (e.g. cluster running on GPLL0 at 400 MHz),
 * forcing its SPM lock event high prevents L2/CCI power collapse exit from
 * stalling forever waiting for a disabled PLL to lock.
 */
static void clk_hfpll_spm_event(struct clk_hfpll *h, bool force)
{
	const struct hfpll_data *hd = h->d;
	void __iomem *en_reg, *ev_reg;
	u32 val;

	if (!h->spm_base)
		return;

	en_reg = h->spm_base + hd->spm_event_offset;
	ev_reg = en_reg + SPM_FORCE_EVENT_OFF;

	if (force) {
		val = readl_relaxed(en_reg) | BIT(hd->spm_event_bit);
		writel_relaxed(val, en_reg);
		mb();

		val = readl_relaxed(ev_reg) | BIT(hd->spm_event_bit);
		writel_relaxed(val, ev_reg);
		mb();
	} else {
		val = readl_relaxed(ev_reg) & ~BIT(hd->spm_event_bit);
		writel_relaxed(val, ev_reg);
		mb();

		val = readl_relaxed(en_reg) & ~BIT(hd->spm_event_bit);
		writel_relaxed(val, en_reg);
		mb();
	}
}

static void __clk_hfpll_configure_vco(struct clk_hfpll *h, unsigned long rate,
				      u32 user_val)
{
	struct hfpll_data const *hd = h->d;
	struct regmap *regmap = h->clkr.regmap;
	bool is_low_vco = rate <= hd->low_vco_max_rate;

	if (hd->low_vco_config_val)
		regmap_write(regmap, hd->config_reg,
			     is_low_vco ? hd->low_vco_config_val : hd->config_val);

	if (hd->user_reg && hd->user_vco_mask) {
		if (hd->low_vco_mask_set ? is_low_vco : !is_low_vco)
			user_val |= hd->user_vco_mask;
		else
			user_val &= ~hd->user_vco_mask;
		regmap_write(regmap, hd->user_reg, user_val);
	}
}

/* Initialize a HFPLL at a given rate and enable it. */
static void __clk_hfpll_init_once(struct clk_hw *hw)
{
	struct clk_hfpll *h = to_clk_hfpll(hw);
	struct hfpll_data const *hd = h->d;
	struct regmap *regmap = h->clkr.regmap;

	if (likely(h->init_done))
		return;

	/* Configure PLL parameters for integer mode. */
	if (hd->config_val)
		regmap_write(regmap, hd->config_reg, hd->config_val);
	regmap_write(regmap, hd->m_reg, 0);
	regmap_write(regmap, hd->n_reg, 1);

	if (hd->user_reg) {
		if (hd->user_vco_mask) {
			__clk_hfpll_configure_vco(h, clk_hw_get_rate(hw),
						  hd->user_val);
		} else {
			regmap_write(regmap, hd->user_reg, hd->user_val);
		}
	}

	/* Write L_VAL from conf if it exist */
	if (hd->l_val)
		regmap_write(regmap, hd->l_reg, hd->l_val);

	if (hd->droop_reg)
		regmap_write(regmap, hd->droop_reg, hd->droop_val);

	h->init_done = true;
}

static void __clk_hfpll_enable(struct clk_hw *hw)
{
	struct clk_hfpll *h = to_clk_hfpll(hw);
	struct hfpll_data const *hd = h->d;
	struct regmap *regmap = h->clkr.regmap;
	u32 val;

	__clk_hfpll_init_once(hw);

	clk_hfpll_spm_event(h, false);

	/* Disable PLL bypass mode. */
	regmap_update_bits(regmap, hd->mode_reg, PLL_BYPASSNL, PLL_BYPASSNL);

	/*
	 * H/W requires a 5us delay between disabling the bypass and
	 * de-asserting the reset. Delay 10us just to be safe.
	 */
	udelay(10);

	/* De-assert active-low PLL reset. */
	regmap_update_bits(regmap, hd->mode_reg, PLL_RESET_N, PLL_RESET_N);

	/* Wait for PLL to lock. */
	if (hd->status_reg) {
		/*
		 * MSM8976 HFPLL / SR-PLL require a post-reset settling delay
		 * before polling lock, plus a second lock-bit read 1us later
		 * to reject transient false locks (stock 3.10 clock-pll.c).
		 */
		if (hd->lock_delay_us)
			udelay(hd->lock_delay_us);

		/*
		 * Busy wait. Should never timeout, we add a timeout to
		 * prevent any sort of stall. Status lock_bit is 1 when locked.
		 */
		regmap_read_poll_timeout_atomic(regmap, hd->status_reg, val,
						(val & BIT(hd->lock_bit)) &&
						(udelay(1),
						 !regmap_read(regmap, hd->status_reg, &val) &&
						 (val & BIT(hd->lock_bit))),
						1, 100 * USEC_PER_MSEC);
	} else {
		udelay(60);
	}

	/* Enable PLL output. */
	regmap_update_bits(regmap, hd->mode_reg, PLL_OUTCTRL, PLL_OUTCTRL);
}

/* Enable an already-configured HFPLL. */
static int clk_hfpll_enable(struct clk_hw *hw)
{
	unsigned long flags;
	struct clk_hfpll *h = to_clk_hfpll(hw);
	struct hfpll_data const *hd = h->d;
	struct regmap *regmap = h->clkr.regmap;
	u32 mode;

	spin_lock_irqsave(&h->lock, flags);
	regmap_read(regmap, hd->mode_reg, &mode);
	if (!(mode & (PLL_BYPASSNL | PLL_RESET_N | PLL_OUTCTRL)))
		__clk_hfpll_enable(hw);
	spin_unlock_irqrestore(&h->lock, flags);

	return 0;
}

static void __clk_hfpll_disable(struct clk_hfpll *h)
{
	struct hfpll_data const *hd = h->d;
	struct regmap *regmap = h->clkr.regmap;

	clk_hfpll_spm_event(h, true);

	/*
	 * Disable the PLL output, disable test mode, enable the bypass mode,
	 * and assert the reset.
	 */
	regmap_update_bits(regmap, hd->mode_reg,
			   PLL_BYPASSNL | PLL_RESET_N | PLL_OUTCTRL, 0);
}

static void clk_hfpll_disable(struct clk_hw *hw)
{
	struct clk_hfpll *h = to_clk_hfpll(hw);
	unsigned long flags;

	spin_lock_irqsave(&h->lock, flags);
	__clk_hfpll_disable(h);
	spin_unlock_irqrestore(&h->lock, flags);
}

static int clk_hfpll_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	struct clk_hfpll *h = to_clk_hfpll(hw);
	struct hfpll_data const *hd = h->d;
	unsigned long rrate;

	req->rate = clamp(req->rate, hd->min_rate, hd->max_rate);

	rrate = DIV_ROUND_UP(req->rate, req->best_parent_rate) * req->best_parent_rate;
	if (rrate > hd->max_rate)
		rrate -= req->best_parent_rate;

	req->rate = rrate;
	return 0;
}

/*
 * For optimization reasons, assumes no downstream clocks are actively using
 * it.
 */
static int clk_hfpll_set_rate(struct clk_hw *hw, unsigned long rate,
			      unsigned long parent_rate)
{
	struct clk_hfpll *h = to_clk_hfpll(hw);
	struct hfpll_data const *hd = h->d;
	struct regmap *regmap = h->clkr.regmap;
	unsigned long flags;
	u32 l_val, val;
	bool enabled;

	l_val = rate / parent_rate;

	spin_lock_irqsave(&h->lock, flags);

	enabled = __clk_is_enabled(hw->clk);
	if (enabled)
		__clk_hfpll_disable(h);

	__clk_hfpll_init_once(hw);

	/* Pick the right VCO. */
	if (hd->user_reg && hd->user_vco_mask) {
		regmap_read(regmap, hd->user_reg, &val);
		__clk_hfpll_configure_vco(h, rate, val);
	}

	regmap_write(regmap, hd->l_reg, l_val);

	if (enabled)
		__clk_hfpll_enable(hw);

	spin_unlock_irqrestore(&h->lock, flags);

	return 0;
}

static unsigned long clk_hfpll_recalc_rate(struct clk_hw *hw,
					   unsigned long parent_rate)
{
	struct clk_hfpll *h = to_clk_hfpll(hw);
	struct hfpll_data const *hd = h->d;
	struct regmap *regmap = h->clkr.regmap;
	u32 l_val;

	regmap_read(regmap, hd->l_reg, &l_val);

	return l_val * parent_rate;
}

static int clk_hfpll_init(struct clk_hw *hw)
{
	struct clk_hfpll *h = to_clk_hfpll(hw);
	struct hfpll_data const *hd = h->d;
	struct regmap *regmap = h->clkr.regmap;
	u32 mode, status;

	regmap_read(regmap, hd->mode_reg, &mode);
	if ((mode & (PLL_BYPASSNL | PLL_RESET_N | PLL_OUTCTRL)) !=
	    (PLL_BYPASSNL | PLL_RESET_N | PLL_OUTCTRL)) {
		clk_hfpll_spm_event(h, true);
		__clk_hfpll_init_once(hw);
		return 0;
	}

	if (hd->status_reg) {
		regmap_read(regmap, hd->status_reg, &status);
		if (!(status & BIT(hd->lock_bit))) {
			WARN(1, "HFPLL %s is ON, but not locked!\n",
			     __clk_get_name(hw->clk));
			clk_hfpll_disable(hw);
			__clk_hfpll_init_once(hw);
			return 0;
		}
	}

	clk_hfpll_spm_event(h, false);
	h->init_done = true;

	return 0;
}

static int hfpll_is_enabled(struct clk_hw *hw)
{
	struct clk_hfpll *h = to_clk_hfpll(hw);
	struct hfpll_data const *hd = h->d;
	struct regmap *regmap = h->clkr.regmap;
	u32 mode;

	regmap_read(regmap, hd->mode_reg, &mode);
	mode &= 0x7;
	return mode == (PLL_BYPASSNL | PLL_RESET_N | PLL_OUTCTRL);
}

const struct clk_ops clk_ops_hfpll = {
	.enable = clk_hfpll_enable,
	.disable = clk_hfpll_disable,
	.is_enabled = hfpll_is_enabled,
	.determine_rate = clk_hfpll_determine_rate,
	.set_rate = clk_hfpll_set_rate,
	.recalc_rate = clk_hfpll_recalc_rate,
	.init = clk_hfpll_init,
};
EXPORT_SYMBOL_GPL(clk_ops_hfpll);
