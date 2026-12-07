// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MSM8956/MSM8976 CPU clock controller
 *
 * Ported from the Samsung 3.10 clock-cpu-8976.c. The Cortex-A53 cluster, the
 * Cortex-A72 cluster and the CCI each have a mux and half-integer divider
 * fed by an HFPLL, half of its rate, GPLL0 or GPLL4.
 */

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/regmap.h>
#include <linux/smp.h>

#include <dt-bindings/clock/qcom,msm8976-cpucc.h>

#include "clk-regmap.h"
#include "clk-regmap-mux-div.h"

#define CPUCC_CMD_RCGR		0x0
#define CPUCC_CMD_RCGR_UPDATE	BIT(0)
#define CPUCC_CFG_RCGR		0x4
#define CPUCC_CBCR		0x8
#define CPUCC_CBCR_EN		BIT(0)

/* Source select values of the muxes */
#define SRC_GPLL4		1
#define SRC_PLL_MAIN		3
#define SRC_GPLL0		4
#define SRC_PLL			5

/* GPLL0 is 800 MHz: these dividers give the safe 400 MHz and 200 MHz */
#define SAFE_DIV_CPU		3
#define SAFE_DIV_CCI		7

static const char * const pll_names[] = { "a53pll", "a72pll", "ccipll" };
static const char * const mux_names[] = { "a53mux", "a72mux", "ccimux" };

static const u32 a53_parent_map[] = { SRC_PLL, SRC_PLL_MAIN, SRC_GPLL0, SRC_GPLL4 };
static const u32 a72_parent_map[] = { SRC_PLL_MAIN, SRC_GPLL0, SRC_GPLL4, SRC_PLL };
static const u32 cci_parent_map[] = { SRC_PLL_MAIN, SRC_GPLL0, SRC_PLL };

/* Below L2 retention (244/272 us) and L2 PC (419/899 us) */
#define CPU_LATENCY_NO_L2_PC_US	200

struct cpucc_cluster {
	struct clk_regmap_mux_div md;
	struct notifier_block mux_nb;
	struct pm_qos_request qos_req;
	cpumask_t cpumask;
	unsigned int qos_active;
	bool has_qos;
	u32 safe_div;
};

static const struct regmap_config cpucc_regmap_config = {
	.reg_bits	= 32,
	.reg_stride	= 4,
	.val_bits	= 32,
	.max_register	= 0xc,
};

static void cpucc_wake_cpu(void *unused)
{
}

static void cpucc_qos_remove(void *data)
{
	cpu_latency_qos_remove_request(data);
}

static void cpucc_cluster_get(struct cpucc_cluster *cl)
{
	if (!cl->has_qos)
		return;

	/*
	 * Prevent cluster L2 power collapse and wake one core in the target
	 * cluster while reprogramming its PLL/RCG (stock 3.10 clock-cpu-8976).
	 */
	if (!cl->qos_active++) {
		cpu_latency_qos_update_request(&cl->qos_req,
					       CPU_LATENCY_NO_L2_PC_US);
		smp_call_function_any(&cl->cpumask, cpucc_wake_cpu, NULL, 1);
	}
}

static void cpucc_cluster_put(struct cpucc_cluster *cl)
{
	if (!cl->has_qos)
		return;

	if (cl->qos_active && !--cl->qos_active)
		cpu_latency_qos_update_request(&cl->qos_req,
					       PM_QOS_DEFAULT_VALUE);
}

/*
 * Switch to a safe source while the PLL is reprogrammed. The mux is moved
 * back by the clock framework once the new rate is set.
 */
static int cpucc_notifier_cb(struct notifier_block *nb, unsigned long event,
			     void *data)
{
	struct clk_regmap_mux_div *md = container_of(nb,
						struct clk_regmap_mux_div,
						clk_nb);
	struct cpucc_cluster *cl = container_of(md, struct cpucc_cluster, md);
	int ret = 0;

	if (event == PRE_RATE_CHANGE) {
		cpucc_cluster_get(cl);
		ret = mux_div_set_src_div(md, SRC_GPLL0, cl->safe_div);
		if (ret)
			cpucc_cluster_put(cl);
	} else if (event == POST_RATE_CHANGE || event == ABORT_RATE_CHANGE) {
		cpucc_cluster_put(cl);
	}

	return notifier_from_errno(ret);
}

static int cpucc_mux_notifier_cb(struct notifier_block *nb, unsigned long event,
				 void *data)
{
	struct cpucc_cluster *cl = container_of(nb, struct cpucc_cluster,
						mux_nb);

	if (event == PRE_RATE_CHANGE)
		cpucc_cluster_get(cl);
	else if (event == POST_RATE_CHANGE || event == ABORT_RATE_CHANGE)
		cpucc_cluster_put(cl);

	return NOTIFY_OK;
}

static int cpucc_register_cluster(struct device *dev, struct regmap *regmap,
				  struct clk_hw_onecell_data *data,
				  unsigned int id)
{
	struct clk_parent_data pdata[4] = { };
	struct clk_init_data init = { };
	struct cpucc_cluster *cl;
	struct clk_hw *pll_main;
	struct clk *pll;
	char *name;
	int ret, np;

	cl = devm_kzalloc(dev, sizeof(*cl), GFP_KERNEL);
	if (!cl)
		return -ENOMEM;

	name = devm_kasprintf(dev, GFP_KERNEL, "%s_pll_main", pll_names[id]);
	if (!name)
		return -ENOMEM;

	/* Half of the HFPLL rate, a separate mux input */
	pll_main = devm_clk_hw_register_fixed_factor_index(dev, name, id,
						CLK_SET_RATE_PARENT, 1, 2);
	if (IS_ERR(pll_main))
		return PTR_ERR(pll_main);

	if (id == CPUCC_CCI) {
		pdata[0].hw = pll_main;
		pdata[1].fw_name = "gpll0";
		pdata[2].fw_name = pll_names[id];
		np = 3;
		cl->md.parent_map = cci_parent_map;
		cl->safe_div = SAFE_DIV_CCI;
	} else if (id == CPUCC_A72) {
		/*
		 * Prefer pll_main (/2, 50% duty cycle) over raw pll so mid
		 * OPPs such as 883.2 MHz use 1766.4 MHz / 2 instead of an
		 * asymmetric /1.5 half-integer divider (stock 3.10 a72ssmux).
		 */
		pdata[0].hw = pll_main;
		pdata[1].fw_name = "gpll0";
		pdata[2].fw_name = "gpll4";
		pdata[3].fw_name = pll_names[id];
		np = 4;
		cl->md.parent_map = a72_parent_map;
		cl->safe_div = SAFE_DIV_CPU;
	} else {
		pdata[0].fw_name = pll_names[id];
		pdata[1].hw = pll_main;
		pdata[2].fw_name = "gpll0";
		pdata[3].fw_name = "gpll4";
		np = 4;
		cl->md.parent_map = a53_parent_map;
		cl->safe_div = SAFE_DIV_CPU;
	}

	init.name = mux_names[id];
	init.parent_data = pdata;
	init.num_parents = np;
	init.ops = &clk_regmap_mux_div_ops;
	init.flags = CLK_IS_CRITICAL | CLK_SET_RATE_PARENT;

	cl->md.clkr.hw.init = &init;
	cl->md.clkr.regmap = regmap;
	cl->md.reg_offset = 0;
	cl->md.hid_width = 5;
	cl->md.hid_shift = 0;
	cl->md.src_width = 3;
	cl->md.src_shift = 8;

	pll = devm_clk_get(dev, pll_names[id]);
	if (IS_ERR(pll))
		return dev_err_probe(dev, PTR_ERR(pll), "no %s clock\n",
				     pll_names[id]);

	cl->md.pclk = pll;
	cl->md.clk_nb.notifier_call = cpucc_notifier_cb;
	ret = devm_clk_notifier_register(dev, pll, &cl->md.clk_nb);
	if (ret)
		return dev_err_probe(dev, ret, "notifier for %s failed\n",
				     mux_names[id]);

	/*
	 * Like the stock 3.10 early_initcall (cpu_clock_a72_init), start the
	 * Cortex-A72 cluster on GPLL0 (800 MHz, div=1) and enable its core
	 * branch BEFORE registering with CCF so get_parent/recalc_rate read a
	 * valid source instead of src=0 (rate=0), which breaks cpufreq-dt.
	 */
	if (id == CPUCC_A72) {
		u32 val;
		int count;

		ret = regmap_update_bits(regmap, CPUCC_CFG_RCGR,
					 GENMASK(10, 8) | GENMASK(4, 0),
					 (SRC_GPLL0 << 8) | 1);
		if (ret)
			return ret;

		ret = regmap_update_bits(regmap, CPUCC_CMD_RCGR,
					 CPUCC_CMD_RCGR_UPDATE,
					 CPUCC_CMD_RCGR_UPDATE);
		if (ret)
			return ret;

		for (count = 500; count > 0; count--) {
			ret = regmap_read(regmap, CPUCC_CMD_RCGR, &val);
			if (ret)
				return ret;
			if (!(val & CPUCC_CMD_RCGR_UPDATE))
				break;
			udelay(1);
		}
		if (!count) {
			dev_err(dev, "a72mux: RCG did not update\n");
			return -EBUSY;
		}

		regmap_update_bits(regmap, CPUCC_CBCR, CPUCC_CBCR_EN,
				   CPUCC_CBCR_EN);
		cl->md.src = SRC_GPLL0;
		cl->md.div = 1;
	}

	ret = devm_clk_register_regmap(dev, &cl->md.clkr);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register %s\n",
				     mux_names[id]);

	if (id != CPUCC_CCI) {
		int cpu;

		for_each_possible_cpu(cpu) {
			struct device_node *cpu_np = of_cpu_device_node_get(cpu);
			struct of_phandle_args clkspec;

			if (!cpu_np)
				continue;
			if (!of_parse_phandle_with_args(cpu_np, "clocks",
							"#clock-cells", 0,
							&clkspec)) {
				if (clkspec.np == dev->of_node &&
				    clkspec.args_count > 0 &&
				    clkspec.args[0] == id)
					cpumask_set_cpu(cpu, &cl->cpumask);
				of_node_put(clkspec.np);
			}
			of_node_put(cpu_np);
		}

		if (!cpumask_empty(&cl->cpumask)) {
			cpu_latency_qos_add_request(&cl->qos_req,
						    PM_QOS_DEFAULT_VALUE);
			ret = devm_add_action_or_reset(dev, cpucc_qos_remove,
						       &cl->qos_req);
			if (ret)
				return ret;
			cl->has_qos = true;

			cl->mux_nb.notifier_call = cpucc_mux_notifier_cb;
			ret = devm_clk_notifier_register(dev, cl->md.clkr.hw.clk,
							 &cl->mux_nb);
			if (ret)
				return dev_err_probe(dev, ret,
						     "mux notifier for %s failed\n",
						     mux_names[id]);
		}
	}

	data->hws[id] = &cl->md.clkr.hw;

	return 0;
}

static int cpucc_msm8976_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *data;
	unsigned int i;
	int ret;

	data = devm_kzalloc(dev, struct_size(data, hws, ARRAY_SIZE(mux_names)),
			    GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->num = ARRAY_SIZE(mux_names);

	for (i = 0; i < ARRAY_SIZE(mux_names); i++) {
		struct resource *res;
		struct regmap *regmap;
		void __iomem *base;

		/*
		 * The Cortex-A72 mux lies inside the register range of the
		 * APCS mailbox, which owns it, so the region is not requested.
		 */
		res = platform_get_resource(pdev, IORESOURCE_MEM, i);
		if (!res)
			return -EINVAL;

		base = devm_ioremap(dev, res->start, resource_size(res));
		if (!base)
			return -ENOMEM;

		regmap = devm_regmap_init_mmio(dev, base, &cpucc_regmap_config);
		if (IS_ERR(regmap))
			return PTR_ERR(regmap);

		ret = cpucc_register_cluster(dev, regmap, data, i);
		if (ret)
			return ret;
	}

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
}

static const struct of_device_id cpucc_msm8976_match_table[] = {
	{ .compatible = "qcom,msm8976-cpucc" },
	{ }
};
MODULE_DEVICE_TABLE(of, cpucc_msm8976_match_table);

static struct platform_driver cpucc_msm8976_driver = {
	.probe = cpucc_msm8976_probe,
	.driver = {
		.name = "qcom-msm8976-cpucc",
		.of_match_table = cpucc_msm8976_match_table,
	},
};
/*
 * Switch the Cortex-A72 cluster (CPU4-7) from bootloader reset XO (19.2 MHz)
 * to GPLL0 (800 MHz, div=1) right after SMP brings CPU4-7 online. Without this,
 * tasks migrated onto the big cluster run ~42x slower until cpucc probes.
 */
static int __init cpucc_msm8976_a72_early_init(void)
{
	struct device_node *np;
	void __iomem *base;
	u32 val;
	int count;

	np = of_find_compatible_node(NULL, NULL, "qcom,msm8976-cpucc");
	if (!np)
		return 0;

	base = of_iomap(np, CPUCC_A72);
	of_node_put(np);
	if (!base)
		return -ENOMEM;

	val = readl(base + CPUCC_CFG_RCGR);
	val &= ~(GENMASK(10, 8) | GENMASK(4, 0));
	val |= (SRC_GPLL0 << 8) | 1;
	writel(val, base + CPUCC_CFG_RCGR);

	val = readl(base + CPUCC_CMD_RCGR) | CPUCC_CMD_RCGR_UPDATE;
	writel(val, base + CPUCC_CMD_RCGR);

	for (count = 500; count > 0; count--) {
		if (!(readl(base + CPUCC_CMD_RCGR) & CPUCC_CMD_RCGR_UPDATE))
			break;
		udelay(1);
	}
	if (!count)
		pr_err("qcom-msm8976-cpucc: early a72mux RCG did not update\n");
	else
		writel(readl(base + CPUCC_CBCR) | CPUCC_CBCR_EN,
		       base + CPUCC_CBCR);

	iounmap(base);
	return 0;
}
core_initcall(cpucc_msm8976_a72_early_init);

module_platform_driver(cpucc_msm8976_driver);

MODULE_DESCRIPTION("Qualcomm MSM8956/MSM8976 CPU clock controller driver");
MODULE_LICENSE("GPL");
