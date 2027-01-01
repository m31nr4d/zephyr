/*
 * Copyright (c) 2027 David Paul-Beier
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Private watchdog of the Arm Cortex-A9 MPCore (TWD block).
 *
 * Every CPU has its own watchdog at the same address, and an access reaches
 * the one of the CPU that makes it. The 32-bit down-counter runs at
 * PERIPHCLK / (PRESCALER + 1). In watchdog mode it asserts the reset request
 * of its CPU at zero, without an interrupt first; what that request resets
 * is up to the SoC (on the Zynq-7000 SLCR RS_AWDT_CTRL selects the CPU or
 * the whole PS, the PS by default). In timer mode it raises its private
 * interrupt instead. Watchdog mode is only left through a key sequence
 * written to the disable register; until then plain writes to the control
 * register change neither the mode nor the enable bit.
 */

#define DT_DRV_COMPAT arm_cortex_a9_twd_wdt

#include <zephyr/device.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(wdt_arm_twd, CONFIG_WDT_LOG_LEVEL);

#define TWD_WDT_LOAD    0x00U
#define TWD_WDT_CONTROL 0x08U
#define TWD_WDT_INTSTAT 0x0CU
#define TWD_WDT_DISABLE 0x14U

#define TWD_WDT_CONTROL_ENABLE    BIT(0)
#define TWD_WDT_CONTROL_IT_ENABLE BIT(2)
#define TWD_WDT_CONTROL_WD_MODE   BIT(3)
#define TWD_WDT_CONTROL_PRESCALER GENMASK(15, 8)

/* Set when the counter reaches zero in timer mode, write 1 to clear */
#define TWD_WDT_INTSTAT_EVENT BIT(0)

#define TWD_WDT_DISABLE_KEY1 0x12345678U
#define TWD_WDT_DISABLE_KEY2 0x87654321U

#define TWD_WDT_PRESCALER_MAX 256U

struct wdt_arm_twd_config {
	DEVICE_MMIO_ROM;
	uint32_t clk_freq;
	void (*irq_config_func)(void);
	unsigned int irq;
};

struct wdt_arm_twd_data {
	DEVICE_MMIO_RAM;
	struct k_spinlock lock;
	wdt_callback_t callback;
	uint32_t load;
	uint32_t prescaler;
	bool reset_soc;
	bool installed;
	bool enabled;
#ifdef CONFIG_SMP
	/* The CPU whose watchdog was set up */
	uint32_t cpu;
#endif
};

/* Finest prescaler whose 32-bit count reaches the timeout, rounded up */
static int wdt_arm_twd_calc(const struct device *dev, uint32_t timeout_ms, uint32_t *load,
			    uint32_t *prescaler)
{
	const struct wdt_arm_twd_config *config = dev->config;
	uint64_t ticks = DIV_ROUND_UP((uint64_t)config->clk_freq * timeout_ms, MSEC_PER_SEC);
	uint64_t divider = DIV_ROUND_UP(ticks, BIT64(32));

	if (divider > TWD_WDT_PRESCALER_MAX) {
		return -EINVAL;
	}

	/* The counter runs for (PRESCALER + 1) * (LOAD + 1) clock cycles */
	*load = (uint32_t)(DIV_ROUND_UP(ticks, divider) - 1U);
	*prescaler = (uint32_t)(divider - 1U);

	return 0;
}

/* Watchdog and timer access reaches the calling CPU's block only */
static bool wdt_arm_twd_on_setup_cpu(const struct wdt_arm_twd_data *data)
{
#ifdef CONFIG_SMP
	return arch_curr_cpu()->id == data->cpu;
#else
	ARG_UNUSED(data);
	return true;
#endif
}

static void wdt_arm_twd_stop(mm_reg_t base)
{
	/* Leave watchdog mode first (no effect in timer mode), then stop */
	sys_write32(TWD_WDT_DISABLE_KEY1, base + TWD_WDT_DISABLE);
	sys_write32(TWD_WDT_DISABLE_KEY2, base + TWD_WDT_DISABLE);
	sys_write32(0U, base + TWD_WDT_CONTROL);
	sys_write32(TWD_WDT_INTSTAT_EVENT, base + TWD_WDT_INTSTAT);
}

static int wdt_arm_twd_install_timeout(const struct device *dev, const struct wdt_timeout_cfg *cfg)
{
	const struct wdt_arm_twd_config *config = dev->config;
	struct wdt_arm_twd_data *data = dev->data;
	uint32_t flags = cfg->flags & WDT_FLAG_RESET_MASK;
	uint32_t load;
	uint32_t prescaler;
	k_spinlock_key_t key;
	int ret;

	if ((flags != WDT_FLAG_RESET_SOC) && (flags != WDT_FLAG_RESET_NONE)) {
		return -ENOTSUP;
	}

	/* Watchdog mode resets without an interrupt first */
	if ((cfg->callback != NULL) &&
	    ((flags != WDT_FLAG_RESET_NONE) || (config->irq_config_func == NULL))) {
		return -ENOTSUP;
	}

	if ((cfg->window.min != 0U) || (cfg->window.max == 0U)) {
		return -EINVAL;
	}

	ret = wdt_arm_twd_calc(dev, cfg->window.max, &load, &prescaler);
	if (ret < 0) {
		LOG_ERR("Timeout %u ms out of range", cfg->window.max);
		return ret;
	}

	key = k_spin_lock(&data->lock);

	if (data->enabled) {
		ret = -EBUSY;
	} else if (data->installed) {
		ret = -ENOMEM;
	} else {
		data->load = load;
		data->prescaler = prescaler;
		data->reset_soc = (flags == WDT_FLAG_RESET_SOC);
		data->callback = cfg->callback;
		data->installed = true;
	}

	k_spin_unlock(&data->lock, key);

	return ret;
}

static int wdt_arm_twd_setup(const struct device *dev, uint8_t options)
{
	const struct wdt_arm_twd_config *config = dev->config;
	struct wdt_arm_twd_data *data = dev->data;
	mm_reg_t base = DEVICE_MMIO_GET(dev);
	uint32_t control;
	k_spinlock_key_t key;
	int ret = 0;

	if (options != 0U) {
		return -ENOTSUP;
	}

	key = k_spin_lock(&data->lock);

	if (!data->installed) {
		ret = -EINVAL;
	} else if (data->enabled) {
		ret = -EBUSY;
	} else {
		control = FIELD_PREP(TWD_WDT_CONTROL_PRESCALER, data->prescaler) |
			  TWD_WDT_CONTROL_ENABLE;

		if (data->reset_soc) {
			control |= TWD_WDT_CONTROL_WD_MODE;
		} else if (data->callback != NULL) {
			control |= TWD_WDT_CONTROL_IT_ENABLE;
			/*
			 * A private interrupt: its priority, trigger and enable
			 * are banked, so set them up for the calling CPU
			 */
			config->irq_config_func();
		}

#ifdef CONFIG_SMP
		data->cpu = arch_curr_cpu()->id;
#endif
		sys_write32(TWD_WDT_INTSTAT_EVENT, base + TWD_WDT_INTSTAT);
		/* Also loads the counter */
		sys_write32(data->load, base + TWD_WDT_LOAD);
		sys_write32(control, base + TWD_WDT_CONTROL);
		data->enabled = true;
	}

	k_spin_unlock(&data->lock, key);

	return ret;
}

static int wdt_arm_twd_disable(const struct device *dev)
{
	const struct wdt_arm_twd_config *config = dev->config;
	struct wdt_arm_twd_data *data = dev->data;
	k_spinlock_key_t key;
	int ret = 0;

	key = k_spin_lock(&data->lock);

	if (!data->enabled) {
		ret = -EFAULT;
	} else if (!wdt_arm_twd_on_setup_cpu(data)) {
		ret = -EPERM;
	} else {
		wdt_arm_twd_stop(DEVICE_MMIO_GET(dev));
		if (data->callback != NULL) {
			irq_disable(config->irq);
		}
		data->enabled = false;
	}

	if (ret != -EPERM) {
		/* A timeout installed without setup is dropped as well */
		data->installed = false;
		data->callback = NULL;
	}

	k_spin_unlock(&data->lock, key);

	return ret;
}

static int wdt_arm_twd_feed(const struct device *dev, int channel_id)
{
	struct wdt_arm_twd_data *data = dev->data;
	k_spinlock_key_t key;
	int ret = 0;

	if (channel_id != 0) {
		return -EINVAL;
	}

	key = k_spin_lock(&data->lock);

	if (!data->enabled) {
		ret = -EINVAL;
	} else if (!wdt_arm_twd_on_setup_cpu(data)) {
		ret = -EPERM;
	} else {
		sys_write32(data->load, DEVICE_MMIO_GET(dev) + TWD_WDT_LOAD);
	}

	k_spin_unlock(&data->lock, key);

	return ret;
}

static void __maybe_unused wdt_arm_twd_isr(const struct device *dev)
{
	struct wdt_arm_twd_data *data = dev->data;
	mm_reg_t base = DEVICE_MMIO_GET(dev);
	wdt_callback_t callback = NULL;
	k_spinlock_key_t key;

	key = k_spin_lock(&data->lock);

	if (data->enabled && wdt_arm_twd_on_setup_cpu(data) &&
	    ((sys_read32(base + TWD_WDT_INTSTAT) & TWD_WDT_INTSTAT_EVENT) != 0U)) {
		sys_write32(TWD_WDT_INTSTAT_EVENT, base + TWD_WDT_INTSTAT);
		callback = data->callback;
	}

	k_spin_unlock(&data->lock, key);

	/* Called without the lock, so that it can feed the watchdog */
	if (callback != NULL) {
		callback(dev, 0);
	}
}

static DEVICE_API(wdt, wdt_arm_twd_api) = {
	.setup = wdt_arm_twd_setup,
	.disable = wdt_arm_twd_disable,
	.install_timeout = wdt_arm_twd_install_timeout,
	.feed = wdt_arm_twd_feed,
};

static int wdt_arm_twd_init(const struct device *dev)
{
	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE);

	/* Runs on the boot CPU, so it stops that CPU's watchdog only */
	if (IS_ENABLED(CONFIG_WDT_DISABLE_AT_BOOT)) {
		wdt_arm_twd_stop(DEVICE_MMIO_GET(dev));
	}

	return 0;
}

#define WDT_ARM_TWD_IRQ_CONFIG(n)                                                                  \
	static void wdt_arm_twd_irq_config_##n(void)                                               \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), wdt_arm_twd_isr,            \
			    DEVICE_DT_INST_GET(n),                                                 \
			    COND_CODE_1(DT_INST_IRQ_HAS_CELL(n, flags),                            \
					(DT_INST_IRQ(n, flags)), (0)));                            \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}

#define WDT_ARM_TWD_INIT(n)                                                                        \
	BUILD_ASSERT(DT_INST_PROP(n, clock_frequency) > 0, "clock-frequency must be non-zero");    \
	IF_ENABLED(DT_INST_IRQ_HAS_IDX(n, 0), (WDT_ARM_TWD_IRQ_CONFIG(n)))                         \
	static struct wdt_arm_twd_data wdt_arm_twd_data_##n;                                       \
	static const struct wdt_arm_twd_config wdt_arm_twd_config_##n = {                          \
		DEVICE_MMIO_ROM_INIT(DT_DRV_INST(n)),                                              \
		.clk_freq = DT_INST_PROP(n, clock_frequency),                                      \
		.irq_config_func = COND_CODE_1(DT_INST_IRQ_HAS_IDX(n, 0),                          \
					       (wdt_arm_twd_irq_config_##n), (NULL)),              \
		.irq = COND_CODE_1(DT_INST_IRQ_HAS_IDX(n, 0), (DT_INST_IRQN(n)), (0)),             \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(n, wdt_arm_twd_init, NULL, &wdt_arm_twd_data_##n,                    \
			      &wdt_arm_twd_config_##n, POST_KERNEL,                                \
			      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &wdt_arm_twd_api);

DT_INST_FOREACH_STATUS_OKAY(WDT_ARM_TWD_INIT)
