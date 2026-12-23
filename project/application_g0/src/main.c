/*
 * Sailing GPS compass — main application
 *
 * Initialisation order:
 *   1. GNSS
 *   2. NVS settings + config
 *   3. AHRS (sensors)
 *   4. Nav library
 *   5. Data engine thread
 *   6. Data processor thread
 *   7. LoRa comms threads (if enabled)
 *   8. Display engine thread
 *
 * The main thread then watches the power button.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "config.h"
#include "data_engine.h"
#include "data_processor.h"
#include "lora_comms.h"
#include "display_engine.h"

#include <ahrs.h>
#include <nav.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/regulator.h>
#include <zephyr/pm/device.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

/* ── Power button ────────────────────────────────────────────────────────── */

#define PWR_OFF_HOLD_MS 2000
#define PWR_POLL_MS     50

static const struct gpio_dt_spec pwr_btn =
	GPIO_DT_SPEC_GET(DT_NODELABEL(pwr_btn), gpios);
static const struct device *const ldo_hold =
	DEVICE_DT_GET(DT_NODELABEL(ldo_hold));

/* Power off on a long press. The button must be seen released first, so the
 * press that turned the unit on does not count. */
static void power_button_watch(void)
{
	bool released = false;
	int held_ms = 0;
	int ret;

	ret = gpio_pin_configure_dt(&pwr_btn, GPIO_INPUT);
	if (ret < 0) {
		LOG_ERR("pwr_btn configure failed: %d", ret);
		return;
	}

	while (1) {
		if (gpio_pin_get_dt(&pwr_btn) == 0) {
			released = true;
			held_ms = 0;
		} else if (released) {
			held_ms += PWR_POLL_MS;
			if (held_ms >= PWR_OFF_HOLD_MS) {
				released = false;
				LOG_INF("Powering off");
				ret = regulator_disable(ldo_hold);
				if (ret < 0) {
					LOG_ERR("Power off failed: %d", ret);
				}
			}
		}
		k_msleep(PWR_POLL_MS);
	}
}

/* ── Main ────────────────────────────────────────────────────────────────── */

int main(void)
{
	int ret;

	/* 1. Resume the GNSS driver — starts suspended with CONFIG_PM_DEVICE. */
	ret = pm_device_action_run(DEVICE_DT_GET(DT_NODELABEL(gnss)),
				   PM_DEVICE_ACTION_RESUME);
	if (ret < 0 && ret != -EALREADY) {
		LOG_ERR("GNSS resume failed: %d", ret);
	}

	/* 2. Load config from NVS flash. */
	ret = config_init();
	if (ret < 0) {
		LOG_WRN("config_init failed (%d), continuing with defaults", ret);
	}

	const struct app_config *cfg = config_get();

	/* 3. Initialise AHRS with calibration values from config. */
	const struct device *imu = DEVICE_DT_GET(DT_ALIAS(accel0));
	const struct device *mag = DEVICE_DT_GET(DT_ALIAS(mag0));

	ret = ahrs_init(imu, mag);
	if (ret < 0) {
		LOG_ERR("ahrs_init failed: %d", ret);
	} else {
		ahrs_set_mag_calibration(cfg->hard_iron,
					 (const float (*)[3])cfg->soft_iron);
		ahrs_set_accel_offset(cfg->accel_offset);
	}

	/* 4. Initialise nav library. */
	nav_init();

	/* 5. Start data engine (spawns thread; GNSS callback registered statically). */
	ret = data_engine_init();
	if (ret < 0) {
		LOG_ERR("data_engine_init failed: %d", ret);
	}

	/* 6. Start data processor. */
	ret = data_processor_init();
	if (ret < 0) {
		LOG_ERR("data_processor_init failed: %d", ret);
	}

	/* 7. Start LoRa comms if enabled in config. */
	if (cfg->lora.enabled) {
		ret = lora_comms_init();
		if (ret < 0) {
			LOG_ERR("lora_comms_init failed: %d", ret);
		}
	} else {
		LOG_INF("LoRa disabled in config");
	}

	/* 8. Start display engine (last — benefits from fully initialised system). */
	ret = display_engine_init();
	if (ret < 0) {
		LOG_ERR("display_engine_init failed: %d", ret);
	}

	LOG_INF("Tracker started");

	config_set_sample_rate(DATA_RATE_10HZ);

	power_button_watch();

	return 0;
}
