/*
 * Driver da ponte H BTS7960 (modulo IBT-2).
 *
 *   sentido +  : RPWM = duty, LPWM = 0
 *   sentido -  : RPWM = 0,    LPWM = duty
 *   parado     : RPWM = LPWM = 0 e R_EN/L_EN em nivel baixo (ponte desligada)
 *
 * O motor de para-brisa tem reducao por coroa/sem-fim, que e auto-travante:
 * com a ponte desligada o painel fica parado na posicao, sem gastar energia.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include "app.h"

LOG_MODULE_REGISTER(motor, LOG_LEVEL_INF);

#define ZEPHYR_USER DT_PATH(zephyr_user)

static const struct pwm_dt_spec rpwm = PWM_DT_SPEC_GET_BY_NAME(ZEPHYR_USER, rpwm);
static const struct pwm_dt_spec lpwm = PWM_DT_SPEC_GET_BY_NAME(ZEPHYR_USER, lpwm);
static const struct gpio_dt_spec motor_en = GPIO_DT_SPEC_GET(ZEPHYR_USER, motor_en_gpios);

static bool motor_ok;
static int motor_duty; /* ultimo valor aplicado, -100..100 */

/*
 * Corte de seguranca: quem move o motor precisa chamar motor_set() de novo
 * em ate MOTOR_WATCHDOG_MS. Se a malha travar (ex.: I2C preso), o timer
 * desliga o enable da ponte por interrupcao, sem depender das threads.
 */
#define MOTOR_WATCHDOG_MS MAX(500, 3 * CONFIG_APP_MOTOR_CONTROL_PERIOD_MS)

static void motor_watchdog_expired(struct k_timer *t)
{
	ARG_UNUSED(t);
	gpio_pin_set_dt(&motor_en, 0);
}

static K_TIMER_DEFINE(motor_watchdog, motor_watchdog_expired, NULL);

static int set_pct(const struct pwm_dt_spec *spec, int pct)
{
	uint32_t pulse = (uint32_t)(((uint64_t)spec->period * (uint32_t)pct) / 100U);

	return pwm_set_pulse_dt(spec, pulse);
}

int motor_init(void)
{
	/* Primeiro de tudo: ponte desligada */
	if (!gpio_is_ready_dt(&motor_en)) {
		LOG_ERR("GPIO do enable da ponte H nao esta pronto");
		return -ENODEV;
	}
	gpio_pin_configure_dt(&motor_en, GPIO_OUTPUT_INACTIVE);

	if (!pwm_is_ready_dt(&rpwm) || !pwm_is_ready_dt(&lpwm)) {
		LOG_ERR("PWM da ponte H nao esta pronto");
		return -ENODEV;
	}
	set_pct(&rpwm, 0);
	set_pct(&lpwm, 0);
	motor_duty = 0;
	motor_ok = true;
	return 0;
}

bool motor_is_ready(void)
{
	return motor_ok;
}

void motor_set(int duty)
{
	if (!motor_ok) {
		return;
	}

	duty = CLAMP(duty, -100, 100);
	if (IS_ENABLED(CONFIG_APP_MOTOR_INVERT)) {
		duty = -duty;
	}

	if (duty == 0) {
		motor_stop();
		return;
	}

	/* Nunca os dois lados ao mesmo tempo: zera o lado oposto primeiro */
	if (duty > 0) {
		set_pct(&lpwm, 0);
		set_pct(&rpwm, duty);
	} else {
		set_pct(&rpwm, 0);
		set_pct(&lpwm, -duty);
	}
	k_timer_start(&motor_watchdog, K_MSEC(MOTOR_WATCHDOG_MS), K_NO_WAIT);
	gpio_pin_set_dt(&motor_en, 1);
	motor_duty = IS_ENABLED(CONFIG_APP_MOTOR_INVERT) ? -duty : duty;
}

void motor_stop(void)
{
	if (!motor_ok) {
		return;
	}
	gpio_pin_set_dt(&motor_en, 0);
	k_timer_stop(&motor_watchdog);
	set_pct(&rpwm, 0);
	set_pct(&lpwm, 0);
	motor_duty = 0;
}

int motor_get_duty(void)
{
	return motor_duty;
}
