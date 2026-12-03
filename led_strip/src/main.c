/*
 * ESP Tracker - leitura do MPU-6050 (acelerometro/giroscopio) e do
 * RTC DS3231, com impressao no monitor serial (115200 baud).
 *
 * - MPU-6050: driver de sensor do Zephyr (I2C 0x69, AD0 em 3V3).
 * - DS3231:   acesso direto por I2C (0x68). O driver de RTC do Zephyr
 *             v4.4 grava o mes com deslocamento errado e nao verifica a
 *             flag de oscilador parado (OSF), por isso nao e usado aqui.
 * - SQW (GPIO26): o DS3231 gera 1 Hz; cada pulso dispara uma leitura,
 *             deixando o log sincronizado com o segundo do RTC. Se nao
 *             houver pulso, o programa cai para um timer de 1 s.
 * - imu.c:    angulos (roll/pitch/incl) + calibracao salva na flash.
 * - sun.c:    posicao do sol (NOAA) e angulo-alvo do tracker de 1 eixo.
 */

#include <stdlib.h>
#include <math.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include "app.h"

LOG_MODULE_REGISTER(tracker, LOG_LEVEL_INF);

/* ------------------------------------------------------------------ */
/* Hardware (definido em boards/esp32_devkitc_procpu.overlay)          */
/* ------------------------------------------------------------------ */

#define ZEPHYR_USER DT_PATH(zephyr_user)

static const struct device *const i2c_bus = DEVICE_DT_GET(DT_PHANDLE(ZEPHYR_USER, rtc_i2c_bus));
static const struct gpio_dt_spec sqw_gpio = GPIO_DT_SPEC_GET(ZEPHYR_USER, rtc_sqw_gpios);

#define DS3231_ADDR DT_PROP(ZEPHYR_USER, rtc_i2c_addr)

/* ------------------------------------------------------------------ */
/* DS3231                                                              */
/* ------------------------------------------------------------------ */

#define DS3231_REG_TIME    0x00 /* 0x00..0x06: seg, min, hora, dia sem, dia, mes, ano */
#define DS3231_REG_CONTROL 0x0E
#define DS3231_REG_STATUS  0x0F

#define DS3231_STATUS_OSF  BIT(7) /* oscilador parou -> hora invalida */
#define DS3231_MONTH_CENT  BIT(7) /* bit de seculo no registrador de mes */
#define DS3231_HOUR_12H    BIT(6)
#define DS3231_HOUR_PM     BIT(5)

struct datetime {
	uint16_t year;
	uint8_t month; /* 1..12 */
	uint8_t day;   /* 1..31 */
	uint8_t wday;  /* 1..7, 1 = domingo */
	uint8_t hour;
	uint8_t min;
	uint8_t sec;
};


static int ds3231_read_reg(uint8_t reg, uint8_t *val)
{
	return i2c_reg_read_byte(i2c_bus, DS3231_ADDR, reg, val);
}

static int ds3231_write_reg(uint8_t reg, uint8_t val)
{
	return i2c_reg_write_byte(i2c_bus, DS3231_ADDR, reg, val);
}

static int ds3231_get_time(struct datetime *dt)
{
	uint8_t r[7];
	int err = i2c_burst_read(i2c_bus, DS3231_ADDR, DS3231_REG_TIME, r, sizeof(r));

	if (err) {
		return err;
	}

	dt->sec = bcd2bin(r[0] & 0x7F);
	dt->min = bcd2bin(r[1] & 0x7F);
	if (r[2] & DS3231_HOUR_12H) {
		uint8_t h = bcd2bin(r[2] & 0x1F);

		dt->hour = (h % 12) + ((r[2] & DS3231_HOUR_PM) ? 12 : 0);
	} else {
		dt->hour = bcd2bin(r[2] & 0x3F);
	}
	dt->wday = r[3] & 0x07;
	dt->day = bcd2bin(r[4] & 0x3F);
	dt->month = bcd2bin(r[5] & 0x1F);
	dt->year = 2000 + bcd2bin(r[6]) + ((r[5] & DS3231_MONTH_CENT) ? 100 : 0);

	return 0;
}

static int ds3231_set_time(const struct datetime *dt)
{
	/* Primeiro byte = registrador inicial; escrita unica, sem restart */
	uint8_t buf[8] = {
		DS3231_REG_TIME,
		bin2bcd(dt->sec),
		bin2bcd(dt->min),
		bin2bcd(dt->hour), /* modo 24 h */
		dt->wday,
		bin2bcd(dt->day),
		bin2bcd(dt->month),
		bin2bcd(dt->year % 100),
	};

	return i2c_write(i2c_bus, buf, sizeof(buf), DS3231_ADDR);
}

/* Dia da semana (algoritmo de Sakamoto): 0 = domingo */
static uint8_t day_of_week(int y, int m, int d)
{
	static const int t[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};

	if (m < 3) {
		y -= 1;
	}
	return (y + y / 4 - y / 100 + y / 400 + t[m - 1] + d) % 7;
}

/* Data/hora em que este arquivo foi compilado (__DATE__ = "Nov 23 2026") */
static void build_datetime(struct datetime *dt)
{
	static const char months[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
	const char *d = __DATE__;
	const char *t = __TIME__;
	char mon[4] = {d[0], d[1], d[2], '\0'};
	const char *p = strstr(months, mon);

	dt->month = p ? (uint8_t)((p - months) / 3 + 1) : 1;
	dt->day = (uint8_t)atoi(d + 4);
	dt->year = (uint16_t)atoi(d + 7);
	dt->hour = (uint8_t)atoi(t);
	dt->min = (uint8_t)atoi(t + 3);
	dt->sec = (uint8_t)atoi(t + 6);
	dt->wday = day_of_week(dt->year, dt->month, dt->day) + 1;
}

static int ds3231_setup(void)
{
	uint8_t status;
	int err;

	if (!device_is_ready(i2c_bus)) {
		LOG_ERR("Barramento I2C nao esta pronto");
		return -ENODEV;
	}

	err = ds3231_read_reg(DS3231_REG_STATUS, &status);
	if (err) {
		LOG_ERR("DS3231 nao responde em 0x%02x (err %d)", DS3231_ADDR, err);
		return err;
	}

	/*
	 * Controle = 0x00:
	 *   EOSC=0  oscilador ligado
	 *   INTCN=0 pino INT/SQW como onda quadrada
	 *   RS2:RS1=00 -> 1 Hz
	 *   alarmes desabilitados
	 */
	err = ds3231_write_reg(DS3231_REG_CONTROL, 0x00);
	if (err) {
		LOG_ERR("Falha ao configurar SQW do DS3231 (err %d)", err);
		return err;
	}

	bool lost = status & DS3231_STATUS_OSF;

	/*
	 * Hora perdida: nao inventar uma. Sem hora valida nao ha alvo e o motor
	 * fica parado, em vez de apontar o painel para o lugar errado.
	 */
	if (lost && !IS_ENABLED(CONFIG_APP_RTC_FORCE_SET_TIME)) {
		printk("\n*** RTC SEM HORA VALIDA: o DS3231 ficou sem energia e perdeu a hora.\n"
		       "*** Troque a bateria do modulo e acerte a hora com o build rtc_set.\n"
		       "*** O motor fica parado ate la.\n\n");
		return -ENODATA;
	}

	if (IS_ENABLED(CONFIG_APP_RTC_FORCE_SET_TIME)) {
		struct datetime dt;

		build_datetime(&dt);
		err = ds3231_set_time(&dt);
		if (err) {
			LOG_ERR("Falha ao ajustar a hora do DS3231 (err %d)", err);
			return err;
		}
		printk("DS3231: %s -> hora ajustada para a da compilacao: "
		       "%04u-%02u-%02u %02u:%02u:%02u\n",
		       lost ? "hora perdida (OSF)" : "ajuste forcado (Kconfig)", dt.year, dt.month,
		       dt.day, dt.hour, dt.min, dt.sec);

		/* Limpa OSF mantendo os demais bits */
		err = ds3231_write_reg(DS3231_REG_STATUS, status & ~DS3231_STATUS_OSF);
		if (err) {
			LOG_WRN("Nao foi possivel limpar a flag OSF (err %d)", err);
		}
	}

	return 0;
}

/* ------------------------------------------------------------------ */
/* SQW (1 Hz) no GPIO26                                                */
/* ------------------------------------------------------------------ */

static K_SEM_DEFINE(sqw_sem, 0, 1);
static struct gpio_callback sqw_cb;

static void sqw_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(port);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	k_sem_give(&sqw_sem);
}

static int sqw_setup(void)
{
	int err;

	if (!gpio_is_ready_dt(&sqw_gpio)) {
		return -ENODEV;
	}
	err = gpio_pin_configure_dt(&sqw_gpio, GPIO_INPUT);
	if (err) {
		return err;
	}
	gpio_init_callback(&sqw_cb, sqw_isr, BIT(sqw_gpio.pin));
	err = gpio_add_callback(sqw_gpio.port, &sqw_cb);
	if (err) {
		return err;
	}
	/* ACTIVE_LOW no overlay -> dispara na borda de descida */
	return gpio_pin_interrupt_configure_dt(&sqw_gpio, GPIO_INT_EDGE_TO_ACTIVE);
}

/* ------------------------------------------------------------------ */
/* Diagnostico do barramento I2C                                       */
/* ------------------------------------------------------------------ */

static const struct gpio_dt_spec i2c_sda = GPIO_DT_SPEC_GET(DT_NODELABEL(i2c0), sda_gpios);
static const struct gpio_dt_spec i2c_scl = GPIO_DT_SPEC_GET(DT_NODELABEL(i2c0), scl_gpios);

/*
 * Destrava o barramento no boot, ANTES do driver do MPU inicializar.
 * O DS3231 tem bateria e nao reinicia junto com a ESP: se ela resetar no
 * meio de uma leitura (gravar firmware, botao EN), ele fica segurando o
 * SDA em nivel baixo. 9 pulsos de clock + STOP o liberam.
 * Prioridade 70: depois do driver I2C (50) e antes dos sensores (90).
 */

static int i2c_boot_recover(void)
{
	uint8_t id;

	if (!device_is_ready(i2c_bus)) {
		return 0;
	}
	/*
	 * Olhar so o nivel do SDA nao basta: o escravo pode estar no meio de um
	 * byte com o bit em 1. Destrava sempre e repete ate o MPU responder.
	 */
	for (int i = 0; i < 5; i++) {
		if (gpio_pin_get_raw(i2c_sda.port, i2c_sda.pin) == 0) {
		}
		i2c_recover_bus(i2c_bus);
		if (i2c_reg_read_byte(i2c_bus, DT_REG_ADDR(DT_ALIAS(accel0)), 0x75, &id) == 0) {
			break;
		}
		k_msleep(20);
	}
	return 0;
}

SYS_INIT(i2c_boot_recover, POST_KERNEL, 70);

/* Em repouso, SDA e SCL ficam em 1 pelos resistores de pull-up dos modulos */
static bool i2c_lines_ok(void)
{
	int sda = gpio_pin_get_raw(i2c_sda.port, i2c_sda.pin);
	int scl = gpio_pin_get_raw(i2c_scl.port, i2c_scl.pin);

	if (sda == 1 && scl == 1) {
		return true;
	}
	printk("PROBLEMA no I2C: SDA(GPIO21)=%d SCL(GPIO22)=%d (deviam ser 1)\n", sda, scl);
	if (scl == 0) {
		printk("  SCL em nivel baixo: fio do SCL encostando no GND, ou MPU/RTC sem\n"
		       "  alimentacao (sem pull-up). Confira 3V3 e GND dos modulos.\n");
	}
	if (sda == 0) {
		printk("  SDA em nivel baixo: algum modulo travado segurando a linha, fio\n"
		       "  encostando no GND, ou MPU/RTC sem alimentacao.\n");
	}
	return false;
}

/* Confere os modulos no I2C; so imprime se houver problema */
static void i2c_check(void)
{
	static const struct {
		uint8_t addr;
		const char *name;
	} devs[] = {
		{0x68, "RTC DS3231"},
		{0x69, "acelerometro MPU-6050 (AD0 em 3V3)"},
	};

	if (!i2c_lines_ok()) {
		printk("  Tentando destravar o barramento (9 pulsos de clock)...\n");
		i2c_recover_bus(i2c_bus);
		k_msleep(10);
		if (!i2c_lines_ok()) {
			printk("  Continua preso: problema de fiacao/alimentacao. Desligue a ESP\n"
			       "  do USB, tire a bateria do RTC por 5 s e confira as ligacoes.\n");
		}
	}

	for (size_t i = 0; i < ARRAY_SIZE(devs); i++) {
		uint8_t dummy;
		int err = i2c_read(i2c_bus, &dummy, 1, devs[i].addr);

		if (err) {
			printk("PROBLEMA: %s nao responde no endereco 0x%02x%s\n", devs[i].name,
			       devs[i].addr, err == -ETIMEDOUT ? " (linha presa)" : "");
		}
	}
}

/* ------------------------------------------------------------------ */
/* Local da instalacao (Kconfig / prj.conf)                            */
/* ------------------------------------------------------------------ */

static double site_lat;
static double site_lon;

/* ------------------------------------------------------------------ */
/* Impressao                                                           */
/* ------------------------------------------------------------------ */

/* Le o RTC (ate 3 tentativas) */
static bool read_rtc(bool rtc_ok, struct datetime *dt)
{
	for (int i = 0; rtc_ok && i < 3; i++) {
		if (ds3231_get_time(dt) == 0) {
			return true;
		}
		k_msleep(5);
	}
	return false;
}

/*
 * Angulo-alvo do tracker para a posicao atual do sol, limitado ao curso
 * mecanico; repouso em 0 a noite.
 */
static double compute_target(const struct datetime *dt, bool *night)
{
	struct sun_pos sun;
	double target;

	sun_position(dt->year, dt->month, dt->day, dt->hour, dt->min, dt->sec,
		     CONFIG_APP_UTC_OFFSET_MIN, site_lat, site_lon, &sun);

	*night = !tracker_target_angle(&sun, CONFIG_APP_TRACKER_AXIS_AZIMUTH, &target);
	if (*night) {
		return 0.0;
	}
	return CLAMP(target, -(double)CONFIG_APP_TRACKER_MAX_ANGLE,
		     (double)CONFIG_APP_TRACKER_MAX_ANGLE);
}

/* Uma linha por segundo: hora | painel | alvo | erro | motor */
static void print_status(const struct datetime *dt, const struct tracker_status *s, bool night)
{
	bool panel_ok = s->state != TRACKER_OFF && s->imu_valid;

	if (dt) {
		printk("%02u:%02u:%02u", dt->hour, dt->min, dt->sec);
	} else {
		printk("SEM HORA (RTC)");
	}

	if (panel_ok) {
		printk(" | painel %+6.1f", s->measured);
	} else {
		printk(" | painel SEM LEITURA (confira o acelerometro)");
	}
	if (dt) {
		printk(" | alvo %+6.1f%s", s->target, night ? " (noite)" : "");
	}
	if (dt && panel_ok) {
		printk(" | erro %+6.1f", s->target - s->measured);
	}

	printk(" | motor %s", tracker_state_name(s->state));
	if (s->state == TRACKER_MOVING) {
		printk(" %+d%%", s->duty);
	} else if (s->state == TRACKER_FAULT) {
		printk(": %s", s->fault);
	}
	printk("\n");
}

/* ------------------------------------------------------------------ */

#ifndef CONFIG_APP_MPU_PERIOD_MS
#define CONFIG_APP_MPU_PERIOD_MS 200
#endif

/* Modo somente MPU: imprime os dados do MPU-6050 periodicamente */
static void mpu_only_run(void)
{
	struct imu_reading r;

	printk("\n=== ESP Tracker: somente MPU-6050 (%s) ===\n", CONFIG_BOARD_TARGET);

	while (!imu_ready()) {
		LOG_ERR("MPU-6050 nao inicializou em 0x69. Confira a fiacao e o AD0 em 3V3, "
			"depois aperte EN (reset).");
		k_sleep(K_SECONDS(5));
	}

	if (!imu_is_calibrated()) {
		imu_print_calibration();
	}

	int64_t next = k_uptime_get();

	while (1) {
		if (imu_read(&r) != 0) {
			printk("painel SEM LEITURA (confira o acelerometro)\n");
		} else {
			printk("painel %+6.1f graus\n", tracker_measured_angle(&r));
		}

		/* Periodo fixo, sem acumular atraso da impressao */
		next += CONFIG_APP_MPU_PERIOD_MS;
		k_sleep(K_TIMEOUT_ABS_MS(next));
	}
}

int main(void)
{
	/* Antes de tudo: ponte H desligada, em qualquer modo */
	motor_init();

	if (IS_ENABLED(CONFIG_APP_MPU_TEST)) {
		mpu_test_run();
		return 0;
	}

	imu_init();

	if (IS_ENABLED(CONFIG_APP_ACCEL_CALIB)) {
		imu_calibration_run();
		return 0;
	}
	if (IS_ENABLED(CONFIG_APP_MPU_ONLY)) {
		mpu_only_run();
		return 0;
	}
	if (IS_ENABLED(CONFIG_APP_MOTOR_TEST)) {
		motor_test_run();
		return 0;
	}

	site_lat = strtod(CONFIG_APP_LATITUDE, NULL);
	site_lon = strtod(CONFIG_APP_LONGITUDE, NULL);

	printk("\n=== ESP Tracker ===\n");

	if (device_is_ready(i2c_bus)) {
		i2c_check();
	}

	bool rtc_ok = (ds3231_setup() == 0);

	bool mpu_ok = imu_ready();

	if (!mpu_ok) {
		LOG_ERR("MPU-6050 nao inicializou em 0x69. Verifique se AD0 esta em 3V3 "
			"(em GND ele fica em 0x68 e colide com o DS3231).");
	}

	bool use_sqw = rtc_ok && (sqw_setup() == 0);

	if (rtc_ok && !use_sqw) {
		LOG_WRN("Nao foi possivel configurar o SQW no GPIO%d; usando timer de 1 s",
			sqw_gpio.pin);
	}

	if (mpu_ok && !imu_is_calibrated()) {
		imu_print_calibration();
	}

	struct datetime boot_dt;

	if (read_rtc(rtc_ok, &boot_dt)) {
		printk("Data: %02u/%02u/%04u\n", boot_dt.day, boot_dt.month, boot_dt.year);
	}
	if (IS_ENABLED(CONFIG_APP_MOTOR_ENABLE) && !motor_is_ready()) {
		printk("PROBLEMA: o PWM da ponte H nao inicializou\n");
	}
	printk("Angulos em graus: + = Leste, - = Oeste\n\n");

	tracker_start(mpu_ok);

	int64_t last_tick = 0;

	while (1) {
		if (use_sqw) {
			if (k_sem_take(&sqw_sem, K_MSEC(1500)) != 0) {
				LOG_WRN("Sem pulso no SQW (GPIO%d) em 1,5 s; usando timer de 1 s. "
					"Confira o fio SQW.",
					sqw_gpio.pin);
				use_sqw = false;
			} else {
				/* Filtro: pulsos a menos de 800 ms do anterior sao ruido */
				int64_t now = k_uptime_get();

				if (last_tick != 0 && (now - last_tick) < 800) {
					continue;
				}
				last_tick = now;
			}
		} else {
			k_sleep(K_SECONDS(1));
		}

		struct datetime dt;
		struct tracker_status ts;
		bool have_time = read_rtc(rtc_ok, &dt);
		bool night = false;

		/* Sem hora valida nao ha alvo e o motor fica parado */
		tracker_set_target(have_time ? compute_target(&dt, &night) : 0.0, have_time);

		tracker_get_status(&ts);
		print_status(have_time ? &dt : NULL, &ts, night);
	}

	return 0;
}
