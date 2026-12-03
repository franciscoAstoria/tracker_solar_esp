/*
 * MPU-6050: leitura do acelerometro, calibracao e calculo de angulos.
 *
 * Calibracao em 6 posicoes: com cada eixo apontando para cima e para
 * baixo, o sensor deveria ler +1 g e -1 g. A diferenca revela, por eixo:
 *   offset = (leitura_cima + leitura_baixo) / 2
 *   escala = 2 / (leitura_cima - leitura_baixo)
 *   valor_corrigido = (leitura - offset) * escala
 * O resultado fica salvo na flash (particao "storage", via settings/NVS)
 * e sobrevive a resets e a novas gravacoes do firmware.
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include "app.h"

LOG_MODULE_REGISTER(imu, LOG_LEVEL_INF);

#define IMU_AVG_SAMPLES 16
#define CAL_VERSION     1
#define CAL_KEY         "tracker/accel_cal"

static const struct device *const mpu = DEVICE_DT_GET(DT_ALIAS(accel0));
static const struct i2c_dt_spec mpu_i2c = I2C_DT_SPEC_GET(DT_ALIAS(accel0));

struct accel_cal {
	uint32_t version;
	double offset[3]; /* g */
	double scale[3];
};

static struct accel_cal cal = {
	.version = 0,
	.offset = {0.0, 0.0, 0.0},
	.scale = {1.0, 1.0, 1.0},
};
static bool calibrated;
static bool settings_ok;

bool imu_ready(void)
{
	return device_is_ready(mpu);
}

/* ------------------------------------------------------------------ */
/* Persistencia                                                        */
/* ------------------------------------------------------------------ */

static int cal_load_cb(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg,
		       void *param)
{
	struct accel_cal tmp;

	ARG_UNUSED(param);

	if (key == NULL || strcmp(key, "accel_cal") != 0 || len != sizeof(tmp)) {
		return 0;
	}
	if (read_cb(cb_arg, &tmp, sizeof(tmp)) == sizeof(tmp) && tmp.version == CAL_VERSION) {
		cal = tmp;
		calibrated = true;
	}
	return 0;
}

void imu_init(void)
{
	int err = settings_subsys_init();

	if (err) {
		LOG_ERR("Falha ao iniciar armazenamento na flash (err %d)", err);
		return;
	}
	settings_ok = true;
	settings_load_subtree_direct("tracker", cal_load_cb, NULL);
}

bool imu_is_calibrated(void)
{
	return calibrated;
}

void imu_print_calibration(void)
{
	if (!calibrated) {
		printk("Calibracao do acelerometro: NAO ENCONTRADA (usando valores de fabrica).\n"
		       "  -> grave o modo de calibracao (calib.conf) para melhorar a precisao.\n");
		return;
	}
	printk("Calibracao do acelerometro: carregada da flash\n"
	       "  offset (g): X=%+.4f Y=%+.4f Z=%+.4f | escala: X=%.4f Y=%.4f Z=%.4f\n",
	       (double)cal.offset[0], (double)cal.offset[1], (double)cal.offset[2],
	       (double)cal.scale[0], (double)cal.scale[1], (double)cal.scale[2]);
}

/* ------------------------------------------------------------------ */
/* Leitura                                                             */
/* ------------------------------------------------------------------ */

#define MPU_REG_PWR_MGMT1 0x6B

/*
 * Se o MPU perde a alimentacao por um instante, ele volta em modo sleep e
 * passa a responder zero, ou sempre o mesmo valor, em todos os eixos (o
 * driver so o acorda no boot).
 * As escalas do overlay (2 g, 250 graus/s) sao as de fabrica do chip, entao
 * basta tirar do sleep.
 */
static void mpu_wake(void)
{
	static int64_t last_warn = -5000;
	int64_t now = k_uptime_get();

	if (now - last_warn >= 5000) {
		last_warn = now;
		printk("AVISO: o acelerometro perdeu energia e reiniciou. "
		       "Firme os fios VCC e GND dele.\n");
	}
	if (i2c_reg_write_byte_dt(&mpu_i2c, MPU_REG_PWR_MGMT1, 0x00) == 0) {
		k_msleep(50); /* partida do acelerometro */
	}
}

/* Media de n amostras, em g, SEM calibracao */
static int read_raw_avg(int n, double a[3])
{
	struct sensor_value v[3];
	struct sensor_value first[3];
	bool changed = false;
	int ok = 0;
	int err = 0;

	a[0] = a[1] = a[2] = 0.0;
	for (int i = 0; i < n; i++) {
		err = sensor_sample_fetch(mpu);
		if (err == 0) {
			err = sensor_channel_get(mpu, SENSOR_CHAN_ACCEL_XYZ, v);
		}
		if (err == 0) {
			/* Zero exato nos 3 eixos nao existe com gravidade: sleep */
			if (v[0].val1 == 0 && v[0].val2 == 0 && v[1].val1 == 0 &&
			    v[1].val2 == 0 && v[2].val1 == 0 && v[2].val2 == 0) {
				mpu_wake();
				return -EAGAIN;
			}
			if (ok == 0) {
				memcpy(first, v, sizeof(first));
			} else if (memcmp(first, v, sizeof(first)) != 0) {
				changed = true;
			}
			for (int k = 0; k < 3; k++) {
				a[k] += sensor_value_to_double(&v[k]);
			}
			ok++;
		} else {
			/* Falha rapido: cada timeout do I2C custa 500 ms */
			return err;
		}
		k_msleep(2);
	}
	if (ok == 0) {
		return err ? err : -EIO;
	}
	/* O ruido sempre muda alguma amostra; todas iguais = chip congelado */
	if (ok >= IMU_AVG_SAMPLES && !changed) {
		mpu_wake();
		return -EAGAIN;
	}
	for (int k = 0; k < 3; k++) {
		a[k] /= ok * STANDARD_GRAVITY;
	}
	return 0;
}

int imu_read(struct imu_reading *r)
{
	double raw[3];
	int err = read_raw_avg(IMU_AVG_SAMPLES, raw);

	if (err) {
		return err;
	}

	for (int k = 0; k < 3; k++) {
		r->a[k] = (raw[k] - cal.offset[k]) * cal.scale[k];
	}

	double ax = r->a[0], ay = r->a[1], az = r->a[2];

	r->mag = sqrt(ax * ax + ay * ay + az * az);
	r->roll = atan2(ay, az) * RAD_TO_DEG;
	r->pitch = atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG;
	return 0;
}

/* ------------------------------------------------------------------ */
/* Calibracao guiada em 6 posicoes                                     */
/* ------------------------------------------------------------------ */

/* Posicoes: indice = eixo*2 + (0 = eixo para cima, 1 = eixo para baixo) */
static const char *const pos_name[6] = {
	"eixo X para CIMA   (modulo de pe, seta X apontando para o teto)",
	"eixo X para BAIXO  (modulo de pe, seta X apontando para o chao)",
	"eixo Y para CIMA   (modulo de lado, seta Y apontando para o teto)",
	"eixo Y para BAIXO  (modulo de lado, seta Y apontando para o chao)",
	"eixo Z para CIMA   (modulo deitado, chip virado para CIMA)",
	"eixo Z para BAIXO  (modulo deitado, chip virado para BAIXO)",
};

static void print_pending(const bool done[6])
{
	printk("  Faltam:\n");
	for (int i = 0; i < 6; i++) {
		if (!done[i]) {
			printk("    - %s\n", pos_name[i]);
		}
	}
}

void imu_calibration_run(void)
{
	double sample[6][3];
	bool done[6] = {false};
	int captured = 0;
	double prev[3] = {0};
	bool have_prev = false;
	int still = 0;
	int64_t last_hint = 0;

	printk("\n=== CALIBRACAO DO ACELEROMETRO (6 posicoes) ===\n");

	if (!imu_ready()) {
		printk("ERRO: MPU-6050 nao encontrado. Confira a fiacao e aperte EN.\n");
		return;
	}
	if (calibrated) {
		printk("Ja existe uma calibracao salva; ela sera substituida.\n");
		imu_print_calibration();
	}

	printk("\nComo fazer:\n"
	       "  Apoie o modulo sobre uma superficie FIRME e NIVELADA (mesa), em\n"
	       "  cada uma das 6 posicoes abaixo, em qualquer ordem. Use as setas X/Y\n"
	       "  desenhadas na placa. Segure PARADO ~2 s em cada posicao: a captura\n"
	       "  e automatica. Quanto mais alinhado com a mesa, melhor.\n\n");
	print_pending(done);
	printk("\n");

	while (captured < 6) {
		double cur[3];

		if (read_raw_avg(50, cur) != 0) {
			k_msleep(100);
			continue;
		}

		/* Parado = leitura praticamente igual a anterior */
		if (have_prev && fabs(cur[0] - prev[0]) < 0.01 && fabs(cur[1] - prev[1]) < 0.01 &&
		    fabs(cur[2] - prev[2]) < 0.01) {
			still++;
		} else {
			still = 0;
		}
		memcpy(prev, cur, sizeof(prev));
		have_prev = true;

		if (still < 5) {
			continue;
		}

		/* Eixo dominante: o que esta alinhado com a gravidade */
		int k = 0;

		for (int i = 1; i < 3; i++) {
			if (fabs(cur[i]) > fabs(cur[k])) {
				k = i;
			}
		}
		bool aligned = fabs(cur[k]) > 0.85 && fabs(cur[(k + 1) % 3]) < 0.25 &&
			       fabs(cur[(k + 2) % 3]) < 0.25;

		int64_t now = k_uptime_get();

		if (!aligned) {
			if (now - last_hint > 4000) {
				printk("  (parado, mas nenhum eixo alinhado com a vertical; "
				       "ajuste a posicao)\n");
				last_hint = now;
			}
			continue;
		}

		int slot = k * 2 + (cur[k] > 0 ? 0 : 1);

		if (done[slot]) {
			if (now - last_hint > 4000) {
				printk("  (posicao \"%s\" ja capturada; mude de posicao)\n",
				       pos_name[slot]);
				last_hint = now;
			}
			continue;
		}

		/* Captura definitiva: media longa */
		printk("  Capturando...\n");
		if (read_raw_avg(400, sample[slot]) != 0) {
			printk("  erro de leitura, tente de novo\n");
			still = 0;
			continue;
		}
		done[slot] = true;
		captured++;
		still = 0;
		printk("  [%d/6] OK: %s  (X=%+.4f Y=%+.4f Z=%+.4f g)\n", captured, pos_name[slot],
		       sample[slot][0], sample[slot][1], sample[slot][2]);
		if (captured < 6) {
			print_pending(done);
			printk("\n");
		}
	}

	/* Calculo do offset e da escala por eixo */
	struct accel_cal nc = {.version = CAL_VERSION};
	bool sane = true;

	for (int k = 0; k < 3; k++) {
		double up = sample[k * 2][k];
		double down = sample[k * 2 + 1][k];

		nc.offset[k] = ((up + down) / 2.0);
		nc.scale[k] = (2.0 / (up - down));
		if (fabs(nc.offset[k]) > 0.2 || nc.scale[k] < 0.8 || nc.scale[k] > 1.2) {
			sane = false;
		}
	}

	printk("\nResultado:\n"
	       "  offset (g): X=%+.4f Y=%+.4f Z=%+.4f\n"
	       "  escala    : X=%.4f Y=%.4f Z=%.4f\n",
	       (double)nc.offset[0], (double)nc.offset[1], (double)nc.offset[2],
	       (double)nc.scale[0], (double)nc.scale[1], (double)nc.scale[2]);

	/* Verificacao: |a| corrigido em cada posicao deve ficar ~1,000 g */
	printk("  |a| corrigido em cada posicao (ideal 1,000):");
	for (int i = 0; i < 6; i++) {
		double m = 0.0;

		for (int k = 0; k < 3; k++) {
			double c = (sample[i][k] - nc.offset[k]) * nc.scale[k];

			m += c * c;
		}
		printk(" %.3f", sqrt(m));
	}
	printk("\n");

	if (!sane) {
		printk("\nCALIBRACAO REJEITADA: valores fora do esperado (offset > 0,2 g ou\n"
		       "escala fora de 0,8..1,2). Repita com o modulo bem apoiado. Nada foi salvo.\n");
		return;
	}
	if (!settings_ok) {
		printk("\nERRO: armazenamento na flash indisponivel; nada foi salvo.\n");
		return;
	}

	int err = settings_save_one(CAL_KEY, &nc, sizeof(nc));

	if (err) {
		printk("\nERRO ao salvar na flash (err %d)\n", err);
		return;
	}
	cal = nc;
	calibrated = true;
	printk("\nCALIBRACAO SALVA NA FLASH. Agora grave o firmware normal; ele carrega\n"
	       "esses valores automaticamente a cada boot.\n");
}
