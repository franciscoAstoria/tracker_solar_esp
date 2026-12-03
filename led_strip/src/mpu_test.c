/*
 * Modo de teste isolado do MPU-6050 (CONFIG_APP_MPU_TEST=y).
 *
 * Fala com o chip direto por I2C (sem o driver do Zephyr, que recusa
 * chips com WHO_AM_I diferente) e executa:
 *   1. deteccao em 0x68 e 0x69
 *   2. leitura do WHO_AM_I e identificacao do chip
 *   3. teste de escrita/leitura de registrador (wake-up)
 *   4. auto-teste de fabrica (somente MPU-6050 legitimo, WHO_AM_I 0x68)
 *   5. leitura continua com verificacoes de sanidade
 *
 * Para resultados confiaveis, DESCONECTE o DS3231 durante o teste
 * (ele tambem ocupa o endereco 0x68).
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#define REG_SELF_TEST_X 0x0D /* 0x0D..0x10: X, Y, Z, A */
#define REG_SMPLRT_DIV  0x19
#define REG_CONFIG      0x1A
#define REG_GYRO_CFG    0x1B
#define REG_ACCEL_CFG   0x1C
#define REG_ACCEL_OUT   0x3B /* 0x3B..0x48: AX AY AZ T GX GY GZ (big endian) */
#define REG_PWR_MGMT1   0x6B
#define REG_WHO_AM_I    0x75

static const struct device *const bus = DEVICE_DT_GET(DT_NODELABEL(i2c0));
static uint8_t addr;

struct raw {
	int16_t a[3];
	int16_t t;
	int16_t g[3];
};

static int rd(uint8_t reg, uint8_t *v)
{
	return i2c_reg_read_byte(bus, addr, reg, v);
}

static int wr(uint8_t reg, uint8_t v)
{
	return i2c_reg_write_byte(bus, addr, reg, v);
}

static int read_raw(struct raw *r)
{
	uint8_t b[14];
	int err = i2c_burst_read(bus, addr, REG_ACCEL_OUT, b, sizeof(b));

	if (err) {
		return err;
	}
	for (int i = 0; i < 3; i++) {
		r->a[i] = (int16_t)sys_get_be16(&b[i * 2]);
		r->g[i] = (int16_t)sys_get_be16(&b[8 + i * 2]);
	}
	r->t = (int16_t)sys_get_be16(&b[6]);
	return 0;
}

static const char *chip_name(uint8_t id)
{
	switch (id) {
	case 0x68: return "MPU-6050/6000 (legitimo)";
	case 0x70: return "MPU-6500";
	case 0x71: return "MPU-9250";
	case 0x73: return "MPU-9255";
	case 0x74: return "MPU-6515";
	case 0x19: return "MPU-6880";
	case 0x12: return "ICM-20602";
	case 0x98: return "clone (comum em GY-521 genericos) / ICM-20689";
	case 0x72: return "clone desconhecido (0x72)";
	case 0x00:
	case 0xFF: return "INVALIDO (chip nao responde corretamente)";
	default:   return "desconhecido";
	}
}

/* Media de n amostras (para o auto-teste) */
static int average(int n, int32_t acc[3], int32_t gyr[3])
{
	struct raw r;

	for (int i = 0; i < 3; i++) {
		acc[i] = 0;
		gyr[i] = 0;
	}
	for (int k = 0; k < n; k++) {
		int err = read_raw(&r);

		if (err) {
			return err;
		}
		for (int i = 0; i < 3; i++) {
			acc[i] += r.a[i];
			gyr[i] += r.g[i];
		}
		k_msleep(5);
	}
	for (int i = 0; i < 3; i++) {
		acc[i] /= n;
		gyr[i] /= n;
	}
	return 0;
}

/*
 * Auto-teste de fabrica (MPU-6000/6050 Register Map rev 4.2, sec. 4.1).
 * Resposta = saida com self-test ligado - saida desligado; comparada com
 * o valor de fabrica (Factory Trim). Aprovado se desvio dentro de +/-14%.
 */
static bool self_test(void)
{
	uint8_t st[4];
	int32_t a_off[3], g_off[3], a_on[3], g_on[3];
	bool pass = true;
	static const char axis[] = "XYZ";

	for (int i = 0; i < 4; i++) {
		if (rd(REG_SELF_TEST_X + i, &st[i])) {
			printk("  erro lendo registradores de self-test\n");
			return false;
		}
	}

	int a_test[3] = {
		((st[0] >> 5) << 2) | ((st[3] >> 4) & 3),
		((st[1] >> 5) << 2) | ((st[3] >> 2) & 3),
		((st[2] >> 5) << 2) | (st[3] & 3),
	};
	int g_test[3] = {st[0] & 0x1F, st[1] & 0x1F, st[2] & 0x1F};

	/* Self-test exige acel +/-8 g e giro +/-250 dps */
	wr(REG_ACCEL_CFG, 0x10);
	wr(REG_GYRO_CFG, 0x00);
	k_msleep(250);
	if (average(50, a_off, g_off)) {
		printk("  erro de leitura\n");
		return false;
	}

	wr(REG_ACCEL_CFG, 0xF0); /* XA_ST|YA_ST|ZA_ST + 8 g */
	wr(REG_GYRO_CFG, 0xE0);  /* XG_ST|YG_ST|ZG_ST + 250 dps */
	k_msleep(250);
	if (average(50, a_on, g_on)) {
		printk("  erro de leitura\n");
		return false;
	}

	wr(REG_ACCEL_CFG, 0x00);
	wr(REG_GYRO_CFG, 0x00);

	for (int i = 0; i < 3; i++) {
		double ft = a_test[i] ? 4096.0 * 0.34 * pow(0.92 / 0.34, (a_test[i] - 1) / 30.0)
				      : 0.0;
		double str = a_on[i] - a_off[i];
		double dev = ft != 0.0 ? (str - ft) / ft * 100.0 : 999.0;
		bool ok = fabs(dev) <= 14.0;

		pass &= ok;
		printk("  Acel %c: resposta %7.0f  fabrica %7.0f  desvio %+7.1f%%  %s\n", axis[i],
		       str, ft, dev, ok ? "OK" : "FALHOU");
	}
	for (int i = 0; i < 3; i++) {
		double ft = g_test[i] ? 25.0 * 131.0 * pow(1.046, g_test[i] - 1) : 0.0;

		if (i == 1) {
			ft = -ft; /* eixo Y do giro tem sinal invertido */
		}
		double str = g_on[i] - g_off[i];
		double dev = ft != 0.0 ? (str - ft) / ft * 100.0 : 999.0;
		bool ok = fabs(dev) <= 14.0;

		pass &= ok;
		printk("  Giro %c: resposta %7.0f  fabrica %7.0f  desvio %+7.1f%%  %s\n", axis[i],
		       str, ft, dev, ok ? "OK" : "FALHOU");
	}
	return pass;
}

void mpu_test_run(void)
{
	uint8_t id = 0, v;
	int err;

	printk("\n=== TESTE ISOLADO DO MPU-6050 ===\n");
	printk("(desconecte o DS3231 para nao haver conflito em 0x68)\n\n");

	if (!device_is_ready(bus)) {
		printk("ERRO: barramento I2C nao esta pronto\n");
		return;
	}

	/* 1. Deteccao */
	printk("[1] Procurando o MPU em 0x69 e 0x68...\n");
	addr = 0;
	for (uint8_t a = 0x69; a >= 0x68; a--) {
		if (i2c_reg_read_byte(bus, a, REG_WHO_AM_I, &v) == 0) {
			printk("  responde em 0x%02x (AD0 %s)\n", a, a == 0x69 ? "em 3V3" : "em GND");
			if (!addr) {
				addr = a;
				id = v;
			}
		}
	}
	if (!addr) {
		printk("  FALHOU: nenhum dispositivo em 0x68/0x69.\n"
		       "  -> confira VCC/GND/SDA/SCL, alimentacao (veja o LED do modulo)\n"
		       "     e se SDA esta no GPIO21 e SCL no GPIO22.\n");
		return;
	}

	/* 2. Identificacao */
	printk("\n[2] WHO_AM_I = 0x%02x -> %s\n", id, chip_name(id));

	/* 3. Escrita/leitura: reset, wake-up e verificacao */
	printk("\n[3] Teste de escrita em registrador...\n");
	wr(REG_PWR_MGMT1, 0x80); /* reset do dispositivo */
	k_msleep(100);
	err = wr(REG_PWR_MGMT1, 0x01); /* acorda, clock do PLL do giro X */
	k_msleep(50);
	if (err || rd(REG_PWR_MGMT1, &v) || v != 0x01) {
		printk("  FALHOU: escrevi 0x01 no PWR_MGMT_1 e li 0x%02x (err %d)\n", v, err);
		printk("  -> chip nao aceita configuracao; provavel defeito ou fiacao ruim\n");
		return;
	}
	wr(REG_SMPLRT_DIV, 9); /* 100 Hz */
	wr(REG_CONFIG, 0x03);  /* filtro passa-baixa ~44 Hz */
	printk("  OK (chip acordou e aceitou configuracao)\n");

	/* 4. Auto-teste de fabrica */
	printk("\n[4] Auto-teste de fabrica\n");
	if (id == 0x68) {
		printk("  (deixe o modulo PARADO durante o teste)\n");
		bool ok = self_test();

		printk("  RESULTADO: %s\n", ok ? "APROVADO" : "REPROVADO (sensor com defeito ou clone)");
	} else {
		printk("  pulado: o calculo so vale para MPU-6050 legitimo (WHO_AM_I 0x68)\n");
	}

	/* 5. Leitura continua (acel +/-2 g, giro +/-250 dps) */
	wr(REG_ACCEL_CFG, 0x00);
	wr(REG_GYRO_CFG, 0x00);
	k_msleep(50);

	printk("\n[5] Leitura continua (5 Hz). Parado e plano, espere |a| ~ 1,00 g,\n"
	       "    Z ~ +1 g e giro perto de 0. Gire o modulo e veja os eixos mudarem.\n\n");

	struct raw r, prev = {0};
	int same = 0;

	while (1) {
		err = read_raw(&r);
		if (err) {
			printk("erro de leitura I2C (%d)\n", err);
			k_msleep(200);
			continue;
		}

		double ax = r.a[0] / 16384.0, ay = r.a[1] / 16384.0, az = r.a[2] / 16384.0;
		double mag = sqrt(ax * ax + ay * ay + az * az);
		double temp = (id == 0x68) ? r.t / 340.0 + 36.53 : r.t / 333.87 + 21.0;

		printk("acel(g) %+6.3f %+6.3f %+6.3f |a|=%5.3f  giro(dps) %+7.2f %+7.2f %+7.2f"
		       "  temp %5.1f C  raw[%6d %6d %6d]",
		       ax, ay, az, mag, r.g[0] / 131.0, r.g[1] / 131.0, r.g[2] / 131.0, temp,
		       r.a[0], r.a[1], r.a[2]);

		/* Verificacoes de sanidade */
		if (memcmp(&r, &prev, sizeof(r)) == 0) {
			same++;
		} else {
			same = 0;
		}
		prev = r;

		bool all_zero = !r.a[0] && !r.a[1] && !r.a[2] && !r.g[0] && !r.g[1] && !r.g[2];
		bool all_ff = r.a[0] == -1 && r.a[1] == -1 && r.a[2] == -1;

		if (all_zero) {
			printk("  <- TUDO ZERO (chip dormindo ou morto)");
		} else if (all_ff) {
			printk("  <- 0xFFFF (barramento sem resposta)");
		} else if (same >= 5) {
			printk("  <- VALORES TRAVADOS");
		} else if (mag < 0.8 || mag > 1.2) {
			printk("  <- |a| fora de 0,8..1,2 g (ok se estiver em movimento)");
		}
		printk("\n");

		k_msleep(200);
	}
}
