/* Declaracoes compartilhadas entre os modulos da aplicacao */

#ifndef APP_H_
#define APP_H_

#include <stdbool.h>

#define STANDARD_GRAVITY 9.80665
#define RAD_TO_DEG       57.29577951308232
#define DEG_TO_RAD       0.017453292519943295

/* ---------------- imu.c: MPU-6050 + calibracao ---------------- */

struct imu_reading {
	double a[3];   /* aceleracao corrigida, em g (X, Y, Z) */
	double mag;    /* |a| em g (~1,00 parado) */
	double roll;   /* graus, rotacao em torno de X */
	double pitch;  /* graus, rotacao em torno de Y */
};

bool imu_ready(void);
/* Carrega a calibracao salva na flash (chamar uma vez no boot) */
void imu_init(void);
bool imu_is_calibrated(void);
void imu_print_calibration(void);
int imu_read(struct imu_reading *r);
/* Modo de calibracao guiada em 6 posicoes (CONFIG_APP_ACCEL_CALIB) */
void imu_calibration_run(void);

/* ---------------- sun.c: posicao do sol ---------------- */

struct sun_pos {
	double elevation; /* graus acima do horizonte (com refracao) */
	double azimuth;   /* graus a partir do Norte, sentido horario */
};

/* Data/hora LOCAL + fuso em minutos (ex.: Brasilia = -180) */
void sun_position(int year, int month, int day, int hour, int min, int sec, int utc_offset_min,
		  double lat_deg, double lon_deg, struct sun_pos *out);

/*
 * Angulo ideal de um tracker de 1 eixo horizontal cujo eixo aponta para
 * axis_azimuth_deg (0 = eixo Norte-Sul). Positivo = painel virado para o
 * lado "direito" do eixo (Leste, quando o eixo e N-S).
 * Retorna false se o sol esta abaixo do horizonte.
 */
bool tracker_target_angle(const struct sun_pos *sun, double axis_azimuth_deg, double *angle_deg);

/* ---------------- motor.c: ponte H BTS7960 ---------------- */

/* Deixa a ponte desligada; chamar no inicio do boot, em qualquer modo */
int motor_init(void);
bool motor_is_ready(void);
/* duty com sinal, -100..100 (%); 0 desliga a ponte */
void motor_set(int duty);
void motor_stop(void);
int motor_get_duty(void);

/* ---------------- tracker.c: controle ---------------- */

enum tracker_state {
	TRACKER_OFF,     /* sem MPU */
	TRACKER_MONITOR, /* motor desabilitado (CONFIG_APP_MOTOR_ENABLE=n) */
	TRACKER_IDLE,
	TRACKER_MOVING,
	TRACKER_FAULT,
};

struct tracker_status {
	enum tracker_state state;
	struct imu_reading imu;
	bool imu_valid;
	double measured; /* angulo do painel (roll corrigido), graus */
	double target;   /* angulo-alvo, graus */
	bool target_valid;
	int duty; /* -100..100 % */
	char fault[160];
};

void tracker_start(bool imu_ok);
void tracker_set_target(double angle, bool valid);
void tracker_get_status(struct tracker_status *out);
double tracker_measured_angle(const struct imu_reading *r);
const char *tracker_state_name(enum tracker_state s);
void motor_test_run(void);

/* ---------------- mpu_test.c ---------------- */

void mpu_test_run(void);

#endif /* APP_H_ */
