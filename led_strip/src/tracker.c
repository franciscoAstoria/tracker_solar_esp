/*
 * Controle do tracker solar de 1 eixo.
 *
 * Uma thread le o MPU a cada CONFIG_APP_MOTOR_CONTROL_PERIOD_MS e move o
 * motor ate o angulo medido chegar no angulo-alvo (posicao do sol), que a
 * main atualiza a cada segundo.
 *
 * Estrategia (economiza bateria e evita "tremedeira" do motor):
 *   - PARADO: so comeca a mover quando |erro| >= zona morta de partida
 *     (ex.: 2 graus, o sol leva ~8 min para andar isso).
 *   - MOVENDO: duty proporcional ao erro, entre MIN e MAX, com rampa de
 *     partida; para quando |erro| <= zona morta de parada ou ao passar
 *     do alvo.
 *
 * Protecoes (sem chaves de fim de curso, tudo depende do MPU). Qualquer
 * uma delas desliga a ponte e TRAVA em FALHA ate o proximo reset:
 *   - angulo andando no sentido contrario ao comandado;
 *   - motor sem movimento por CONFIG_APP_MOTOR_STALL_TIMEOUT_MS;
 *   - movimento mais longo que CONFIG_APP_MOTOR_MAX_MOVE_S;
 *   - angulo medido alem do limite mecanico (+/- MAX_ANGLE + 10 graus).
 * Leitura invalida do MPU (erro ou aceleracao fora de 0,8..1,2 g) apenas
 * para o motor ate a leitura voltar ao normal.
 */

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include "app.h"

#define PERIOD_MS        CONFIG_APP_MOTOR_CONTROL_PERIOD_MS
#define START_DB         (CONFIG_APP_MOTOR_DEADBAND_START_CDEG / 100.0)
#define STOP_DB          (CONFIG_APP_MOTOR_DEADBAND_STOP_CDEG / 100.0)
#define STALL_MIN_DEG    (CONFIG_APP_MOTOR_STALL_MIN_CDEG / 100.0)
#define KP               (CONFIG_APP_MOTOR_KP_X10 / 10.0) /* % de duty por grau */
#define RAMP_STEP        MAX(1, CONFIG_APP_MOTOR_RAMP_PCT_PER_S * PERIOD_MS / 1000)
#define WRONG_DIR_DEG    1.5
#define LIMIT_MARGIN_DEG 10.0
#define TARGET_MAX_AGE   5000 /* ms sem alvo novo -> para */
#define BAD_IMU_LIMIT    3    /* leituras ruins seguidas para parar */
#define ANGLE_FILTER_ALPHA 0.3 /* filtro exponencial (~0,3 s a 100 ms/leitura) */

static K_MUTEX_DEFINE(lock);
static K_THREAD_STACK_DEFINE(tracker_stack, 4096);
static struct k_thread tracker_thread_data;

static struct tracker_status st;
static int64_t target_time;

/* Estado interno do movimento (so usado pela thread) */
static int move_dir;
static int64_t move_start_t;
static double move_start_angle;
static int64_t progress_t;
static double progress_angle;
static int cur_duty;

const char *tracker_state_name(enum tracker_state s)
{
	switch (s) {
	case TRACKER_OFF:     return "DESLIGADO";
	case TRACKER_MONITOR: return "DESABILITADO";
	case TRACKER_IDLE:    return "PARADO";
	case TRACKER_MOVING:  return "MOVENDO";
	case TRACKER_FAULT:   return "FALHA";
	default:              return "?";
	}
}

double tracker_measured_angle(const struct imu_reading *r)
{
	double ang = r->roll;

	if (IS_ENABLED(CONFIG_APP_TRACKER_INVERT_ROLL)) {
		ang = -ang;
	}
	return ang + CONFIG_APP_TRACKER_ANGLE_OFFSET_CDEG / 100.0;
}

void tracker_set_target(double angle, bool valid)
{
	k_mutex_lock(&lock, K_FOREVER);
	st.target = angle;
	st.target_valid = valid;
	target_time = k_uptime_get();
	k_mutex_unlock(&lock);
}

void tracker_get_status(struct tracker_status *out)
{
	k_mutex_lock(&lock, K_FOREVER);
	*out = st;
	k_mutex_unlock(&lock);
}

/* Chamadas abaixo: somente pela thread, com o lock tomado */

static void stop_move(void)
{
	motor_stop();
	cur_duty = 0;
	st.duty = 0;
}

static void __printf_like(1, 2) fault(const char *fmt, ...)
{
	va_list ap;

	stop_move();
	va_start(ap, fmt);
	vsnprintf(st.fault, sizeof(st.fault), fmt, ap);
	va_end(ap);
	st.state = TRACKER_FAULT;
	printk("MOT | *** FALHA: %s\n", st.fault);
	printk("MOT | *** Motor desligado. Corrija e aperte EN (reset) para tentar de novo.\n");
}

static void control_step(int64_t now, bool meas_ok)
{
	double meas = st.measured;
	bool target_ok = st.target_valid && (now - target_time) < TARGET_MAX_AGE;

	if (st.state == TRACKER_FAULT || st.state == TRACKER_MONITOR ||
	    st.state == TRACKER_OFF) {
		return;
	}

	if (!meas_ok || !target_ok) {
		if (st.state == TRACKER_MOVING) {
			printk("MOT | parado: %s\n", !meas_ok ? "leitura do MPU invalida"
							      : "sem angulo-alvo (RTC?)");
			stop_move();
			st.state = TRACKER_IDLE;
		}
		return;
	}

	if (fabs(meas) > CONFIG_APP_TRACKER_MAX_ANGLE + LIMIT_MARGIN_DEG) {
		fault("angulo medido %+.1f graus alem do limite mecanico (+/-%.0f)", meas,
		      CONFIG_APP_TRACKER_MAX_ANGLE + LIMIT_MARGIN_DEG);
		return;
	}

	double err = st.target - meas;

	if (st.state == TRACKER_IDLE) {
		if (fabs(err) < START_DB) {
			return;
		}
		move_dir = err > 0 ? 1 : -1;
		move_start_t = now;
		move_start_angle = meas;
		progress_t = now;
		progress_angle = meas;
		cur_duty = 0;
		st.state = TRACKER_MOVING;
		printk("MOT | movendo %s: de %+.2f para %+.2f graus\n",
		       move_dir > 0 ? "+ (Leste)" : "- (Oeste)", meas, st.target);
	}

	/* MOVENDO */
	if (fabs(err) <= STOP_DB || err * move_dir < 0) {
		stop_move();
		st.state = TRACKER_IDLE;
		printk("MOT | parado em %+.2f graus (alvo %+.2f, erro %+.2f) apos %.1f s\n", meas,
		       st.target, err, (now - move_start_t) / 1000.0);
		return;
	}

	if ((meas - move_start_angle) * move_dir < -WRONG_DIR_DEG) {
		fault("angulo andou %+.1f graus no sentido CONTRARIO ao comandado (%+.0f). "
		      "Use CONFIG_APP_MOTOR_INVERT=y ou troque os fios M+/M-",
		      meas - move_start_angle, (double)move_dir);
		return;
	}

	/*
	 * Travamento: a cada janela de STALL_TIMEOUT o angulo precisa ter
	 * andado STALL_MIN no sentido comandado. Uma comparacao por janela
	 * (e nao a cada leitura) evita que o ruido reinicie a contagem.
	 */
	if (now - progress_t >= CONFIG_APP_MOTOR_STALL_TIMEOUT_MS) {
		double moved = (meas - progress_angle) * move_dir;

		if (moved < STALL_MIN_DEG) {
			fault("motor sem movimento: andou %+.2f graus em %.1f s com duty %d%% "
			      "(travado, sem bateria, fusivel ou fio solto)",
			      moved, (now - progress_t) / 1000.0, cur_duty);
			return;
		}
		progress_angle = meas;
		progress_t = now;
	}

	if (now - move_start_t > CONFIG_APP_MOTOR_MAX_MOVE_S * 1000LL) {
		fault("movimento passou de %.0f s sem chegar no alvo (falta %+.1f graus)",
		      (double)CONFIG_APP_MOTOR_MAX_MOVE_S, err);
		return;
	}

	/* Duty proporcional ao erro, limitado e com rampa de subida */
	int want = (int)(KP * fabs(err));

	want = CLAMP(want, CONFIG_APP_MOTOR_MIN_DUTY, CONFIG_APP_MOTOR_MAX_DUTY);
	if (want > cur_duty) {
		cur_duty = MIN(want, cur_duty + RAMP_STEP);
	} else {
		cur_duty = want;
	}
	motor_set(move_dir * cur_duty);
	st.duty = move_dir * cur_duty;
}

static void tracker_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	int64_t next = k_uptime_get();
	int bad = 0;
	bool have_filt = false;
	double filt = 0.0;

	while (1) {
		struct imu_reading r;
		int err = imu_read(&r);
		bool good = err == 0 && r.mag > 0.8 && r.mag < 1.2;

		bad = good ? 0 : bad + 1;

		/* Filtro passa-baixa no angulo: reduz ruido e vibracao do motor */
		if (err == 0) {
			double a = tracker_measured_angle(&r);

			filt = have_filt ? filt + ANGLE_FILTER_ALPHA * (a - filt) : a;
			have_filt = true;
		} else {
			have_filt = false; /* recomeca do angulo real quando voltar */
		}

		k_mutex_lock(&lock, K_FOREVER);
		if (err == 0) {
			st.imu = r;
			st.measured = filt;
		}
		st.imu_valid = (err == 0);
		control_step(k_uptime_get(), bad < BAD_IMU_LIMIT && err == 0);
		k_mutex_unlock(&lock);

		next += PERIOD_MS;
		int64_t now = k_uptime_get();

		if (next < now) {
			next = now; /* leitura demorou mais que o periodo */
		}
		k_sleep(K_TIMEOUT_ABS_MS(next));
	}
}

void tracker_start(bool imu_ok)
{
	k_mutex_lock(&lock, K_FOREVER);
	memset(&st, 0, sizeof(st));
	if (!imu_ok) {
		st.state = TRACKER_OFF;
	} else if (!IS_ENABLED(CONFIG_APP_MOTOR_ENABLE) || !motor_is_ready()) {
		st.state = TRACKER_MONITOR;
	} else {
		st.state = TRACKER_IDLE;
	}
	k_mutex_unlock(&lock);

	if (!imu_ok) {
		return;
	}

	/* Primeira leitura antes de liberar o status para a main */
	struct imu_reading r;

	if (imu_read(&r) == 0) {
		k_mutex_lock(&lock, K_FOREVER);
		st.imu = r;
		st.imu_valid = true;
		st.measured = tracker_measured_angle(&r);
		k_mutex_unlock(&lock);
	}

	k_thread_create(&tracker_thread_data, tracker_stack, K_THREAD_STACK_SIZEOF(tracker_stack),
			tracker_thread, NULL, NULL, NULL, 5, 0, K_NO_WAIT);
	k_thread_name_set(&tracker_thread_data, "tracker");
}

/* ------------------------------------------------------------------ */
/* Modo de teste do motor (CONFIG_APP_MOTOR_TEST)                      */
/* ------------------------------------------------------------------ */

/* Gira num sentido por CONFIG_APP_MOTOR_TEST_TIME_MS e retorna a variacao */
static bool test_pulse(int dir, double *delta, double *end_angle)
{
	struct imu_reading r;
	double start;

	if (imu_read(&r) != 0) {
		return false;
	}
	start = tracker_measured_angle(&r);
	*end_angle = start;

	printk("  Girando %s com %d%% por %d ms (inicio %+.2f graus)...\n",
	       dir > 0 ? "+ (RPWM)" : "- (LPWM)", CONFIG_APP_MOTOR_TEST_DUTY,
	       CONFIG_APP_MOTOR_TEST_TIME_MS, start);

	int64_t end = k_uptime_get() + CONFIG_APP_MOTOR_TEST_TIME_MS;
	bool ok = true;

	motor_set(dir * CONFIG_APP_MOTOR_TEST_DUTY);
	while (k_uptime_get() < end) {
		motor_set(dir * CONFIG_APP_MOTOR_TEST_DUTY); /* renova o corte de seguranca */
		if (imu_read(&r) != 0) {
			printk("  ABORTADO: falha de leitura do MPU com o motor ligado\n");
			ok = false;
			break;
		} else {
			double a = tracker_measured_angle(&r);

			if (fabs(a) > CONFIG_APP_TRACKER_MAX_ANGLE + LIMIT_MARGIN_DEG ||
			    fabs(a - start) > 30.0) {
				printk("  ABORTADO: angulo %+.1f graus (limite de seguranca)\n", a);
				ok = false;
				break;
			}
		}
		k_msleep(20);
	}
	motor_stop();
	k_msleep(1000); /* espera parar e a leitura assentar */

	if (imu_read(&r) != 0) {
		return false;
	}
	*end_angle = tracker_measured_angle(&r);
	*delta = *end_angle - start;
	printk("  -> fim %+.2f graus, variacao %+.2f graus (%.1f graus/s)\n", *end_angle, *delta,
	       fabs(*delta) * 1000.0 / CONFIG_APP_MOTOR_TEST_TIME_MS);
	return ok;
}

void motor_test_run(void)
{
	double dpos = 0, dneg = 0, a;

	printk("\n=== TESTE DO MOTOR (ponte H BTS7960) ===\n");

	if (!imu_ready()) {
		printk("ERRO: MPU-6050 nao encontrado; o teste precisa dele para medir o giro.\n");
		return;
	}
	if (!motor_is_ready()) {
		printk("ERRO: PWM/enable da ponte H nao inicializaram.\n");
		return;
	}

	imu_print_calibration();
	printk("\nATENCAO: o motor vai girar nos dois sentidos. Afaste as maos e\n"
	       "confira se o painel tem espaco livre. Inicio em 5 s...\n");
	for (int i = 5; i > 0; i--) {
		printk("  %d\n", i);
		k_sleep(K_SECONDS(1));
	}

	bool ok = test_pulse(+1, &dpos, &a);

	if (ok) {
		ok = test_pulse(-1, &dneg, &a);
	}
	motor_stop();

	printk("\nResultado:\n");
	if (!ok) {
		printk("  Teste interrompido (limite de seguranca ou erro do MPU).\n");
	}
	if (fabs(dpos) < 1.0 && fabs(dneg) < 1.0) {
		printk("  O angulo quase nao mudou. Possiveis causas:\n"
		       "   - bateria/fusivel/fios B+ B- M+ M- da ponte H\n"
		       "   - R_EN/L_EN nao ligados no GPIO33, VCC/GND da ponte\n"
		       "   - duty baixo demais: aumente CONFIG_APP_MOTOR_TEST_DUTY\n"
		       "   - MPU nao esta preso a parte que gira (eixo X paralelo ao eixo)\n");
		return;
	}
	if (dpos > 0 && dneg < 0) {
		printk("  Sentido CORRETO: comando + aumenta o angulo. Nada a mudar.\n");
	} else if (dpos < 0 && dneg > 0) {
		printk("  Sentido INVERTIDO: comando + diminui o angulo.\n"
		       "  -> adicione CONFIG_APP_MOTOR_INVERT=y no prj.conf\n"
		       "     (ou troque os fios M+ e M- do motor na ponte H).\n");
	} else {
		printk("  Resultado inconsistente (os dois sentidos moveram para o mesmo lado).\n"
		       "  Confira se o MPU esta bem preso e repita o teste.\n");
	}

	double speed = MAX(fabs(dpos), fabs(dneg)) * 1000.0 / CONFIG_APP_MOTOR_TEST_TIME_MS;

	printk("  Velocidade com %d%%: ~%.1f graus/s.\n", CONFIG_APP_MOTOR_TEST_DUTY, speed);
	if (speed > 5.0) {
		printk("  Rapido para controle fino: reduza CONFIG_APP_MOTOR_MAX_DUTY ou use\n"
		       "  uma reducao mecanica maior.\n");
	}
}
