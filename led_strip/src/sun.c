/*
 * Posicao do sol (elevacao e azimute) a partir de data/hora e local.
 *
 * Algoritmo da NOAA (Global Monitoring Laboratory, planilha "NOAA Solar
 * Calculator"), baseado em Jean Meeus, "Astronomical Algorithms".
 * Precisao tipica melhor que 0,1 grau entre 1800 e 2100, muito alem do
 * necessario para um tracker solar.
 */

#include <math.h>

#include "app.h"

static double deg_sin(double d)
{
	return sin(d * DEG_TO_RAD);
}

static double deg_cos(double d)
{
	return cos(d * DEG_TO_RAD);
}

static double wrap360(double d)
{
	d = fmod(d, 360.0);
	return d < 0.0 ? d + 360.0 : d;
}

/* Dia juliano a 0h UTC (calendario gregoriano, Meeus cap. 7) */
static double julian_day(int y, int m, int d)
{
	if (m <= 2) {
		y -= 1;
		m += 12;
	}
	int a = y / 100;
	int b = 2 - a + a / 4;

	return floor(365.25 * (y + 4716)) + floor(30.6001 * (m + 1)) + d + b - 1524.5;
}

/* Correcao aproximada de refracao atmosferica (graus), NOAA */
static double refraction(double elev)
{
	if (elev > 85.0) {
		return 0.0;
	}
	double te = tan(elev * DEG_TO_RAD);
	double arcsec;

	if (elev > 5.0) {
		arcsec = 58.1 / te - 0.07 / (te * te * te) + 0.000086 / pow(te, 5);
	} else if (elev > -0.575) {
		arcsec = 1735.0 + elev * (-518.2 + elev * (103.4 + elev * (-12.79 + elev * 0.711)));
	} else {
		arcsec = -20.774 / te;
	}
	return arcsec / 3600.0;
}

void sun_position(int year, int month, int day, int hour, int min, int sec, int utc_offset_min,
		  double lat, double lon, struct sun_pos *out)
{
	double local_min = hour * 60.0 + min + sec / 60.0;
	double tz_h = utc_offset_min / 60.0;
	double jd = julian_day(year, month, day) + (local_min / 1440.0) - tz_h / 24.0;
	double t = (jd - 2451545.0) / 36525.0; /* seculos julianos desde J2000 */

	/* Orbita da Terra */
	double l0 = wrap360(280.46646 + t * (36000.76983 + t * 0.0003032));
	double m = 357.52911 + t * (35999.05029 - 0.0001537 * t);
	double e = 0.016708634 - t * (0.000042037 + 0.0000001267 * t);
	double c = deg_sin(m) * (1.914602 - t * (0.004817 + 0.000014 * t)) +
		   deg_sin(2 * m) * (0.019993 - 0.000101 * t) + deg_sin(3 * m) * 0.000289;
	double true_long = l0 + c;
	double omega = 125.04 - 1934.136 * t;
	double app_long = true_long - 0.00569 - 0.00478 * deg_sin(omega);

	/* Obliquidade da ecliptica e declinacao */
	double eps0 = 23.0 + (26.0 + (21.448 - t * (46.815 + t * (0.00059 - t * 0.001813))) / 60.0) /
				     60.0;
	double eps = eps0 + 0.00256 * deg_cos(omega);
	double decl = asin(deg_sin(eps) * deg_sin(app_long)) * RAD_TO_DEG;

	/* Equacao do tempo (minutos) */
	double y = tan(eps / 2.0 * DEG_TO_RAD);

	y *= y;
	double eot = 4.0 * RAD_TO_DEG *
		     (y * deg_sin(2 * l0) - 2 * e * deg_sin(m) +
		      4 * e * y * deg_sin(m) * deg_cos(2 * l0) - 0.5 * y * y * deg_sin(4 * l0) -
		      1.25 * e * e * deg_sin(2 * m));

	/* Tempo solar verdadeiro e angulo horario */
	double tst = fmod(local_min + eot + 4.0 * lon - 60.0 * tz_h, 1440.0);

	if (tst < 0) {
		tst += 1440.0;
	}
	double ha = tst / 4.0 < 0 ? tst / 4.0 + 180.0 : tst / 4.0 - 180.0;

	/* Zenite e azimute */
	double cos_zen = deg_sin(lat) * deg_sin(decl) + deg_cos(lat) * deg_cos(decl) * deg_cos(ha);

	if (cos_zen > 1.0) {
		cos_zen = 1.0;
	} else if (cos_zen < -1.0) {
		cos_zen = -1.0;
	}
	double zen = acos(cos_zen) * RAD_TO_DEG;
	double az;
	double den = deg_cos(lat) * deg_sin(zen);

	if (fabs(den) < 1e-9) {
		az = 0.0; /* sol exatamente no zenite ou no polo */
	} else {
		double ca = (deg_sin(lat) * deg_cos(zen) - deg_sin(decl)) / den;

		if (ca > 1.0) {
			ca = 1.0;
		} else if (ca < -1.0) {
			ca = -1.0;
		}
		double a = acos(ca) * RAD_TO_DEG;

		az = ha > 0 ? wrap360(a + 180.0) : wrap360(540.0 - a);
	}

	double elev = 90.0 - zen;

	out->elevation = elev + refraction(elev);
	out->azimuth = az;
}

bool tracker_target_angle(const struct sun_pos *sun, double axis_az, double *angle)
{
	if (sun->elevation <= 0.0) {
		return false;
	}

	/* Vetor do sol em coordenadas Leste-Norte-Cima */
	double zen = 90.0 - sun->elevation;
	double e = deg_sin(zen) * deg_sin(sun->azimuth);
	double n = deg_sin(zen) * deg_cos(sun->azimuth);
	double u = deg_cos(zen);

	/* Direcao horizontal perpendicular ao eixo ("direita" do eixo) */
	double rx = deg_cos(axis_az);
	double ry = -deg_sin(axis_az);
	double side = e * rx + n * ry;

	/* Rotacao do painel em torno do eixo que aponta a normal para o sol */
	*angle = atan2(side, u) * RAD_TO_DEG;
	return true;
}
