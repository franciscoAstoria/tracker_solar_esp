ESP Tracker - tracker solar de 1 eixo
#####################################

ESP32 DevKit V1 (``esp32_devkitc/esp32/procpu``), MPU-6050, RTC DS3231 e motor
de para-brisa 12 V com ponte H BTS7960. Serial: 115200 baud.

Ligacoes
********

==========  ==============================================================
ESP32       Destino
==========  ==============================================================
3V3         MPU VCC, MPU AD0, RTC VCC, ponte VCC
GND         MPU GND, RTC GND, ponte GND
GPIO21      MPU SDA, RTC SDA
GPIO22      MPU SCL, RTC SCL
GPIO26      RTC SQW
GPIO25      ponte RPWM
GPIO27      ponte LPWM
GPIO33      ponte R_EN e L_EN (juntos), resistor de 10k para o GND
==========  ==============================================================

Ponte R_IS e L_IS: nao ligar. Bateria (+) -> fusivel 15 A -> B+, bateria (-)
-> B-, motor -> M+ e M-.

Firmwares
*********

Cada um fica em ``build/<nome>``; grave com ``west flash -d build/<nome>``.

======================  ==================================================
Nome                    Funcao
======================  ==================================================
rtc_set                 acerta o RTC com a hora do PC; nao move o motor
no_motor                sensores, sol e erro; nao move o motor
bridge_test             gira 5 s por sentido; SO com o motor solto
motor_test              pulso curto por sentido, com o painel acoplado
esp32_devkitc/...       programa completo
calib                   calibracao do acelerometro em 6 posicoes
mpu_test, mpu_only      diagnostico e leitura do MPU
======================  ==================================================

Para recriar um build:
``west build -b esp32_devkitc/esp32/procpu -d build/<nome> -- "-DEXTRA_CONF_FILE=<nome>.conf"``

Se o RTC perder a hora (sem bateria), o programa avisa e nao move o motor.
Depois de usar o ``rtc_set``, grave outro firmware: ele repoe a hora da
compilacao a cada reset.

Serial
******

Uma linha por segundo, angulos em graus (+ = Leste, - = Oeste)::

  14:44:39 | painel  -25.3 | alvo  -38.4 | erro  -13.1 | motor PARADO

Qualquer outra linha e um aviso de problema ou de movimento do motor.
