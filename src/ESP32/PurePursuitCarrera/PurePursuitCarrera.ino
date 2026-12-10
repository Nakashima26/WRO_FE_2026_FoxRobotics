// GENERADO por exportar_carrera.py desde ruta_perfil + carrera_bench.json. No editar: editar PurePursuit.ino y regenerar.
#define FOX_ENCODER 1
#define FOX_TOF 1
#define PI_BAUD 460800
#define USB_BAUD 460800
/*
 * PurePursuit.ino — WRO Future Engineers
 * Firmware ESP32 con soporte de protocolo V2 (Pure Pursuit desde Raspberry Pi).
 *
 * Basado en Controller_PI.ino. Diferencias respecto a la versión anterior:
 *   1. Parseo del campo pp= en mensajes V2.
 *   2. Cuando piPurePursuit=true:
 *        - Se suspende el PID de paredes (ultrasonidos).
 *        - La Pi envía obs=steer_deg/35 → ESP32 aplica ppSteerGain=35.
 *        - Solo se mantiene una corrección liviana de gyro para estabilizar heading.
 *   3. Cuando piPurePursuit=false (V1 o pp=0):
 *        - Comportamiento idéntico a Controller_PI.ino.
 *   4. Timeout de Pi (>800 ms sin mensaje):
 *        - Fallback a wall PID + gyro (igual que antes).
 *
 * PINES (sin cambios):
 *   HC-SR04 izq  : TRIG=27, ECHO=32
 *   HC-SR04 der  : TRIG=26, ECHO=35
 *   Motor DC     : PWMA=23, A1=18, A2=19  (TB6612FNG)
 *   Servo SG90   : SERVO_PIN=13
 *   MPU-6050     : I2C (SDA/SCL por defecto)
 *   Serial Pi    : Serial2 RX=17, TX=16 @ 115200
 */

#include <Wire.h>

// ═════════════════════════════════════════════════════════════════════════════
// CONFIGURACIÓN DE CARRERA — lo que se puede tener que cambiar el día de la competencia.
// Después de cambiar algo: compilar y flashear este .ino al ESP, y reiniciar wro-runtime.
// ═════════════════════════════════════════════════════════════════════════════

// Salida del estacionamiento: servo a tope ANTES del botón (hacia el lado de salida, según los ToF).
//   true  = las llantas ya están giradas al picar el botón: sale de una vez.
//   false = el servo se queda al centro hasta el botón (si los jueces no permiten pregirar);
//           al picarlo gira y espera INICIO_SERVO_ESPERA_MS quieto antes de rodar.
// Por qué girar antes: el arco necesita ~95 mm libres delante de la nariz; arrancar mientras el servo
// viaja (~73° a ~600°/s) se come ese margen y la esquina delantera toca la madera de enfrente.
const bool INICIO_PRE_SERVO = true;
const unsigned long INICIO_SERVO_ESPERA_MS = 300;   // 100 -> 300: en real (orillas512-515) los primeros ~50 mm salian casi rectos (yaw<6) con el servo aun viajando; a 60 grados iba ~75 mm mas adelante y topaba la lata de T2

// ═════════════════════════════════════════════════════════════════════════════

// ── Pines ─────────────────────────────────────────────────────────────────────
#define TRIG_L      27
#define ECHO_L      32
#define TRIG_R      26
#define ECHO_R      35

#define PWMA        23
#define A1          18
#define A2          19
#define SERVO_PIN   13
#define TRIG_F      14   // HC-SR04 frontal (ronda de obstáculos: CRUCERO/MANIOBRA)
#define ECHO_F      33

#if defined(FOX_SIL)
#ifndef FOX_ENCODER
#define FOX_ENCODER 0
#endif
#ifndef FOX_TOF
#define FOX_TOF 0
#endif
#ifndef FOX_BNO
#define FOX_BNO 0
#endif
#else
// carro v2: encoder, 4 ToF y BNO085 por defecto; compilar con -DFOX_ENCODER=0 etc. para el carro viejo
#ifndef FOX_ENCODER
#define FOX_ENCODER 1
#endif
#ifndef FOX_TOF
#define FOX_TOF 1
#endif
#ifndef FOX_BNO
#define FOX_BNO 1
#endif
#endif

#if !FOX_BNO || defined(FOX_SIL)
#include <MPU6050_tockn.h>
MPU6050 mpu(Wire);
#endif

#if FOX_ENCODER && !defined(FOX_SIL)
// Encoder de cuadratura del N20 (hardware nuevo). 34/36 son solo-entrada y SIN
// pull-up interno: el encoder debe traer pull-ups (o ponerlos en la PCB).
// Se cuenta con el PCNT (hardware), no con interrupciones: la ISR (digitalRead de A y B en cada
// CHANGE) perdía 60-67 % de las cuentas en el carro v2 (2026-11-09: 1 m empujado a mano = 326 y
// 411 mm de odometría). Misma configuración que carro-real-v2 / RectaBnoTest (probada en el piso).
#include "driver/pulse_cnt.h"
#define ENC_PIN_A   34
#define ENC_PIN_B   36   // morado (CalibFox / EncoderTest de parking)
// Con azul->34 y morado->36, adelante cuenta NEGATIVO (RectaBnoTest). Si odomMm baja al avanzar, cambiar.
#ifndef ENC_SIGNO
#define ENC_SIGNO   -1
#endif
#endif

#if FOX_TOF && !defined(FOX_SIL)
#include <VL53L1X.h>
#include <esp_system.h>
// pinout probado en TofBnoTest/TofTest4 (v2). GPIO0 y GPIO15 son pines de strapping del ESP32: el módulo no debe forzarlos a nivel que cambie el arranque
#define TOF_XSHUT_F 0
#define TOF_XSHUT_L 15
#define TOF_XSHUT_R 4
#define TOF_XSHUT_B 5
#endif
#define TOF_N 4   // 0=L 1=R 2=trasero 3=frontal (mismo orden en el ACK y en el SIL)

#if FOX_BNO && !defined(FOX_SIL)
// BNO085 en modo UART-RVC: TX del BNO -> GPIO25 (Serial1 RX). Paquetes de 19 bytes a 115200.
const int BNO_RX_PIN = 25;
// VERIFICAR: girar el carro a la derecha a mano; anguloGyro debe subir igual que con el MPU6050; si baja, poner -1.0f
// -1 verificado en el carro v2 (RondaAbierta BNO_SIGNO -1; carro-real-v2). Con +1 el yaw sube al girar a la
// DERECHA y la pose (poseYf += ds·sin yaw, + = izquierda) sale espejeada: en modo RUTA el carro gira antes
// de la esquina y se va contra la isla (corrida 2026-11-09: salida DER con py=+187, yaw +100 -> choque).
const float BNO_YAW_SIGN = -1.0f;
float bnoYaw=0, bnoYawPrev=0;
bool bnoYawValid=false, bnoYawPrevValid=false;
uint32_t bnoLastMs=0, bnoPrevMs=0;
float bnoDeltaAcc=0;        // grados de yaw acumulados desde el último actualizarGyro()
uint32_t bnoDtAccMs=0;      // ms que cubren esos grados
uint8_t bnoBuf[19];
int bnoN=0;
uint32_t bnoMalos=0;
// Aceleración del paquete RVC (bytes 9-14, int16 en mg, ejes del BNO, con gravedad).
// Se promedian los paquetes entre ACKs (ACK bax/bay/baz) y se guarda el pico de |x|,|y|
// (bxm/bym) para comparar con el encoder y ver si la llanta patina. Solo diagnóstico.
int32_t bnoAxSum=0, bnoAySum=0, bnoAzSum=0;
int16_t bnoAxMax=0, bnoAyMax=0;
uint16_t bnoAccN=0;
#endif
// Parking (12-08): aceleracion del BNO entre renglones PL (mg, ejes del BNO, con gravedad): media, min y max de x/y
// y cuantos paquetes. Para ver el golpe contra una madera y si el carro sigue rodando con el encoder ya quieto (juego).
int32_t parkAxSum = 0, parkAySum = 0; int16_t parkAxMin = 32767, parkAxMax = -32768, parkAyMin = 32767, parkAyMax = -32768; uint16_t parkAccN = 0;

// ── RONDA OBSTACULOS ──────────────────────────────────────────────────────────
const bool rondaObstaculos  = true;    // false = giro continuo de siempre (ronda abierta)
const int TURNS_PER_RACE = 12;   // 12 = carrera real (3 vueltas). 4 = TEST de 1 vuelta y a estacionar.

// ── ESTACIONAMIENTO: ÚNICO switch ─────────────────────────────────────────────
// Antes eran PARK_ENABLED + PARK_DE_PUNTA + PARK_MODO_PARALELO y había que mover
// dos a la vez (PARK_DE_PUNTA=true con PARK_MODO_PARALELO=true estacionaba en
// PARALELO). Ahora el modo es uno solo:
//   PARK_NINGUNO  : tras la última vuelta, TERMINANDO (avanza un poco y frena)
//   PARK_PUNTA    : de punta, 7 pts  (estado ESTACIONANDO_PUNTA)
//   PARK_PARALELO : paralelo, 10 pts (estado ESTACIONANDO)
//   PARK_PARALELO_REV : paralelo en reversa de un solo tramo (T15b2, estado
//                   ESTACIONANDO, mismas fases 0/1 de escaneo; desde ahí fases
//                   30+): swing a 90° hacia la pared, recto opcional al fondo
//                   (ToF trasero), swing a 180° hacia la pared (queda paralelo
//                   mirando al revés del sentido de marcha) y pasadas
//                   adelante/atrás para enderezar contra rumboRef+180.
// PARK_MEDIA_VUELTA aplica a los tres modos:
//   true  = sigue hasta la MANIOBRA 13, media vuelta y estaciona REGRESANDO
//   false = estaciona de frente justo tras el giro 12
enum ModoPark { PARK_NINGUNO, PARK_PUNTA, PARK_PARALELO, PARK_PARALELO_REV };
const ModoPark PARK_MODO         = PARK_PARALELO;
const bool     PARK_MEDIA_VUELTA = true;



// ── PWM ───────────────────────────────────────────────────────────────────────
const int freqServo  = 50;
const int resServo   = 16;
const int freqMotor  = 1000;
const int resMotor   = 8;

// ── PID Paredes (ultrasónicos) ────────────────────────────────────────────────
float KpWall = 1.0;
float KiWall = 0.0;
float KdWall = 1.35;

// Ronda ABIERTA: en vez de centrar entre paredes (distL-distR -> 0), una vez que
// ya se sabe el sentido de giro de la pista, el wall PID mantiene esta distancia
// fija a la pared INTERIOR (la del lado hacia donde gira). Menos "hunting" y
// línea más corta en rectas anchas; además la pared interior no "desaparece" en
// las esquinas (esa es la exterior), así que el PID no se clava.
const float WALL_HOLD_CM = 28.0;

// El error de UNA sola pared tiene ~la mitad de ganancia geométrica que
// distL-distR (al desplazarte lateralmente solo cambia un sensor, no dos). Sin
// re-escalar, el término de pared no le gana al gyro PID —que tras cada giro
// continuo defiende un heading viciado (~13°, el giro se pasa por inercia)— y el
// carro se ABRE hacia la pared de afuera en vez de pegarse a la de adentro.
const float WALL_HOLD_GAIN = 2;

// ── Seguir la pared EXTERIOR en la recta (ronda de obstáculos) ───────────────
// wallCorr solo centra con AMBAS paredes. En la recta la pared INTERIOR está
// ausente (dR/dL ~200) casi todo el tramo -> sin centrado lateral: tras esquivar
// un cono el carro holdea el heading pero DERIVA lateralmente hacia el interior
// (run 750 giro 10: dL 54->71 = se corre 17cm adentro con ang~+5) -> llega a la
// esquina pegado a la pared/cono interior -> lo roza / la cola lo barre al
// reversear. La pared EXTERIOR sí está SIEMPRE (dL 54-72). PID para mantener
// EXT_WALL_TARGET_CM de ella -> el carro va parejo y a posición lateral estable
// toda la recta, sin importar que falte la interior. Solo con dir de giro
// conocida y cuando wallCorr (ambas paredes) NO está actuando.
const float EXT_WALL_TARGET_CM = 50.0f; // distancia a mantener de la pared exterior
const float EXT_WALL_GAIN      = 0.5f;  // grados de servo por cm de error
const float EXT_WALL_MAX_DEG   = 15.0f; // tope de la corrección

float errorWall    = 0;
float prevErrorWall = 0;
float integralWall  = 0;

// ── PID Gyro ──────────────────────────────────────────────────────────────────
float KpGyro = 2.0;
float KiGyro = 0.0;
float KdGyro = 0.5;
float gyroScale = 1;

float errorGyro     = 0;
float prevErrorGyro = 0;
float integralGyro  = 0;

// ── Tiempo ────────────────────────────────────────────────────────────────────
unsigned long lastPIDTime  = 0;
unsigned long lastGyroTime = 0;

// ── Giroscopio ────────────────────────────────────────────────────────────────
float anguloGyro    = 0;
float anguloTotal   = 0;      // yaw continuo (misma integración que anguloGyro, sin reset)
float anguloObjetivo = 0;
// Velocidad de giro filtrada (°/s, mismo signo que anguloGyro). La usa el gate
// del re-referenciado de CRUCERO para no adoptar como "recto" un chasis que
// TODAVÍA está rotando. Ver REREF_RATE_MAX_DEG_S.
float gyroRate      = 0;
unsigned long lastDodgeMs = 0;   // último loop con esquiva activa (prio/mem/RECUPERANDO)
unsigned int  rerefCount  = 0;   // diagnóstico: veces que el re-referenciado SÍ corrió

// ── Control ───────────────────────────────────────────────────────────────────
int velocidadMotor = 160;
int centroServo    = 81;   // 2026-12-01 servo nuevo: recto ~80-82 (orillas686: 72-77 curveaba +24°/m a la derecha). Antes 75, recto medido 2026-10-24 (rectas a PWM 150 llegando desde 55 y desde 95; SeguirRuta va derecho con 75). El 78 era la mitad de 1..156
const int SERVO_MIN_DEG = 1;    // tope derecho medido 2026-10-22
const int SERVO_MAX_DEG = 173;  // tope izquierdo mecánico del servo nuevo (usuario 2026-12-01: de ahí en adelante zumba). Antes 156 (servo viejo, medido 2026-10-22)
const float SERVO_JUEGO_COMP = 4.0f;   // 12-10 gemelo con juego 7.5: J4 nom 3/66 vs 7 -0.37, cal 1=1 -0.07, reales 0/18 -0.50. u servo: al invertir el sentido del comando suma ±esto (compensa el juego); 0 = apagado
// Dirección medida 2026-10-22 en el tapete (twin/calib/medidas_20261022): grados de rueda
// equivalente (bicicleta, atan(113/R)) por tick de servo desde el centro, uno por lado.
// Der lineal hasta el tope (servo 1 -> R 123 mm); izq lineal hasta 144 y de 148 a 156 se
// queda en R ~134 (la llanta de afuera ya no acompaña).
const float RUEDA_POR_TICK_DER = 0.552f;
const float RUEDA_POR_TICK_IZQ = 0.588f;
// Tope simétrico por si acaso (usuario 2026-10-22): R 134 mm a los dos lados = atan(113/134).
// Debe coincidir con config.MAX_WHEEL_STEER_DEG y KAPPA_MAX de route_planner.py.
const float RUEDA_TOPE_DEG     = 53.0f;
const float RUTA_CENTRO_SERVO  = 85.0f;   // 2026-12-02: 86 -> 85 (754 con 86 midió 84; 748-754 dan 84-88, combinado ~85 = lo de Jesse). Antes 83.5 -> 86. Giro 0 (rumbo en ventanas de 1 s vs servo con 120 ms de retraso) en 748-753: 88.4/86.7/87.9/86.6/85.6, todas 86.9; Jesse estimaba 85. 2026-12-01 servo nuevo: 80.5 -> 83.5. Ajuste comando vs giro BNO/odometría en ruta (688-702 vs 560-680, misma dirección): el nuevo traía ~3 unidades más de sesgo a la derecha; retraso y ganancia iguales al viejo. Antes 80.5 (+6 como centroServo 75->81). Antes 74.5: centro del ajuste a 5 vueltas (twin steering.servo_center_deg)

// ── Integración Pi → ESP32 ───────────────────────────────────────────────────
float obsBiasNorm  = 0.0;     // obs  [-1, 1] del mensaje V2
int   turnHint     = 0;       // turn {-1, 0, +1}
bool  piPriority   = false;   // prio=1: obstáculo activo en Pi
int   piMemoryFrames = 0;     // mem=N: frames de memoria restantes
bool  piPurePursuit = false;  // pp=1: Pi en modo Pure Pursuit
// ACK de un V2 que ya quedó viejo (hay otra línea de la Pi esperando): 0 = se
// manda siempre (como antes); 1 = se salta solo en ESTACIONANDO/ESTACIONANDO_PUNTA
// (el ACK largo del parking satura el UART y el loop se iba a >1 s).
// La Pi usa el último ACK, así que saltar los viejos no le quita información.
const int ACK_SALTA_VIEJOS = 0;
const int  PARK_ACK_SALTA_BYTES = 200;   // 2026-11-24: solo con cola profunda en pkf 1..43 (orillas250)
// Estacionando el ACK (316 B = 27 ms a 115200) llega a 40 Hz y satura Serial2: cada loop dura 30-60 ms.
// Mínimo de ms entre ACKs en ESTACIONANDO/ESTACIONANDO_PUNTA; 0 = cada V2 (antes). 2026-10-16: 100 (prepark motor físico 0/100 -> 100/100 junto con LOG_MIN_MS y PARK_ANG_IN_DEG 70 / PARK_POSTE2_MM 60; ver docs/HANDOFF_PARKING.md).
const int ACK_E_MIN_MS = 100;
unsigned long loopMaxUs = 0;   // loop más largo desde el último ACK (lpm=), diagnóstico del UART
// lps=a/b/c/d: máximo por sección desde el ACK anterior (ms): a = BNO+gyro, b = ToF, c = readPiSerial,
// d = el resto del loop (control, motor, servo, log USB). Para ubicar el lpm=40 del carro v2 (ToF ya descartado: ltf 1.3-1.5).
unsigned long lpsMaxUs[4] = {0, 0, 0, 0};
static unsigned long lpsT = 0;
static unsigned long *lpsFinSerial = nullptr;
static inline void lpsMarca(int i, unsigned long &t) { unsigned long n = micros(); if (n - t > lpsMaxUs[i]) lpsMaxUs[i] = n - t; t = n; }
unsigned long ackEUltimoMs = 0;
// Log periódico (~170 B por loop = ~15 ms a 115200) frena el loop al estacionar; mínimo de ms entre logs SOLO en ESTACIONANDO/ESTACIONANDO_PUNTA. 0 = cada loop (antes).
const int LOG_MIN_MS = 100;
unsigned long logUltimoMs = 0;
bool logEsteLoop = true;

// ── Modo RUTA: la Pi sube la vuelta como puntos en mm del tapete y el ESP la
// sigue con pure pursuit sobre su propia odometría (encoder + IMU), a la
// velocidad del loop y sin el atraso del UART. Mensajes de la Pi:
//   RTB,n,paso      empieza una ruta de n puntos separados `paso` mm (cerrada)
//   RTP,i,x,y,x,y…  puntos desde el índice i (enteros, mm)
//   RTE,n           fin: la ruta queda activa si llegaron los n puntos
// y en cada V2: rt=1 (seguirla) y rtx,rty,rth = odometría -> tapete
// (mundo = (rtx,rty) + px·F + py·L con F = (sin rth, cos rth),
// L = (-cos rth, sin rth); rumbo = rth - anguloTotal, 0 = +y, 90 = +x).
const int   RUTA_MAX = 640;
float rutaX[RUTA_MAX], rutaY[RUTA_MAX];
float rutaXb[RUTA_MAX], rutaYb[RUTA_MAX];   // carga en curso (se copia en RTE)
int   rutaVel     = -1;      // rv= : PWM máximo pedido por la Pi (-1 = sin tope)
int   rutaN       = 0;       // puntos de la ruta activa (0 = sin ruta)
int   rutaCarga   = 0;       // puntos anunciados en RTB (carga en curso)
int   rutaRecib   = 0;       // puntos recibidos de la carga en curso
int   rutaUltRte  = 0;       // n del último RTE recibido (re= en el ACK)
volatile int uartErrs = 0;                          // ue= : errores del UART de la Pi
volatile int uartErrTipo[8] = {0};                 // por tipo: [3] FIFO_OVF, [4] FRAME (ruido), [2] BUFFER_FULL
int lineasV2 = 0, lineasRT = 0, lineasOtras = 0;
int lineasMalas = 0;                                // lc= : líneas con checksum malo (descartadas)    // lv/lr/lo : líneas recibidas por tipo
float rutaPaso    = 20.0f;   // mm entre puntos
float rutaPasoB   = 20.0f;   // paso de la carga en curso (se copia en RTE con los puntos)
int   rutaI       = -1;      // índice del punto más cercano (-1 = buscar en toda)
bool  piRuta      = false;   // rt=1
bool  piSteerPi   = false;   // ps=1: mientras sube la ruta, girar con obs de la Pi (ruta nueva) en vez de la ruta vieja
float piWheelDeg  = 0.0f;    // pw=: rueda de la Pi con la ruta nueva (+ = derecha), la usa ps=1
// pq=x;y;x;y...: con ps=1, puntos de la ruta nueva adelante del carro (tapete, marco de la ruta activa). El ESP hace
// su pure pursuit hacia ellos con su propia pose y la predicción RUTA_LAG_S (modo 'Q' en el RL) en vez de usar pw=.
// orillas832-834 (12-03, CW, esquina NW de la isla): pw= llega ~100 ms tarde y sin predicción; con el carro girando
// ~95°/s la Pi seguía pidiendo +13..15° a la derecha cuando el ESP ya pedía -18° (832 pegó en la isla, 834 a 72 mm).
// Sin pq= (Pi vieja o ROUTE_UPLOAD_PI_POINTS_MM vacío) se usa pw= como antes.
const int PI_PQ_MAX = 8;
float piPqX[PI_PQ_MAX], piPqY[PI_PQ_MAX];
int   piPqN = 0;
bool  piEsquiveTarde = false; // ld=1: la Pi confirmó tarde un asiento y la ruta cambió de lado (carro lejos de la ruta nueva)
// Esquive tardío (2026-12-03, orillas828 W/T2 rojo confirmado a 506 mm saliendo de S->W en CW): pure pursuit a 250 mm
// de la ruta nueva pide ~29° (el punto objetivo queda lejos: atan(2·b·d/(L²+d²))) de 53° posibles; el carro pasó a 84 mm
// de la lata (831, mismo caso: 124 mm). Con ld=1 la rueda (de la Pi con ps=1 o del ESP) se multiplica por esto, tope
// RUEDA_TOPE_DEG. La Pi ya baja a ROUTE_LATE_CONF_PWM (150, ~0.48 m/s): a tope ~1.7 m/s², lejos del derrape de 774 (0.94 m/s).
// 1.0 = apagado.
const float RUTA_TARDE_GANANCIA = 1.5f;
float rutaTardeAntes = 0.0f;   // log RL (pre10): rueda antes de la ganancia
bool  rutaTfOk    = false;
float rutaTx = 0.0f, rutaTy = 0.0f, rutaTh = 0.0f;
int   rutaSecSalida = -1;    // sección del tapete de la pose de salida (odometría 0,0); -1 = sin transformación aún
float rutaPkl = NAN;  // corrección longitudinal observada con señal
unsigned long rutaPklMs = 0;
bool rutaPfr = false;
float rutaPkr = NAN;  // BEV: cara exterior de la madera lejana en el marco de pka
float rutaPka       = NAN;   // pka= : along (alongSalidaMm) de la madera del cajón más adelante en la carrera; NAN = sin dato
bool  rutaPge       = false; // pge=1 : la Pi permite cambiar la U por la pared exterior + busqueda del cajon en reversa (PARK_GEOM_EXT)
float rutaPgn       = NAN;   // pgn= : along (mm) de la senal de la salida lejana del cajon que TAPA el lado de la pared (la ruta pasa por adentro de ella)
float rutaPgf       = NAN;   // pgf= : along (mm) de senal ocupada en la salida lejana del cajon (recta interior)
const bool RUTA_SALIDA_ANCLA_PARED = true;  // ToF lateral corrige el seguimiento hacia la primera pared
const float RUTA_LOOKAHEAD_MM   = 200.0f;
const float RUTA_LOOKAHEAD_L1_MM = 0.0f;   // opt-in: seguir la curva de vuelta 1 más cerca, sin tocar INICIO ni parking
// Lookahead adaptativo (opt-in, 2026-11-25). seguimiento_run.py sobre orillas244-261: el rumbo cruza la ruta ~2 veces/s
// (rms 11-14°) y en rectas de vueltas 2-3 (340 mm fijos, más rápido) 2.7/s: el fijo se queda corto con la velocidad.
// Con RUTA_LOOK_ADAPT: L = clamp(RUTA_LOOK_T_S x v_plan, fijo, RUTA_LOOK_MAX_MM), v_plan = vMando(rv) (el tope que la Pi
// ya baja antes de las curvas; sin rv, el encoder). Y nunca más que RUTA_LOOK_R_K x radio mínimo de la ruta en los
// próximos RUTA_LOOK_CURV_WIN_MM (solo muerde en curvas cerradas, no en el slalom suave). false = lookahead fijo.
const bool  RUTA_LOOK_ADAPT        = true;   // 12-03: de nuevo, solo desde RUTA_LOOK_ADAPT_TC (798/799 con pila cargada oscilan a >=1 m/s con L fijo 340; gemelo 46/48 = base, conos 54 vs 46 mm)
const int   RUTA_LOOK_ADAPT_TC     = 4;      // esquinas completadas para activarlo (vuelta 1 sigue con L fijo). 11-25 en todas las vueltas: 262/267 chocaron con la isla en la esquina NW
const float RUTA_LOOK_T_S          = 0.30f;   // s de anticipación a la velocidad planeada (0.40/550 + amort 0.4 en orillas266: cte ±100 mm, flojo)
const float RUTA_LOOK_MAX_MM       = 450.0f;
const float RUTA_LOOK_R_K          = 1.2f;    // L <= k x R_min adelante
const float RUTA_LOOK_CURV_WIN_MM  = 400.0f;
const float RUTA_LOOK_CURV_BACK_MM = 0.0f;   // >0: incluye curvatura detrás de la proyección en V2-3
const float RUTA_EXIT_HOLD_MM      = 600.0f;   // >0: conserva L corto tras una curva cerrada en V2-3
// Amortiguamiento de giro (2026-11-25, orillas263-265: rumbo rebota ~0.75 s en rectas, roza pared al salir de la esquina).
// Pure pursuit solo mira la posición: si el carro ya gira más de lo que pide la ruta, sigue metiendo volante hasta que el
// error cambia de signo. Aquí: rueda -= K x (rueda equivalente al giro MEDIDO por el gyro - rueda que pide la curvatura de
// la ruta entre el carro y el punto objetivo). En recta = frena el giro; en curva = solo la diferencia. 0 = apagado.
const float RUTA_AMORT_K           = 0.0f;    // 0.40 (orillas266: conos rozados) y 0.20 (267: isla) en pista; apagado hasta el gemelo
const float RUTA_AMORT_MAX_DEG     = 15.0f;   // tope de la corrección (° de rueda)
const float RUTA_AMORT_V_MIN       = 300.0f;  // mm/s: abajo de esto no (giro/v se dispara)
// Reflejo de ToF lateral (2026-11-25, orillas267: la pose iba ~25 cm corrida en la diagonal a la esquina NW y el
// localizador no podía usar tL (43° de incidencia, 3σ); tL bajó 231->145->61 mm en 0.2 s y pegó con la isla).
// Si tL/tR leen menos de RUTA_REFLEJO_MM, la rueda se mueve al lado contrario RUTA_REFLEJO_K °/mm, sin pasar por la
// pose ni la Pi. No toca la ruta: con un cono a ese lado se sigue dejando del mismo lado. 0 = apagado.
const float RUTA_REFLEJO_MM        = 100.0f;  // gemelo 11-25: al azar 48/48 (base 47/48), acomodo 262-267 21/24 (base 22/24, fallas de parking pkf=8)
const float RUTA_REFLEJO_K         = 0.15f;   // ° de rueda por mm debajo del umbral
const float RUTA_REFLEJO_MAX_DEG   = 15.0f;
// Pi callada en modo RUTA (orillas270: el loop de la Pi se trabó 3.7 s, a los 0.8 s la ESP soltó la ruta y el
// respaldo pared+gyro se fue recto contra la pared E): se sigue la ruta ya cargada con la odometría, con un tope de PWM
// porque el rv de la Pi (más lento antes de las curvas) ya no se actualiza. 0 = comportamiento viejo (respaldo).
const int   RUTA_SOLA_PWM          = 120;
float rutaLookMm = 0.0f;                      // último lookahead usado (diagnóstico)
const float RUTA_LOOKAHEAD_L23_MM = 340.0f;   // >0: lookahead propio en vueltas 2-3 (tc 4..11); 0 = RUTA_LOOKAHEAD_MM
const float RUTA_L23_CTE_MAX_MM   = 60.0f;    // fuera de la ruta mas que esto: vuelve al lookahead corto (0 = siempre el L23)
// Subviraje reactivo (vueltas 1-3): volante casi a tope Y el error de seguimiento propio (pose del ESP a la ruta) pasa de
// RUTA_SUB_CTE_MM y sigue creciendo -> tope de PWM RUTA_SUB_PWM hasta que deja de crecer. 0 = apagado.
const float RUTA_SUB_CTE_MM     = 60.0f;
const int   RUTA_SUB_PWM        = 120;
const float RUTA_SUB_SAT        = 0.5f;    // fraccion de RUEDA_TOPE_DEG
const float RUTA_SUB_RISE_MM    = 4.0f;    // crecimiento minimo del error en RUTA_SUB_VENT_MS
const unsigned long RUTA_SUB_VENT_MS = 100;
const unsigned long RUTA_SUB_HOLD_MS = 150;
int rutaSubCap = -1;                       // tope vigente (-1 = ninguno)
const float RUTA_BATALLA_MM     = 113.0f;
const float RUTA_LAG_S          = 0.10f;   // retraso rueda tras servo (twin lag_tau_s); 0 = sin predicción
// 2026-11-23 (orillas155): la Pi corrige rtx/rty/rth a saltos de 45-116 mm y el volante daba un golpe (vuelta 3,
// recta 3: +116 mm a lo largo -> giro adelantado hacia la isla, ToF der 7 cm). Solo el pure pursuit usa una copia
// de la transformación que sigue a la de la Pi con constante RUTA_TF_SUAVE_S; un salto mayor a RUTA_TF_SALTO_MM
// (ubicación del cajón al arrancar) se aplica entero. Estacionamiento, along y demás siguen con la exacta. 0 = apagado.
const float RUTA_TF_SUAVE_S     = 0.0f;    // 0.25 probado en orillas156: no quitó la oscilación (los saltos vienen del localizador)
const float RUTA_TF_SALTO_MM    = 250.0f;
// 0 = como antes; >0 = en modo RUTA, si la Pi manda rv, el motor usa rv con tope RUTA_PWM_MAX en vez de min(rv, velocidadMotor) y MOTOR_MAX.
const int RUTA_PWM_MAX = 255;
bool  piPasado     = false;   // pasado=1: la Pi confirma que un obstáculo quedó
                               // FÍSICAMENTE detrás del robot este frame (no que
                               // simplemente dejó de verlo) — dispara RECUPERANDO.
bool  piInteriorPass = false; // intr=1: el obstáculo actual se pasa por el mismo
                               // lado hacia el que va a girar la pista (la Pi ya
                               // sabe la dirección de giro, por visión, y el color
                               // del obstáculo) — el giro mismo resuelve el paso,
                               // no hace falta seguir bloqueando detectarEsquina().
bool  piInicioEstacionamiento = false; // inicio=1: al arrancar, la Pi vio rosa
                               // MAYORITARIO en el frame -> el carro está dentro
                               // del estacionamiento y toca la maniobra INICIO
                               // antes de SIGUIENDO. Debe venir ya en el 1er V2.
                               // "Sticky": una vez visto en 1 se queda en 1 (la
                               // Pi puede dejar de mandarlo tras el arranque); el
                               // one-shot de loop() lo consume una sola vez.
int   piPark       = 0;       // park=N: etapa del cajón vista por la Pi en la recta
                               // final (0 nada | 1 magenta ADELANTE | 2 magenta ya
                               // salió del campo de visión = lo estamos pasando /
                               // pasamos). Solo tiene sentido con parkBuscando.
int   piGr           = 0;     // gr=1: Pi autoriza giro rápido (GIRO_RAPIDO_MODO==2)
int   piGf           = 0;     // gf=<cm>: umbral frontal del giro rápido (>0 override)
int   piGv           = 0;     // gv=1: verde adelante y cerca (abrir el arco)
bool  piEsquina      = false; // es=1: la cámara vio la naranja hace poco (la esquina existe)

unsigned long lastPiMsgMs = 0;
const unsigned long piTimeoutMs = 800;  // ms sin mensaje → fallback

// Ganancia de visión V1 (modo fallback / obstáculo)
float visionSteerGain = 80.0;
float turnHintGain    = 7.0;

// Ganancia Pure Pursuit: obs = steer_deg / 60 → steerDeg = obs * 60 = steer_deg
const float ppSteerGain = 60.0;

// Cuánto se deflecta el servo por cada grado de PP.  steerDeg sale de la
// geometría (máx ±35°) y suele quedar corto para la mecánica del servo:
// súbelo si el carrito gira poco, bájalo si oscila/sobregira.
float ppServoGain = 1.0;
float PP_GYRO_BLEND = 0.12;  // 0 = solo vision, 1 = solo gyro. BAJO a propósito: en el modo
                            // por tramos el heading de referencia queda viciado tras cada
                            // MANIOBRA (no gira exacto 90°), y un blend alto "defiende" ese
                            // heading chueco -> el carro deriva lap a lap. Visión + wall PID
                            // re-referencian al carril/paredes reales y no tienen ese problema.
float PP_WALL_BLEND = 0.30;  // SUBIDO: el wall PID (distL-distR) centra en el carril y
                            // ayuda a des-enchuecar. Solo aplica en recta limpia
                            // (!piPriority && mem<=0), así que no choca con la esquina.

// ── Boot sincronización con Pi ────────────────────────────────────────────────
bool piReadyReceived = false;
// READY ya llegó PERO todavía no el primer V2. Entre esos dos, controlPID()
// caía en el fallback wall-PID y setMotor(velocidadMotor) -> el carro rodaba
// ~0.5 s hacia adelante sin ver el obstáculo. Con este gate el carro NO rueda
// hasta el primer V2 real de Pure Pursuit.
bool piFirstV2Received = false;
int  preServoLado = 0;            // antes del botón: 1 = servo ya a tope para salir a la DER, -1 IZQ, 0 centro
unsigned long preServoMs = 0;     // desde cuándo está ahí (el INIT se salta la espera del servo si ya llegó)
unsigned long readyMs = 0;                          // millis() cuando llegó READY
const unsigned long FIRST_V2_TIMEOUT_MS = 3000;     // si tras READY nunca llega V2, seguir igual

// One-shot: la primera vez que el carro va a rodar de verdad (tras pasar el gate
// de WAIT_FIRST_V2) se re-anclan lastTurnTime y timeStart a ESE instante. Sin
// esto ambos quedaban fijados en el READY (varios segundos antes), así que el
// cooldownGiro y el gate de arranque ya estaban vencidos al primer frame de
// marcha y una lectura ancha de la zona de salida podía disparar el giro 1.
bool marchaIniciada = false;

// ── FSM estados ───────────────────────────────────────────────────────────────
// RECUPERANDO: la Pi confirma (piPasado=1) que el robot YA atravesó
// físicamente un obstáculo — no que la cámara simplemente dejó de verlo
// (perder de vista ≠ haber rebasado). En vez de que Pure Pursuit intente
// enderezar solo con lo que ve en ese instante incierto, aquí el wall PID +
// gyro PID (que YA se calculan siempre, ver controlPID()) toman el volante
// hasta que el robot vuelve a estar centrado/alineado.
// CRUCERO / MANIOBRA: solo ronda de obstáculos (rondaObstaculos=true). En lugar
// del giro continuo (GIRANDO), al llegar a una esquina el carro va DERECHO por
// ángulo (CRUCERO) hasta ~50cm de la pared y luego hace una maniobra por tramos
// (MANIOBRA): pivote hacia adelante o EN REVERSA según qué tan pegado va a la
// pared exterior del giro. Con rondaObstaculos=false nada de esto se usa.
// INICIO: solo ronda de obstáculos y solo si la Pi vio rosa mayoritario en el
// frame al arrancar (inicio=1) -> el carro parte dentro del estacionamiento y
// hace una "S" pre-programada para salir antes de entregar el volante a
// SIGUIENDO. Si inicio=0 nunca se entra a este estado (arranque normal).
// ESTACIONANDO: solo ronda de obstáculos, PARK_MODO = PARK_PARALELO. Es el
// ESPEJO de INICIO: estacionamiento paralelo EN REVERSA dentro del cajón
// magenta de la recta de salida. (Con PARK_ESPERA_PI=true la búsqueda del cajón
// es SIGUIENDO con la bandera parkBuscando; con false entra directo al escaneo.)
// ESTACIONANDO_PUNTA: PARK_MODO = PARK_PUNTA. Tras el giro 12 (o la 13)
// sigue la pared exterior SIN visión y, al bajar el ultrasónico exterior por el
// 1er poste magenta, gira 90° y mete la trompa al lote (parcial). Ver su bloque.
enum Estado { SIGUIENDO, RECUPERANDO, GIRANDO, CRUCERO, MANIOBRA, GIRO_RAPIDO, TERMINANDO, INICIO, ESTACIONANDO, ESTACIONANDO_PUNTA };
Estado estado = SIGUIENDO;

// Odometría ESP (marco de arranque: x adelante, y izquierda, mm)
long  odomMm   = 0;
long  poseX    = 0;
long  poseY    = 0;
// Acumuladores en float (camino FOX_ENCODER): redondear ds*cos/ds*sin en cada tick (~5 mm) tiraba el
// desplazamiento lateral (|ds*sin| < 0.5 -> 0) y sesgaba odomMm. Los long de
// arriba son solo lroundf() de estos (lo que sale en el ACK y usa el parking).
float odomMmF  = 0.0f;
float poseXf   = 0.0f;
float poseYf   = 0.0f;
float odomYawPrevDeg = 0.0f;
float odomVfilt = 0.0f;
int   pwmActual = 0;
#if FOX_ENCODER
int32_t encCountPrev = 0;
#if !defined(FOX_SIL)
// PCNT x4 con filtro de glitches de 1 us. accum_count + watch points en los límites: no se desborda a ±30000.
pcnt_unit_handle_t encPcnt = NULL;
bool iniciarEncoder() {
  pcnt_unit_config_t ucfg = {};
  ucfg.low_limit  = -30000;
  ucfg.high_limit =  30000;
  ucfg.flags.accum_count = 1;
  if (pcnt_new_unit(&ucfg, &encPcnt) != ESP_OK) return false;
  pcnt_glitch_filter_config_t fcfg = {};
  fcfg.max_glitch_ns = 1000;
  pcnt_unit_set_glitch_filter(encPcnt, &fcfg);
  pcnt_chan_config_t cfgA = {};
  cfgA.edge_gpio_num  = ENC_PIN_A;
  cfgA.level_gpio_num = ENC_PIN_B;
  pcnt_channel_handle_t chA;
  pcnt_new_channel(encPcnt, &cfgA, &chA);
  pcnt_chan_config_t cfgB = {};
  cfgB.edge_gpio_num  = ENC_PIN_B;
  cfgB.level_gpio_num = ENC_PIN_A;
  pcnt_channel_handle_t chB;
  pcnt_new_channel(encPcnt, &cfgB, &chB);
  pcnt_channel_set_edge_action(chA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  pcnt_channel_set_level_action(chA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  pcnt_channel_set_edge_action(chB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
  pcnt_channel_set_level_action(chB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  pcnt_unit_add_watch_point(encPcnt, ucfg.high_limit);
  pcnt_unit_add_watch_point(encPcnt, ucfg.low_limit);
  pcnt_unit_enable(encPcnt);
  pcnt_unit_clear_count(encPcnt);
  pcnt_unit_start(encPcnt);
  return true;
}
// Cuentas con el signo del carro: adelante = positivo (ENC_SIGNO corrige el cableado).
int32_t leerEncoder() {
  int v = 0;
  if (encPcnt) pcnt_unit_get_count(encPcnt, &v);
  return ENC_SIGNO * (int32_t)v;
}
#endif
#endif
// Perfiles de ToF (12-04, por si la pared de la sede no es negra mate): dashboard -> CALP,n, NVS "foxcal"/"pc".
//  0 normal     : laterales/trasero Short 20 ms, frontal Long 33 ms (lo de siempre)
//  1 oscura     : Short 33 ms, frontal Long 50 ms (más luz por lectura: más alcance, menos fallas)
//  2 muy oscura : Short 50 ms, frontal Long 50 ms (~20 Hz)
// Al cambiar de perfil cambia lo que lee el sensor: recalibrar la curva de los laterales.
const int TOF_N_PERFILES = 3;
const char* const TOF_PERFIL_NOM[TOF_N_PERFILES] = {"normal", "oscura", "muy_oscura"};
uint8_t tofPerfil = 0;
#if FOX_TOF
int tofMm[TOF_N] = {-1, -1, -1, -1};
int tofRaw[TOF_N] = {-1, -1, -1, -1};   // sin corregirToF (dashboard: calibración de los laterales)   // 0=L 1=R 2=trasero 3=frontal
// Calidad de la lectura (dashboard, "Calidad de pared"): de la última medición, con cualquier status.
int tofRx[TOF_N]  = {-1, -1, -1, -1};   // distancia cruda aunque el status no sirva (mm)
int tofSig[TOF_N] = {0, 0, 0, 0};       // señal pico (kcps): qué tanta luz regresa de la pared
int tofAmb[TOF_N] = {0, 0, 0, 0};       // luz de fondo (kcps)
int tofSt[TOF_N]  = {-1, -1, -1, -1};   // range_status
// Diagnóstico del I2C (ltf= en el ACK): lo más que tardó la lectura de cada ToF desde el
// ACK anterior, en µs. En el carro el loop dura 40 ms en casi todos los ACK (lpm=40.0, igual
// parado que andando: no es el encoder) y el trasero no responde (tB=-1 siempre); un
// dataReady() a un sensor que no contesta puede esperar el timeout del Wire (50 ms en 3.3.4).
bool tofOk[TOF_N] = {false, false, false, false};
unsigned long tofUsMax[TOF_N] = {0, 0, 0, 0};
#if !defined(FOX_SIL)
VL53L1X tofL, tofR, tofB, tofF;
#endif
#endif

// GIRO_RAPIDO — estado interno
float grObjetivo = 0.0f;
float grIncl     = 0.0f;
int   grHold     = 0;
unsigned long grEntryMs = 0;
bool  maniobraGirarDerGr = false;   // latcheado al entrar (misma lógica que decidirManiobra)

// ── Giro por tramos (ronda de obstáculos) ────────────────────────────────────
const int  FRONT_TURN_FWD_CM = 75;     // CRUCERO -> MANIOBRA si la maniobra será FORWARD
                                       // (el arco necesita espacio adelante)
const int  FRONT_TURN_REV_CM = 25;     // ... si será REVERSE (hay que estar cerca de la pared
                                       // para que el pivote en reversa no sobrepase)
                                       // 2026-09-15: 20 -> 25. orillas946/947: pivote a dF~15 salía a
                                       // 36-39 cm de la exterior (salida ≈ dF + ~23) y el rojo de la boca
                                       // de la recta 1 quedaba encima -> esquiva a -66° -> pared interior.
const int  FRONT_CRUCERO_CM = 90;      // SIGUIENDO -> CRUCERO (recta ya limpia, esquina cerca)
const int  CRUCERO_GYRO_CM  = 90;      // dentro de CRUCERO: > esto -> visión (centerline recto);
                                       // <= esto -> pura gyro + wall PID (el centerline ya
                                       // curva para "esquivar" la pared del fondo y enchueca)
const int  CRUCERO_STRAIGHTEN_DEG = 15; // en CRUCERO, si el chasis entró/quedó chueco > esto,
                                        // fuerza gyro-hold para enderezar aunque dF > CRUCERO_GYRO_CM
                                        // (un obstáculo que se quedó `mia` hasta la esquina deja
                                        // el chasis ladeado y la MANIOBRA entra tardísima; orillas693 g5)
const int  MANIOBRA_OVERSHOOT_DEG = 14; // sale del pivote a (AngGiro - esto): el carro sigue
                                        // rotando por inercia y sin esto la recta nueva
                                        // arrancaba ~10-15° chueca (orillas460)
const int  HUG_CM           = 20;      // pared exterior <= esto -> FORWARD (no cabe reversear).
                                       // 2026-09-22: 28 -> 20 + histéresis (orillas1188 giro 4:
                                       // dL oscilaba 27-29 justo en el límite -> preview REVERSE
                                       // esperó a dF=25, la decisión final leyó 27 -> FORWARD a
                                       // dF=15 -> se incrustó en la pared de enfrente).
const int  HUG_HIST_CM      = 6;       // modo FORWARD solo se suelta si la exterior pasa de
                                       // HUG_CM + esto (21-25 = zona muerta: se queda el modo previo)
const int  HUG_PEGADO_N     = 2;       // lecturas FRESCAS seguidas <= HUG_CM -> modo FORWARD
const int  HUG_SEPARADO_N   = 3;       // lecturas FRESCAS seguidas >= HUG_CM+HUG_HIST_CM -> modo REVERSE
const int  FWD_MIN_FRONT_CM = 35;      // fallback: con la pared de enfrente <= esto el arco FORWARD
                                       // ya no cabe -> se fuerza REVERSE aunque el modo diga FORWARD
bool giroModoFwd       = false;        // modo latcheado de la aproximación actual (ver actualizarModoGiro)
int  hugPegadoStreak   = 0;
int  hugSeparadoStreak = 0;
const int  MANIOBRA_VEL_REV  = 100;     // PWM objetivo del motor en la reversa-pivote
const int  MANIOBRA_VEL_MIN  = 80;     // PWM de arranque de la rampa (evita el golpe de corriente)

const float CRUCERO_WALL_BLEND = 0.8f; // en CRUCERO: cuánto del wall PID se mezcla para CENTRAR
                                       // en el carril (0 = solo heading, 1 = wall PID completo).
                                       // Solo aplica mientras ambas paredes existen.
const unsigned long MANIOBRA_FRENO_MS      = 47;   // coast (A1=A2=LOW) antes/después de invertir dirección
                                                    // — SIN esto el puente H se fríe por "plugging" (invertir
                                                    // con el motor girando). Reventó un TB6612 así (2026-09-01).
const unsigned long MANIOBRA_RAMP_MS       = 60;    // subir el PWM de reversa de a poco. Corto a
                                                    // propósito: el motor viene PARADO (coast de
                                                    // fase 0), así que arrancar a MANIOBRA_VEL_REV
                                                    // es un inrush normal, no "plugging". Puedes
                                                    // bajarlo más o dejarlo en 0.
// ── Arranque del pivote: GIRAR MIENTRAS RETROCEDE (2026-09-17) ──────────────
// El pivote ponía el servo a tope en el MISMO instante en que arrancaba la
// reversa, y el carro viene PARADO (300 ms de coast en la fase 0). Volante
// atravesado + carro quieto = fricción de barrido pura: las delanteras se
// clavan en el tapete y el tren trasero no rompe la inercia. El carro se atora,
// y cuando por fin se suelta sale de golpe = el derrape en las vueltas.
// La rampa de setMotor() (MOTOR_REV_RAMPA_MS) lo empeora: los primeros 300 ms
// el motor va a PWM bajo, justo cuando la resistencia es la máxima del pivote.
//
// Arreglo: la dirección entra SOBRE LA MARCHA, no precargada.
//   _RETRASO_MS : reversa RECTA (servo centrado) para romper la inercia — con
//                 la rueda ya rodando el barrido casi desaparece.
//   _RAMPA_MS   : de ahí el servo barre linealmente centro -> tope.
// Cuesta ~3-4 cm de reversa recta de más. La salida del pivote sigue cerrando
// por ángulo total (anguloGyro >= EXIT_DEG), así que NO hay que recalibrar
// MANIOBRA_OVERSHOOT_DEG ni los backoff.
//
// Perillas: si todavía se atora, sube _RETRASO_MS (150-200) o baja
// MOTOR_REV_RAMPA_MS para que llegue antes al PWM de trabajo. Si el pivote sale
// muy abierto (se come pista antes de girar), baja _RETRASO_MS a 80.
// _RETRASO_MS = 0 y _RAMPA_MS = 0 devuelven el comportamiento viejo.
// OJO (limpieza 2026-09-26): la _RAMPA_MS (barrido lineal centro -> tope) ya NO
// existe. El pivote de reversa pasó a lazo cerrado (aplicarReversaHoldClamp, ver
// MANIOBRA_PIVOTE_*) y la función de la rampa quedó sin llamarse: moverla no
// hacía nada. Tras _RETRASO_MS el PID toma el servo directo.
const unsigned long MANIOBRA_SERVO_RETRASO_MS = 50;  // reversa recta antes de empezar a girar
const unsigned long MANIOBRA_REV_TIMEOUT_MS = 6000; // red de seguridad del pivote REV (ver MANIOBRA_PIVOTE_ACEPTA_DEG)
// ── Pivote REV atorado (orillas1194 giro 2) ──────────────────────────────────
// El pivote REV se quedó 7 s clavado a 72-75° (objetivo 80) con la cola contra
// la pared de atrás. El timeout de arriba NO disparaba: exigía delta < EXIT_DEG
// (80-14 = 66), una condición del pivote viejo por overshoot, y 74 > 66. Ahora,
// por timeout O porque el gyro dejó de moverse (mismo detector que PARK_ATORO_*:
// menos de PARK_ATORO_DEG en PARK_ATORO_MS):
//   a <= ACEPTA_DEG del objetivo -> se da por bueno (el residual lo cuadra la
//                                   recuperación, igual que siempre)
//   más lejos                    -> frena y termina de frente (fase 3, lo de antes)
const float         MANIOBRA_PIVOTE_ACEPTA_DEG = 15.0f;
const unsigned long MANIOBRA_ATORO_GRACIA_MS   = 600;  // arranque del pivote (rampa + scrub) sin vigilar
// ── FORWARD sin espacio: retroceder recto y hacer el arco FWD (orillas1194 g2) ─
// Antes, si tocaba FORWARD (pegado a la exterior) pero el giro se disparaba con
// dF <= FWD_MIN_FRONT_CM, se forzaba el pivote en REVERSA. Pegado a la exterior
// eso mete la cola en la pared de atrás, que es justo por lo que se eligió
// FORWARD. Ahora: coast -> reversa RECTA (heading-hold) hasta dF >= FWD_REARMA_CM
// (o timeout) -> coast -> arco FORWARD normal (fase 7 -> 3 -> 1).
// FWD_REARMA_CM = 0 regresa al comportamiento viejo (pivote REV).
const int           FWD_REARMA_CM         = 55;
const unsigned long FWD_REARMA_TIMEOUT_MS = 2000;
// ── FORWARD sin evidencia lateral (orillas1194/1195 giro 2) ──────────────────
// Pegado a la exterior tras esquivar el rojo de la boca, el carro entraba a
// CRUCERO ya con dF ~48 y el lateral interior leía 63-73 TODO el acercamiento
// (nunca > umbralPared) -> la esquina no se confirmaba y el giro solo salía por
// "muy cerca" (dF <= 25) -> FORWARD ya no cabía -> reversa. Ahora, en modo
// FORWARD y fuera de la esquina del cajón, basta la pared de enfrente a <= esto
// si la lectura viene CONTINUA (sin saltos > FWD_FRENTE_SALTO_CM entre loops;
// cualquier salto reinicia el debounce). La continuidad es lo que separa la
// pared real del eco de reojo de la exterior (orillas1040: 200 -> 80 -> 197).
// Riesgo residual: un eco de reojo ESTABLE pegado a la exterior (dExt <= 13
// da un fantasma <= 50). 0 = desactivado (exige evidencia lateral como antes).
const int           FWD_SIN_LATERAL_CM    = 50;
const int           FWD_FRENTE_SALTO_CM   = 10;
long                cruceroDfPrev         = 0;   // dF del loop anterior en CRUCERO (continuidad)
const unsigned long CRUCERO_TIMEOUT_MS      = 7000; // en CRUCERO tanto sin llegar a la pared -> MANIOBRA igual (red de seguridad anti-atasco)
const int CRUCERO_FRONT_DEBOUNCE = 5;  // lecturas consecutivas de dF<=30/70 (solo el frontal,
                                       // no los laterales) antes de disparar MANIOBRA
const int CRUCERO_PARED_DEBOUNCE = 3;  // ídem, cuando SÍ hay lateral abierta confirmando
const int CRUCERO_MUY_CERCA_DEBOUNCE = 2; // ídem, cuando dF ya <= FRONT_TURN_REV_CM (pegado a la pared de
                                          // frente): confirma en 2 lecturas para disparar cerca de 25 cm

// ── GIRO_RAPIDO (alternativa a MANIOBRA por tramos) ───────────────────────────
const int GIRO_RAPIDO_MODO       = 1;    // 0=off 1=siempre 2=solo si Pi manda gr=1
// Asientos (wro_field.SEATS): tres filas a lo largo de la recta, en ±500 y 0 mm
// del centro. La pared del fondo está a 1500 mm, así que la última fila —la
// última donde puede haber una lata— queda a 100 cm. Se giran 5 cm después,
// para alcanzar a esquivar esa lata, sin esperar la naranja.
const int GR_ULTIMA_FILA_CM      = 100;
const int GR_MARGEN_ESQUIVA_CM   = 5;
const int GR_FRONT_CM            = GR_ULTIMA_FILA_CM - GR_MARGEN_ESQUIVA_CM; // 95
// Más adentro de esto el arco saldría pegado a la pared: se hace MANIOBRA.
const int GR_VENTANA_CM          = 75;   // dispara entre 40 y 95 cm
const int GR_MIN_FRONT_CM        = 20;
// |anguloGyro| bajo el cual la recta ya está tomada (se zerea al cerrar el giro).
const float GR_RECTO_DEG         = 12.0f;
// Desde que TERMINA un giro (lastTurnTime en completarTurnoObstaculos).
// Sin esto, al salir todavía ves la pared de la esquina y disparas otra.
const unsigned long GR_GAP_MS    = 4000;
// Modo RUTA (rt=1): la cuenta GIRO PI usa su propio gap. Una esquina de la ruta dura ~3.3 s y
// el residual se guarda entero (ver completarTurnoObstaculos), así que no hay doble cuenta.
const unsigned long GR_GAP_RUTA_MS = 1000;
// es=1 de la Pi cuenta como evidencia lateral de esquina (un cono de la recta que
// sigue suele tapar el sonar del lado del giro) mientras el V2 sea reciente.
const unsigned long GR_PI_ESQUINA_MS = 300;
const float GR_EXT_TARGET_CM     = 25.0f;
const float GR_KP                = 2.5f;
const float GR_KD                = 0.12f;
const int GR_PWM                 = 115;
const int GR_PWM_FIN             = 100;
const float GR_TOL_DEG           = 5.0f;
const int GR_HOLD_N              = 3;
const unsigned long GR_TIMEOUT_MS = 2500;
// Verde se pasa por la izquierda. En un giro a la derecha el tope (servo 30)
// mete el arco por dentro de esa lata. Mientras gv=1, no cerrar más que esto.
const int GR_VERDE_ABRE          = 32;
const int GR_ABORT_CM            = 12;
// Giro hecho por la Pi (la línea del mapa dobla sola con prio=1, p. ej. verde
// en la boca de la recta siguiente: hay que girar tarde, por debajo de la
// ventana del giro rápido). En SIGUIENDO con prio, si el gyro ya rotó esto hacia
// el lado de la pista, se cuenta como esquina. 0 = off (carro real).
const float GIRO_PI_CUENTA_DEG   = 70.0f;
// orillas421-423: con el verde W/T1 por dentro y el rojo W/T2 por fuera, la ruta cruza en diagonal y el giro no llega a
// GIRO_PI_CUENTA_DEG hasta 1.2 m despues: tc=12 tarde, pasado el cajon -> U. La ultima esquina tambien se cuenta por la pose.
const float GIRO_POSE_CUENTA_DEG     = 45.0f;    // giro minimo (con la pose ya en la recta de salida); 0 = off
const float GIRO_POSE_CUENTA_ALONG_MM = -400.0f; // along de salida (eje) a partir del cual cuenta: pasado el asiento T1/T2 (along -500)

// ── Odometría (Pi) ────────────────────────────────────────────────────────────
const float ODOM_PWM_K           = 3.5f;
const int   ODOM_PWM_0           = 25;
const float ODOM_TAU_S           = 0.25f;
const float ENC_CUENTAS_POR_MM   = 7.523f;   // N30 7 CPR (N20 era 5.45)

// ── Lazo de velocidad con encoder (2026-11-11) ───────────────────────────────
// Con PWM directo la velocidad depende de la pila: orillas36 a 11.1 V dio
// 255 -> ~710 mm/s y 130 -> 264, contra ~800 / ~325 con carga fresca. Con el lazo,
// el PWM que piden los estados se lee como VELOCIDAD: v* = K·(pwm − PWM0) (el
// modelo a ~12 V, el mismo del gemelo), y setMotorTope() pone feedforward + PI
// sobre la velocidad del encoder. La salida puede pasar del tope (hasta 255):
// el tope limita la velocidad pedida, no el voltaje que hace falta para lograrla.
// _V_MAX recorta v* para que con la pila baja también se alcance (0 = sin tope):
// con 700 la carga fresca ya no sale a 800 en las rectas largas.
// Solo corre si el carro va en el sentido pedido (o casi parado): al frenar con
// reversa mientras avanza se deja el PWM tal cual, el lazo no se mete.
// 0 = PWM directo, como antes.
#define MOTOR_LAZO_VEL 1
const float LAZO_K_FWD       = 3.82f;   // mm/s por PWM adelante (gemelo MotorParams)
const float LAZO_PWM0_FWD    = 45.5f;
const float LAZO_K_REV       = 3.61f;   // reversa
const float LAZO_PWM0_REV    = 61.0f;
// Motor real (N30 30:1, 2026-11-17). Los LAZO_K/PWM0 de arriba se quedan como
// ESCALA DE MANDO (qué velocidad significa el PWM que piden los estados, afinada
// con el N20); estos son el MOTOR, para el feedforward y para traducir el PWM
// cuando el lazo no actúa. N30Test en piso (twin/calib/medidas_20261117), a 11.88 V:
// adelante 100/150/180/255 -> 503/798/1062/1501 mm/s; con la pila a tope k 6.64,
// pwm0 16.6 (255 -> ~1575). Reversa 100/140/180 -> 370/624/~850 (más fricción).
// Arranca (rampa en piso) en PWM 11 adelante y 10 en reversa.
const float MOTOR_K_FWD      = 6.51f;   // mm/s por PWM
const float MOTOR_PWM0_FWD   = 22.9f;
const float MOTOR_K_REV      = 6.0f;
const float MOTOR_PWM0_REV   = 37.6f;
// Escala de mando arriba del crucero (2026-11-17, para usar el N30 a ~1.3 m/s):
// hasta LAZO_CODO_PWM (el MOTOR_MAX de hoy) el PWM significa lo mismo que con el
// N20 (155 -> 418 mm/s); de ahí a 255 sube recto hasta LAZO_V_255. Con 800 es la
// recta del N20 de siempre (3.82·(255−45.5)). Con 1575 (lo que da el N30 a 255 con
// la pila a tope; a 11.9 V da ~1500) cada PWM arriba de 155 son +11.6 mm/s: 180 -> 708, 200 -> 940,
// 230 -> 1288, 255 -> 1575. Con la pila baja el motor ya no llega arriba: el lazo
// se queda en 255 y va a lo que dé. Solo adelante.
// Hoy setMotor() recorta a MOTOR_MAX (155), así que esto solo se nota si se sube
// MOTOR_MAX o si la Pi manda rv > 155 en modo RUTA.
const float LAZO_CODO_PWM    = 155.0f;
const float LAZO_V_255       = 1575.0f; // mm/s a PWM 255 (adelante) = máx. del N30 con pila cargada (N30Test 2026-11-17)
const float LAZO_V_MAX       = 0.0f;  // mm/s; 0 = sin tope
const float LAZO_V_MAX_L1    =  800.0f;   // 12-05: 1000 -> 800 (usuario: -200 mm/s; real 948-954 llegaba a 1080-1140)    // mm/s tope propio de vuelta 1 (tc<4, fuera de INICIO); 0 = usa LAZO_V_MAX
const float LAZO_V_MAX_L23   = 1500.0f;   // mm/s tope de vueltas 2-3 (antes sin tope: real 948-954 pila nueva 1430-1500; usuario -200); 0 = sin tope
const float LAZO_KP          = 0.10f;   // PWM por mm/s
const float LAZO_KI          = 0.60f;   // PWM por mm/s·s
const float LAZO_I_MAX       = 80.0f;   // PWM
// Freno activo (orillas66/67, 2026-11-17): con KP 0.10 el lazo pasado de velocidad
// solo bajaba el PWM ~20 y el N30 desaceleraba ~1 m/s² (rodando), así que entraba a
// 1.1-1.3 m/s a las esquinas aunque la Pi pidiera 700. El TB6612 frena en corto en
// la parte baja del PWM: con más de LAZO_FRENO_E_MMS de sobra se usa LAZO_KP_FRENO
// (más PWM bajo = más freno) sin integrar. Arriba de LAZO_FRENO_LOCK_MMS el PWM no
// baja de LAZO_FRENO_PWM_MIN_ALTO: el freno en corto completo bloquea la llanta
// arriba de ~600 mm/s (N30Test) y patina sin que el encoder lo cuente.
#define LAZO_FRENO_ACTIVO 1
const float LAZO_FRENO_E_MMS       = 200.0f;  // mm/s de sobra para entrar al freno (100 -> 200 2026-11-20: runs 98/99 frenaban 23% del tiempo, 2.4/s; twin N30 s23/5/11/30: 16% -> 6%, sin choques, igual o mas rapido)
const float LAZO_KP_FRENO          = 0.35f;   // PWM por mm/s (escala N20, se multiplica por g)
const float LAZO_FRENO_LOCK_MMS    = 600.0f;
const int   LAZO_FRENO_PWM_MIN_ALTO = 25;     // piso de PWM frenando arriba de LOCK
int lazoFrenando = 0;                         // 1 mientras el lazo frena (ACK fr=)
const float LAZO_V_TAU_S     = 0.05f;   // filtro de la velocidad del encoder
float encVelMmS = 0.0f;                 // velocidad medida (mm/s, con signo)
float lazoI = 0.0f;
// 12-05 (orillas972/973 a ~11.25 V): el carro no mide la pila (sin vb), el ff es del motor a 11.88 V y el I se
// borra en cada freno: con la pila llena iba ~10% más rápido en las rectas. lazoKA = v / (km·(pwm-pm)) aprendida
// con el encoder en ventanas de LAZO_KA_VENTANA_MS sin acelerar ni frenar; el ff se divide entre ella.
const float LAZO_KA_TAU_S       = 1.5f;     // s; 0 = apagado (ff fijo como antes)
const float LAZO_KA_MIN         = 0.80f;
const float LAZO_KA_MAX         = 1.20f;
const float LAZO_KA_ACC_MAX     = 400.0f;   // mm/s²: solo aprende en régimen
const unsigned long LAZO_KA_VENTANA_MS = 60;
// Velocidad pedida en carrera (no en parking) x esto, después de los topes. 0.95 = lo que alcanzaba a ~11.25 V (972/973: rectas p90 ~1040 de 1100).
const float LAZO_V_ESCALA       = 0.95f;
float lazoKA = 1.0f;

// ── Anti-MANIOBRA-fantasma (run 2026-09-07) ──────────────────────────────────
// En 716 la maniobra salía con el carro rotando 40-60° sin control; la
// recuperación no alcanzaba a frenarlo y ~5 s después CRUCERO leía la pose
// chueca/descentrada (un lateral "abierto" por el yaw + dF~25 que era un CONO
// del tramo, no una pared) como esquina nueva -> disparaba otra MANIOBRA falsa
// -> oscilación divergente hasta chocar el verde. Estas dos constantes cortan
// el re-disparo; NO afectan a cruceroLargo (la red anti-atasco).
const unsigned long MANIOBRA_MIN_GAP_MS   = 3000; // el trigger por frontal exige al menos
                                                  // esto desde el último giro. Dos esquinas
                                                  // reales nunca caen tan seguidas (la
                                                  // maniobra + aproximación ya tarda varios s).
const unsigned long CRUCERO_YIELD_LATA_MS = 1500; // ventana tras ENTRAR a CRUCERO en la que
                                                  // una lata `mia` con dF corto se trata como
                                                  // lata (no esquina) y devuelve a SIGUIENDO
                                                  // para esquivarla. Fuera de esta ventana
                                                  // manda el "commit" de orillas696.
const int CRUCERO_YIELD_ANG_DEG = 30;  // |anguloGyro| máx. para esa salida (antes usaba
                                       // CRUCERO_STRAIGHTEN_DEG=15). orillas824 g5: el
                                       // centrado del propio CRUCERO (WALL_BLEND, despegándose
                                       // de la pared interior) llevó el chasis a -15.01° justo
                                       // cuando llegó el rojo `mia` (0.45 s tras entrar) ->
                                       // no soltó y lo ignoró ~1 s. En 78 CRUCEROs de
                                       // orillas821-824 el chasis pasó de 15° en la ventana
                                       // solo 4 veces; con 30 solo cambian 2 casos, ambos el
                                       // rojo de la misma recta. 15 sigue para enderezar.

// ── SETTLE de fin de MANIOBRA (runs 716/718/719) ─────────────────────────────
// El pivote (sobre todo REVERSA + backoff) entrega con velocidad angular: al
// llamar finalizarManiobra() con el carro TODAVÍA girando, se zeraba anguloGyro
// desde una mentira y RECUPERANDO/SIGUIENDO sobre-corregían 40-100° -> el carro
// terminaba encajado contra una pared un par de vueltas después. Antes de cerrar
// se hace coast + servo centro y se espera a que |ΔanguloGyro/Δt| baje del
// umbral por N samples (o venza el timeout).
const unsigned long MANIOBRA_SETTLE_SAMPLE_MS  = 40;    // cada cuánto se mide la velocidad angular
const float         MANIOBRA_SETTLE_RATE_DPS   = 60; // deg/s por debajo de esto = "ya no rota"
const int           MANIOBRA_SETTLE_QUIETO_N   = 2;     // samples lentos SEGUIDOS para cerrar (~120 ms)
const unsigned long MANIOBRA_SETTLE_TIMEOUT_MS = 600;   // tope duro: cierra igual aunque no se aquiete

// Fase 4 (retroceso-post): la reversa a ciegas (servo centrado) giraba el carro
// ~3-5° hacia adentro CADA maniobra (run 745: fase4->fase6 -7±2° sistemático,
// asimetría mecánica + yaw residual). 2026-09-08 (tarde): la fase 4 corre un
// lazo cerrado de heading (aplicarReversaHold / KpRev·KiRev·KdRev) que mantiene
// el rumbo de entrada, así el carro reversea RECTO y puede hacerlo por más
// tiempo. Se quitó el corte por yaw (>4° -> abortaba el retroceso): con el PID
// manteniendo el rumbo ya no hace falta y cortaba la reversa antes de tiempo.

// ── Residual de giro: hace a MANIOBRA_OVERSHOOT_DEG NO crítico ───────────────
// finalizarManiobra() zeraba el heading a ciegas -> si el pivote sub/sobre-giró
// (varía con batería/piso/calibración del gyro), el carro arrancaba la recta
// nueva chueco y "se iba abriendo". Ahora se pasa el RESIDUAL real vs la recta
// nueva (que es 90° - inclinación de entrada) a la recuperación: over o under,
// SIGUIENDO/RECUPERANDO terminan de cuadrar el giro. OVERSHOOT_DEG solo decide
// cuándo el pivote suelta hacia el settle, ya no la precisión del heading final.
const float MANIOBRA_RESIDUAL_MAX_DEG = 45.0f;  // tope del residual que se pasa a la recuperación
                                               // (run 724: subido 30->45 -- el clamp escondía un
                                               //  error REAL grande; RECUPERANDO clampea a 60 igual)

// ── Sesgo hacia AFUERA al cerrar la MANIOBRA (2026-09-07) ────────────────────
// finalizarManiobra() ponía anguloObjetivo=0 = "apunta derecho por el carril".
// El carro venía terminando chueco hacia ADENTRO de la curva -> si RECUPERANDO/
// CRUCERO no cuadraban perfecto, se metía hacia el centro/un obstáculo. En vez
// de 0, el objetivo de la recta nueva se pone unos grados hacia la pared
// EXTERIOR del giro (signo = lado de afuera): el PID de giro lo MANTIENE, así
// que aunque la recuperación salga corta el carro deriva hacia la pared, no
// hacia una lata. NO es un error a corregir: es el objetivo. Costo: recorre la
// recta un poco cangrejo y el wall PID pelea contra este offset fijo.
// TAMBIÉN compensa la DERIVA mecánica del chasis (tira hacia adentro): sin este
// +5 el carro se va abriendo hacia adentro toda la recta y termina chocando
// obstáculos de la recta siguiente. NO bajarlo a 0.
//   giro DER -> exterior = izquierda -> anguloGyro positivo -> +BIAS
//   giro IZQ -> exterior = derecha   -> -BIAS
// Mantener < 12 (fuga de CRUCERO) y < CRUCERO_STRAIGHTEN_DEG(15) (adopt) para
// que esos dos no se lo coman.
const float MANIOBRA_BIAS_AFUERA_DEG = 5.0f;
// Tope duro de anguloObjetivo en la ronda de obstáculos. finalizarManiobra() lo
// pone en ±BIAS_AFUERA (±5); la fuga de CRUCERO y el adopt de esquina lo
// arrastran hacia el chasis chueco -> sin tope llegó a +14.8° en la vuelta 6 y
// cada maniobra entraba más torcida hasta morir (run 747). Con Opción A +
// residual handoff, ±5 YA es la referencia real; el tope deja ~3° de fuga para
// correcciones chicas y CORTA el runaway.
const float MANIOBRA_AO_CLAMP_DEG = 8.0f;
// ── Gate del re-referenciado de CRUCERO (2026-09-12) ─────────────────────────
// Medido sobre orillas853-856 (4 runs CCW, 37 rectas): el re-referenciado de
// abajo movía `anguloObjetivo` de −7.4 a +0.7 MIENTRAS `anguloGyro` subía de
// −1.9 a +15 (≈21 °/s) — o sea, adoptaba como "derecho" el latigazo de la
// esquiva y el carro entraba a la esquina apuntando +11..+15° hacia ADENTRO.
// Δ(heading) medio por recta: recta 0 −1.6°, recta 1 −2.3°, recta 2 +7.3°,
// recta 3 +19.2° — siempre hacia adentro en las rectas con esquivas.
// Ahora, además de chasis casi recto, exige yaw QUIETO y distancia temporal a la
// última esquiva. Si el gate bloquea siempre, `anguloObjetivo` se queda en el ±5
// que dejó finalizarManiobra(), que apunta hacia AFUERA = el lado seguro (el
// error de salida de maniobra medido es de solo −2.5° ± 0.9, el PID lo cubre).
const float         REREF_RATE_MAX_DEG_S = 6.0f;   // |gyroRate| máx. para ratificar
const unsigned long REREF_QUIET_MS       = 600;    // ms desde la última esquiva
// Tope de maniobraInclinacionEntrada: el wall-panic al llegar a la esquina
// spikea anguloGyro +6-10° en 2-3 frames y fase-0 lo captura como inclinación
// real -> envenena maniobraIdealRot/residual -> acumulación -> muere ~vuelta 8
// (run 748). El chasis real no entra a la esquina a más de ~±8.
const float MANIOBRA_INCL_ENTRADA_MAX_DEG = 10.0f;

const unsigned long MANIOBRA_BACKOFF_MS     = 700;   // retrocede esto tras el pivote (REV con holgura)
const unsigned long MANIOBRA_BACKOFF_FWD_MS = 700;   // retrocede esto tras el pivote (FWD)
const int           MANIOBRA_BACKOFF_VEL    = 100;  // PWM del retroceso
const int           MANIOBRA_BACKOFF_MIN_CM = 40;   // SOLO retrocede si la pared exterior del giro
                                                    // (la que sigues) está a MÁS de esto. Si vas
                                                    // pegado a ella, retroceder recto no ayuda.
// Tier "lejos de la pared exterior": si terminó la maniobra con MUCHA holgura
// (distExt > FAR_CM) retrocede más tiempo, para separarse bien de la recta nueva.
const int           MANIOBRA_BACKOFF_FAR_CM = 70;
const unsigned long MANIOBRA_BACKOFF_FAR_MS = 850;
// MANIOBRA 13 (solo con PARK_MEDIA_VUELTA): tras el pivote la pared que queda
// ATRÁS es la pared del lote. Aquí el retroceso ya no es por tiers: siempre corre
// (también en 20-40 cm, donde normalmente no hay) y dura lo suficiente para TOCAR
// esa pared en el peor caso (distExt > FAR_CM). En los casos cercanos llega antes
// y se queda empujando -> la media vuelta sale siempre desde la pared, y
// PARK_RETORNO_AVANCE_MS fija la distancia final al lote. Calibrar con el caso lejano.
const unsigned long MANIOBRA_BACKOFF_13_MS  = 1350;  // = FAR_MS + 500 (caso CERCANO)
// A partir de aquí el retroceso 13 ya no es fijo: por cada cm que la pared
// exterior esté MÁS lejos de FAR_CM, se le suman MS_POR_CM. Sin esto, en los
// casos lejanos el carro no alcanzaba a llegar a la pared del lote y la media
// vuelta arrancaba desde donde cayera.
// Medido en las corridas 1025/1030/1032: maniobraDistExt salió 45 / 36 / 41, o
// sea POR DEBAJO del umbral — en esas tres esto no habría hecho nada. El caso
// lejano que tú viste no está en los logs que tengo, así que MS_POR_CM es un
// punto de partida (a ~30 cm/s el backoff cubre ~1 cm cada 33 ms), no un valor
// medido. Si sigue sin tocar la pared, súbelo.
const int           MANIOBRA_BACKOFF_13_FAR_CM   = 60;
const float         MANIOBRA_BACKOFF_13_MS_POR_CM = 17.0f;
// Tope duro = base + 500 ms. Ese medio segundo es el máximo que hace falta según
// lo visto en pista; más que eso son milisegundos de reversa A CIEGAS contra una
// pared, sin sensor atrás. (Un primer intento con 35 ms/cm y tope 2400 escalaba
// casi el doble de lo necesario.)
const unsigned long MANIOBRA_BACKOFF_13_MAX_MS   = 2150;
const int           MANIOBRA_BACKOFF_13_VEL = 100;   // PWM (bájalo si empuja muy fuerte contra la pared)
// Tras los BACKOFF_13_MS sigue empujando en reversa esto más con el servo CENTRADO (sin
// heading-hold): la cola se asienta plana contra la pared del lote y el chasis queda
// perpendicular a ella de verdad. Ahí finalizarManiobra() pone anguloGyro = 0 (referencia
// real) en vez de heredar el residual de toda la carrera. orillas949-951: el 0 del gyro al
// estacionar estaba -30..+6° fuera de paralelo y el seguidor se iba contra la pared.
// 0 = desactivado (comportamiento anterior).
const unsigned long MANIOBRA_13_CUADRAR_MS  = 300;   // el retroceso normalmente ya llega pegado a la pared

// Grace post-esquiva: SIGUIENDO NO entra a CRUCERO por este tiempo tras el
// último frame CON obstáculo activo. La Pi manda `pasado=1` unos frames DESPUÉS
// de bajar prio/mem; sin el grace, SIGUIENDO ya saltó a CRUCERO y `case CRUCERO`
// se traga el pulso -> RECUPERANDO nunca corre -> el chasis queda chueco
// entrando a la esquina siguiente (run 724).
const unsigned long POST_DODGE_CRUCERO_GRACE_MS = 400;
unsigned long ultimoObstaculoMs = 0;   // millis del último V2 con piPriority || piMemoryFrames>0

unsigned long cruceroEntryMs = 0;
bool cruceroCerca      = false;        // en CRUCERO: true = cerca de la pared -> pura gyro+wall (sin visión)
int  contadorFront     = 0;            // debounce del sensor frontal
int  contadorGrFront   = 0;            // debounce giro rápido (umbral GR)
bool maniobraDecidida  = false;
bool maniobraGirarDer  = false;
bool maniobraReversa   = false;
bool maniobraRetroceso = false;        // true = hay espacio (pared exterior > MANIOBRA_BACKOFF_MIN_CM) -> retrocede un poco DESPUÉS de la maniobra
long maniobraDistExt   = 0;
int  maniobraFase      = -1;           // -1=sin init  0=frenar-antes  1=pivote  2=frenar-después  3=frenar-y-reintentar-fwd  4=retroceso-post  5=frenar-tras-retroceso  6=settle (esperar que deje de rotar)
unsigned long maniobraFaseMs   = 0;    // inicio de la fase actual (para las pausas de freno)
unsigned long maniobraPivoteMs = 0;    // inicio del pivote (para la rampa y el timeout de reversa)
float maniobraInclinacionEntrada = 0;  // anguloGyro (recta actual) justo al entrar a la maniobra
// Fase 6 (SETTLE): esperar a que la velocidad angular baje antes de cerrar.
unsigned long maniobraSettleMs      = 0;   // inicio de la fase 6
unsigned long maniobraSettleSampMs  = 0;   // millis del último sample de rate
float         maniobraSettleAngPrev = 0.0f;// anguloGyro en el último sample
int           maniobraSettleQuieto  = 0;   // samples consecutivos con rate por debajo del umbral
int           maniobraPivoteHold    = 0;   // samples consecutivos dentro de tol en el pivote REV (lazo cerrado)
float         maniobraIdealRot      = 0.0f;// rotación (con signo) que deja el chasis cuadrado con la
                                           // recta nueva; finalizarManiobra() pasa (anguloGyro - esto)
                                           // como residual a la recuperación (ver MANIOBRA_RESIDUAL_MAX_DEG)
float         maniobraFase4AngIni   = 0.0f;// anguloGyro al entrar a fase 4 = setpoint del heading-hold de reversa
bool          maniobraRetrocedeAntes = false; // FORWARD sin espacio: fase 7 (reversa recta) antes del arco
float         maniobraAtoroAng      = 0.0f;   // detector de pivote atorado (ver giroAtorado)
unsigned long maniobraAtoroMs       = 0;

// Rectas con el cajón de estacionamiento: el borde del cajón tapa a ratos el
// lateral que debería "abrirse" en la esquina, así que justo en el frame en
// que dF llega a su umbral de giro, paredAbierta puede leer false -> enLaPared
// nunca dispara y la maniobra termina saliendo por cruceroLargo (el timeout,
// ya muy metida en la esquina). En vez de exigir paredAbierta EN ESE frame, se
// cuenta cuántas veces el lateral hacia el que se gira pasa de "pared" a
// "abierta" desde que dF entra a LATERAL_WATCH_CM: una esquina limpia cae 0-1
// veces; el cajón la hace oscilar y suma varias -> arma giroSucioArmado (ver
// case CRUCERO). El giro NUNCA se dispara SOLO por esto: sigue exigiendo
// distF <= umbral, porque el frontal solo puede leer "sin pared" por eco
// perdido con el lateral perfectamente bien — Y a su vez giroSucioArmado
// tampoco se arma con una sola lectura: distL/distR NO tienen mediana (a
// diferencia de distF/medianaFront), solo EMA con alpha=0.85, que con un solo
// eco malo (raw=200) ya salta el filtrado muy por encima de umbralPared en 1
// frame. LATERAL_OPEN_DEBOUNCE exige que el lateral se sostenga "abierto"
// LATERAL_OPEN_DEBOUNCE frames SEGUIDOS antes de contar la caída — un pico de
// ruido de 1 frame no confirma nada, hace falta apertura real (aunque breve)
// para sumar.
const int  LATERAL_WATCH_CM      = 70;   // dF por debajo de esto -> arranca la vigilancia
const int  LATERAL_DROP_MIN      = 3;    // caídas confirmadas del lateral para armar el trigger alterno
const int  LATERAL_OPEN_DEBOUNCE = 2;    // frames seguidos "abierto" para confirmar UNA caída
bool lateralWatchActivo = false;
int  lateralOpenStreak  = 0;   // frames consecutivos actuales con el lateral vigilado "abierto"
int  lateralDropCount   = 0;
bool giroSucioArmado    = false;

// ── Latch de dirección de APROXIMACIÓN ────────────────────────────────────────
// En la esquina con un obstáculo cercano al costado, el cono de sonido del
// lateral se lockea en ESE obstáculo (~75cm) en cuanto dF baja de ~50 ->
// paredAbierta se apaga justo cuando haría falta y la maniobra sale por el
// timeout (cruceroLargo), ya metida en la pared (esquinas C: turnos 3/7/11).
// PERO antes de eso (dF ~70->50) el lateral SÍ da la apertura real, sólida,
// 5-7 frames. Aquí se latchea el primer lado que abre de forma SOSTENIDA
// durante lateralWatchActivo. Sirve para: (a) habilitar el disparo de enLaPared
// por el frontal aunque el lateral ya no lea abierto, y (b) darle la dirección
// correcta a decidirManiobra en la 1ª esquina (primerGiro aún no latcheado).
// 0 = nada aún | 1 = abrió IZQUIERDA | 2 = abrió DERECHA.
int  direccionAproxLatch     = 0;
int  aproxOpenStreakIzq      = 0;
int  aproxOpenStreakDer      = 0;
const int APROX_DIR_LATCH_FRAMES = 3;  // frames seguidos de un lado abierto para latchear

const float headingSettleDeg = 6.0;  // |errorGyro| por debajo de esto = "alineado"
// (RECUPERANDO sale SOLO por heading; el viejo wallSettleCm/wallOk se calculaba
//  pero nunca entraba en la condición de salida, se quitó.)

// Red de seguridad: si el robot entra a RECUPERANDO cerca de una esquina real
// (donde un ultrasónico lee "sin pared" legítimamente, no por desalineación),
// headingOk puede no cumplirse NUNCA y el estado se quedaría atorado para siempre.
// Este timeout fuerza la salida aunque headingOk no se haya cumplido.
unsigned long recuperandoEntryMs = 0;
const unsigned long recuperandoTimeoutMs = 1500;
// Dwell de RECUPERANDO: NO sale en el mismísimo frame en que roza headingOk
// (ahí las lecturas están más sucias por el latiguazo). Tiene que llevar
// recuperandoMinMs SEGUIDOS con el heading YA alineado -> recién ahí sale, ya
// recto y con el frontal/laterales calmados. (2026-09-07: antes contaba desde
// que ENTRABA a RECUPERANDO, no desde que llegaba al heading -> mal aplicado.)
const unsigned long recuperandoMinMs = 75;
unsigned long headingOkSinceMs = 0;   // millis del 1er frame con headingOk (0 = aún no / se perdió)

// ── Giros ─────────────────────────────────────────────────────────────────────
bool direccionIzquierda = true;
bool primerGiro         = false;

// Ángulo de giro objetivo — DISTINTO por tipo de ronda:
//   ronda de obstáculos (rondaObstaculos=true) : ~90° reales (pivote/maniobra)
//   ronda cerrada       (rondaObstaculos=false): 76° (el giro continuo se pasa
//                                                por inercia, así que sale antes)
const int ANG_GIRO_OBSTACULOS = 90;   // <- bájalo a 88 si se pasa en la de obstáculos
const int ANG_GIRO_CERRADA    = 76;
const int AngGiro = rondaObstaculos ? ANG_GIRO_OBSTACULOS : ANG_GIRO_CERRADA;
// MANIOBRA de FRENTE (arco hacia adelante, no reversa): objetivo un poco menor
// que AngGiro — el arco fwd llega con más inercia y se pasa. La reversa usa AngGiro.
const int ANG_GIRO_MANIOBRA_FWD = 84;
unsigned long lastTurnTime = 0;
int timeStart = 0;
const int COOLDOWN_GIRO_OBSTACULOS = 3000;
const int COOLDOWN_GIRO_ABIERTA    = 1000;
const int cooldownGiro = rondaObstaculos ? COOLDOWN_GIRO_OBSTACULOS : COOLDOWN_GIRO_ABIERTA;

// ── INICIO — maniobra de salida del estacionamiento (ronda de obstáculos) ─────
// Solo corre si la Pi manda inicio=1 (rosa mayoritario al arrancar). El carro
// hace una "S" pre-programada: saca la nariz hacia el interior hasta ~60°,
// avanza un tramo recto, contravuelve hasta volver a ~0° (alineado con la
// recta), y retrocede un colchón por si hay un obstáculo pegado a la salida del
// cajón. Al terminar entra a SIGUIENDO. Ver `case INICIO`.
// El estacionamiento SIEMPRE está sobre la pared exterior, así que el lateral
// más corto (la pared) fija a la vez el lado de salida Y la dirección de giro de
// toda la pista (se latchea como hace GIRANDO en la 1ª esquina).
// TODOS estos números son de ARRANQUE — hay que tunearlos en el tapete.
const int  INICIO_PWM                  = 140;   // PWM de avance durante la maniobra (ruta: 195 por config; ver inicioMotor)
const int  INICIO_PWM_SENAL            = 135;    // PWM si la Pi ve señal cerca de la salida (isen=1); 0 = INICIO_PWM
const int  INICIO_PWM_MIN              = 80;   // arranque de la rampa (evita stall en seco)
const unsigned long INICIO_RAMP_MS     = 120;  // sube de INICIO_PWM_MIN a INICIO_PWM
const int  INICIO_ANG_OUT_DEG          = 50;   // fase 1: ángulo de salida (nariz al interior)
const int  INICIO_ADENTRO_OVERSHOOT_IZQ_DEG = 28; // salida IZQ con isal=2 (a 53 grados la inercia a la izquierda pasa mas: 16 choca la senal T1 en el 136)
const int  INICIO_ADENTRO_OVERSHOOT_DEG = 16;  // ídem para el giro de 90° (isal=2): a mayor PWM la inercia pasa más de 90° y la contravuelta se come la fila de señales
const int  INICIO_OVERSHOOT_DEG        = 15;    // corta el servo antes; la inercia completa (0 = sin corte)
const unsigned long INICIO_SWING_TIMEOUT_MS   = 3000; // red de seguridad de la fase 1 (si no llega al
                                                     //  ángulo — patina / topa la pared del cajón —
                                                     //  pasa a la fase 2 igual; la contravuelta y la
                                                     //  reversa terminan de cuadrar lo que haya)
const unsigned long INICIO_MID_MS      = 700; // fase 2: sale del cajón antes de la contravuelta.
                                              //  Con batalla 113 mm y rueda a ~44.5° (equiv.) el arco de la fase 1
                                              //  termina con la nariz todavía en la punta de la madera;
                                              //  ~700 ms recto la pasan. Con 1 ms la reversa se mete en ella.
const int  INICIO_CONTRA_CORRIGE_DEG   = 25;   // fase 3: la contravuelta hacia ADELANTE solo corrige estos grados
                                              //  (medidos desde el pico de la fase 1); lo que falte lo
                                              //  cuadra la reversa con heading-hold (fase 5)
const int  INICIO_ENDEREZA_MARGEN_DEG  = 8;    // fase 3: piso — nunca pide terminar por debajo de este margen a 0
const unsigned long INICIO_CONTRA_TIMEOUT_MS = 4000; // red de seguridad de la fase 3
const float INICIO_REV_OUT_MAX         = 45.0f; // fase 5: tope de |servo-centro| en la reversa (corrige el residuo)
const int  INICIO_REV_PWM             = 100;  // fases 5/8: PWM de la reversa
const unsigned long INICIO_REV_MS      = 2600; // fases 5+8: presupuesto TOTAL de reversa (colchón de seguridad)
const float INICIO_REV_CORR_TOL_DEG    = 4.0f; // fase 5: corta la reversa-corrige al llegar a |ang| <= esto (adelanta a 0 por la inercia)
const unsigned long INICIO_REV_CORR_TIMEOUT_MS = 1500; // fase 5: red de seguridad si no llega a 0
const unsigned long INICIO_REV_PAUSA_MS = 300;  // fase 7: coast entre la reversa-corrige y la reversa recta
const unsigned long INICIO_REV_RECTO_MIN_MS = 500; // fase 8: reversa recta mínima aunque la fase 5 haya gastado el presupuesto
const int  INICIO_REINT_ECO            = 40;    // >0: reintenta la lectura del cajón (ciclos) si el lateral más cercano > INICIO_PARED_MAX_CM (el cajón siempre toca la pared: un eco perdido en ese lado voltea la dirección)
const int  INICIO_PARED_MAX_CM         = 30;   // el cajón toca la pared (~7 cm): con 60, ToF izq. sin lectura (200) + der. a 60 no reintentaba y salía contra la pared (barrido 12-01: 38/48)
int        inicioReint                 = 0;
const int  INICIO_DIR_MIN_GAP_CM       = 25;   // |dL-dR| mínimo para latchear la dirección de PISTA
                                              // (si el cajón deja lectura ambigua, no se arriesga el
                                              //  latch global: la 1ª esquina real decide como siempre)
// Arranque nuevo (2026-10): el carro sale con el costado al ras de la PUNTA de las
// maderas (borde interior del cajón), no pegado a la pared exterior. La reversa
// "colchón" lo metía detrás de la fila T2 (el rojo T2 en CW ya no se podía pasar
// por la derecha); ahora la "S" termina por distancia lateral (odometría) y no
// retrocede. La Pi manda isal= con el lado de paso de la 1ª señal adelante
// (salida_cajon.py): 2 = ADENTRO (cruzar al carril interior: rojo en CW / verde en
// CCW) -> la S se abre a ~90° (una "caja") hasta pasar la fila interior.
const bool INICIO_REVERSA              = false; // true = fases 4-8 de antes (reversa colchón)
// (INICIO_PRE_SERVO e INICIO_SERVO_ESPERA_MS: ver CONFIGURACIÓN DE CARRERA hasta arriba)
// Aun así, con R ~140 mm la esquina delantera exterior toca la madera de enfrente a ~36° de
// giro (por ~6 mm). A los INICIO_3P_ANG_DEG da una reversa corta con el servo al otro tope
// (la nariz sigue entrando y la cola ya se alejó de la madera de atrás) y vuelve al arco.
const float INICIO_3P_ANG_DEG          = 0.0f;   // 0 = sin corrección; con 53° reales sale directo (2026-10-22)
const float INICIO_3P_REV_MM           = 25.0f;
// Salida a la IZQUIERDA (R 135 vs 123 a la derecha): en arco directo la esquina delantera derecha toca la madera de
// enfrente a ~33° (el cajón deja ~83 mm de nariz y ~5 de cola). Siempre usa la corrección: avanza LENTO (INICIO_3P_PWM,
// para poder frenar en pocos mm) hasta INICIO_3P_ANG_IZQ_DEG, reversa con el servo al otro tope (gira más a la izq con
// la cola hacia el tapete, donde hay ~70 mm) y vuelve al arco. INICIO_3P_ESPERA2_MS: espera del servo al volver.
const float INICIO_3P_ANG_IZQ_DEG      = 0.0f;
const int   INICIO_3P_PWM              = 130;
const unsigned long INICIO_3P_ESPERA2_MS = 250;
const int  INICIO_ANG_ADENTRO_DEG      = 90;   // fase 1 con isal=2: nariz perpendicular a la recta
const float INICIO_LAT_AFUERA_MM       = 200.0f; // desplazamiento lateral final, salida normal (centro a ~33 cm de la pared)
const float INICIO_LAT_ADENTRO_MM      = 620.0f; // ídem con isal=2 (centro a ~75 cm: más allá de la fila interior a 60 cm)
const float INICIO_R_CONTRA_MM         = 130.0f; // radio efectivo de la contravuelta (predice el lateral que falta)
const float INICIO_RECTO_MAX_MM        = 700.0f; // fase 2: tope de avance recto (red de seguridad)
const unsigned long INICIO_RECTO_TIMEOUT_MS = 3000; // fase 2: ídem por tiempo
const int  INICIO_RECTO_DF_MIN_CM      = 15;   // fase 2: corta si el frontal ya ve la isla así de cerca
// 2026-12-05 (orillas940): con isal=2 el sonar marcaba 28-37 cm al empezar la contravuelta (nunca < 15) y el lateral por
// odometría dejó la nariz a 188 mm de la isla; la contravuelta se come 85-205 mm de frente y tocó (mín tF 24).
// Real 847-941 adentro: tF al empezar la contra 188-342 -> mín 24-145. Corta la recta cuando el ToF frontal fresco,
// menos lo que avanza en su edad + INICIO_TF_LEAD_S, ya está a <= INICIO_TF_CONTRA_MM. 0 = apagado.
const int   INICIO_TF_CONTRA_MM        = 240; // 942-943 (320) cortó a tF crudo 339-345: era la isla (isla prevista por tL inicial - lat - tF = 91-146, igual que 983-986), salida sobrada. 240 = red si el cajón queda más cerca
// 2026-12-05 (orillas983-986; 938-986 adentro CCW: dL mín 1-9 cm, 940/957/985/986 chocan): el sostén de rumbo de la fase 2 oscila (pico 98-103°,
// baja a 70-80°) y corta la recta con el servo hacia la isla (srv 121-126). El servo tarda ~0.2 s en cruzar a tope contrario y el carro sigue
// girando hacia la isla 3-16° y se acerca 120-204 mm (942-943, cortadas con el servo al centro: 26-100 mm). En los últimos
// INICIO_RECTO_SUELTA_MM del lateral previsto el sostén casi no gira hacia la isla (endereza hacia afuera sin tope).
const float INICIO_RECTO_SUELTA_MM     = 120.0f;
const float INICIO_RECTO_SUELTA_DEG    = 10.0f;  // ahí el sostén gira hacia la isla a lo más esto (servo°); el gemelo (corr ~8) no cambia
const float INICIO_TF_LEAD_S           = 0.05f;
const float INICIO_TF_VENTANA_MM        = 250.0f; // solo en los últimos mm del lateral previsto: antes el frontal ve la X1 de la fila (gemelo acomodos 0/6 cortaba en lat 70)
// 2026-11-25 (orillas243-254): con isal=2 la inercia deja el swing en 74-88° en vez de 90° y la fase 2 iba con el
// servo al centro: a ~78° (254) el carro avanza ~0.2 mm a lo largo por mm de lateral y se arrima a la señal de la
// fila (rozó el verde W/T2). Con KP > 0, la fase 2 adentro sostiene INICIO_ANG_ADENTRO_DEG con el gyro.
const float INICIO_RECTO_HOLD_KP       = 4.0f;  // servo° por grado de error de rumbo (0 = servo al centro, como antes)
const float INICIO_RECTO_HOLD_MAX      = 45.0f; // tope de |servo-centro|
// 2026-12-08 (orillas1034, verde W/T2): el hold oscilaba a 77-87° justo al cruzar la fila y el carro avanzó ~30 mm hacia
// la lata. Sostener un poco pasado de 90 lo hace retroceder a lo largo mientras cruza (~-35 mm en 400 de lateral).
const float INICIO_RECTO_HOLD_DEG      = 95.0f;
const int  INICIO_TARDE_MIN_DEG    = 25;   // isal=2 llega en la contravuelta (fase 3) con |ang| >= esto: vuelve al recto (0 = no)
const int  INICIO_RECTO_PWM            = 165;    // fase 2 (recta perpendicular): PWM; 0 = inicioPwm(). Es el tramo sin curva: puede ir más rápido que los arcos
const float INICIO_RECTO_LEAD_S        = 0.15f; // fase 2: adelanta el fin esta cantidad de s x velocidad (odometría), para frenar antes de la contravuelta
const int  INICIO_CONTRA_FIN_DEG       = 32;    // fase 3 (sin reversa): suelta el servo a este |ang|; la inercia cierra
const float INICIO_CONTRA_CIERRE_S     = 0.085f; // solo isal=2: |ω de cierre|×esto. La caja de 90° a PWM 180 se pasa de 0 y entra a la fila interior
const int  INICIO_SETTLE_QUIETO_N      = 0;      // fase 6: samples quietos para cerrar la salida; 0 = entrega a SIGUIENDO al terminar la contravuelta (no tira la inercia)
const bool INICIO_SETTLE_MOTOR         = false; // fase 6: true = sigue a INICIO_PWM con el servo al centro mientras se aquieta el giro (no pierde la inercia); false = coast


// Estado interno de INICIO
bool inicioEvaluado = false;   // one-shot: ¿ya se decidió si entrar a INICIO?
unsigned long inicioFinMs = 0; // cierre de INICIO; 0 = no hubo salida de cajón
const unsigned long INICIO_HOLGURA_GIRO_MS = 2500; // no disparar GIRO_RAPIDO pegado al cajón
int  inicioFase     = -1;      // -1 init | 1 swing | 2 recto | 3 contra | 4 coast | 5 reversa-corrige | 7 pausa | 8 reversa recta | 6 settle
bool inicioGirarDer = false;   // lado de salida del cajón (servo full hacia ahí en la fase 1)
unsigned long inicioRevMs = 0; // inicio de la reversa (fase 5): base del presupuesto INICIO_REV_MS
float inicioAngPico = 0.0f;    // máx |anguloGyro| alcanzado en las fases 1-3 (ref. de la contravuelta)
int   piSalida      = 0;       // isal= de la Pi: 0 sin dato | 1 afuera | 2 adentro (sticky, ver arriba)
bool  piSenalSalida = false;   // isen= de la Pi: señal a <~1.3 m adelante del cajón (sticky)
// Salida rápida solo sin señal cerca de la salida; con señal, el PWM de siempre.
int inicioPwm() { return (piSenalSalida && INICIO_PWM_SENAL > 0) ? INICIO_PWM_SENAL : INICIO_PWM; }
void setMotorTope(int velocidad, int tope);
void inicioMotor(int v) { setMotorTope(v, 255); }   // la salida no se recorta a MOTOR_MAX (155 en ruta): recta/arcos pueden ir más rápido
bool  inicioAdentro = false;   // la S de esta salida va al carril interior (latch antes de la fase 3)
bool  inicioTarde   = false;   // isal=2 llegó en la contravuelta: la fase 1 vuelve a tope hasta casi 90°
const int INICIO_TARDE_OVERSHOOT_DEG = 4;   // corte del servo en ese swing tardío (inercia chica: solo faltan ~18°)
bool  inicioMiraHecho = false;   // fase 13 (mirador) solo una vez
// Mirador: sin isal al terminar el swing corto, sigue a tope hasta INICIO_MIRA_DEG y se detiene hasta INICIO_MIRA_MS a
// esperar la lata del asiento cercano (en real solo se ve a ~60 grados: orillas513/515/516 la decision llegaba ya encima).
const int  INICIO_MIRA_DEG = 50;             // corte del servo; con la inercia queda a ~60
// 2026-12-09 (real 1042/1043/1045, fw Dec8-10:27): aun con el servo al centro el carro sigue 23-39 grados tras el corte a 50
// (pico 73-89, w 110-160 grados/s; gemelo 50 -> 80): el servo tarda ~0.2 s en volver y el carro rueda en coast. Corte
// anticipado: cuando ang + |w|*INICIO_MIRA_TAU_S llega a INICIO_MIRA_OBJ_DEG (nunca antes de INICIO_MIRA_MIN_DEG). 0 = solo el corte a 50.
const float INICIO_MIRA_TAU_S   = 0.22f;
const int   INICIO_MIRA_OBJ_DEG = 60;
const int   INICIO_MIRA_MIN_DEG = 30;
const unsigned long INICIO_MIRA_MS = 300;
// 2026-12-08 (orillas1037-1041): con el volante a tope en coast el carro seguía girando en el mirador (60 -> 96-110°) y la
// contravuelta afuera desde ahí dejaba 370-430 de lateral (objetivo 200): la nariz pegaba a la lata de T2. Servo al
// centro al entrar; si luego es isal=2 espera esto a que el servo vuelva a tope antes de rodar.
const unsigned long INICIO_MIRA_SERVO_MS = 150;
bool  inicio3pHecho = false;   // la reversa de corrección (fase 11) solo una vez
float inicioY0 = 0.0f, inicioOdom0 = 0.0f, inicioOdomRecto = 0.0f; // poseYf / odomMmF al INIT y al entrar a la fase 2
unsigned long inicioFaseMs = 0;              // inicio de la fase actual (timers/rampa)
float         inicioSettleAngPrev = 0.0f;   // anguloGyro en el último sample de la fase 6
unsigned long inicioSettleSampMs  = 0;
int           inicioSettleQuieto  = 0;

// ═══════════════════════════════════════════════════════════════════════════════
// ESTACIONANDO — Estacionamiento en PARALELO en reversa (PARK_MODO = PARK_PARALELO)
// ═══════════════════════════════════════════════════════════════════════════════
// Fases (ver case ESTACIONANDO):
//   20-23 : media vuelta + reversa del regreso (solo con PARK_MEDIA_VUELTA)
//   0     : sigue la pared exterior y escanea poste 1 / hueco / poste 2
//   1     : avance extra tras el poste 2 (PARK_POSTE2_*)
//   2     : coast + servo a tope hacia la pared
//   3     : reversa a tope hasta parkAngObjetivo      -> 14 (recto) o 4
//   14    : reversa recta que compensa la altura de llegada (PARK_RECTO_*)
//   4/5/6 : reversa a tope / meneo (PARK_WIGGLE_* = 0 -> se saltan)
//   8     : contravuelta en reversa hasta alinear
//   9, 11 : coast y acomodo hacia adelante hasta PARK_CENTER_HI_CM
//   12,13 : reversa final opcional (PARK_REV_FINAL)
//   10    : prueba a mano (PARK_TEST_MANO)
// PARK_AJ: en el carro es `const`; en el twin (SIL) son variables para que el
// harness de estacionamiento (twin/tools/prepark.py --par) las barra sin recompilar.
#if defined(FOX_SIL)
#define PARK_AJ
#else
#define PARK_AJ const
#endif
// Pruebas de estacionamiento (valen para el PARK_MODO elegido arriba):
const bool          PARK_TEST_DIRECTO        = false; // (solo paralelo) inicia INMEDIATO en reversa (pon el carro AL LADO del cajón)
const bool          PARK_TEST_RECTA_COMPLETA = false; // true = inicia en recta final (pon el carro AL INICIO de la recta)
const bool          PARK_TEST_MANO           = false; // true = prueba A MANO (motor apagado), arranca en el escaneo
const bool          PARK_TEST_RETORNO        = false; // true = arranca directo en la media vuelta (pon el carro como si acabara
                                                      // la MANIOBRA 13). Gira hacia PARK_TEST_PARED_IZQ (= pared del regreso)
const bool          PARK_TEST_PARED_IZQ      = true;  // en tests: true = cajón en pared IZQ (como en tus fotos), false = DER
const bool          PARK_EN_PRUEBA = PARK_TEST_DIRECTO || PARK_TEST_RECTA_COMPLETA
                                     || PARK_TEST_MANO || PARK_TEST_RETORNO;
// Entrada a ESTACIONANDO desde la recta final (parkBuscando).
// false (2026-09-15) = entra a la fase 0 EN CUANTO empieza la recta: el escaneo por
//   sonar encuentra los postes solo (PARK_REQUIERE_PI=false) y el seguidor mantiene
//   los PARK_PUNTA_PARED_CM, así que tiene toda la recta para buscar.
// true = comportamiento viejo: espera a que la Pi mande park=2 (rosa pegado a la
//   defensa, y_max>=420) o al timeout de abajo. orillas974 entró a los 6.7 s porque
//   el rosa alcanzó 375 px justo antes de perderse; en 975/976 se quedó en 334/335,
//   la Pi reseteó la búsqueda y el disparo llegó con la trompa ya en la pared del
//   fondo (dF=2) -> "se va de paso". OJO: con false, en esa recta el carro sigue la
//   pared por sonar y NO esquiva con cámara (en la sección del cajón los conos van
//   en la fila interior, a ~60 cm de la pared exterior).
const bool          PARK_ESPERA_PI           = false;
const unsigned long PARK_BUSCANDO_TIMEOUT_MS = 4000;  // solo con PARK_ESPERA_PI=true: red de
                                                      // seguridad si la Pi nunca ve el cajón
                                                      // (10 s a ~30 cm/s eran 3 m, más que la recta)
const int           PARK_APPROACH_PWM        = 80;   // PWM en recta de aproximación al cajón
PARK_AJ int           PARK_ANG_IN_DEG          = 70;    // tope del ángulo de entrada (ver PARK_RADIO_CM); 2026-10-04 maniobra del mapa (runs/geo2.py), zona limpia 60-66; 2026-10-16: 63 -> 70 con motor físico (docs/HANDOFF_PARKING.md)
PARK_AJ int           PARK_ANG_MIN_IN_DEG      = 35;    // piso: por debajo la maniobra ya no mete el carro
// 2026-09-15, runs 1008-1010: con 3 el ángulo total salía 59-66° en vez de 57.
// La inercia de la reversa a tope vale ~9°, no 3. Con 3 la maniobra entregaba
// 24-29 cm de corrimiento cuando sólo cabían 18-19 -> el carro se encajaba en la
// pared exterior, la contravuelta se quedaba sin poder girar y timeouteaba, y el
// carro terminaba 24-42° chueco (antes terminaba a 9-16°).
PARK_AJ int           PARK_OVERSHOOT_DEG       = 9;     // corte anticipado para absorber inercia (deg)
const int           PARK_REV_PWM             = 92;    // PWM de marcha atrás — suave para control preciso
// Carrito = 22 cm, cajón = 33 cm (1.5*L). Margen libre total = 11 cm. Centrado de
// diseño: ~5 cm al poste de enfrente, ~6 cm atrás (ver PARK_CENTER_HI_CM).


// Paralelo 10 pts — scan poste1/hueco/poste2 + maniobra en reversa (wiggle)
PARK_AJ float         PARK_PARED_CM             = 23.0f;
PARK_AJ float         PARK_U_PARED_CM           = 27.0f;  // escaneo tras la U: orillas422-424 el sonar paso a 1-4 cm de la punta de la madera (sobresale 20) yendo a 23
const float         PARK_KPOS                 = 0.5f;
const float         PARK_ANG_MAX_DEG          = 7.0f;
const float         PARK_KP_ANG               = 2.2f;
const float         PARK_KD_RATE              = 0.30f;
const int           PARK_SERVO_MAX            = 35;
const int           PARK_PWM                  = 105;  // 87 -> 105 2026-11-21 (twin: -0.3 s, 0 fallas nuevas en 576)
const float         PARK_BASE_ALPHA           = 0.2f;
const int           PARK_BASE_N               = 8;
const int           PARK_CAIDA_CM             = 10;
const bool          PARK_TOF_INVALIDO_POSTE   = true;   // fase 0: ToF exterior inválido (-1) = poste (ver ESTACIONANDO)
// (PARK_CAIDA_MIN_CM=8 quitado 2026-09-15: descartaba el poste cuando el carro pasa
//  pegado, orillas959 dio 7,5. La lectura se clasifica como ESTACIONANDO_PUNTA y usa
//  PARK_PUNTA_SALTO_MAX_CM / _ALTO_REBASE_N / _CAIDA_HUECOS_N.)
const int           PARK_CAIDA_N              = 2;
const int           PARK_GAP_N                = 2;
const int           PARK_REBASE_N             = 20;
const int           PARK_PARED_MAX_CM         = 55;
const unsigned long PARK_ARMADO_MS            = 407;
const float         PARK_ARMADO_ANG_DEG       = 15.0f;
const bool          PARK_REQUIERE_PI          = false;
const unsigned long PARK_TIMEOUT_MS           = 10000;
const int           PARK_FRENTE_CM            = 18;
const unsigned long PARK_HUECO_MIN_MS         = 0;      // 2026-09-15: 500 -> 0. El poste 2 se acepta en
                                                        // cuanto vuelve a haber bajada tras el hueco confirmado
                                                        // (la máquina de estados ya ordena poste1/hueco/poste2)
const unsigned long PARK_HUECO_TIMEOUT_MS     = 2500;
// Cuánto avanza el carro DESPUÉS de ver el poste 2 antes de frenar y meterse.
// 2026-09-16 (run 1019, rozó la pared de atrás): es la única palanca real contra
// el fondo del cajón, porque no hay sonar trasero. Mover el arranque hacia
// adelante recorre TODA la maniobra hacia adelante, y la consecuencia (quedar
// más cerca del poste de ENFRENTE) sí la tienes medida: la fase 11 corta con
// PARK_CENTER_HI_CM. O sea cambias un riesgo ciego por uno con sensor.
// 650 -> 800 a ~25 cm/s (PARK_PWM=95) son ~3.7 cm más de aire atrás.
//
// 2026-09-16 (run 1022): pero NO puede ser fijo, y el motivo es geométrico.
// El avance extra ayuda cuando el carro llega SEPARADO de la pared, y estorba
// cuando llega pegado: los postes sobresalen de la pared hacia la pista, así que
// mientras más pegado va el carro, más metida queda su trompa en la franja de
// los postes — y adelantar el arranque la mete todavía más. Medido:
//     1019  llegó a 28 cm  -> solo rozó la pared de ATRÁS
//     1022  llegó a 25 cm  -> la llanta delantera pegó con el poste de ENFRENTE
//           (en la fase 8 el ángulo SUBIÓ 46->51->53: el carro topó y pivoteó
//            sobre el punto de contacto en vez de enderezarse)
// Así que el avance se escala con la distancia de llegada: WAIT_MS es el valor
// EN la distancia de referencia, y se corrige MS_POR_CM por cada cm de más o de
// menos.
const unsigned long PARK_POSTE2_WAIT_MS       = 580;   // valor en PARK_POSTE2_REF_CM
// 2026-09-16 (run 1044): 556 -> 580. Con 556 y pnd=29 la fase 8 YA no topó (1441 ms
// por condición en vez de 2500 por timeout, enderezó 36 deg, ang final -5.35), pero
// quedó CORTO de avance y pegó con la pared de ATRÁS: le faltan ~24 ms.
const float         PARK_POSTE2_REF_CM        = 28.0f; // la llegada de la 1019
const float         PARK_POSTE2_MS_POR_CM     = 0.0f;  // ms de avance por cm de llegada
// 2026-09-16: PENDIENTE A CERO. Todas las llegadas usan 556 ms, que es el único
// valor que se ha visto estacionar bien (run 1025, pnd=26). Los otros dos puntos
// que existen fallaron los dos por PASARSE: pnd=28 con 676 y pnd=29 con 600, y en
// ambos la llanta delantera pegó al girar -> fase 8 topada y salida por timeout.
// Con dos fallas del mismo lado y un solo acierto NO se puede estimar pendiente:
// harían falta dos llegadas distintas que ambas funcionen. La +60 anterior venía
// de 1019/1022, que también fallaron las dos. Cuando haya dos aciertos a distinta
// distancia, ahí sí se pone pendiente; mientras tanto, el valor bueno para todos.
// Anclado en la 1025: con REF=28, WAIT=516 y -20/cm, pnd=26 sigue dando 556 exactos.
// Topes. El piso importa: si avanza MUY poco, arranca la reversa antes de
// rebasar bien el poste 2 y la cola se lo lleva. El techo protege la trompa.
const unsigned long PARK_POSTE2_MIN_MS        = 500;
// 2026-09-16 (run 1024): techo 900 -> 676, o sea el MISMO valor de referencia.
// La ley solo puede RESTAR avance, nunca sumar. Motivo: los dos únicos datos que
// existen están en 28 cm o por debajo (28 -> 650 faltó/676 hubiera servido;
// 25 -> 676 sobró). Arriba de 28 no hay ni un punto, así que subir el avance con
// la distancia era extrapolación sin respaldo — y en la 1024, con una llegada de
// 30 cm, mandó 796 ms de más.
const unsigned long PARK_POSTE2_MAX_MS        = 600;
// 2026-09-16: 676 -> 600. Solo recorta las llegadas de 27.3 cm para arriba (el
// caso que se fue de largo); de 27 para abajo la ley manda y no cambia nada.
const float         PARK_ALIGN_CM             = 25.0f;
// 2026-09-15, medido en los 4 intentos de la noche (runs 1004-1007): con 700 ms
// la fase 3 SIEMPRE salía por timeout, nunca por ángulo — llegaba a 19-29° en vez
// de los 57 que pide PARK_ANG_IN_DEG. El giro lo terminaba de dar la fase 4, y
// como esa es de tiempo fijo, el ángulo TOTAL caía donde cayera: 42, 49, 53, 62°.
// Ese es el verdadero origen de la inconsistencia (no la altura lateral):
//     total 62° -> quedó a  7 cm      total 49° -> quedó a 15 cm
//     total 53° -> quedó a 13 cm      total 42° -> quedó a 14 cm
// 2000 ms es red de seguridad pura: a ~50 deg/s los 57° se cierran en ~1.3 s.
const unsigned long PARK_SWING_TIMEOUT_MS     = 2000;
// Y por eso mismo este se va a 0: con la fase 3 cerrando de verdad en 57°, los
// 550 ms extra a tope sumaban ~27° más (total ~84°) = casi 45 cm de corrimiento
// lateral, más del doble de lo que cabe. El reparto correcto es TODO el ángulo
// en la fase 3 y el ajuste fino en el tramo recto de la fase 14.
// El tiempo total de reversa casi no cambia (antes 700+550, ahora ~1300 solo que
// cortando por ángulo en vez de por reloj).
const unsigned long PARK_REV_EXT_HOLD_MS      = 0;
// ── Compensación de altura lateral de llegada (fase 14, 2026-09-15) ─────────
// PROBLEMA: arco 60° + PARK_REV_EXT_HOLD_MS a tope + contravuelta son los tres
// fijos, así que la maniobra entrega SIEMPRE el mismo corrimiento lateral, sin
// importar con qué distancia a la pared exterior llegó el carro. La distancia
// final al cajón sigue 1:1 a la de llegada: cada cm más abierto = un cm que se
// queda fuera del cajón.
// FIX: un tramo RECTO nuevo (fase 14) justo al cerrar los 60°, ANTES del tramo
// a tope ya calibrado. Con el carro a 60° cada cm que retrocede vale sin(60°) =
// 0.866 cm de corrimiento lateral, así que el tramo se come el exceso y a la
// maniobra vieja le entrega siempre la misma altura efectiva:
//     tau_ms = (parkBase - PARK_RECTO_D0_CM) / (0.866 * v) * 1000
// En D0 el tramo dura 0 ms => la maniobra queda EXACTAMENTE como está hoy.
// PEAJE: también retrocede cos(60°)/sin(60°) = 0.577 cm por cm corregido; el
// tope PARK_RECTO_MAX_MS es lo que lo separa del poste trasero.
// Si llega MÁS pegado que D0 el tramo se queda en 0 (no se puede restar): el
// carro acaba más metido hacia la pared, que es el lado seguro — y la guarda
// `pegado` (PARK_PEGADO_CM) de la fase 8 corta la contravuelta si se arrima.
const bool          PARK_RECTO_ENABLED        = true;
// OJO: D0 es la lectura del SONAR (parkBase), no una medida de flexómetro. La
// primera corrida imprime "d=" en la entrada a la fase 14 y manda pnb=/pnt= por
// telemetría: si el carro que sí entra bien reporta otra cosa, ajusta D0 a ESE
// número. Un error de 4 cm aquí son ~185 ms de sesgo en toda la tabla.
// 2026-09-15 (runs 1008-1010): D0 YA NO SE FIJA A MANO. Con el ángulo cerrando
// de verdad se vio que llegar a 32 era la anomalía — la fase 1 persigue
// PARK_ALIGN_CM=25, así que lo normal es llegar a 25-26. Y a 25 sólo caben 18 cm
// de corrimiento, mientras que un arco de 60° entrega 25 => el carro se encajaba
// en la pared. Ahora D0 sale de la geometría: es la altura donde el arco de 60°
// cae clavado, D0 = PARK_FINAL_CM + PARK_RADIO_CM (con 7+25 da los mismos 32,
// que es justo la corrida que sí funcionó).
//   delta = parkBase - PARK_FINAL_CM     (corrimiento lateral que hace falta)
//   delta >= R  -> ángulo 60° + tramo recto de (delta-R)/(0.866*v)   [caso lejos]
//   delta <  R  -> ángulo acos(1 - delta/2R), sin tramo recto        [caso cerca]
// Las dos ramas son la MISMA curva; la de abajo es la que faltaba y la que está
// mordiendo hoy.
// R medido ajustando final = pnb - 2R(1-cos a) a 4 corridas: 23.6/24.9/27.0/25.0.
// 2026-09-16 (run 1019): 25 -> 30. Con 25 el modelo pidió 55° para una llegada
// de 28 cm y el carro terminó a dR=2 cuando el objetivo son 7 — se metió 5 cm de
// más, o sea giró de más. Despejando el radio de esa corrida sale ~30.5.
// Subirlo baja el ángulo pedido (55 -> 49 para la misma llegada) y eso arregla
// DOS cosas a la vez: deja de pasarse de lado Y retrocede ~4 cm menos, que es
// justo lo que rozó atrás.
// Ojo: las corridas 1014/1016 daban 24.7 y ~31 — hay dispersión porque la
// contravuelta se corta en distintos ángulos. 30 es el mejor ajuste con lo que
// hay hoy, no un número cerrado.
PARK_AJ float         PARK_RADIO_CM             = 14.0f;
// Distancia final a la pared exterior que se busca (misma lectura que parkBase).
// 7 cm es lo que midió la corrida buena (21:38).
PARK_AJ float         PARK_FINAL_CM             = 0.0f;
PARK_AJ float         PARK_RECTO_D0_CM          = PARK_FINAL_CM + PARK_RADIO_CM;
// 2026-09-15: ya NO hace falta medirlo a mano. Ajustando final = pnb - 2R(1-cos a)
// a los 4 intentos de la noche sale R = 23.6 / 24.9 / 27.0 / 25.0 cm (media 25.1),
// y con la fase 4 girando a ~49 deg/s => v = R*w = 25.1 * 0.86 = 21.6 cm/s.
// Con 22 cm/s la corrección sale a 52 ms por cm. Si aun así queda corto/largo de
// forma consistente, esta es la constante que se mueve.
const float         PARK_RECTO_VEL_CMS        = 22.0f;
// Tope de seguridad. 500 ms a 25 cm/s = 12.5 cm de reversa = 10.8 cm laterales
// de rango (hasta parkBase ~43) y 6.2 cm extra hacia el fondo del cajón.
const unsigned long PARK_RECTO_MAX_MS         = 500;
// Meneo de ruedas entre la reversa de entrada y la contravuelta (fases 5 y 6).
// 2026-09-15: AMBOS EN 0 = se saltan esas fases (de la 4 se va directo a la 8).
// Eran ciegos, ~8 cm de reversa en total, y el usuario no los quiere.
const unsigned long PARK_WIGGLE_INT_MS        = 0;      // reversa con volante al lado contrario
const unsigned long PARK_WIGGLE_EXT_MS        = 0;      // reversa con volante hacia la pared
// ── Fases por DISTANCIA de encoder (T15b, ruta A; solo con FOX_ENCODER) ─────
// Mismas fases y mismos ángulos que arriba: lo que era TIEMPO (avance tras el
// poste 2, reversa recta de la fase 14, hold/meneo de las fases 4-6) ahora son
// mm del encoder, así no depende de la batería ni de la velocidad. Los *_MS de
// arriba quedan para el carro sin encoder y como timeouts de seguridad.
const bool          PARK_POR_ENCODER          = true;
PARK_AJ float         PARK_POSTE2_MM            = 110.0f;  // 135 -> 110 2026-11-21 con PARK_PWM 105  // 80 -> 135: el ToF ve el poste 55 mm antes que el sonar, el eje trasero para donde siempre (w0 ~285)  // avance tras el poste 2; 2026-10-04: 133 -> 40 (el coast de la fase 2 mete ~20 mm más); 2026-10-16: 40 -> 60 (motor físico)
const float         PARK_POSTE2_MM_POR_CM     = 0.0f;   // mm de más por cm de llegada sobre PARK_POSTE2_REF_CM
PARK_AJ float         PARK_RECTO_MAX_MM         = 110.0f; // tope de la fase 14; 2026-10-22: 100 -> 110. Con hueco 264 y U a 200, 100 deja la semilla 18 a 8 mm de la madera de enfrente; 120 choca en los dos postes; 110 termina 24/24
const float         PARK_REV_EXT_HOLD_MM      = 0.0f;
const float         PARK_WIGGLE_INT_MM        = 0.0f;
const float         PARK_WIGGLE_EXT_MM        = 0.0f;
const unsigned long PARK_FASE_DIST_TIMEOUT_MS = 3000;   // si el encoder no avanza (atorado)
long                parkOdom0                 = 0;      // odomMm al entrar a la fase
long                parkColaMm               = 0;      // odom más atrás en el freno de la fase 11
bool                parkFrenoCola            = false;  // solo si el lateral ya está a ≤5 cm
bool                parkFrenoFin             = false;  // freno del desliz al cortar la fase 13 guiñada
float               parkRectoMm               = 0.0f;   // largo de la fase 14 (encoder)
const unsigned long PARK_CONTRA_TIMEOUT_MS    = 2500;
PARK_AJ float         PARK_ENDEREZA_TOL_DEG     = 24.0f;
const int           PARK_PEGADO_CM            = 2;
// 2026-10-04 (hw_nuevo, FOX_TOF): corte de seguridad para las reversas de
// ENTRADA (fases 3/14/4/8) con el ToF trasero — "pegado" de atrás, igual que
// PARK_PEGADO_CM pero del otro lado. Al cortar por esto van a la fase 9
// (acomodo ENFRENTE) en vez de seguir con la maniobra de entrada, y la fase
// 13 (reversa de acomodo final) también lo usa junto con el corte por dF que
// ya tenía (ver PARK_CICLOS_MAX: ahí decide si vuelve a corregir o termina).
// Inerte sin FOX_TOF: distB_filtrada se queda en -1 y esto nunca da true.
PARK_AJ float         PARK_ATRAS_MIN_CM         = 6.0f;   // 2026-10-04: corta la contravuelta (fase 8) como el plan del mapa
// Corte trasero SOLO de la fase 13 (reversa de acomodo final). Separado de
// PARK_ATRAS_MIN_CM porque esa reversa termina más pegada: la maniobra
// planeada con el mapa (runs/geo2.py) corta la contravuelta con ToF atrás ~6 cm
// y endereza en la fase 13 hasta ~2.5 cm. Con un solo umbral la fase 13 se
// cortaba al arrancar (distB ya bajo PARK_ATRAS_MIN_CM).
PARK_AJ float         PARK_ATRAS_FINAL_CM       = 3.10;

// T15b2 (t15b2_esquina13, "patrón 3"): fase 8 (FULL INTERNO) corta por
// PARK_ATRAS_MIN_CM con el carro todavía girando fuerte (medido: ~80 deg/s,
// seed 2 trace.csv 90.024-90.111: Ang 39.07 -> 32.22 en 87ms) y 25-30 grados
// lejos de parkRumboRef; la fase 9 centra el servo de inmediato y la inercia
// angular sigue sola ~100ms, barriendo la esquina delantera contra el cajón
// antes de llegar a la fase 11 (seeds 2/14/20 del tag: el log se corta justo
// ahí). Se probaron dos arreglos, los dos descartados:
//   - Subir PARK_ATRAS_MIN_CM (cortar antes): prepark.py --solo-cajon
//     98 -> 78/100 (sesión previa).
//   - Fase intermedia de contra-volante para frenar el giro antes de
//     entregar a la fase 9 (PARK_GIRO_FRENO_DPS): bajaba el gyroRate
//     (57.4 -> 17.3 deg/s en CW_c25_p2) pero los ~74ms extra de frenado, con
//     el carro todavía reverseando por inercia, lo acercan más al fondo del
//     cajón. prepark.py --solo-cajon 98 -> 94/100 — revertido.
// El límite real parece ser el colchón trasero (distB al cortar, ~5-6cm)
// contra el swing completo, no solo la velocidad angular con que se corta.

// ── PARK_PARALELO_REV (T15b2): un solo tramo en reversa ─────────────────────
// Reutiliza la fase 0/1 del paralelo (escaneo, postes, parkRumboRef). Al
// terminar la fase 1 (si PARK_MODO == PARK_PARALELO_REV) pasa a las fases
// 30+ en vez de a la 2:
//   30 ajuste en mm tras el poste 2 (puede ser negativo = retroceder)
//   31 coast (MANIOBRA_FRENO_MS)
//   32 (A) REV SWING FULL EXTERNO hasta 90° de parkRumboRef
//   33 (B) REV recta (servo centro) hasta distB_filtrada <= PARK_REV_B_CM
//   34 (C) REV SWING FULL EXTERNO hasta 180° de parkRumboRef
//   35 coast -> 36 ADELANTE acomodo (rumbo = parkRumboRef+180) -> 37 coast ->
//   38 REV final de enderezado, cicla a la 35 hasta PARK_REV_CICLOS_MAX.
// Mismo patrón de seguridad que las fases 3/14/4/8: si distB_filtrada se pega
// MUCHO durante el swing A o C, salta a la 35 (pasadas) en vez de seguir
// metiendo la cola contra el fondo del cajón. OJO: NO reutiliza
// PARK_ATRAS_MIN_CM (6 cm) — con el carro girando 90-180° el ToF trasero deja
// de apuntar al fondo bastante antes de llegar ahí (apunta de refilón a la
// pared/poste lateral) y 6 cm disparaba el corte casi al arrancar el swing
// (medido: swing cortado en pleno giro, nunca llega ni a la fase B). Un
// umbral propio y más chico es el "de verdad ya va a topar", no "se acercó".
// ToF trasero: cm que la lectura queda DELANTE de la esquina de la cola (CAD v2: -19.6 contra cola -21.8 = 0.22; el carro v1 con ToF metido eran 2.2). Medir en el carro.
PARK_AJ float         PARK_TOF_COLA_CM          = 0.22f;
PARK_AJ float         PARK_REV_ATRAS_MIN_CM     = 2.0f;   // corte de seguridad propio de los swings A/C (ver nota arriba)
PARK_AJ float         PARK_REV_AJUSTE_MM        = 0.0f;   // avance(+)/retroceso(-) tras poste 2, antes del swing A
const unsigned long PARK_REV_AJUSTE_MAX_MS    = 1200;    // tope de seguridad de la fase 30 (sin encoder o atorado)
PARK_AJ float         PARK_REV_SWING_OVERSHOOT_DEG = 9.0f; // corte anticipado de los swings A y C (igual idea que PARK_OVERSHOOT_DEG)
PARK_AJ float         PARK_REV_B_CM             = 0.0f;   // objetivo de distB_filtrada al fondo del cajón al cerrar la fase B (0 = sin tramo recto)
// t15b2: 150mm (sin ToF) deja la fase B comerse casi todo el margen al fondo
// antes del swing C -> "ATRAS PEGADO" casi de inmediato; 30mm (barrido Mac,
// --solo-cajon) sube fuera<=5 de 0/100 a 69/100 (sigue sin limpiar el cajón).
PARK_AJ float         PARK_REV_B_MAX_MM         = 30.0f;  // tope de la fase B si no hay ToF trasero o no llega al objetivo
const unsigned long PARK_REV_B_MAX_MS         = 1200;    // tope de tiempo de la fase B
PARK_AJ float         PARK_REV_FINAL_TOL_DEG    = 3.0f;    // ±2-3° de parkRumboRef+180 para terminar (fases 36/38)
PARK_AJ int           PARK_REV_CENTER_HI_CM     = 5;       // corte de la fase 36 (ACOMODO ADELANTE) por distF_filtrada
const unsigned long PARK_REV_FWD_MS           = 1200;    // tope de tiempo de la fase 36
PARK_AJ int           PARK_PR_FINAL_DF_CM       = 100;     // corte por distF_filtrada de la fase 38 (100 = sin efecto, como el paralelo)
const int           PARK_REV_CICLOS_MAX       = 3;       // tope de ciclos 35<->38 (igual idea que PARK_CICLOS_MAX)

// 2026-09-16: 650 -> 2000. La fase 11 YA cortaba por distancia (dF <=
// PARK_CENTER_HI_CM), pero el reloj siempre ganaba: en la run 1014 salió por
// timeout con dF todavía en 8 cm, dejando al carro 15.9° chueco. Ahora manda la
// distancia y esto queda de RED DE SEGURIDAD — no se puede quitar, porque si el
// HC-SR04 pierde el eco la guarda `distF_filtrada > 0` deja pasar y sólo esto
// detiene el avance.
// 2026-09-16: 2000 -> 1200. En la 1016 la fase 11 cubrió dF 9->3 en ~1.2 s, y
// con el corte ahora en 6 cm le toca la mitad de ese recorrido. 1200 deja ~2x de
// margen sin convertir un eco perdido en 40 cm de embestida contra el poste.
const unsigned long PARK_FWD_MS               = 1200;
PARK_AJ float         PARK_FINAL_TOL_DEG        = 5.0f;
// Reversa final de enderezado DESPUÉS del acomodo hacia adelante (fases 12 y 13).
// 2026-09-15: false = al terminar la fase 11 se acaba la maniobra ahí mismo. Con
// true vuelve a reversear hasta quedar a PARK_FINAL_TOL_DEG, que es lo que estaba
// empujando el carro contra la pared de atrás.
// 2026-09-16 REACTIVADO, pero la fase 13 es otra cosa ahora: volante a tope
// hacia AFUERA y corte por sonar frontal, no reversa recta hasta un ángulo.
// Solo entra si al acabar la fase 11 el carro quedó a más de PARK_FINAL_TOL_DEG;
// si ya salió derecho, se la salta.
const bool          PARK_REV_FINAL            = true;
// dF al que se detiene la reversa de acomodo final. Cada cm extra vale ~2.3° de
// enderezado, y también ~1 cm menos de aire con la pared TRASERA (sin sensor).
PARK_AJ int           PARK_REV_FINAL_DF_CM      = 100;  // 2026-10-04: 8 -> 100 = sin corte por dF; corta alineado / PARK_ATRAS_FINAL_CM
// Tope de seguridad. De dF~3 a dF=8 son ~5 cm = ~250 ms; 900 deja 3x de margen
// sin convertir un eco perdido en una embestida a ciegas contra la pared trasera.
const unsigned long PARK_REV_FINAL_TIMEOUT_MS = 900;
// 2026-10-04 (hw_nuevo, FOX_TOF): ciclo adelante/atrás (fase 9/11 <-> 12/13)
// mientras el rumbo siga a más de PARK_FINAL_TOL_DEG, hasta PARK_CICLOS_MAX
// repeticiones. Antes la fase 13 reverseaba UNA sola vez y terminaba aunque
// no hubiera alcanzado PARK_FINAL_TOL_DEG (sea por dF, por tope de la pared
// lateral o por timeout); ahora, si quedan ciclos, en vez de terminar vuelve
// a la fase 9 (acomodo ENFRENTE) para otra pasada. "pegado" (lado) sigue
// terminando directo, por seguridad.
const int           PARK_CICLOS_MAX           = 3;
// Distancia a la pared/poste de ENFRENTE a la que se detiene el avance final.
// 2026-09-16 (run 1016): con 3 el corte por distancia SÍ funcionó — la traza va
// dF = 9,8,6,5,4,3 y ahí dispara — pero entre la granularidad del sonar y el
// coast del motor el carro se sigue ~1 cm y terminó en dF=2, tocando la pared
// de enfrente. 3 -> 6 para que se detenga en ~5, que es exactamente el
// centrado de diseño (5 cm al frente, ~6 atrás).
// De paso 6 cm está lejos del piso de ~2 cm del HC-SR04, donde las lecturas se
// caen a 0 y el corte por distancia no dispararía.
PARK_AJ int           PARK_CENTER_HI_CM         = 5;    // 2026-10-04: 6 -> 5 (plan del mapa: ToF frente ~45 mm)
// La fase 11 es la que fija la POSICIÓN LONGITUDINAL final: avanza hasta que el
// frontal baje de PARK_CENTER_HI_CM y ahí se planta. Medido en 1154 vs 1155: el
// frontal NUNCA llegó a <=6 en ninguna muestra del ACK y aun así las dos fases
// terminaron — o sea las cortó un PICO suelto entre muestras. Con alpha=0.85 una
// sola lectura cruda de 3 cm jala el filtrado de 15 a ~4.8 y dispara la salida.
// Resultado: el carro se planta donde le cayó el pico. 1154 quedó en dF=9 y 1155
// en dF=15, SEIS CM más atrás — justo el desplazamiento que se ve a ojo y que se
// come el aire trasero. En esta fase el frontal viene sucísimo porque el carro
// está rotando: la traza de 1155 va 15,15,...,14, luego 48,71,78,59,57,61 y de
// vuelta a 15.
// Con N lecturas SEGUIDAS bajo el umbral, un pico suelto ya no planta el carro.
// PARK_FWD_MS sigue acotando por si la pared nunca aparece.
// PARA REVERTIR: PARK_CENTER_DEB = 1.
const int           PARK_CENTER_DEB           = 3;
const int           PARK_CENTER_PWM_PAR       = 80;
// Fase 8 corta ~30° con ~180 mm/s de reversa y la cola a ~9 mm de la pared.
// PWM 80 frena a ~1900 mm/s² y se come el hueco (para en ~7 mm). A 180 el
// objetivo ya pega con a_max (~4300 mm/s²): v²/2a ≈ 4 mm, la cola no cierra.
const int           PARK_FRENO_COLA_PWM       = 180;
// Fase 3: el carro ya viene rodando (~300 mm/s), no hay fricción de arranque que
// proteger; la rampa de reversa de setMotor() (300 ms) solo retrasa el frenado.
// Frena la cola al terminar la fase 13 en cualquier corte (no solo pegado de lado): el coast deja ~10 mm de desliz contra el poste.
const bool          PARK_FRENO_FIN_TODO       = true;
const int           PARK_F12_FRENO_PWM        = 70;    // >0: fase 12 frena con reversa suave en vez de coast (el coast deja ~10 mm hacia el poste); 0 = coast
const unsigned long PARK_F3_RAMPA_MS          = 50;
const unsigned long PARK_F13_RAMPA_MS         = 300;   // ídem fase 13 (sale de un coast de 47 ms, ya con la inercia del acomodo)

// ── Referencia de rumbo MEDIDA CONTRA LA PARED (2026-09-17) ─────────────────
// El 0 del gyro con el que llega el tramo final NO es paralelo a la pared del
// lote: medido con la pendiente del sonar, la 1057 entró con +9° de sesgo y la
// 1056 con +17°. De ahí salen TODOS los males del final:
//   · el follower se satura contra el tope de "aléjate" y nunca recupera la
//     distancia objetivo (1056: clavado a 19-20 cm en vez de 28),
//   · el candado |anguloGyro| < PARK_ARMADO_ANG_DEG mide la chuecura contra un
//     cero falso y TIRA postes buenos (1056 descartó el poste 2 con ang=17.4),
//   · parkRumboRef se captura torcido y toda la maniobra de reversa se alinea
//     a esa referencia (1057 terminó a +11.7° del carril de verdad).
// El integral de pared existía justo para esto (ver nota de la 1020) pero está
// capado a ±6° y ADEMÁS vive dentro del cap de rumbo, así que no puede expresar
// un sesgo de 9-17°, y tarda ~15 s en cargarse cuando la fase 0 dura 5-9 s.
//
// Esto lo MIDE en ~1 s, sin integrar: con el carro avanzando a v, la pendiente
// de la distancia a la pared da el rumbo real   phi = asin(d_punto / v)   y el
// sesgo es   trim = anguloGyro_medio - phi   (con el signo del lado de pared).
// Validado contra la 1057: ventana a 3.2° dando -2.5 cm/s -> trim +7.8; ventana
// a 12.2° dando +2.4 cm/s -> trim +7.8; el paralelo real medido a mano: +8.9.
//
// PARK_TRIM_VEL_CM_S es la única perilla física y sale de la misma 1057: la
// sensibilidad medida fue 0.54 (cm/s)/° => v = 0.54/sin(1°) = 31 cm/s a
// PARK_PUNTA_PWM=95. Si cambias ese PWM, re-mídela (o el trim sale escalado).
// Un error del 20% en v solo vale 20% DEL ÁNGULO medido (~1-2°).
// PARK_TRIM_VEL_CM_S = 0 apaga todo esto y deja el comportamiento viejo.
const float         PARK_TRIM_VEL_CM_S        = 31.0f;  // avance en fase 0 (cm/s)
const int           PARK_TRIM_N               = 12;     // muestras de la ventana (~0.9 s)
const float         PARK_TRIM_MAX_DEG         = 25.0f;  // tope del sesgo que acepta
// 2026-09-18: 0.20 -> 0.40. El sesgo del gyro no es un valor fijo con ruido, DERIVA:
// medido sobre los sonares logueados de la fase 0, el "gyro cuando el carro va
// paralelo" salió +7.3/+7.3/+9.4/+9.0/+7.4/+9.3 en la 1140 (plano) pero
// +12.0/+13.9/+19.3/+18.8/+18.4/+21.1 en la 1141 — sube ~1.6°/s. Contra una rampa
// un EMA de 0.20 se queda corto: aterriza en ~16.6 cuando la verdad era ~21 (4.5°
// de atraso, y esos 4.5° son los que abrieron el swing de más). Con 0.40 el atraso
// baja a ~1.5°. PARA REVERTIR: regrésalo a 0.20.
const float         PARK_TRIM_ALPHA           = 0.40f;  // filtro de la estimación
const int           PARK_TRIM_LISTO_N         = 3;      // estimaciones antes de fiarse
// El valor que se LATCHEA en parkRumboRef no es el instantáneo sino la MEDIANA de
// las últimas N actualizaciones (~0.5 s). Motivo: durante la fase 0 la estimación
// oscila mientras el chasis maniobra (1142: rango 10.8°, 1143: 8.6°) y solo se
// asienta al final. Si el poste 2 cae en un momento malo, toda la reversa se
// alinea contra un valor de paso — que es justo lo que mató a la 1141, con la
// estimación todavía subiendo ~1.6°/s.
// Verificado contra 1142/1143: con el carro ya asentado, mediana y valor vivo
// coinciden dentro de 0.8° y 0.1° -> en las runs buenas esto NO cambia nada.
// PARA REVERTIR: PARK_TRIM_MED_N = 1 (vuelve a usar el valor instantáneo).
const int           PARK_TRIM_MED_N           = 15;

// ── Velocímetro por separación de postes ────────────────────────────────────
// El carro puede medir su propia velocidad de avance ANTES de necesitarla: entre
// la detección del POSTE 1 y la del POSTE 2 recorre una distancia fija, así que
// v = PARK_POSTE_SEP_CM / dt. Medido sobre logs (runs 1145-1153) da 21.2, 21.8,
// 23.1, 23.6, 24.3, 24.3 cm/s — consistente, y cuadra con el otro velocímetro
// (la tasa de giro de la fase 3, w = v/R) en la velocidad RELATIVA entre runs.
// Sirve para que la fase 1 avance siempre la misma DISTANCIA en vez del mismo
// TIEMPO: espera = WAIT_MS * (VEL_REF / v_medida).
// OJO CON LA MAGNITUD: el rango medido (21.2-24.3) son solo ~1.8 cm de avance a
// 580 ms. Es real pero chico contra los ~5 cm de aire trasero, y encima
// PARK_POSTE2_MAX_MS = 600 solo deja sumar 20 ms sobre los 580. Si quieres que
// esta compensación de verdad se mueva, hay que ensanchar ese tope.
// 2026-09-18 APAGADO tras medirlo en pista (1154 vs 1155). El velocimetro SIGUE
// midiendo y publicandose en vel=, pero ya no toca el avance. Razon: la diferencia
// REAL de velocidad entre runs es de ~2% (tiempo de carrera 54.0 s vs 55.1 s, que
// es la medicion de baseline largo y por tanto la fiable), y este metodo tuvo un
// error mayor que eso: reporto 23.4 vs 24.3, o sea el signo AL REVES.
// El culpable es el supuesto de PARK_POSTE_SEP_CM: la distancia entre las dos
// detecciones depende de que tan pegado venga el carro a la pared (1154 llego con
// base 24, 1155 con 27). Tres cm de diferencia lateral contaminan mas que el 2%
// de velocidad que se quiere medir.
// Consecuencia practica: 2% de velocidad = 0.25 cm de avance. La variacion de
// velocidad entre runs NO alcanza para explicar un roce trasero.
// PARA REACTIVAR: true (y antes arregla la dependencia con la distancia lateral).
const bool          PARK_VEL_COMP             = false;
const float         PARK_POSTE_SEP_CM         = 34.0f;  // avance entre las dos detecciones
const float         PARK_VEL_REF_CM_S         = 23.0f;  // velocidad a la que se afinó WAIT_MS
// Fuera de esta banda la medición no es creíble (poste perdido, doble rebote):
// se ignora y se usa el tiempo nominal, así el peor caso es "no hace nada".
const float         PARK_VEL_MIN_CM_S         = 15.0f;
const float         PARK_VEL_MAX_CM_S         = 35.0f;

// ── Anti-atoro de la reversa (fases 3 y 8) ──────────────────────────────────
// En una contravuelta sana el carro gira a ~25°/s (1140: 56.96 -> 34.17 en menos
// de 1 s). Cuando topa, el gyro se CONGELA: la 1141 se quedó clavada en 55.79 con
// dL clavado en 73 durante más de 1.3 s, y siguió empujando hasta vencer los 2500
// ms de PARK_CONTRA_TIMEOUT_MS. Lo mismo en 1054/1134/1136. Ese empuje ciego es lo
// que mete el carro contra la pared de atrás: no hay sensor de ese lado, así que
// el único que puede darse cuenta es el propio gyro dejando de moverse.
// Si en PARK_ATORO_MS el rumbo no cambió ni PARK_ATORO_DEG, se corta la fase ahí
// mismo. En una reversa sana ni se acerca (25°/s = 12° en 500 ms).
// No se arma hasta PARK_ATORO_GRACIA_MS porque al entrar a la fase el servo se va
// de tope a tope y el carro se queda un instante quieto raspando.
// PARA DESACTIVAR: PARK_ATORO_DEG = 0.
const float         PARK_ATORO_DEG            = 1.5f;   // cambio mínimo de rumbo...
const unsigned long PARK_ATORO_MS             = 500;    // ...en esta ventana
const unsigned long PARK_ATORO_GRACIA_MS      = 350;    // sin vigilar al entrar a la fase

// Estado interno de ESTACIONANDO
bool          parkBuscando          = false;
unsigned long parkBuscandoEntryMs   = 0;
int           parkFase              = -1;
const char   *parkFinMotivo         = "";     // ACK pfm=: por qué cerró ESTACIONANDO
const char   *parkPlanWhy           = "";     // ACK pwy=: cómo terminó el último tramo del PLAN (pli=)
unsigned long parkFaseMs            = 0;
bool          parkParedEsIzquierda  = false;
// Ciclo adelante/atrás (fases 9/11 <-> 12/13) del paralelo: ver PARK_CICLOS_MAX.
int           parkCiclos            = 0;

unsigned long parkEntryMs           = 0;
int           parkScanSubFase       = 0;
bool          parkBajadaPre         = false;  // poste 1 confirmado antes de PARK_ARMADO_MS
unsigned long parkBajadaPreMs       = 0;
long          parkOdomLastBajada     = -1;    // odometria de la ultima bajada ToF en escaneo (regreso por pose)
float         parkBase              = 0.0f;
int           parkBaseN             = 0;
int           parkCaidaCnt          = 0;
int           parkCaidaHuecos       = 0;   // "sin eco" tolerados a media bajada
int           parkAltasCnt          = 0;   // lecturas altas seguidas (eco perdido/rebote)
int           parkGapCnt            = 0;
int           parkInvalidasCnt      = 0;
int           parkFrenteCnt         = 0;
bool          parkRosaVisto         = false;
float         parkErrPared          = 0.0f;
// Referencia de rumbo medida contra la pared (ver PARK_TRIM_*)
float         parkTrimPared         = 0.0f;   // lo que marca el gyro cuando va PARALELO
// Anti-atoro: rumbo y marca de tiempo de la última vez que el carro SÍ giraba.
int           parkCenterCnt         = 0;      // debounce de la fase 11 (ver PARK_CENTER_DEB)
unsigned long parkPoste1Ms          = 0;      // millis de la detección del POSTE 1
// Poste 2 por odometría (orillas70, 2026-11-17): el poste mide 10 cm y el ToF derecho (ROI 8) a veces
// no lo ve; el poste 1 salió en 1 lectura y el 2 en ninguna, y el carro siguió hasta el fondo de la recta.
// Si tras el poste 1 avanza PARK_POSTE2_POSE_MM sin ver el 2, se toma ahí (misma separación que
// PARK_POSTE_SEP_CM entre detecciones). 0 = apagado.
const long          PARK_POSTE2_POSE_MM   = 340;
PARK_AJ int          PARK_POSTE2_EXT_MAX_CM  = 10;       // poste 2 por sonar solo con ext <= esto (0 = apagado)
PARK_AJ int          PARK_POSTE2_ESPERA_MS   = 350;      // espera maxima a que la bajada llegue a la cara
unsigned long        parkP2DefMs             = 0;
PARK_AJ float        PARK_POSTE2_SEP_POSE_MM = 200.0f;   // odometria minima desde el poste 1 (sonar) para aceptar el poste 2 por pose
PARK_AJ float        PARK_POSTE2_SEP_TOL_MM = 60.0f;    // tolerancia de la separacion odometrica poste1-poste2 (normal 223-294 mm)
PARK_AJ float        PARK_POSTE2_SEP_MM     = 272.0f;   // separacion nominal usada para corregir el ancla
PARK_AJ long         PARK_D_P1_ODOM_MM     = 60;    // entrada directa: tras ver el poste 1 no se aborta por ventana de pose hasta POSE_MM+esto de odometria (0 = como antes)
long          parkOdomPoste1        = -1;     // odomMm en el poste 1 (-1 = sin poste 1)
bool          parkP1Sonar           = false;  // el poste 1 se vio de verdad con el sonar (no por la via de "paso antes del armado")
bool          parkP1ComoP2          = false;  // tras la U: el poste 1 visto era la madera de adelante, se ancla ahi (PARK_U_REINTENTO)
bool          parkUReintento        = false;  // ya se hizo la reversa de reintento tras la U
float         parkAlongPoste1       = 0.0f;   // along del eje al ver el poste 1
int           parkPoste2Pose        = 0;      // 1 = el poste 2 salió por odometría (ACK p2o=)
float         parkVelCmS            = 0.0f;   // velocidad medida entre postes (0 = sin medir)
float         parkTrimMed[PARK_TRIM_MED_N];   // últimas estimaciones (para la mediana)
int           parkTrimMedN          = 0;
int           parkTrimMedIdx        = 0;
float         parkAtoroAng          = 0.0f;
unsigned long parkAtoroMs           = 0;
bool          parkAtoroDisparo      = false;   // la fase anterior se cortó por atoro
bool          parkTrimListo         = false;
int           parkTrimUpd           = 0;
long          parkTrimD[PARK_TRIM_N];
float         parkTrimA[PARK_TRIM_N];
unsigned long parkTrimT[PARK_TRIM_N];
float         parkTrimV[PARK_TRIM_N];   // cm/s comandados en cada muestra de la ventana
int           parkTrimN             = 0;
int           parkTrimIdx           = 0;
float         parkRumboRef          = 0.0f;
long          parkExtRaw            = 0;
long          parkCaidaLectura      = 0;
unsigned long parkHuecoEntryMs      = 0;
float         parkBaseLlegada       = 0.0f; // parkBase latcheada al parar junto al cajón (fase 1 -> 2)
unsigned long parkRectoMs           = 0;    // duración calculada del tramo recto de la fase 14
float         parkAngObjetivo       = (float)PARK_ANG_IN_DEG; // ángulo de entrada calculado para esta llegada
float         parkRumboGiro0        = 0.0f;
int           parkServoU            = 0;    // servo latcheado de la U de 180° (PARK_PARALELO_USA_UTURN, fase 24)
int           parkSettleQuieto      = 0;
unsigned long parkSettleSampMs      = 0;
unsigned long parkLogMs             = 0;
bool          cajonParedEsIzquierda = false; // detectada y latcheada en INICIO al arrancar la carrera
bool          cajonParedDetectada    = false;

// ═══════════════════════════════════════════════════════════════════════════════
// ESTACIONANDO_PUNTA — Estacionamiento DE PUNTA (parcial) tras el giro 12
// ═══════════════════════════════════════════════════════════════════════════════
// Primer escalón antes del paralelo: basta con que PARTE del carro quede dentro
// del lote (regla 1.8.3 "partly or not parallel" = 7 pts; tocar un poste = 0).
// Tras el giro 12 el carro NO maneja con visión: sigue la pared EXTERIOR (donde
// siempre está el lote). Los postes magenta salen 20 cm de la pared, así que al
// llegar al primero el ultrasónico exterior BAJA ~20 cm de golpe vaya a la
// distancia que vaya (30->10, 45->25). Por eso la bajada se mide RELATIVA a una
// línea base (EMA de las lecturas de pared), nunca contra un valor absoluto.
//
// Wall follower en CASCADA: error de pared -> rumbo objetivo (capado) -> gyro PD.
// Un sesgo del gyro de X° solo corre el carril X/KPOS cm; no hace que derive,
// porque la pared siempre corrige la posición. La Pi solo sirve de filtro: la
// bajada se acepta si ya vio rosa (park>=1).
//   Fase 0 SEGUIR : wall follower + vigila la bajada
//   Fase 1 FRENO  : coast + servo recto (el carro se detiene)
//   Fase 2 AJUSTE : opcional, recto adelante (+ms) o en reversa (-ms): mueve el
//                   punto donde cae la trompa según tu radio de giro
//   Fase 3 PREP   : coast + servo a tope hacia la pared (espera a que llegue)
//   Fase 4 ARCO   : avanza con servo a tope hasta PARK_PUNTA_ARCO_DEG, o dF tope
//   Fase 5 ENTRA  : recto (gyro hold) hacia la pared hasta dF tope o timeout
//   Fase 6 FIN    : motor apagado, carrera terminada
//   Fase 10 MANO  : (solo PARK_TEST_MANO) servo a tope, motor apagado
//
// MEDIA VUELTA (PARK_MEDIA_VUELTA=true): el carro NO estaciona tras el giro 12.
// Sigue la carrera normal por la recta de salida (esquivando con colores: el cono
// del borde de la esquina 12 todavía es de la vuelta 3), hace la MANIOBRA 13 como
// siempre y, en vez de volver a SIGUIENDO, da 90° MÁS hacia adelante en el mismo
// sentido de la carrera. Queda de regreso hacia la recta de salida con la pared del
// lote del OTRO lado (vigila el sensor contrario) y ahí hace lo mismo de siempre.
//   Fase 20 GIRO     : avanza recto PARK_RETORNO_AVANCE_MS (aleja el final de la
//                      pared del lote) y luego servo a tope hacia la pared del
//                      regreso hasta ~90°
//   Fase 21 SETTLE   : coast hasta que deja de rotar; 0° = recta de regreso
//   Fase 22 REVERSA  : opcional, recto hacia atrás POR TIEMPO con heading-hold de GYRO
//                      (aplicarReversaHold, NO la pared) para ganar carrera (ver REV_*)
//   Fase 23 FRENO    : coast antes de volver a adelante -> fase 0
// Reglamento 9.23: en sentido contrario solo se anda en la sección donde cambió de
// sentido (esquina 13) y la vecina (recta de salida). Si no ve la bajada, TIENE que
// parar antes de salir de la recta de salida (PARK_PUNTA_TIMEOUT_MS).
//
// Prueba a mano (PARK_TEST_MANO=true con PARK_MODO=PARK_PUNTA): arranca directo
// aquí con el motor SIEMPRE apagado. Empuja el carro por el carril hasta que
// imprima "BAJADA"; el servo se va a tope hacia la pared y ahí empujas el carro
// por el arco para ver dónde cae la trompa. Si cae antes del lote ->
// PARK_PUNTA_AJUSTE_MS > 0; si cae sobre el poste lejano -> PARK_PUNTA_AJUSTE_MS < 0.
// (El modo de estacionamiento y PARK_MEDIA_VUELTA se eligen arriba del todo.)
// Media vuelta (fases 20-23, en ESTACIONANDO y en ESTACIONANDO_PUNTA)
const int           PARK_RETORNO_PWM           = 92;
const int           PARK_RETORNO_PWM_MIN       = 70;     // arranque de la rampa
const unsigned long PARK_RETORNO_RAMP_MS       = 120;
const unsigned long PARK_RETORNO_AVANCE_MS     = 450;    // solo el estacionamiento en paralelo
const int           PARK_RETORNO_OVERSHOOT_DEG = 10;     // corta antes del ángulo; la inercia completa
// Tras la vuelta 12: U de 180° en la recta, no la reversa de la media vuelta.
// Se gira hacia la pared exterior que ya va al lado. Hacia el otro lado el
// arco (2 radios) cae dentro de la isla. La naranja solo dice "esta es la
// esquina": si todavía hay lata, se sigue esquivando. El frontal es el tope.
const int           PARK_UTURN_DEG             = 170;    // 180 menos el overshoot
const int           PARK_UTURN_EXT_MIN_CM      = 32;     // menos que esto, el arco roza la pared
// 40 -> 28 (barrido en el twin, 37 seeds con U: el margen a la lata del cuadrante inicial tras la U
// sube de ~52/107 a ~149/190 mm CW/CCW y la U termina a ~180 mm de la pared exterior). Con ext <= 35 cm
// al arrancar la U el radio ya es el mínimo y este valor no actúa. Del lado exterior no hay latas.
PARK_AJ long         PARK_UTURN_EXT_OBJ_CM      = 28;     // se pega aquí antes de cerrar: si no, el regreso cae en las latas
// Antes de la U: si la pared del lado del giro está a menos de esto (cm, ext corregido por el ángulo), el carro se aleja
// a PARK_UTURN_ALEJAR_ANG grados (tope PARK_UTURN_ALEJAR_MAX_MM) y se endereza (fases 26/27). 0 = U directa (como antes).
PARK_AJ long         PARK_UTURN_ALEJAR_CM       = 45;
PARK_AJ long         PARK_UTURN_ALEJAR_ANG      = 35;
PARK_AJ long         PARK_UTURN_ALEJAR_MAX_MM   = 500;
// Fase 27 (enderezar antes de la U): 1 = siempre (como antes); 0 = nunca (26 -> 24); 2 = se salta si ya
// estaba lejos al disparar (carro metido al interior y girado hacia la esquina: enderezar lo mete en la esquina, s18).
PARK_AJ bool         PARK_UTURN_CONTINUA        = true;   // arco con solape y barrido predictivo
PARK_AJ long         PARK_UTURN_ENDEREZA        = 1;
// Modo RUTA: si al terminar de alejarse quedan menos de esto (mm, eje trasero a la pared del fondo) no se endereza: la U arranca ya
// (enderezar come ~250 mm de recta y el arco de la U se pasa de la pared del fondo). 0 = apagado.
PARK_AJ long         PARK_UTURN_ENDEREZA_REST_MM = 750;
PARK_AJ long         PARK_UTURN_ENDEREZA_REST_TOL = 14;   // con poco fondo: 0 = salta el enderezado; >0 = endereza solo hasta esta tolerancia (grados, en vez de 5)
PARK_AJ long         PARK_UTURN_ALEJAR_REST_MM  = 650;   // fase 26: con menos recta que esto (1500 - along) deja de alejarse y hace la U ya; 0 = apagado (orillas140 CW: se alejó 500 mm y la U empezó a ~25 cm de la pared del fondo)
PARK_AJ long         PARK_UTURN_SIN_SETTLE      = 1;   // 1 = al cerrar la U (fase 24) pasa directo al escaneo sin coast ni settle (fase 25); 0 = como antes
PARK_AJ long         PARK_PEGADO_CICLA          = 1;   // 1 = en la fase 13, "pegado de lado" sin estar alineado cicla a la fase 9 en vez de terminar
PARK_AJ long         PARK_UTURN_TOPE            = 200;   // tope PWM propio de alejar (26/27) y la U (24); 0 = MOTOR_MAX
PARK_AJ long         PARK_SCAN_TOPE             = 255;   // tope PWM propio del escaneo rápido; 0 = MOTOR_MAX
// PWM de alejarse/enderezar (fases 26/27) y de la U (fase 24; rampa desde PARK_RETORNO_PWM_MIN). 0 = como antes.
PARK_AJ long         PARK_UTURN_ALEJAR_PWM      = 188;
const long          PARK_UTURN_CCW_ALEJAR_PWM  = 165;   // PWM propio para CCW; 0 conserva el general
const bool          PARK_UTURN_CCW_SETTLE      = true;
PARK_AJ long         PARK_UTURN_PWM             = 170;
// Modo RUTA: escaneo del paralelo a este PWM mientras el carro va a más de PARK_SCAN_RAPIDO_MM (along) de la
// madera del cajón que manda la Pi (pka=); luego PARK_PUNTA_PWM. 0 = escaneo todo a PARK_PUNTA_PWM (como antes).
PARK_AJ long         PARK_SCAN_RAPIDO_PWM       = 188;
PARK_AJ long         PARK_SCAN_U_PWM            = 230;   // tras U 180° (!parkDirecto); 0 = PARK_SCAN_RAPIDO_PWM. No sube escaneo GEOM/directo.
PARK_AJ long         PARK_SCAN_RAPIDO_MM        = 370;
PARK_AJ int          PARK_U_REINTENTO           = 1;     // tras la U, si se pasa el cajon (orillas412): el poste 1 visto en la ventana del 2 ancla como poste 2; sin poste, reversa y otro escaneo lento
PARK_AJ long         PARK_U_REINT_MM            = 450;   // la reversa del reintento para en along = pka + esto (antes de la primera madera de regreso)
PARK_AJ long         PARK_U_LENTO_MM            = 250;   // tras la U, el escaneo rapido acaba esto antes (orillas412: ~370 mm/s sobre la madera, no la vio)
PARK_AJ int          PARK_U_PWM_LENTO           = 100;   // PWM del escaneo tras la U fuera del tramo rapido (antes PARK_PUNTA_PWM); 0 = como antes
const int           PARK_UTURN_DF_FORZAR_CM    = 26;
// T15b2: reglamento 9.23 — el cambio de sentido solo puede hacerse en la
// esquina 13 (la que sigue a la recta de salida tras la vuelta 12), no a
// mitad de la recta. Antes, vigilarUturn() disparaba por un umbral fijo de
// `recorrido` (odómetro desde la vuelta 12): PARK_UTURN_RECORRIDO_MM=1000 para
// CW y PARK_UTURN_RECORRIDO_CCW_MM=650 para CCW (el mismo umbral en los dos
// sentidos caía DENTRO de la franja del cajón en CCW — ver el diagnóstico de
// "patrón 1" en twin_plan.md). Las dos constantes quedan sin efecto: ya no
// hay umbral de recorrido que ajustar por sentido porque el disparo ahora
// usa la MISMA señal que detectarEsquina() usa para las otras 12 esquinas de
// la carrera (pared de enfrente cerca + un lateral que se abre, ver
// vigilarUturn()), que por construcción solo arma cerca de la esquina real
// — sea cual sea el sentido. PARK_UTURN_ARRANQUE_MM se deja como piso de
// seguridad: nada más saliendo de la esquina 12 el lateral puede leer
// "abierto" un instante por la geometría de esa esquina misma.
PARK_AJ long         PARK_UTURN_ARRANQUE_MM      = 300;
// Espera extra (mm de odómetro, avanzando recto) entre que la esquina 13 queda
// detectada y que arranca la U de 180°. 0 = comportamiento anterior (arranca en
// cuanto se detecta). El disparo por frontal muy cerca (PARK_UTURN_DF_FORZAR_CM)
// ignora la espera. Se barre con prepark.py --par PARK_UTURN_ESPERA_MM=...
PARK_AJ long         PARK_UTURN_ESPERA_MM        = 0;
// Modo RUTA: la U de 180 se dispara por la pose del tapete (rtx/rty de la Pi), no
// por el detector de esquina (en la ruta el carro no va recto y los ToF ven señales:
// disparaba a mitad de la recta). >0 = mm a lo largo de la sección de salida desde
// su centro, en el sentido de la marcha (la isla termina en 500). 0 = como antes.
// > 0 también habilita estacionar en modo ruta (la U ignora prio=1 de la ruta). Apagado por defecto: el modo ruta es solo 3 vueltas.
PARK_AJ long         PARK_UTURN_RUTA_ALONG_MM    = 500;
PARK_AJ long         PARK_UTURN_ADELANTO_MM      = 450;  // U adelantada: desde este along (< PARK_UTURN_RUTA_ALONG_MM) dispara si AMBOS sonares ya ven hueco >= ADELANTO_EXT_CM (la isla ya terminó); 0 = apagado
PARK_AJ long         PARK_UTURN_ADELANTO_EXT_CM  = 70;
const float         PARK_UTURN_ADELANTO_POSE_CM = 70.0f;  // adelanto alternativo si la pose confirma espacio lateral; 0 = apagado
PARK_AJ long         PARK_UTURN_RUTA_PKA_MM      = 120;   // piso extra de la U en ruta: along >= pka + esto (madera del cajón más adelante, pka= de la Pi); 0 = apagado
// Modo RUTA: además del along, la U espera a que el carro vaya casi recto al carril (|anguloGyro| <= esto); si dispara
// girado (esquivando) el ToF no ve la pared y el radio sale mal. 0 = sin compuerta.
PARK_AJ long         PARK_UTURN_RUTA_ANG_MAX     = 0;   // 2026-10-16: 15 empeoró (U tarde o nunca: ruta 28 -> 20/41)
// Final SIN vuelta en U: tras la vuelta 3 el carro sigue en el sentido de la marcha (la ruta de la Pi lo pega a
// la pared del cajón) y arranca el escaneo PARK_SINU_ADELANTO_MM antes de la primera madera (along >= pka - largo del cajón - esto).
const bool           PARK_SIN_U                  = true;
PARK_AJ long         PARK_SINU_PKA_MIN_MM        = 100;   // cajon muy al inicio de la recta (pka menor): no hay linea de escaneo a tiempo, se hace la U
bool                 parkDirecto                 = false; // true: estaciona de frente (sin U); false: tras la U
float                parkRevGyroOff              = 0.0f;   // anguloGyro - error de carril al tomar el mando (para volver a la U)
float                parkRevBase                 = 0.0f;   // pared (cm) vista por el sonar durante la reversa-S
int                  parkRevDrop                 = 0;
bool                 parkRevAnc                  = false;
bool                 parkRevEnMadera             = false;  // al empezar a retroceder el sonar ya ve madera  // ya se ancla w con la madera de adelante vista por el sonar
bool                 parkRevModo                 = false;  // el plan arranca desde la reversa en S
bool                 parkRevDir                  = false;  // el cajon al inicio se resuelve con reversa en S (sin U)
int                  parkSinUDec                 = 0;     // para pka < PKA_MIN: 0 sin decidir, 1 directo, 2 con U
PARK_AJ float        PARK_SINU_DEC_TOL_CM        = 12.0f;
PARK_AJ long         PARK_SINU_CORRE_MM          = 200;
PARK_AJ float        PARK_SINU_DEC_ANG_DEG       = 12.0f;
PARK_AJ long         PARK_SINU_DEC_MM            = -560;  // along al que se decide (cajon al inicio): directo si ya va pegado a la pared del cajon
PARK_AJ long         PARK_UTURN_FONDO_ALONG_MIN  = 300;     // el frontal cerca (DF_FORZAR) solo dispara la U en ruta con along >= esto
PARK_AJ int          PARK_SINU_FORZAR_U          = 1;     // 1: si el escaneo sin U habria que forzarlo (carro lejos de la pared o chueco, lote cerca), hace la U
bool sinUActivo() { return PARK_SIN_U && parkSinUDec != 2; }
PARK_AJ int          PARK_SINU_GEOMETRIA         = 1;     // espera alineacion en la ruta mientras quede espacio para el sonar
PARK_AJ long         PARK_SINU_ADELANTO_MM       = 450;
PARK_AJ long         PARK_SINU_FORZAR_MM         = 450;   // sin estar en linea, el escaneo arranca a esto de la madera de adelante (pka)
PARK_AJ long         PARK_SINU_B2_OFF_MM         = 80;    // eje trasero a esto antes de pka al empezar a ver la madera de adelante
PARK_AJ long         PARK_SINU_B2_WIN_MM         = 130;
const float         PARK_D_B2_WIN_MM            = 120.0f;   // valida el segundo poste en la entrada directa; 0 = apagado
const float         PARK_D_B2_OFF_MM            = 130.0f;
const float         PARK_U_B2_OFF_MM            = 160.0f; // distancia en along de pka al eje durante la detección del poste 2 de regreso
const float         PARK_U_B2_WIN_MM            = 110.0f;   // ventana experimental del twin (0 usa la secuencia de postes)
PARK_AJ long         PARK_SINU_PRE_MM            = -560;  // con la cuenta en 11, along (centro de la recta = 0) desde el que ya se salio de la esquina 12
PARK_AJ long         PARK_SINU_MIN_MM            = -2000;  // no entregar al seguidor de pared antes de pasar la senal de la entrada (T2 esta en -500)
PARK_AJ long         PARK_SINU_LENTO_MM          = 250;   // zona lenta antes de la madera de adelante
PARK_AJ int          PARK_SINU_PWM_B2            = 100;
PARK_AJ float        PARK_SINU_TOL_CM            = 11.0f;   // 5 -> 11: a 28-33 cm bien alineado hacia U y la U falla 23% (directo 5%). Twin 96: 81 -> 86, U 25 -> 18
PARK_AJ float        PARK_SINU_ANG_DEG           = 10.0f;
// Plan de entrada al cajon por segmentos (fase 40), derivado de una busqueda de trayectorias con el modelo calibrado
// (radios de reversa 156 izq / 145 der, adelante 135 / 125; nariz 154.2, cola 21.8, ancho 125, hueco 264):
//   1 reversa EXT hasta T1 (nariz alta, ~75), 2 reversa INT hasta T2 (~24), 3 adelante EXT hasta T3 (~12), 4 reversa INT hasta ~0.
// theta = grados de la nariz hacia la isla respecto a parkRumboRef. Cada corte va ADELANTADO por la inercia del volante (retraso 0.1 s).
const bool           PARK_PLAN_ON                = true;
PARK_AJ float        PARK_PL_W_DET               = 145.0f;  // 2026-11-12: 200 -> 145 (ToF lateral v2 a 110.6 mm del eje, el sonar a 56.3: ve la madera 54 mm antes); w del eje trasero cuando el sonar empieza a ver la madera de adelante
PARK_AJ float        PARK_PL_W_DET_U             = 155.0f;  // 185 -> 130 -> 138 (12.5 V, U: truth del gemelo 8 mm mas adelante que 130), igual (ToF a 110.6)  // igual, tras la U (el poste 2 sale de la secuencia poste1-hueco-poste2)
PARK_AJ float        PARK_PL_TOF_TH_MAX          = 38.0f;   // el ToF trasero ve la madera de atras solo con theta chico
PARK_AJ float        PARK_PL_MTOF_MM             = 8.0f;    // cola a esto de la madera de atras (ToF): corta la reversa
PARK_AJ float        PARK_PL_M_MM                = 12.0f;   // un tramo termina si la huella queda a menos de esto de una madera (cen96 91/96 vs 90; rescue s21)
PARK_AJ float        PARK_PL_T1                  = 45.0f;   // theta1 con la llegada a PARK_PL_H_NOM (el corte va ~2-3 grados adelantado a lo que alcanza)
PARK_AJ float        PARK_PL_T2                  = 14.0f;   // 11-28: el INT para a 14 y una correccion adelante endereza (reales 395/413)
PARK_AJ float        PARK_PL_HEND                = 85.0f;  // altura del eje al final del tramo 2 (theta T2); el tramo 1 termina donde el arco INT que sigue llega ahi (0 = tramo 1 por theta)
PARK_AJ float        PARK_PL_U_PG_BACK_MM        = 130.0f; // tras U con pgf: no abrir el arco si along ya paso la senal lejana
PARK_AJ float        PARK_PL_U_PG_TH_MAX         = 38.0f;  // tope |theta| en tramo 1 del plan si hay pgf
PARK_AJ float        PARK_PKA_OFS_MM             = 0.0f;    // twin: corrimiento sobre pka de la Pi (estres poste 2)
PARK_AJ float        PARK_PL_WF                  = 55.0f;    // >0 con RECTA: T1 se calcula al arrancar para que arco EXT + recta + arco INT dejen el eje en (WF, HEND); T1 = ese angulo - LEAD
const float         PARK_PL_WF_DIRECT_NEAR      = 63.0f;    // objetivo opcional cuando el escaneo directo llega cerca
PARK_AJ float        PARK_PL_H_BAJA_MM           = 290.0f;
PARK_AJ float        PARK_PL_WF_H_BAJA           = 35.0f;
const float         PARK_PL_WF_DIRECT_NEAR_H_MM = 360.0f;  // altura máxima estimada en el segundo poste
PARK_AJ float        PARK_PL_WF_U                = 58.0f;   // igual que WF tras la U (la pose w sale unos 17 mm mas atras que sin U)
PARK_AJ float        PARK_PL_LEAD                = 15.0f;   // grados que la inercia del volante suma despues de soltar el arco EXT
PARK_AJ int          PARK_PL_ANCLA_IGN           = 120;       // mm: el anclaje por pose usa la ultima bajada ignorada si fue hasta esto antes
PARK_AJ float        PARK_PL_CONO                = 0.25f;    // mm de w que adelanta la deteccion por mm de h sobre 350 (cono del sonar)
PARK_AJ int          PARK_PL_TILT_H              = 0;       // 1 = la altura del eje por sonar del escaneo normal usa la inclinacion (empeoro n1 s11 y n3 s20)
PARK_AJ int          PARK_PL_TILT                = 1;       // 1 = corrige el anclaje de w por la inclinacion de la nariz al detectar el poste 2
PARK_AJ int          PARK_REV_DIR                = 0;       // (12.5 V: 0/7 con 1, la reversa en S choca en todas las h) 1 = cajon al inicio y el carro va por adentro (iba a hacer U): sigue recto, pasa el cajon y entra de reversa en S sin U
PARK_AJ float        PARK_REV_W_TOMA             = 150.0f;  // toma el mando de la Pi con el eje trasero en este w (marco del plan; 264 = cara de la madera de adelante)
PARK_AJ float        PARK_REV_TH1                = 60.0f;   // angulo de la recta de la reversa: fija en que w para (mas h = mas lejos)
PARK_AJ float        PARK_REV_KH                 = 0.06f;   // grados de rumbo hacia la pared por mm de h sobre PARK_REV_H0
PARK_AJ float        PARK_REV_CAIDA_CM           = 8.0f;
PARK_AJ float        PARK_REV_INICIO_MADERA_MM   = -150.0f; // GEOM: con el eje mas adelante que pka+esto, la reversa no puede empezar sobre la madera
PARK_AJ float        PARK_REV_HMAX               = 950.0f;  // mm de la pared al tomar el mando; mas lejos hace la U
PARK_AJ float        PARK_REV_DWF                = -8.0f;    // se suma a WF en el plan que viene de la reversa en S
PARK_AJ float        PARK_REV_SIN_ANCLA_MM       = 120.0f;  // sin ver la madera de ida sigue avanzando esto mas y luego la busca retrocediendo
PARK_AJ int          PARK_REV_BUSCA_PWM          = 90;
PARK_AJ float        PARK_REV_BUSCA_W_MIN        = 60.0f;   // w mas atras al que se busca la madera retrocediendo
PARK_AJ float        PARK_REV_B0                 = 34.6f;   // correccion de w del ancla hecha retrocediendo: B0 + B1*(h-350) + B2*(h-200)*tan(theta)
PARK_AJ float        PARK_REV_B1                 = 0.362f;
PARK_AJ float        PARK_REV_B2                 = 0.816f;
PARK_AJ int          PARK_REV_SOLO_ATRAS         = 0;       // prueba: ignora la madera vista de ida y siempre la busca retrocediendo
PARK_AJ float        PARK_REV_ALTA_H             = 520.0f;  // desde mas lejos de la pared que esto la recta es larga y la inercia del volante pasa mas
PARK_AJ float        PARK_REV_LEAD_ALTA          = 18.0f;   // LEAD en ese caso (ventana 17-19 en s22)
PARK_AJ float        PARK_REV_EXT_CM             = 66.0f;   // al iniciar el escaneo, si el carro esta mas lejos de la pared que esto y fuera de la linea, reversa en S
PARK_AJ float        PARK_REV_DF_CM              = 25.0f;   // el sonar frontal ve algo (senal) a menos de esto: para de avanzar
PARK_AJ float        PARK_REV_H0                 = 400.0f;
PARK_AJ int          PARK_REV_AVANCE_PWM         = 110;
// U evitada por la pared exterior (g_geom, opt-in con pge=1 de la Pi = ROUTE_PARK_GEOM_EXT): si ya se decidio la U y la ruta
// de la Pi deja al carro sobre la linea de escaneo pasado el cajon, en vez de la U frena con reversa, retrocede recto
// buscando la madera de adelante con el sonar (fase 42, w=284), avanza al w de parada (fase 41) y hace el plan normal.
const bool PARK_SCAN_ARRIVAL_COMP = true;
PARK_AJ int          PARK_M2_SOLO_REVERSA        = 1;       // carrera con mapa: confirma M2 al volver desde el lado del fondo
PARK_AJ int          PARK_GEOM_EXT               = 1;       // 1 = solo con pge=1 de la Pi (default on; 0 apaga)
PARK_AJ float        PARK_GEOM_ACERCA_MM         = 450.0f;  // el acercamiento a la pared (f45) avanza ~esto en along; si la senal pgn queda antes, no acercar: seguir la ruta/U
PARK_AJ float        PARK_GEOM_PASA_MM           = 150.0f;  // along >= pka + esto para tomar el mando (el sonar ya paso la madera)
PARK_AJ float        PARK_GEOM_MAX_MM            = 550.0f;  // mas alla de pka + esto ya no (sigue la U): la reversa larga sale mas lenta que la U (6/6 en el gemelo con 600-640)
PARK_AJ float        PARK_GEOM_TOL_CM            = 12.0f;   // |ext - PARK_PARED_CM| maximo para tomar el mando
PARK_AJ float        PARK_GEOM_ANG_DEG           = 25.0f;   // |error de carril| maximo para tomar el mando (412: la ruta ya giraba al verde S/T1, err 21 -> U y no se estaciono)
PARK_AJ int          PARK_GEOM_FRENO_PWM         = 160;     // fase 44: reversa para frenar
PARK_AJ float        PARK_GEOM_V_REV             = 120.0f;  // mm/s: por debajo, a la busqueda en reversa (fase 42)
PARK_AJ int          PARK_GEOM_BUSCA_PWM         = 120;  // 12-04: 100 -> 120 (852-903: gateaba 1.2-2 s a ~125 mm/s; el cruce de 692 fue con RAPIDO hasta pka-200, no por BUSCA)  // 12-01 vuelve a 100 (692: con 130 y RAPIDO hasta pka-200 cruzaba la madera a PWM 200 en loseta)     // fase 42 cerca de la madera (100: gateaba 1.2-2.2 s a ~150 mm/s en 620-655)
PARK_AJ int          PARK_GEOM_RAPIDO_PWM        = 200;     // fase 42 lejos de la madera (along > pka + LENTO_MM)
PARK_AJ float        PARK_GEOM_LENTO_MM          = -100.0f; // lento desde pka + esto (620-655: la madera real cae en eco mediana -155 de pka; con -100 gateaba 1.2-2.2 s)  (gemelo detecta en pka-132; carro 366-371 en pka-259..-471: con +100 la reversa iba a ~80 mm/s 6 s en 371)
PARK_AJ float        PARK_M2_FWD_LENTO_MM        = 80.0f;   // M2: tambien lento desde (ultima madera vista de ida en la 45/44) + esto. La madera 2 cae a -50..+107 de pka en CW (965+), no a -155 como al afinar LENTO: 945/953/1008 la cruzaron a 500-700 mm/s y tomaron la madera 1. 0 = apagado
PARK_AJ float        PARK_GEOM_W_REV             = 181.0f;  // w del eje al ver la cara de atras de la madera en reversa con el eje a 300 mm de la pared (gemelo, 21 corridas)
PARK_AJ float        PARK_GEOM_W_REV_KH          = -0.29f;  // mm de w por mm de altura del sonar sobre 300 (cono del ToF)
PARK_AJ int          PARK_GEOM_TOPE              = 200;     // tope de PWM de la busqueda en reversa
PARK_AJ float        PARK_GEOM_H_OBJ             = 340.0f;  // 12-08: 400 -> 340 = lo que deja M2 (28 cm): con 400 la reversa lo abria 2-4 cm a -5 grados (fake 224825-225539: base 279-320 -> SEP 309-341, arriba del tope y0). altura del eje (mm de la pared) que busca la reversa. 300 -> 400: con 300 la reversa larga (913/914/918/919, 0.7-0.9 m) acercaba el carro 10° hacia la pared y el ToF pasaba a 6-10 cm de la punta de la madera 2 (punta = pared - ~230); 400 se queda en ToF ~330 = ~10 cm
PARK_AJ float        PARK_GEOM_KH                = 0.15f;   // grados de nariz a la isla por mm de altura de mas, en reversa
PARK_AJ float        PARK_GEOM_TH_MAX            = 10.0f;
PARK_AJ float        PARK_M2_REV_TH_MAX          = 5.0f;    // reversa de la fase 42 tras M2: tope del rumbo para sostener la altura del ToF
PARK_AJ float        PARK_GEOM_WSTOP             = 268.0f;  // w de parada antes del plan (el escaneo directo arranca en ~285 tras el coast); 0 = formula de la reversa en S
PARK_AJ long         PARK_GEOM_BUSCA_MS          = 9000;   // con BUSCA_FIN 560 la parte lenta son ~460 mm a ~80 mm/s
PARK_AJ float        PARK_GEOM_BUSCA_FIN_MM      = 560.0f;  // sin ver la madera con el eje ya a esto detras de pka: a la U (carro 371 la vio en pka-471; 374 paro en pka-427 sin verla y se estaciono con el ancla)
PARK_AJ int          PARK_GEOM_PLAN_NORMAL       = 1;       // 1 = el plan de la fase 40 como en el escaneo directo (no el de la reversa en S)
PARK_AJ int          PARK_GEOM_ROJO              = 1;       // 1 = permite recuperar la banda exterior sin permiso verde (pge=0)
PARK_AJ int          PARK_GEOM_RESCATE           = 1;       // 1 = solo cuando el DIRECTO ya fallo lejos de la pared (ventana vencida), GEOM en vez de la U; sin pge
PARK_AJ int          PARK_GEOM_IDA               = 1;       // 2026-11-27 orillas384-390: cajon a la salida de la esquina, el DIRECTO no se arma antes de la madera de adelante; su bajada de ida ancla el GEOM (sin 41->42->41)
PARK_AJ float        PARK_GEOM_IDA_REL_MM        = -225.0f; // along - pka donde el sonar empieza a ver la madera de ida (real: -219..-243, 388 -158)
PARK_AJ float        PARK_GEOM_IDA_WIN_MM        = 75.0f;   // ventana -300..-150 (gemelo 11-27: bajadas a -310..-323 y -121 estacionaban un cajón antes)
float parkIdaBase = 0.0f; int parkIdaDrop = 0;
// La altura del ancla de ida sale de la base del sonar a velocidad de ruta: 396-398 erro -75..+70 mm
// contra el ToF al arrancar el plan (T1 y el arco salen de esa altura: fondo a 42-49 grados). 1 = la mide el ToF lateral al entrar a f40;
// 2 = tambien con el ancla de reversa (orillas400: hs 335 contra ToF 264, fondo a 51 y termino a tR 46).
PARK_AJ int   PARK_GEOM_IDA_TOF_H = 2;
PARK_AJ float PARK_GEOM_IDA_TH_MAX = 8.0f;   // grados: la ida no ancla girando (orillas399: el reflejo de la madera la giro 20 y hs salio 439)
bool parkIdaAncla = false;
PARK_AJ int          PARK_GEOM_SIN_U             = 1;       // 1 = si la reversa GEOM no halla la madera, ancla con el pka de la Pi y entra (GEOM->U salia ~1/10 en el carro)
PARK_AJ float        PARK_GEOM_SIN_U_OFS_MM      = -277.0f; // parkDetAlong = pka + esto (carro 366/367: el sonar ancló a pka-259 y pka-295; 368/369 con -168 quedó un cajón adelante)
PARK_AJ int          PARK_RESCATE_LENTO          = 1;       // 2026-11-27 orillas358: DIRECTO fallido antes de pka+DET -> sigue despacio en el carril (fase 41) en vez de volver a la ruta a 255 y frenar resbalando
PARK_AJ int          PARK_GEOM_ROJO_PWM          = 155;     // avance durante el acercamiento
PARK_AJ float        PARK_GEOM_FRENO_S           = 0.30f;   // s: la frenada recorre v*esto antes de arrancar la reversa (n1/s21: 651 mm/s -> ~190 mm)
PARK_AJ float        PARK_GEOM_DET_MM            = 40.0f;   // ROJO cerca: la reversa debe arrancar al menos en pka + esto (madera nominal pka-105, ±50); si no, la busqueda retrocede lejos de ella
bool                 parkGeomVeniaLejos          = false;
bool                 parkGeomModo                = false;
static bool          parkM2ReversaActiva         = false;
PARK_AJ int          PARK_PL_THLANE              = 1;       // 1 = theta del plan sale del rumbo del carril (tapete) en vez del rumbo de pared por sonar
PARK_AJ int          PARK_PL_ARC1_PWM           = 130;     // PWM del arco EXT del tramo 1 mientras th < 0.4*T1
PARK_AJ int          PARK_PL_RECTA_PWM           = 130;     // PWM de la recta lejos del final
PARK_AJ float        PARK_PL_RECTA_FRENA_MM      = 60.0f;   // a esta distancia del final de la recta vuelve a PARK_PL_PWM_REV
PARK_AJ int          PARK_PL_RECTA               = 1;       // 1 = tramo 1: reversa EXT hasta T1, luego RECTA a T1 hasta que el arco INT (radio RI) a T2 deje el eje a HEND (con 53 grados RI~85)
PARK_AJ float        PARK_PL_RI                  = 85.0f;  // radio efectivo del plan (batalla / tan(53°)); pendiente medir arcos de reversa N30
PARK_AJ float        PARK_PL_TA_MAX              = 92.0f;
PARK_AJ float        PARK_PL_T2_PISO             = 12.0f;
PARK_AJ float        PARK_PL_T1_POR_MM           = 0.10f;   // grados mas de theta1 por mm de altura de llegada sobre PARK_PL_H_NOM (orillas404/406: DIRECTO a h 221-250 con T1 45 quedaba adelantado y rozaba la madera; 405 a h 348 perfecto)
PARK_AJ float        PARK_PL_H_NOM               = 350.0f;
PARK_AJ float        PARK_PL_T3                  = 25.0f;
PARK_AJ float        PARK_PL_T4                  = 13.0f;
PARK_AJ float        PARK_PL_T5                  = 2.0f;
PARK_AJ float        PARK_PL_C_MM                = 84.0f;   // reversa recta a theta T2
PARK_AJ float        PARK_PL_EB_CM               = 3.0f;    // holgura de la esquina de la cola que corta cada tramo
PARK_AJ float        PARK_PL_EC_CM               = 3.0f;
PARK_AJ float        PARK_PL_ED_CM               = 1.5f;
PARK_AJ float        PARK_PL_D3_MM               = 45.0f;   // tope de distancia del tramo adelante
PARK_AJ int          PARK_PL_PWM_REV             = 100;   // 12-04: 84 (83 mm/s) -> 100 (~141 mm/s). 907 loseta: a 83 mm/s se pegaba, el arranque 88 lo lanzaba a 200-230, el corte a 0 lo frenaba: golpecitos cada ~0.3 s
PARK_AJ int          PARK_PL_PWM_FWD             = 80;
// Anti-atasco del plan: si en PARK_PL_ATASCO_MS el encoder no avanzó PARK_PL_ATASCO_MM, sube el PWM
// PARK_PL_ATASCO_PASO (hasta +PARK_PL_ATASCO_MAX); en cuanto se mueve vuelve al PWM normal. 2026-11-11:
// con la pila en 11.25 V la reversa a 92 con el volante a tope se quedaba parada (5 mm en 1 s) y el
// tramo terminaba por TIMEOUT con el carro a medio meter. 0 = apagado.
PARK_AJ int          PARK_PL_ATASCO_MS           = 250;
PARK_AJ float        PARK_PL_ATASCO_MM           = 4.0f;
PARK_AJ int          PARK_PL_ATASCO_PASO         = 20;
PARK_AJ int          PARK_PL_ATASCO_MAX          = 100;
PARK_AJ float        PARK_PL_CIEGO_MM            = 40.0f;   // zigzag adelante sin lectura del ToF frontal: tope del tramo (2026-11-23)
PARK_AJ int          PARK_PL_AVANCE_MS           = 900;     // tramo sin cambio de ángulo (BNO) ni encoder por esto -> se corta (2026-11-23)
PARK_AJ int          PARK_PL_PAUSA_MS            = 220;     // parado con el volante girando antes de cada tramo nuevo
PARK_AJ float        PARK_PL_PAUSA_MS_GRADO      = 1.7f;    // + ms por grado de volante que cambia (servo 600 grados/s del gemelo): de tope a tope (155) la pausa de 220 arrancaba con las ruedas a medio camino y cada tramo giraba de menos (baile 6-10 tramos, carro 371-379)
PARK_AJ int          PARK_PL_PAUSA_LAG_MS        = 100;     // margen estimado con el modelo del servo del gemelo
PARK_AJ int          PARK_PL_PAUSA_SOLAPE_MS     = 0;       // 12-09: 150 -> 0 (volante a tope y luego avanza). 002801 tramo 53: arrancaba 310 ms tras mandar 173->1 y los primeros ~20 mm giraba 1.4 grados (luego 3.4 en 6 mm): avanzaba sin girar y la nariz pego. Antes: el motor arranca esto antes de que termine la pausa del volante: el despegue (piso) tarda en mover el carro y se encima con el final del servo
unsigned long parkPlPausaMs = 0;  // se inicializa al entrar a cada tramo
PARK_AJ float        PARK_PL_Z1_MM               = 150.0f;  // 21.0 -> 150 2026-11-23: tope de seguridad; el tramo corta por ángulo (BNO) o ToF   // zigzag de la busqueda de trayectorias: adelante 14, atras 28, adelante 28, atras 14
PARK_AJ float        PARK_PL_Z2_MM               = 150.0f;  // 42.0 -> 150 2026-11-23: tope de seguridad; el tramo corta por ángulo (BNO) o ToF
PARK_AJ float        PARK_PL_Z3_MM               = 150.0f;  // 42.0 -> 150 2026-11-23: tope de seguridad; el tramo corta por ángulo (BNO) o ToF
PARK_AJ float        PARK_PL_Z4_MM               = 150.0f;  // 21.0 -> 150 2026-11-23: tope de seguridad; el tramo corta por ángulo (BNO) o ToF
PARK_AJ float        PARK_PL_TOK                 = 3.0f;    // theta final aceptable (grados)
PARK_AJ float        PARK_PL_DF_MM               = 150.0f;  // 30 -> 150 2026-11-23 (ver Z1)   // zigzag: largo de cada tramo adelante
PARK_AJ float        PARK_PL_DR_MM               = 150.0f;   // y atras
PARK_AJ float        PARK_PL_ATRAS_CM            = 2.0f;    // ToF trasero: corta la reversa del zigzag
PARK_AJ float        PARK_PL_ESQ_CM              = 1.5f;    // tramos 1-2: la esquina de la cola calculada con el ToF trasero
PARK_AJ int          PARK_PL_FRENTE_CM           = 3;   // 4 -> 3 2026-11-23       // sonar frontal: corta el avance del zigzag
PARK_AJ float        PARK_PL_FRENTE_LAG_S        = 0.25f;    // el corte FRENTE suma v*esto (mm/s*s): la reversa del carro real arranca a tirones y el sonar llega ~0.25 s tarde (orillas79: dF 2-3 cm, tocó la pared de enfrente)
PARK_AJ float        PARK_PL_COAST_VMIN          = 90.0f;    // mm/s: piso del tope de velocidad del tramo adelante del zigzag (v_max = (holgura-M)/LAG); abajo de esto se corta
PARK_AJ float        PARK_PL_FRENTE_LIBRE_CM     = 5.0f;   // zigzag adelante: con mas holgura frontal no corte HOLGURA/cierre huella
PARK_AJ bool         PARK_PL_ZZ_ANCLA             = false;  // reancla lateral en zigzag; sin probar en el gemelo (apagado igual que el SIL)
// Centrado final (2026-11-23, 3265): la reversa del zigzag corta en el ToF trasero (~3 cm) y el avance antes,
// por holgura de la pose; sin objetivo longitudinal quedaba tB 29 / tF 111 mm. Al cerrar, recto hasta dF ~ dB.
PARK_AJ int          PARK_PL_CENTRAR             = 1;
PARK_AJ float        PARK_PL_CENTRAR_TOL_CM      = 1.5f;   // |dF - dB - OFF| que ya cuenta como centrado
PARK_AJ float        PARK_PL_CENTRAR_OFF_CM      = 0.0f;   // dF - dB objetivo
PARK_AJ float        PARK_PL_CENTRAR_TH_MAX      = 12.0f;  // mas chueco, el tramo recto se mete de lado: no centra
PARK_AJ int          PARK_PL_CENTRAR_MS          = 2000;
PARK_AJ int          PARK_PL_ARRANQUE_PWM        = 78;       // PWM de salida minimo mientras el carro esta parado (<25 mm/s) en un tramo del plan: el lazo de velocidad integraba ~1 s (pw 36->72) hasta vencer la friccion estatica y luego daba tirón (orillas79); 0 = apagado
// Despegue aprendido (2026-11-23, g_w_park): cada tramo del plan arrancaba en PARK_PL_ARRANQUE_PWM y el anti-atasco tardaba
// ~0.3 s en subir hasta el PWM con el que el carro despega (gemelo motor real 11.5 V: ~147 con el volante a tope, ~107 recto).
// Se guarda FRAC x el PWM con el que despego el tramo anterior (volante a tope / recto, nunca baja) y el siguiente tramo en
// reversa arranca ahi, solo hasta que se mueve (no es piso de movimiento). Banco cen_seeds 96: 95/96 igual que main, -0.33 s.
// Probado y descartado: tambien en los tramos de adelante (cortos, pegados a la madera de enfrente: 2 choques con el cajon),
// tope 140 (la reversa INT corta antes por holgura y queda afuera), y rampa propia desde el aprendido (13 choques).
PARK_AJ float        PARK_PL_DESPEGUE_FRAC       = 0.85f;   // 0 = apagado (como antes)
PARK_AJ int          PARK_PL_DESPEGUE_MAX        = 125;
PARK_AJ bool         PARK_PL_DESPEGUE_FWD        = true;    // true = tambien los tramos hacia adelante (12-04: real 903 fase 53 tardo 0.6 s en despegar; el descarte de arriba fue en el gemelo)
PARK_AJ int          PARK_PL_DESPEGUE_FWD_MM     = 100;     // adelante solo con ToF de enfrente fresco y > esto (nunca el tiron pegado a la madera)
// Piso en movimiento (2026-11-23, 4532): fuera del arranque el lazo bajaba la salida a 36-55 (por debajo de lo que
// sostiene la friccion cinetica), el carro se volvia a pegar y el anti-atasco lo despegaba: tramos a 25-40 mm/s,
// fase 40 en 10 s. Medido en las corridas reales (11.5 V): volante a tope 80-99 PWM -> ~75 mm/s sin pegarse,
// recto 60-79 -> ~100 mm/s. Se interpola por el giro del volante y solo actua debajo del 90 % de la velocidad
// pedida (vMando del PWM del tramo): no pasa de lo que el plan ya pide. 0 = apagado.
PARK_AJ int          PARK_PL_PISO_RECTO          = 72;
PARK_AJ int          PARK_PL_PISO_LOCK           = 88;
PARK_AJ float        PARK_PL_PISO_VMAX           = 130.0f;  // 12-04: 80 -> 130 (con REV 100 el piso sostiene la marcha en vez de dejarla pegarse; el real ya pulsaba a 200+)   // mm/s: arriba de esto el piso no empuja (gemelo: a 120 mm/s el avance del zigzag tocaba la madera)
const int            PARK_PL_LEGS                = 8;
const bool           PARK_PL_ZZ                  = true;   // tras el tramo 2 solo zigzag (sin recta ni tramos 4-6)
// ══ PARK_SIMPLE (2026-11-28): parking por geometria medida, fases 50-59 ═══════════════════════════════
// Dos medidas y nada de pose/mapa: (1) el ToF lateral ve el BORDE DE SALIDA de la madera 2 (la lectura brinca
// de la punta de la madera a la pared) y el encoder cuenta desde ahi; (2) ese mismo ToF, ya sobre la pared,
// da el hueco carro-pared. Con el hueco sale de la tabla cuanto mas avanzar (eje trasero pasado la madera 2).
// Luego: 50 reversa EXT hasta T1 -> 51 reversa recta hasta que el ToF trasero lea RECTA_TB -> 52 reversa INT
// hasta T2 o el ToF trasero pegado -> 53.. adelante/atras alternando hasta |theta| <= TOK. Adelante solo corta
// por theta, por una lectura REAL y fresca del ToF frontal <= FRENTE o por el tope de mm (una lectura invalida
// o lejana = todavia no llego a la madera, sigue). Atras corta por theta o por ToF trasero <= ATRAS.
// Tabla de scripts/parking_geo/tabla.py (carro 176x125, cajon 264x200, R reversa 165/200, adelante 160).
// Si no ve la madera en el ToF lateral, cae al camino de siempre (fase 1 -> fase 40). PARK_SIMPLE = 0 apaga todo.
PARK_AJ int   PARK_SIMPLE            = 0;   // 0 = fase 1 de siempre (carrera intacta); el guiado usa 50-59 sin este disparo
PARK_AJ int   PARK_S_INT             = 1;      // 1 = tras la recta, arco INT en reversa (sim: tolera +15 grados de mas); 0 = directo a adelante (reversa, ToF trasero, adelante)
PARK_AJ float PARK_S_T1              = 63.0f;  // orillas445 a mano: 63 (era 55 del sim)
//  // angulo de entrada (grados de nariz hacia la isla)
PARK_AJ float PARK_S_T1_ANT_S        = 0.20f;  // pasa a recto antes: theta + tasa*esto >= T1 (orillas438: el servo siguio 32->45)
PARK_AJ float PARK_S_RECTA_TB_MM     = 110.0f; // orillas445: 110
PARK_AJ float PARK_S_ATRAS_K         = 0.5f;   // mm por grado: inclinado la esquina toca antes (455: toco a 35 grados con tB 38)
// 2026-12-05 orillas991 (y 989): la 52 acabó a ~30° con tB 24-27 y la esquina de la cola tocó la madera de atrás: el corte de arriba
// no ve lo que avanza en la latencia (~200 mm/s) ni la esquina (6.3 cm*sin). true = también corta con parkColaEsqMm (lo del zigzag PL).
const bool    PARK_S_ATRAS_ESQ       = true;
PARK_AJ int   PARK_S_QUIETO_MS       = 400;    // tramo sin giro del BNO (a tope) o sin encoder (recto) -> contacto, se corta
// // ToF trasero que corta la recta (sim: 100 da la ventana mas ancha de 22 a 30 cm)
PARK_AJ float PARK_S_RECTA_MAX_MM    = 380.0f; // tope de la recta si el ToF trasero no lee
PARK_AJ float PARK_S_T2              = 28.0f;  // orillas445: INT hasta ~26-30
//  // fin del arco INT
PARK_AJ float PARK_S_ATRAS_MM        = 30.0f;  // orillas445: ~31 al final
//  // ToF trasero: corta cualquier reversa de acomodo
PARK_AJ float PARK_S_FRENTE_MM       = 40.0f;  // orillas445: adelante hasta tF ~28-54
//  // ToF frontal (lectura real y fresca): corta el avance
PARK_AJ float PARK_S_FRENTE_LAG_S    = 0.30f;  // + v*esto al corte del frente (inercia). 12-08: 0.15 -> 0.30: 1047 cortó a tF 62 con 173 mm/s y pegó (tF 0); 1031/1033/1035/1038/1051 quedaron a 1-9 mm. Con 0.30 cortan 15-30 mm antes (replay: >= 14 mm), 2-9 grados más chueco al corte (lo arregla el tramo siguiente)
PARK_AJ float PARK_S_AVANCE_MAX_MM   = 140.0f; // tope de un tramo adelante
PARK_AJ float PARK_S_REV_MAX_MM      = 140.0f; // tope de un tramo atras de acomodo
PARK_AJ float PARK_S2_TB_FIN         = 48.0f;  // 52/2 sigue tras el tope hasta tB ~48: rapidas (602/605/613/624) acaban 52/2 con tB 43-56; con 74-88 (606-611) 53/3 pega FRENTE y acomodo tarda 2.4-3.6 s
PARK_AJ float PARK_S2_EXTRA_MAX_MM   = 60.0f;  // tope extra; si patina el ToF no baja y corta tras (tb-48)/0.75 mm
PARK_AJ float PARK_S_FRENTE_TB_MM     = 80.0f;  // tramo adelante del acomodo sin ToF frontal: corta con el trasero a esto (x cos th)
PARK_AJ float PARK_S_TOK             = 2.0f;   // |theta| final
PARK_AJ float PARK_SKIP_TOL_DEG      = 0.0f;   // 0 desactiva el corte de tramos 55+
PARK_AJ float PARK_SKIP_MIN_MM       = 0.0f;   // 0 desactiva el corte de tramos 55+

// Prediccion del arco al umbral TH sin adelanto por tasa. Radio efectivo conservador.
bool parkSOmitirTramo(int tramo, float errorDeg) {
  if (tramo < 5 || PARK_SKIP_TOL_DEG <= 0.0f || PARK_SKIP_MIN_MM <= 0.0f) return false;
  const float radioMm = 200.0f;
  const float arcoMm = radioMm * DEG_TO_RAD * max(0.0f, errorDeg - PARK_S_TOK * 0.5f);
  return errorDeg <= PARK_SKIP_TOL_DEG && arcoMm < PARK_SKIP_MIN_MM;
}

// 506/508/509: el tramo del acomodo cortaba en 0-1 grados y al frenar (~0.3 s, el volante tarda en volver) seguia
// girando 2.6/7.2/5.1 grados (rate 29/40/46 grados/s). Corta antes: |th| <= TOK/2 + rate*LAG (solo si th va hacia 0).
// 12-09: lag efectivo medido 0.15 (968-1045) / 0.22 s (casa), pasada med 3.3 / 9.8 grados -> 0.20 y tope 14.
PARK_AJ float PARK_S_TH_LAG_S        = 0.20f;
PARK_AJ float PARK_S_TH_LAG_MAX      = 14.0f;
PARK_AJ int   PARK_S_ARRANQUE_SIN_LAG_MS = 150;
PARK_AJ float PARK_S_V_LAG_MAX         = 120.0f; // acomodo: v maxima creible para el margen (real 60-110; el encoder marca 140-270 al arrancar)   // acomodo: margen por velocidad apagado al arrancar el tramo (pico falso del encoder)
PARK_AJ int   PARK_S_LEGS            = 6;      // tramos de acomodo maximos
PARK_AJ float PARK_S_TOF_EJE_MM      = 110.6f; // ToF lateral delante del eje trasero
PARK_AJ float PARK_S_TOF_LAT_OFS_MM  = 27.3f;  // ToF lateral metido desde el costado (62.5 - 35.2): hueco = lectura - esto
PARK_AJ float PARK_S_BORDE_OFS_MM    = 0.0f;   // calibracion del cono: + = el borde se detecta tarde (avanza menos)
PARK_AJ float PARK_S_TABLA_MM        = 160.0f; // lectura <= esto = punta de madera (la pared lee >= 240)
PARK_AJ float PARK_S_SUBIDA_MM       = 90.0f;  // brinco minimo para el borde de salida
PARK_AJ float PARK_S_BUSCA_MM        = 120.0f; // sin borde tras esto desde el poste 2: lo supone en poste2 + SUPONE
PARK_AJ float PARK_S_SUPONE_MM       = 40.0f;
PARK_AJ float PARK_S_COAST_A         = 2700.0f; // mm/s2 de coast medido: corta antes para parar en el punto
PARK_AJ float PARK_R_XS_COAST_A      = 770.0f;  // replay tramo 0 con encVel (va atrasado acelerando): 918-922 rodaban 36-44 mm tras XS; con el volante al centro (923-925) el corte predijo 19-22 y rodo 30-38
PARK_AJ float PARK_R_Y0_TB_EXTRA_MM  = 100.0f;  // con ToF trasero sano la recta 70/2 corta por ToF (X MIN); el Y0 por odometria queda de seguro +100. 923/925: Y0 cortaba con tB 215/256 (925: odom 131 vs ToF 67, patina) -> R final 110/146; lento 898-905 cortaba X MIN tB 159-167, R final 80-102
PARK_AJ float PARK_R_GIRO_V_MAX      = 80.0f;   // pausa entre tramos: volante al centro mientras rueda contra el tramo nuevo a mas de esto (922: a tope rodando 39 mm giro -6.6 al reves y derrapo)
PARK_AJ float PARK_R_T1_LEAD_S       = 0.155f;  // T1 corta con el rumbo predicho: tras el corte sigue girando giro*0.155 s (898-922: 0.10-0.18 s)
PARK_AJ float PARK_R_T1_PASADO_DEG   = 4.8f;    // lo que se pasaba T1 a ~35 grados/s (898-905, PWM_REV 84): ya esta en la calibracion del replay
// hueco carro-pared (mm) -> eje trasero pasado la cara de afuera de la madera 2 (mm): centro de la ventana del sim con T1 55 y RECTA_TB 100
const float PARK_S_TAB_H[] = {220, 230, 245, 260, 275, 290, 305};
const float PARK_S_TAB_E[] = {  2,   5,  17,  33,  42,  65,  70};
const int   PARK_S_TAB_N   = 7;
float parkSTablaE(float h) {
  if (h <= PARK_S_TAB_H[0]) return PARK_S_TAB_E[0];
  for (int i = 1; i < PARK_S_TAB_N; i++)
    if (h <= PARK_S_TAB_H[i]) return PARK_S_TAB_E[i-1] + (PARK_S_TAB_E[i] - PARK_S_TAB_E[i-1]) * (h - PARK_S_TAB_H[i-1]) / (PARK_S_TAB_H[i] - PARK_S_TAB_H[i-1]);
  return PARK_S_TAB_E[PARK_S_TAB_N-1];
}
// estado del disparo (fase 1) y de la maniobra (50-59); resetParkScan los limpia
bool  parkSFallback = false, parkSTabla = false, parkSBorde = false, parkSDisparo = false, parkSMov = false;
float parkSOdP2 = 0, parkSOdBorde = 0, parkSMin = 1e9f, parkSH = -1, parkSHsum = 0, parkSObj = 0, parkSOd0 = 0, parkSThPrev = 0;
int   parkSHn = 0, parkSLeg = 0, parkSDir = 0, parkSSrv = 0;
unsigned long parkSTofMs = 0, parkSPausa = 0, parkSThMs = 0;
#if FOX_TOF && !defined(FOX_SIL)
extern unsigned long tofUltimoMs[];   // definido abajo; setMotorTope lo usa para el despegue adelante
#define PARK_S_TOFT(i) tofUltimoMs[i]
#else
#define PARK_S_TOFT(i) millis()
#endif
// ══ PARK_TEST_GUIADO (2026-11-28): medir el parking a mano ══════════════════════════════════════════
// Al dar GO el carro sigue la pared exterior (el lado con el ToF lateral mas cercano) a PARK_G_PARED_MM,
// sin ruta ni mapa: madera 1 -> hueco -> madera 2 y SE PARA al ver la madera 2 (fase 60 -> 61). En la
// fase 61 el motor queda suelto (lo empujan con la mano) y el volante obedece al USB Serial:
//   i = tope izquierda · d = tope derecha · c = centro · m = marca · z = cero de odometria y angulo
// Cada PARK_G_LOG_MS imprime "G,ms,fase,sub,od_mm,yaw_deg,servo,tL,tR,tB,tF,v" (yaw + = izquierda,
// relativo al rumbo de la recta). Logger/mando en la PC: scripts/parking_geo/guiado.py. false = carrera normal.
const bool    PARK_TEST_GUIADO = false;
// PARK_TEST_FINAL (12-08): parking de carrera sin pista. Al GO arranca como recien salido de la esquina 12 (U pendiente);
// la Pi falsa (pure_pursuit/fake_final.py) le da la ruta de la ultima recta, la pose y el pka. Con PARK_TEST_GUIADO = false.
const bool    PARK_TEST_FINAL = false;
#ifndef FOX_GIT
#define FOX_GIT "nogit"
#endif
// PARK_TEST_REVERSA (12-08): con PARK_TEST_GUIADO = true la prueba copia la carrera: pasa la madera 2 hacia adelante,
// se para, la busca EN REVERSA (fase 63, mismo criterio que la fase 42: 2 lecturas <= pared - PARK_G_BAJADA_MM a
// PARK_GEOM_BUSCA_PWM) y arranca el replay 70 como la carrera (cara de afuera, PARK_G_REV_EDGE_MM). Asi entran el
// cambio de sentido (juego del engrane) y la latencia de la deteccion en reversa. false = la prueba vieja (replay al
// ver la madera 2 yendo adelante, sin reversa). En carrera no hace nada.
const bool    PARK_TEST_REVERSA = true;
PARK_AJ float PARK_TEST_REV_PASA_MM = 280.0f;   // tras ver la madera 2 (ida) avanza esto y para: en carrera (1041/1045) la reversa arranca ~29 cm antes de ver la madera
const bool    PARK_FINAL_GUIADO = true;   // carrera: tras ver la 2a madera del cajon (frente, retorno o media vuelta) entra el replay de Erick (fase 70)
bool parkGSesion = false;   // guiado activo (test o carrera): cambia PL, T2 y el final de 50-59
bool parkGHook   = false;   // escaneo armado: el 2o poste (madera 2) arranca el replay 70
// PARK_TEST_COMO_1045 (12-08): la prueba copia la ultima recta de orillas1045 (carrera, CCW, la llanta pego atras):
// pared a PARK_TEST_1045_PARED_MM (1045: base 345, SEP 329) y la reversa de busqueda con la nariz PARK_TEST_1045_RUMBO_DEG
// hacia la pared (1045: -2.9 grados al ver la madera 2). Solo prueba (PARK_TEST_GUIADO); la carrera no cambia.
const bool    PARK_TEST_COMO_1045 = true;
const float   PARK_TEST_1045_PARED_MM = 345.0f;
const float   PARK_TEST_1045_RUMBO_DEG = 3.0f;
PARK_AJ float PARK_G_PARED_MM  = 300.0f;  // usuario 11-28: 330 casi pega atras (471 reverseo a 380 por el rumbo en el hueco)
//  // lectura del ToF lateral a seguir (hueco 26 cm + 27.3 del montaje)
PARK_AJ int   PARK_G_PWM       = 95;
PARK_AJ float PARK_G_KP        = 0.15f;   // grados de rumbo por mm de error a la pared (482: con 0.05 cerraba ~1/2 del error en 700 mm y se quedo en 265 con meta 300)
PARK_AJ float PARK_G_ANG_MAX   = 10.0f;
PARK_AJ float PARK_G_TABLA_MM  = 160.0f;  // lectura <= esto = punta de madera
PARK_AJ float PARK_G_MAX_MM    = 3000.0f; // tope del escaneo sin ver las dos maderas
PARK_AJ int   PARK_G_LOG_MS    = 40;
PARK_AJ int   PARK_G_AUTO      = 2;       // 2 = REPLAY de orillas445 por encoder (fase 70); 1 = maniobra por sensores (fases 50-59); 0 = se para y espera el volante a mano
PARK_AJ bool  PARK_G_GEOM_CW_PLAN = false; // CW: usar el ancla geométrica tras detectar la madera en reversa
PARK_AJ bool  PARK_R_T0_RUMBO = true;     // replay en carrera: el tramo 0 sostiene el rumbo de referencia en vez de volante al centro
PARK_AJ bool  PARK_G_REF_CARRIL = true;   // replay en carrera: rumbo de referencia = carril (0), no el rumbo al ver la madera 2
PARK_AJ float PARK_G_REV_EDGE_MM = 20.0f;  // GEOM: la madera 2 vista en reversa es su cara de afuera; el borde del replay (cara del cajon) esta ~grosor atras
PARK_AJ float PARK_G_E_MM      = -10.0f;  // eje trasero respecto a la cara de afuera de la madera 2 al empezar la reversa (orillas445: ~ -1 cm)
float parkGOdBorde = 0;
PARK_AJ float PARK_R_ESCALA    = 1.0f;    // REPLAY: multiplica los mm de cada tramo
PARK_AJ float PARK_R_SEGURO_MM = 25.0f;   // REPLAY: corta el tramo si el ToF de ese lado lee esto o menos
PARK_AJ float PARK_R_RECTA_MAX_MM = 230.0f;  // reversa recta: corta por ToF trasero <= PARK_S_RECTA_TB_MM; esto es el tope (445: 140 mm)
// 11-30 (591/597/599-601): tramos 70/1 y 70/2 iban a 83-88 mm/s con ToF >=121 lateral y >=146 atras; frenan en 3-5 mm.
// Rapido solo lejos del corte; el corte sigue a la velocidad de hoy (mismo frenado medido).
// Ronda 2 (orillas602 con PWM 100): corte igual (T1 59.1, Y0 a 1 mm, frenado 4.3/3.6 mm), pero el lazo solo baja
// ~160 mm/s2 (149->97 en 39 mm) y en 70/1 el ToF trasero no tiene eco los primeros 66-92 mm (6/6 corridas, 1a lectura 412-896).
const int   PARK_R_PWM_LIBRE       = 120;    // mando en lazo cerrado (vMando REV: 3.61*(120-61) = 213 mm/s)
// 12-08 noche: el tramo 0 (avanzar hasta que el eje trasero quede en el poste) arrancaba adelante en el instante en que veia
// la madera 2 en reversa (aun rodando a ~250 mm/s hacia atras, el juego del engrane se come 20-40 mm de encoder) e iba a
// 250-315 mm/s al corte XS (rodaba 25-35 mm que el encoder no ve). true = se para del todo (|v| <= PARK_R_T0_V_PARADO
// por PARK_R_T0_QUIETO_MS) y avanza lento y parejo a PARK_R_T0_PWM hasta XS (sin PARK_R_T0_LIBRE).
PARK_AJ bool  PARK_R_T0_PARADO     = true;
PARK_AJ float PARK_R_T0_V_PARADO   = 8.0f;    // mm/s
PARK_AJ int   PARK_R_T0_QUIETO_MS  = 150;     // sugerencia para prueba aparte: 60-80 ms
PARK_AJ int   PARK_R_T0_PWM        = 85;      // mando en lazo (~90 mm/s recto)
PARK_AJ int   PARK_R_T0_PWM_LEJOS  = 0;       // 0 conserva el PWM fijo del T0 parado
PARK_AJ float PARK_R_T0_LENTO_MM   = 30.0f;   // distancia al corte para volver al PWM normal
PARK_AJ bool PARK_R_T0_LIBRE      = true;   // 12-04: tramo 0 (adelante, recto) tambien a PARK_R_PWM_LIBRE con frenado al corte XS (852-903: 135 mm en ~1 s a PARK_G_PWM)
const int   PARK_R_PWM_LIBRE_T1    = 100;    // 70/1 a tope: 141 mm/s = lo que iba en 605-615 (121-143); a 213 patina con pila llena (618-620)
const float PARK_LIBRE_DECEL       = 700.0f; // mm/s2 para la zona de frenado; real sin motor: ~820 desde 200, ~1100 desde 90
const float PARK_LIBRE_MARGEN_MM   = 15.0f;  // + a la zona: llega a la rapidez de hoy antes del corte
const float PARK_LIBRE_LAT_S       = 0.06f;  // ciclo PL ~40 ms + latencia del BNO/encoder
const int   PARK_R_RECTA_TB_LIBRE  = 180;    // 70/2: eco trasero fresco >= esto (guard 100)
const float PARK_R_T1_DEG_MM       = 0.34f;  // 70/1 real: grados de yaw por mm a tope (40->80 mm)
const float PARK_S2_TB_POR_MM      = 0.75f;  // 52/2 real: el ToF trasero baja ~0.75 mm por mm (145->47 en 140)
const float PARK_S2_TH_POR_MM      = 0.33f;  // 52/2 real: grados por mm (46 en 140)
// 12-08: la zona de frenado del 52 (parkMandoLibre) solo veia los cortes MM/ATRAS-recto/T2, pero el 52 corta por la
// esquina (parkColaEsqMm): en 30 parkings (1030-1063) frenaba 1 ciclo antes del corte y cortaba a 174-256 mm/s; despues
// rodaba 37-68 mm mas y giraba 16-23 grados sin control (ahi la nariz pasa a 0-9 mm de la madera 2 en 11 de 30).
// true = la zona tambien cuenta la distancia al corte de la esquina: llega al corte a la base (PARK_PL_PWM_REV ~141 mm/s).
// 12-08 noche: APAGADO. Probado en casa 1064-1072: el 52 rueda menos pero acaba 5-15 grados mas chueco -> 4-7 tramos
// (antes 3-5) y en CW el 53 arranca a 36-46 grados: el ToF de enfrente no ve la madera 2 (FRENTE tB) y se pasa (1069 agotados).
PARK_AJ bool  PARK_S2_ZONA_ESQ       = false;
int parkMandoLibre(int base, float rem, int dir, int tramo);
PARK_AJ float PARK_R_T0_RODADA_MM = -10.0f;  // tramo 0 = 139 + 10 mm (antes 139 - 10). 473-488: la reversa contraria arranca 36-47 mm atras y queda a 20-30 grados; las buenas (476/481/486) arrancaron 10-35 mm atras
PARK_AJ float PARK_R_T1_ANT_DEG = 2.0f;    // tramo 1 (rev a tope hacia la pared) corta a PARK_S_T1 - esto por BNO
PARK_AJ float PARK_R_T1_MAX_MM  = 330.0f;  // tope del tramo 1 (700 loseta: 230 mm solo giró 41° por patinaje; que corte el BNO, ToF ATRAS protege)
PARK_AJ float PARK_R_RECTA_TB_MM = 170.0f;  // reversa recta hasta ToF trasero (inclinado ~65-70 apunta a la pared de AFUERA): 472 a 109 quedo tan hondo que al girar a la izq la llanta pego con la pared de afuera; 447 corto a 177 y fue la mejor
// Separacion de la pared exterior al reversear (ToF lateral despues de la madera 2) -> compensacion.
// 472-481: buena zona tR 276-325; 347-371 queda atras y roza enfrente; ~400 pega atras; ~260 pega afuera.
PARK_AJ float PARK_R_SEP_LEJOS_MM = 310.0f;  // arriba de esto: avanzar mas antes de reversear
PARK_AJ float PARK_R_K_LEJOS      = 0.5f;    // mm de avance extra por mm de separacion de mas (~1/tan 61)
PARK_AJ float PARK_R_EXTRA_MAX_MM = 80.0f;
PARK_AJ float PARK_R_SEP_CERCA_MM = 250.0f;  // (con la recta por profundidad, solo para muy pegado)  // abajo de esto: girar menos en el tramo 1
PARK_AJ float PARK_R_T1_POR_CM    = 2.0f;    // grados menos por cm de separacion de menos
PARK_AJ float PARK_R_T1_MIN_DEG   = 40.0f;
// La reversa contraria endereza 0.34 grados/mm (499-505) y corta por ToF trasero a ~150-160 mm: termina en
// (angulo al iniciarla) - 0.34*mm. La recta se tuerce mas entre mas larga (55 mm -> +4.6..6.3, 90-138 -> +7.3..7.9):
// 503-505 (recta 90-138) llegaban a 68 grados y quedaban a 14-18 (acomodo termina pegado enfrente); 501/502 a 66 -> 9-12.
// El tramo 1 corta en TH0_OBJ - deriva esperada de la recta (deriva = A + K*mm, tope MAX).
// 12-09: 66 -> 72 y T1 hasta 66. CW de competencia (972-999) acababa la recta en y 205-245 y la contravuelta llegaba a 15-28 grados;
// CCW (983/992/995 y casa) en y 150-220 y llegaba a la madera 1 a 40-55 (rueda trasera, luego nariz). Mas inclinado = mas hondo con menos x.
PARK_AJ float PARK_R_TH0_OBJ_DEG  = 72.0f;
PARK_AJ float PARK_R_T1_MAX_DEG   = 66.0f;   // tope del T1 del replay (era PARK_S_T1 - PARK_R_T1_ANT_DEG = 61)
PARK_AJ float PARK_R_DERIVA_A     = 3.0f;
PARK_AJ float PARK_R_DERIVA_K     = 0.05f;   // grados por mm de recta
PARK_AJ float PARK_R_DERIVA_MAX   = 8.0f;
PARK_AJ float PARK_R_RECTA_DY_MM  = 0.91f;   // dy por mm de la recta (~66 grados)
float parkRSep = -1.0f, parkRT1 = 61.0f, parkRExtra0 = 0.0f;
// Piso del SEP con la pared de la reversa M2 (ToF, mm): buenas 898-908 base-SEP 20-34; 910/911 (llego 7-9 cm mas lejos) 118/144:
// el tramo 0 corta justo tras la madera y el EMA aun trae la madera -> y0 al minimo y quedo 135-150 mm afuera. 0 = apagado.
PARK_AJ float PARK_R_SEP_BASE_MARGEN = 50.0f;
float parkRSepBase = -1.0f;
// Pose por encoder + BNO desde la bajada de la madera 2: x a lo largo (+ adelante), y hacia la isla (+).
// La reversa recta corta en x <= PARK_R_X0_MM: el corte por ToF trasero (170) dejaba siempre x0 ~ -35..-47 (473-498)
// y la reversa contraria se quedaba a 20-30 grados; las buenas arrancaron en x0 -10..-26 (476/486).
PARK_AJ float PARK_R_X0_MM       = -18.0f;   // 12-08 noche: de vuelta a -18 para probar. Antes: 12-08: -18 -> -8 (avanza 1 cm mas antes de meterse: 1039/1045 rozaron la madera de atras con la llanta; la esquina de enfrente tenia 3.5-10 cm a la madera 2). x donde debe empezar la reversa contraria (499-502 en -18: termino a 9-17 grados)
// Profundidad: la recta corta en y <= -(sep - PARK_R_D_MM). 499-502 con x0 fijo quedaban siempre en y0 ~ -140 y el hueco final
// a la pared seguia a la separacion (sep 290 -> tR final 51 y rozo afuera; 329 -> 121, quedo afuera). tR_final ~ sep - |y0| - 80.
PARK_AJ float PARK_R_D_MM        = 150.0f;   // -> tR final ~70
PARK_AJ float PARK_R_Y0_MIN_MM   = 110.0f;   // |y0| minimo y maximo
PARK_AJ float PARK_R_Y0_MAX_MM   = 170.0f;   // 916: y0 190 (SEP 340), recta acabo en y -195 x 25 y la contravuelta pego el costado con la madera 2 (tR 3, SIN AVANCE); la mas honda buena: 915 y -169
// Para que x0 caiga en PARK_R_X0_MM con esa profundidad, el tramo 0 termina en x_s = X0 + DX_EXT + K_RECTA*(|y0| - DY_EXT):
PARK_AJ float PARK_R_DX_EXT_MM   = 140.0f;   // 499-502: el tramo 1 (rev a tope a 61) mueve x -138..-143, y -73..-91
PARK_AJ float PARK_R_DY_EXT_MM   = 84.0f;
PARK_AJ float PARK_R_K_RECTA     = 0.45f;    // recta a ~67 grados: dx/dy medido 0.44-0.45
PARK_AJ float PARK_R_XS_DEF_MM   = 150.0f;   // si no midio la separacion
PARK_AJ float PARK_R_X_MIN_MM    = -45.0f;   // seguro: la recta nunca deja x mas atras que esto
PARK_AJ float PARK_R_X_MIN_TB    = 165.0f;   // 12-09: 190 no adelanto nada (001957 x -40 igual) y quedo menos hondo (y -151): inclinado el ToF trasero ve la pared, no la madera 1. X MIN con eco trasero: las buenas 605-615 acaban 70/2 con ToF 161-179
PARK_AJ float PARK_R_X_MIN_TB_PIZQ = 165.0f; // 12-09: 145->165 (1114/1115 CW: recta cortaba con tB 137-139, la contravuelta arrancaba pegada y giraba 8-12 vs 21-30 en CCW; con TH0 72 el T1 de CW ya acaba en x 8-21 como CCW). Antes: igual con la pared a la izquierda (CW): el T1 acaba 2-4 cm mas adelante (pose x 58-72 vs 0-45 en CCW) y la contravuelta paso a 34-49 mm de la madera 2 (820/821; CCW 61-107)
float parkRY0 = 140.0f, parkRXs = 150.0f;
PARK_AJ float PARK_R_RECTA_TB_SEG = 100.0f;   // seguro: la recta corta igual si el ToF trasero baja a esto (472 a 109 pego afuera)
float parkPX = 0.0f, parkPY = 0.0f, parkPOd = 0.0f;
int   parkRSepN = 0; unsigned long parkRSepMs = 0;
PARK_AJ int   PARK_R_TRAMOS_ENC = 3;      // tramos del replay por encoder (adelante, rev hacia pared, rev recta); el resto por BNO + ToF
PARK_AJ float PARK_R_T2        = 3.0f;    // en el guiado la reversa INT sigue hasta el ToF trasero (o casi paralelo); orillas446 paro a 52 grados con 139 mm libres
int   parkRLeg = 0; bool parkRMov = false; float parkROd0 = 0;
int   parkGSub = 0, parkGSrv = 0, parkGMarca = 0;
float parkGOd0 = 0, parkGOdB1 = 0, parkGRef = 0, parkGErr = 0, parkGRumbo = 0;
float parkGPared = -1.0f;   // lectura de pared reciente (EMA, solo pared limpia): las maderas se detectan RELATIVAS a esto
float parkGBuf[15]; int parkGBufN = 0, parkGCnt = 0;   // escaneo de carrera: lecturas de pared (la pared = su mediana), lecturas seguidas
float parkGAncOd = 0.0f, parkGAncAng = 0.0f; bool parkGQuieto = false;
// Carrera: desde la salida de la esquina 12 el ToF lateral busca las maderas con la ruta al volante (la ruta respeta las senales) y en la
// madera 2 entra el replay de Erick (fase 70), como la prueba suelta. orillas522/524: el GEOM (44 -> reversa 42) tomaba la madera 1 por la 2.
PARK_AJ int   PARK_CT_ON        = 1;
PARK_AJ float PARK_CT_ANG_DEG   = 8.0f;     // |rumbo - carril| para contar lecturas antes de la madera 1 (despues el triple: 515/520 iban a 16-18 en el hueco)
PARK_AJ float PARK_CT_M2_REL    = -120.0f;  // along - pka del eje trasero cuando el ToF ve la madera 2 (orillas515/516/520/524: -105..-128)
// Fase 0 (tras la U o DIRECTO de respaldo): rumbo asentado = <= PARK_GT_ANG_DEG de cambio en cada tramo de PARK_GT_PASO_MM.
PARK_AJ float PARK_GT_PASO_MM = 50.0f;
PARK_AJ float PARK_GT_ANG_DEG = 6.0f;
float parkGI = 0.0f;        // integral del rumbo (servo): 461 se quedo +2.5 grados con P solo (servo 70 = recto real)
PARK_AJ int   PARK_UNA_PASADA = 1;                  // experimental: fase 45 -> replay, sin escaneo 42
PARK_AJ float PARK_UNA_ECO_WIN_MM = 135.0f;          // ventana del eco proyectado respecto a pka
PARK_AJ float PARK_UNA_BAJADA_MM = 70.0f;            // dos muestras dentro de la ventana
PARK_AJ float PARK_UNA_BAJADA_FUERTE_MM = 130.0f;   // una muestra, seguida de pared limpia
PARK_AJ float PARK_UNA_YAW_MAX_DEG = 25.0f;          // para medir el eco
PARK_AJ float PARK_UNA_ENTREGA_YAW_DEG = 12.0f;      // para iniciar el replay
PARK_AJ float PARK_UNA_BORDE_MAX_MM = 100.0f;        // recorrido máximo entre bajada y pared limpia
PARK_AJ float PARK_G_BAJADA_MM = 100.0f;  // madera = lectura <= pared - esto (461: madera 2 en 176 con pared 370; el 160 fijo no la vio)
PARK_AJ float PARK_G_SUBIDA_MM = 50.0f;   // fin de madera (hueco) = lectura >= pared - esto
float parkGMediana() {
  float t[15]; int n = parkGBufN;
  for (int i = 0; i < n; i++) { float v = parkGBuf[i]; int j = i; while (j > 0 && t[j - 1] > v) { t[j] = t[j - 1]; j--; } t[j] = v; }
  return t[n / 2];
}
#include <stdarg.h>
void parkPEvf(const char *fmt, ...);   // PEV con motivo formateado (definido junto a parkPEv)
// Maderas por el ToF lateral (criterio de la fase 60), una lectura nueva por llamada: cada cambio pide 2 lecturas seguidas y rumbo paralelo;
// girando no cuenta ni alimenta la pared (orillas521: la madera 1 falsa 414->206 llego girando -11 grados a la salida de la esquina 12).
// rel = along - pka: una primera bajada cerca de la madera 2 de la Pi ES la madera 2 (ya paralelo dentro del hueco, 524). paredRef = pared
// por pose para la primera lectura (una madera no se vuelve la pared). NAN = sin pose. err = rumbo vs carril (solo log). true = madera 2.
// Margen longitudinal del eco respecto a la segunda madera al recuperar sin M1.
PARK_AJ float PARK_CT_M2_ECO_ANTES_MM = 145.0f;
// Busqueda M2 en reversa (fase 42): orillas565/566 la madera 2 real caia ~170-200 mm detras de rutaPka; con 145/300 se paraba encima de ella.
PARK_AJ float PARK_M2_REV_ECO_ANTES_MM = 550.0f;  // 698 CW la vio en rel-333 (eco-210), 699 CCW en rel~-430 (eco~-315): antes 300   // eco aceptado hasta esto detras de rutaPka
PARK_AJ float PARK_M2_REV_LIMITE_MM   = 650.0f;   // corta la busqueda a rel < -esto
PARK_AJ float PARK_M2_REV_UNA_V         = 0.0f;     // 0 = apagado (probar solo en real; con 350: 945 CW: a ~550 mm/s la madera 2 dio 1 sola lectura (tL 91, base 342) y la de 2 fue la madera 1, 300 mm atras: arriba de esto basta 1
PARK_AJ float PARK_M2_REV_UNA_BAJADA_MM = 150.0f;   // con 1 sola lectura pide mas bajada que PARK_G_BAJADA_MM
PARK_AJ float PARK_M2_REV_UNA_ARRANCA_V = 250.0f;   // replay de esa lectura ya frenado (la deteccion normal entra a ~150-225 mm/s)
PARK_AJ float PARK_M2_REV_UNA_MAX_MM    = 150.0f;   // o tras esto pasado de la lectura (la madera 1 queda ~300 atras)
PARK_AJ float PARK_M2_REV_MAPA_MM     = 600.0f;   // (692: con 200 entró en rel-211 sin ver la madera, que estaba más atrás) sin eco hasta rel < -esto: estaciona con la madera del mapa (pka), como el parking normal (orillas688); 0 = apagado
PARK_AJ float PARK_M2_REV_MAPA_DET_MM = -143.0f;  // rel donde el ToF ve la madera en reversa (gemelo p30: mediana -143, rango -187..-86)
bool parkGMaderas(float r, float od, bool paralelo, float rel, float paredRef, float err, bool paredIzquierda) {
  static float odRech = -1e9f;
  if (!paralelo) {
    if (fabsf(od - odRech) >= 100.0f) { odRech = od; parkPEvf("GATE err%.1f r%d sub%d", err, (int)r, parkGSub); }   // 1 por 100 mm
    parkGCnt = 0; if (parkGSub == 0) parkGBufN = 0; return false;
  }
  const bool baja = parkGPared > 0.0f && r <= parkGPared - PARK_G_BAJADA_MM;
  if (parkGSub == 0 && baja && od > 30.0f) {
    if (++parkGCnt < 2) return false;
    parkGCnt = 0;
    // Con el coche en diagonal el eje puede estar cerca del cajon y el haz
    // todavia sobre M1 (orillas558). Proyecta el eco, no solo el eje.
    const float yaw = err * DEG_TO_RAD;
    const float ecoRel = rel + PARK_S_TOF_EJE_MM * cosf(yaw)
                       + (paredIzquierda ? -1.0f : 1.0f) * (r + 35.2f) * sinf(yaw);
    if (rel >= PARK_CT_M2_REL - 145.0f && rel <= PARK_CT_M2_REL + 200.0f
        && ecoRel >= -PARK_CT_M2_ECO_ANTES_MM) {
      Serial.print("PARK ToF: madera 2 por pose rel="); Serial.print(rel, 0); Serial.print(" r="); Serial.print(r, 0); Serial.print(" pared="); Serial.println(parkGPared, 0);
      parkPEvf("M2 tof pose rel%d r%d pared%d err%.1f", (int)rel, (int)r, (int)parkGPared, err);
      return true;
    }
    parkGSub = 1; parkGOdB1 = od;
    Serial.print("PARK ToF: madera 1 r="); Serial.print(r, 0); Serial.print(" pared="); Serial.println(parkGPared, 0);
    parkPEvf("M1 tof r%d pared%d ref%d err%.1f od%d rel%d", (int)r, (int)parkGPared, (int)paredRef, err, (int)od, (int)rel);
    return false;
  }
  if (parkGSub == 1 && r >= parkGPared - PARK_G_SUBIDA_MM) {
    if (++parkGCnt >= 2) { parkGSub = 2; parkGCnt = 0; parkPEvf("HUECO tof r%d od%d", (int)r, (int)(od - parkGOdB1)); }
    return false;
  }
  if (parkGSub == 2 && baja && od - parkGOdB1 >= 200.0f) {
    if (++parkGCnt < 2) return false;
    Serial.print("PARK ToF: madera 2 r="); Serial.print(r, 0); Serial.print(" pared="); Serial.print(parkGPared, 0); Serial.print(" sep="); Serial.println(od - parkGOdB1, 0);
    parkPEvf("M2 tof sep%d r%d pared%d err%.1f rel%d", (int)(od - parkGOdB1), (int)r, (int)parkGPared, err, (int)rel);
    return true;
  }
  parkGCnt = 0;
  if (parkGSub >= 1 && od - parkGOdB1 > 500.0f) { parkGSub = 0; parkGBufN = 0; parkPEvf("M1 descartada od%d", (int)od); }   // sin madera 2 a 500 mm: la madera 1 no era
  if (parkGSub == 0 && r > 150.0f && r < 600.0f
      && (parkGPared > 0.0f ? r > parkGPared - PARK_G_BAJADA_MM : !(fabsf(r - paredRef) > PARK_G_BAJADA_MM))) {
    if (parkGBufN == 15) { for (int i = 1; i < 15; i++) parkGBuf[i - 1] = parkGBuf[i]; parkGBufN = 14; }
    parkGBuf[parkGBufN++] = r;
    parkGPared = parkGMediana();
  }
  return false;
}
PARK_AJ float PARK_G_KI        = 2.0f;    // servo por grado*s
PARK_AJ float PARK_G_I_MAX     = 12.0f;   // tope de la integral (servo)
// Error a la pared de la fase 60: solo lecturas limpias de pared (sub 0/2). true = limpia. Lo usa tambien el escaneo de carrera (fase 0).
// Prueba (fase 60): la pared se escoge ya rodando, no al picar el boton (1053/1054 CW: la mano del lado derecho
// ganaba al arrancar -> siguio una pared que no existia y nunca vio las maderas de la izquierda).
bool parkGLadoOk = true;
bool parkGErrPared(float r) {
  if (!parkGLadoOk) return false;
  static float rPrev = -1.0f;   // pared: lecturas 150-500 sin salto > 40 mm (la bajada de la madera 1 salta; 456: a 265 el filtro +-40 dejaba sin correccion)
  const bool sub02 = parkGSub == 0 || parkGSub == 2;
  const bool limpia = r > 150.0f && r < 600.0f && rPrev > 0.0f && fabsf(r - rPrev) <= 40.0f;
  if (sub02 && limpia && r < 500.0f && (parkGPared < 0.0f || r >= parkGPared - 40.0f)) parkGErr = r - (PARK_TEST_COMO_1045 ? PARK_TEST_1045_PARED_MM : PARK_G_PARED_MM);   // 486: la orilla de la madera 2 (309->189 en pasos < 40) entro al error y lo abrio +6 grados
  rPrev = sub02 ? r : -1.0f;
  return limpia;
}
bool parkGPI = false;   // fase 0: el volante es el PI de pared de la fase 60 (rumbo asentado y sin senal entre el carro y el cajon)

unsigned long parkGTofMs = 0, parkGLogMs = 0;
bool parkM2Cand = false; float parkM2CandOd = 0.0f; bool park42Lento = false; float parkM2FwdAl = NAN, parkM2FwdBase = 0.0f; unsigned long parkM2FwdMs = 0;   // fase 42: madera 2 vista 1 vez a velocidad (odom de la lectura)
int   parkGPiSeq = -1, parkGPiCmd = 0;   // mando de la Pi (gsq/gsv): 1 i, 2 d, 3 c, 4 m, 5 z; 0 = ya aplicado
bool                 parkSinULinea               = false;
float                parkPlanClrPrev             = 1e9f;
float                parkPlanT1                  = 80.0f;
int                  parkPlanDir                 = -1;
int                  parkPlanSrv                 = 75;
float                parkPlanSgn                 = 1.0f;
int                  parkPlanI                   = 0;
bool                 parkPlanMov                 = false;
float                parkPlanThMax               = 0.0f;
const float          PARK_CAJON_LARGO_MM         = 304.0f;   // 2 maderas de 20 + hueco 264 (1.5 x largo del carro)
long                 parkUturnDisparoOdom        = -1;   // odómetro al armar la espera
// T15b2 (t15b2_esquina13, "patrón 2", seeds 7/19 CCW): tras la U (fase 25)
// el carro puede quedar a ext 9-11 cm y la fase 0 (resetParkScan) separa con
// el tope de rumbo PARK_PUNTA_ANG_MAX_CERCA_DEG=12 (pensado para arrancar a
// 25-26 cm): ~2 cm cada 10 cm de avance, no llega a PARK_PARED_CM antes del
// poste 1. Intento descartado: fase 26 "aleja de pared" con giro acotado por
// gyro — el carro no giraba (f=26 ext=11 girado=0.1), disparaba sin filtro de
// sentido y empeoraba la carrera (seed 6 pasaba a cajón).
// T15b2: con PARK_MODO == PARK_PARALELO/_REV y retorno, usar la U de 180° de
// PUNTA (fases 24-25 de ESTACIONANDO, reusa el arco de PARK_UTURN_*) en vez de
// la media vuelta de 90° + reversa (fases 20-23). Al cerrar la U entrega
// directo al escaneo paralelo (resetParkScan(), fase 0), sin la reversa recta.
// false = comportamiento viejo (fases 20-23, probado y documentado en
// twin_plan.md "T15b (ruta A)"); no se tocó ese camino.
const bool          PARK_PARALELO_USA_UTURN    = true;
const unsigned long PARK_RETORNO_TIMEOUT_MS    = 4000;
const unsigned long PARK_RETORNO_SETTLE_MAX_MS = 670;    // tope de la espera a que deje de rotar (>= MANIOBRA_FRENO_MS)
// Reversa recta tras la media vuelta, para tener carrera antes del 1er poste. En CCW
// el lote está pegado a la esquina 13 (Fig. 4/8d del reglamento): sin esto la media
// vuelta deja el carro casi encima del 1er poste y la detección (BASE_N + ARMADO_MS)
// no alcanza a armarse. En CW el lote queda al fondo del regreso. Solo gyro, sin pared.
const unsigned long PARK_RETORNO_REV_CCW_MS    = 1200;   // regreso con pared a la IZQ (carrera CCW)
// 2026-09-15: estaba en 0, y en 0 la fase 22 NO EXISTE — el `if (revMs > 0)` de
// la fase 21 se la brinca y cae directo al scan. Por eso la reversa "a veces sí y
// a veces no": no era aleatorio, dependía del sentido de la carrera. En los logs
// de la noche, los dos regresos con pared IZQ hicieron la fase 22 y los dos con
// pared DER no la hicieron, y esos son justo los que acabaron pegados a la pared
// de enfrente ignorando el primer poste. Se iguala al valor de CCW, que ya está
// probado. Si en pista resulta que el CW necesita otro tiempo, se separa aquí.
const unsigned long PARK_RETORNO_REV_CW_MS     = 1200;   // regreso con pared a la DER (carrera CW)
const int           PARK_RETORNO_REV_PWM       = 88;
// ── La reversa del regreso también sigue la PARED, no solo el gyro ──────────
// Ver el bloque de la fase 22. false = comportamiento anterior (solo rumbo a 0).
// 2026-09-16 APAGADO tras la run 1031. El signo era correcto (el carro sí pasó de
// dR=22 a dR=30), pero la fase salió a -2.8° de rumbo y en cuanto el escaneo
// arranca hacia ADELANTE ese ángulo se invierte de efecto y vuelve a meter el
// carro: dR se fue de 30 a 20 en 2 s y el seguidor pasó el escaneo rescatándolo.
// Peor que no corregir. La 1025, sin esto, salía a 27 y se quedaba plana.
// El problema de fondo: en 1200 ms de reversa (~26 cm) no caben las dos cosas —
// correr 6 cm de lado exige ir ~13° inclinado, y no queda tramo para volver a 0.
// Para reactivarlo hay que: (1) alargar la reversa, y (2) salir de la fase por
// CONDICIÓN DE RUMBO (|ang| <= 1.5°) y no por reloj. Con eso vuelve a tener
// sentido; así como está, no.
const bool          PARK_RETORNO_REV_WALL      = false;
const float         PARK_RETORNO_REV_KPOS      = 0.8f;  // grados de rumbo por cm de error
const float         PARK_RETORNO_REV_ANG_MAX   = 8.0f;  // tope de la corrección
// Últimos ms de la reversa SIN corregir distancia, para entregar el chasis recto.
const unsigned long PARK_RETORNO_REV_RECTO_MS  = 350;
// EN REVERSA EL SIGNO SE INVIERTE: para acercarse a la pared hay que apuntar la
// trompa AFUERA. Si en pista ves que se aleja cuando debería acercarse (o al
// revés), cambia esto a +1 y queda arreglado — no toques nada más.
const int           PARK_RETORNO_REV_SIGNO     = -1;
// Wall follower
const int           PARK_PUNTA_PWM             = 155;     // PWM de la recta final
const float         PARK_PUNTA_PARED_CM        = 31.0f;  // distancia a mantener de la pared exterior (lectura del sonar)
                                                         // 2026-09-15: 30 -> 35 (orillas949 se enchuecaba hacia la pared) -> 33
                                                         // (orillas950 con 35 se saltó el 1er poste: eco débil más lejos)
const float         PARK_PUNTA_KPOS            = 1.4f;   // grados de rumbo objetivo por cm de error de pared
                                                         // (2026-09-15: 0.8 -> 1.2 -> 1.0: con 1.2 + KP_ANG 3.0 el servo
                                                         // se iba a tope en ambos sentidos, orillas953)
// Integral del error de pared: compensa que el 0 del gyro no quede paralelo a la pared
// (orillas952: tras cuadrar contra la pared quedaron ~4-5° de abertura; con solo P se
// estabilizó en 43 cm pidiendo 33). Grados de rumbo por cm·s de error acumulado.
// Simulado con la respuesta medida en 952: a los 2.5 s 37 cm (antes 42); con abertura 0
// baja a ~30 a los 4 s; hacia la pared (-5°) mínimo ~27 (la zona CERCA sigue mandando).
const float         PARK_PUNTA_KI_POS          = 0.4f;
const float         PARK_PUNTA_I_MAX_DEG       = 6.0f;   // tope de lo que aporta el integral (±grados)
PARK_AJ float        PARK_PARED_LOOK_MM         = 300.0f; // fase 0: punto adelante del seguidor de pared (0 = KPOS lineal de antes)
PARK_AJ float        PARK_PARED_KD              = 0.5f;   // D del rumbo en fase 0 con LOOK (antes PARK_PUNTA_KD_RATE 0.3)
PARK_AJ float        PARK_LEJOS_CM              = 5.0f;   // fase 0: más de esto por encima de PARK_PARED_CM = lejos (2026-11-23)
PARK_AJ float        PARK_ANG_MAX_LEJOS_DEG     = 20.0f;  // tope de rumbo hacia la pared estando lejos
const float         PARK_PUNTA_ANG_MAX_DEG     = 8.0f;   // tope del rumbo objetivo (15 -> 8: orillas953 llegó al 1er
                                                         // poste a +10.8° y el arco relativo entró chueco)
const float         PARK_PUNTA_KP_ANG          = 2.0f;   // servo por grado de error de rumbo
const float         PARK_PUNTA_KP_ANG_SEGUIR   = 1.3f;   // idem SOLO en la fase 0 (seguir pared). 3.0 saturó el
                                                         // servo en orillas953 -> de vuelta a 2.0
const float         PARK_PUNTA_KD_RATE         = 0.3f;   // servo por deg/s de gyroRate (amortigua)
const int           PARK_PUNTA_SERVO_MAX       = 30;     // tope |servo - centro| con servo "recto"
const float         PARK_PUNTA_CERCA_CM        = 26.0f;  // más pegado que esto a la pared -> se aleja más fuerte
const float         PARK_PUNTA_KPOS_CERCA      = 1.5f;   // grados EXTRA por cm por debajo de CERCA_CM (19 cm -> ~-19°)
const float         PARK_PUNTA_ANG_MAX_CERCA_DEG = 12.0f; // tope del rumbo alejándose cuando va pegado (20 -> 12)
// Detección de la bajada (poste magenta)
const int           PARK_PUNTA_CAIDA_CM        = 10;     // bajada vs la base que cuenta como poste (el poste da ~20)
const int           PARK_PUNTA_CAIDA_N         = 2;      // lecturas bajas para confirmar
const int           PARK_PUNTA_CAIDA_HUECOS_N  = 2;      // "sin eco" seguidos tolerados a media bajada sin reiniciarla
const int           PARK_PUNTA_REBASE_N        = 25;     // bajada que dura esto NO es un poste: el carro se acercó -> nueva base
const int           PARK_PUNTA_BASE_N          = 8;      // lecturas de pared antes de armar la detección
const float         PARK_PUNTA_BASE_ALPHA      = 0.2f;   // EMA de la base (sigue derivas lentas, no la bajada)
const int           PARK_PUNTA_PARED_MAX_CM    = 80;     // lecturas > esto = sin pared (no entran a la base)
const int           PARK_PUNTA_SALTO_MAX_CM    = 8;      // lectura > base + esto = eco perdido/rebote, NO la pared: no toca
                                                         // base ni error. orillas942: antes del 1er poste dR dio 200/96/92/94
                                                         // y ~60-70; esas <=80 subieron la base 28->41 y metieron el carro a
                                                         // 15° hacia la pared -> la pared real a 23 pareció "bajada" y giró
const int           PARK_PUNTA_ALTO_REBASE_N   = 15;     // tantas lecturas altas (en rango) sin ninguna normal = el carro SÍ se
                                                         // alejó -> nueva base (los "sin eco" no cuentan ni reinician)
const unsigned long PARK_PUNTA_ARMADO_MS       = 500;    // no detecta antes de esto (deja asentar el giro 12)
const float         PARK_PUNTA_ARMADO_ANG_DEG  = 28.0f;  // ni con el chasis más chueco que esto (> ANG_MAX_CERCA:
                                                         // alejándose de la pared tiene que seguir armada)
const bool          PARK_PUNTA_REQUIERE_PI     = true;   // solo acepta la bajada si la Pi ya vio rosa (park>=1)
// Red de seguridad si nunca hay bajada
const unsigned long PARK_PUNTA_TIMEOUT_MS      = 6000;   // sin bajada en este tiempo -> se detiene donde está.
                                                         // AJÚSTALO: tiene que parar ANTES de salir de la recta de
                                                         // salida (en el regreso, cruzar a la esquina 12 detiene la ronda)
const int           PARK_PUNTA_FRENTE_CM       = 20;     // algo de frente en la fase 0 -> se detiene (inactivo con SOLO_EXTERIOR)
const bool          PARK_PUNTA_SOLO_EXTERIOR   = true;   // buscando el cajón (fase 0): solo el sonar exterior (interior y
                                                         // frontal apagados, sin crosstalk). Al detectar la bajada vuelven
                                                         // los tres como antes. OJO: en la fase 0 ya no frena por
                                                         // FRENTE_CM (usa el frontal), solo por TIMEOUT.
const unsigned long PARK_PUNTA_PING_MIN_MS     = 30;     // fase 0 con un solo sonar: espacio mínimo entre disparos (un HC-SR04
                                                         // disparado muy seguido oye el eco tardío de su pulso anterior)
// Maniobra
const unsigned long PARK_PUNTA_FRENO_MS        = 350;    // coast tras la bajada (el carro se detiene)
const int           PARK_PUNTA_HUECO_MM        = 0;      // gira al abrirse el hueco; más adentro la trompa da en el poste lejano
const int           PARK_PUNTA_AJUSTE_MM       = 0;      // el hueco ya posicionó; no avanzar otra vez
const int           PARK_PUNTA_AJUSTE_PWM      = 90;
const unsigned long PARK_PUNTA_SERVO_MS        = 200;    // espera a que el servo llegue a tope antes de avanzar
const int           PARK_PUNTA_ARCO_PWM        = 95;
const int           PARK_PUNTA_ARCO_PWM_MIN    = 80;     // arranque de la rampa (evita stall)
const unsigned long PARK_PUNTA_RAMP_MS         = 120;
const int           PARK_PUNTA_ARCO_DEG        = 90;     // giro total buscado
const int           PARK_PUNTA_OVERSHOOT_DEG   = 8;      // corta antes; la inercia completa
// Estacionando tras la media vuelta (retorno): el arco se mide desde el 0 del gyro (paralelo a
// la pared, referenciado al cuadrar en la MANIOBRA 13) y no desde el rumbo que traiga al detectar
// el poste. orillas953: detectó a +10.8°, el arco relativo giró 60° y frenó por dF a -49°.
const bool          PARK_PUNTA_ARCO_ABSOLUTO   = true;
const unsigned long PARK_PUNTA_ARCO_TIMEOUT_MS = 4000;
const int           PARK_PUNTA_ENTRA_MM        = 160;    // tras el arco, recto hacia la pared máx. esto (0 = no entra más)
const int           PARK_PUNTA_ENTRA_PWM       = 85;
const int           PARK_PUNTA_DF_STOP_CM      = 8;      // frontal <= esto -> para (arco o entrada)
const int           PARK_PUNTA_DF_N            = 2;      // lecturas seguidas

// Estado interno de ESTACIONANDO_PUNTA
int           puntaFase         = -1;
unsigned long puntaFaseMs       = 0;
unsigned long puntaEntryMs      = 0;
bool          puntaParedIzq     = false;
float         puntaBase         = 0.0f;  // línea base del sonar exterior (cm)
int           puntaBaseN        = 0;
int           puntaCaidaCnt     = 0;
int           puntaCaidaHuecos  = 0;     // "sin eco" seguidos dentro de la bajada actual
int           puntaInvalidasCnt = 0;
int           puntaAltasCnt     = 0;     // lecturas altas (> base + SALTO_MAX) seguidas sin una normal
long          puntaAltasTot     = 0;     // total de lecturas altas descartadas en la fase 0 (ACK pna=)
int           puntaFrenteCnt    = 0;
int           puntaDfCnt        = 0;
bool          puntaRosaVisto    = false;
float         puntaErrPared     = 0.0f;  // último error de pared válido (congelado durante la bajada)
float         puntaIntPared     = 0.0f;  // integral del error de pared (cm·s), ver PARK_PUNTA_KI_POS
unsigned long puntaIntMs        = 0;
float         puntaRumboRef     = 0.0f;  // heading de la recta al detectar (fase 2)
float         puntaRumboArco0   = 0.0f;  // heading al empezar el arco
bool          puntaRetorno      = false; // estacionando de regreso, tras la U
float         puntaRumboGiro0   = 0.0f;  // heading al empezar la U
bool          parkUturnPendiente = false; // vuelta 12 cerrada: falta la U
long          parkUturnOdom0     = 0;
// Contador propio para "ya estoy en la esquina 13" (ver vigilarUturn()): usa
// el mismo criterio que detectarEsquina() (pared de enfrente + lateral que se
// abre), pero NO comparte contadorEsquina — vigilarUturn() corre en el mismo
// frame, antes de la detectarEsquina() de la rama "ronda cerrada" de más
// abajo; de compartir el contador, un solo frame lo movería dos veces.
int           contadorEsquina13  = 0;
int           puntaMuros         = 0;     // paredes del cajón ya contadas (0..2)
bool          puntaEnPoste       = false; // la bajada actual ya se contó
bool          puntaHueco         = false; // entre la 1a y la 2a pared
long          puntaOdom0         = 0;
int           puntaServoU        = 0;      // servo latcheado de la U (no re-medirlo a media curva)
unsigned long puntaSettleSampMs = 0;
int           puntaSettleQuieto = 0;
long          puntaExtRaw       = 0;     // diag: última lectura cruda del sonar exterior
long          puntaCaidaLectura = 0;     // diag: lectura que confirmó la bajada
unsigned long puntaLogMs        = 0;

// ── Detección de esquinas ─────────────────────────────────────────────────────
int contadorEsquina    = 0;
int contadorForzado    = 0;   // debounce de giroForzado (giro 1, ver FRONT_FORCE_GIRO_CM)
const int umbralPared  = 100;   // cm — pared "desaparece" → esquina
const int esquinaDebounce = 2;  // lecturas consecutivas antes de confiar
const int FRONT_ESQUINA_MAX = 100;  // lateral abierto solo cuenta como esquina si
                                    // además hay pared de frente < esto (anti
                                    // giro-falso por glitch de un lateral).

// Ronda cerrada: al acercarse a la pared de ENFRENTE se baja la velocidad para
// darle tiempo a detectarEsquina() de leer limpio qué lado se abre antes de
// llegar a la esquina (a full 180 el carro se pasaba antes de confirmar).
const int FRONT_SLOWDOWN_CM  = 90;    // pared de frente más cerca que esto -> frena un poco
const int VEL_APROX_CERRADA  = 120;   // velocidad reducida en la aproximación a la esquina

// Giro 1: detectarEsquina espera a ver la pared de enfrente (paredFrente), así
// que confirma tarde y el carro tiende a pasarse. Red de seguridad SOLO en el
// giro 1: a menos de FRONT_SLOWDOWN2_CM de la pared de enfrente, corta a
// VEL_APROX2 (más lento que VEL_INICIAL) para que la esquina tardía no raspe.
const int FRONT_SLOWDOWN2_CM = 60;
const int VEL_APROX2         = 90;

// Giro 1: si detectarEsquina NO disparó y ya estás muy cerca de la pared de
// enfrente -> girá igual, hacia el lado con más hueco (distL vs distR). Cubre
// el caso "vengo despegado de la pared interior y el lateral nunca la perdió
// limpio". El frontal baja gradual y fiable dentro de ~1 m, así que es un
// trigger más estable que el lateral en esa aproximación. Subilo si el arco de
// 90° raspa la pared de enfrente al arrancar desde acá.
const int FRONT_FORCE_GIRO_CM = 40;

// giroForzado sin debounce disparaba con UN solo glitch de crosstalk/multipath
// del frontal (distF < 45 por 1-2 frames aunque la pared real estuviera a más
// de 1 m) -> giro falso en plena recta. 3 frames SEGUIDOS (reset duro, sin
// histéresis) antes de forzar — es una red de seguridad, no la ruta rápida, así
// que puede permitirse ser estricta.
const int FORZADO_DEBOUNCE = 3;

// Wall panic: un lateral crítico (< WALL_PANIC_CM) -> empujón FIJO al centro que
// escala al acercarse, ENCIMA de todo el control (visión, wall PID, gyro-hold).
// Cubre "esquiva hacia una pared sin espacio": la lata está del lado interior, el
// carro se pega a la pared, visión/wall PID no alcanzan y sin esto se clava y
// muere (orillas690 g6). Prefiere rozar la lata a incrustarse en la pared. Solo
// ronda de obstáculos. WALL_PANIC_CM apretado: el carro no debería llegar ahí.
const int   WALL_PANIC_CM   = 18;
// Umbral SOLO para la pared exterior en la recta del estacionamiento (giros
// 4/8/12) — ver el bloque de wallPanic. Ponlo igual a WALL_PANIC_CM para
// desactivar la guardia sin borrar nada.
const int   WALL_PANIC_EXT_CM = 30;
const float WALL_PANIC_GAIN = 2.4f;
const int   WALL_PANIC_DEB  = 2;
const float WALL_PANIC_RAMPA = 150.0f;  // modo ruta: unidades de servo/s (12-04 orillas911: entraba/salía 0<->30 en un ciclo, servo 85->126 en 40 ms)
const float WALL_PANIC_RAMPA_SALE = 600.0f;  // al soltar (|panic| baja): 918 con 150 seguia empujando 0.12 s con el carro ya alejandose de la isla -> se pasaba al otro lado
const float WALL_HOLD_RUTA_MARGEN_CM = 3.0f;  // modo ruta: el hold deja al carro hasta esto más cerca de la pared que la ruta (12-04 919)
const float WALL_HOLD_MIN_CM         = 5.0f;  // piso del hold en modo ruta aunque la ruta pida ir más pegado
// 12-01 orillas637: en RECTA (modo ruta) no se avienta: se sostiene WALL_HOLD_SEG_CM.
// Rumbo permitido hacia la pared = asin(KV*(d - SEG)/v); solo se corrige el rumbo de más,
// así no rebota al otro lado. Esquinas (cuadros de 1 m del tapete): wallPanic de siempre.
const int   WALL_HOLD_SEG_CM   = 12;
const float WALL_HOLD_KV       = 3.0f;    // 1/s
const float WALL_HOLD_KH       = 1.5f;    // servo° por ° de rumbo de más
const float WALL_HOLD_RECTA_MM = 500.0f;  // recta: |x| o |y| del tapete < esto
int contadorPanicL = 0, contadorPanicR = 0;

// Antes del PRIMER giro el carro va lento: la aproximación va más tranquila
// (menos yaw del PID de centrado), el lateral lee limpio y detectarEsquina
// confirma a tiempo. Después del giro 1 -> velocidad normal.
const int VEL_INICIAL = 158;

// ── Carrera ───────────────────────────────────────────────────────────────────
int  turnsCompleted      = 0;
bool raceFinished        = false;
// true  = el carro NUNCA se detiene: al llegar a TURNS_PER_RACE sigue dando vueltas
//         (ni maniobra 13, ni media vuelta, ni estacionamiento, ni TERMINANDO).
//         turnsCompleted sigue subiendo (13, 14, ...) y se ve en tc= del ACK.
// false = corrida normal: giro 13, regreso y estacionamiento como está hoy.
const bool MODO_CONTINUO = false;

// ── Terminando (regreso al área de salida) ───────────────────────────────────
// Al completar la última vuelta el carro NO frena de golpe: entra en TERMINANDO,
// que maneja igual que SIGUIENDO (visión + PID) pero SIN buscar esquinas y solo
// durante TERMINANDO_MS, para meterse en el área de salida y ahí sí frenar.
// Sube/baja este tiempo según la distancia que falte hasta la zona de salida.
const unsigned long TERMINANDO_MS = 0;
// Modo RUTA: la cuenta 12 cae a ~70° de la última curva, a veces antes de la diagonal; tras
// TERMINANDO_MS se sigue hasta estar en la sección de salida a este margen de la diagonal (tope MAX_MS).
const float TERMINANDO_RUTA_MARGEN_MM = 100.0f;
const unsigned long TERMINANDO_RUTA_MAX_MS = 3000;
unsigned long terminandoEntryMs   = 0;

// ── Filtro EMA para ultrasonidos ──────────────────────────────────────────────
float alpha         = 0.85;
float distL_filtrada = 0;
float distR_filtrada = 0;
float distF_filtrada = 0;   // sensor frontal (solo ronda de obstáculos)
// (Los laterales NO tienen mediana, solo el EMA: ver LATERAL_OPEN_DEBOUNCE.)
// ToF trasero (hw_nuevo, FOX_TOF): red de seguridad de las reversas del
// estacionamiento paralelo (ver PARK_ATRAS_MIN_CM). -1 = sin lectura.
float distB_filtrada = -1;

// ═══════════════════════════════════════════════════════════════════════════════
// Actuadores
// ═══════════════════════════════════════════════════════════════════════════════

int ultimoServo = 90;   // último ángulo escrito al servo — para debug en el ACK

// ledcWrite del servo (50 Hz) espera a que el duty anterior se aplique en el siguiente periodo de 20 ms: medido
// 17-27 ms por loop en el ESP real (banco 12-09, loop clavado en 40 ms). Ahora se escribe solo cuando el registro
// dice que el duty anterior ya se aplicó (duty_start lo limpia el HW en el periodo siguiente); si no, el último
// pedido queda pendiente y servoFlush (inicio de loop()) lo manda en cuanto se pueda. Mismo retraso al servo que
// antes, sin bloquear: banco real con la Pi, loop 40 -> 8 ms. En el SIL ledcWrite no espera: escribe directo.
#if !defined(FOX_SIL)
#include "soc/ledc_struct.h"
#include "esp32-hal-periman.h"
#endif
uint32_t servoDutyPend = UINT32_MAX, servoDutyHw = UINT32_MAX;
void servoFlush() {
  if (servoDutyPend == servoDutyHw) return;
#if !defined(FOX_SIL)
  static int servoCh = -1;
  if (servoCh < 0) {
    ledc_channel_handle_t *bus = (ledc_channel_handle_t *)perimanGetPinBus(SERVO_PIN, ESP32_BUS_TYPE_LEDC);
    if (bus) servoCh = bus->channel;
  }
  if (servoCh >= 0 && LEDC.channel_group[servoCh / 8].channel[servoCh % 8].conf1.duty_start) return;
#endif
  ledcWrite(SERVO_PIN, servoDutyPend);
  servoDutyHw = servoDutyPend;
}

void escribirServo(int angulo) {
  angulo = constrain(angulo, 0, 180);
  // juegoDir: sentido del último movimiento del comando (+1/-1/0); solo cambia al invertirse
  static int juegoDir = 0;
  if (SERVO_JUEGO_COMP > 0) {
    int d = angulo - ultimoServo;
    if (d >= 1) juegoDir = 1;
    else if (d <= -1) juegoDir = -1;
  }
  ultimoServo = angulo;   // el ACK y la Pi ven el comando sin compensar
  int escrito = angulo;
  if (SERVO_JUEGO_COMP > 0) escrito = constrain((int)lroundf(angulo + juegoDir * SERVO_JUEGO_COMP), 0, 180);
  int pulso = map(escrito, 0, 180, 500, 2500);
  int duty  = (pulso * ((1 << resServo) - 1)) / 20000;
  servoDutyPend = duty;
  servoFlush();
}

// PWM de arranque suave: sube lineal de pwmMin a pwm en rampMs (t = ms desde el arranque).
int rampaPWM(unsigned long t, unsigned long rampMs, int pwmMin, int pwm) {
  if (t >= rampMs) return pwm;
  return (int)map((long)t, 0, (long)rampMs, pwmMin, pwm);
}

// Techo del PWM del motor — DISTINTO por tipo de ronda:
//   ronda de obstáculos (rondaObstaculos=true) : 120 (maniobras lentas y finas)
//   ronda cerrada       (rondaObstaculos=false): 180 (fiuuummmmm)
// OJO: setMotor() recorta TODO a esto. SIGUIENDO/CRUCERO/RECUPERANDO piden
// MOTOR_MAX (antes decían 180 y salían a 120), y los 165/145 del pivote FWD
// también salen a 120: la velocidad de crucero se cambia AQUÍ.
const int MOTOR_MAX = 155;

// ── Rampa de arranque en REVERSA (2026-09-16) ───────────────────────────────
// Toda reversa arrancaba de golpe al PWM pedido y el carro derrapaba: la rueda
// delantera mete más fricción que las traseras, así que en el primer instante
// el tren trasero patina en vez de empujar y el pivote sale sucio. La rampa da
// ~150 ms para que el neumático agarre antes de llegar al PWM de trabajo.
//
// Vive dentro de setMotor() a propósito: hay ~20 llamadas a motorReversa() en
// el archivo y así ninguna tiene que acordarse de rampear. Solo dispara en el
// CAMBIO de dirección — una reversa que continúa (p.ej. la fase 14 del
// estacionamiento, que viene enlazada de la fase 3) no se ve afectada.
//
// Solo REVERSA: la marcha adelante ya está calibrada y no se toca.
// _MS es la perilla principal. 300 ms contra el derrape; si el pivote sale muy
// lento, bájala a 200/150. 0 = apagar la rampa sin borrar nada.
// _MIN: el pivote de MANIOBRA usaba 80 como PWM de arranque, así que 55 puede
// quedar por DEBAJO de lo que el motor necesita para vencer el arranque con
// carga. Síntoma: una pausa corta al empezar la reversa y luego un jalón. Si lo
// ves, sube _MIN a 70 (y entonces _MS puede quedarse en 250).
const unsigned long MOTOR_REV_RAMPA_MS   = 300;  // 0 = apagar la rampa
const int           MOTOR_REV_RAMPA_MIN  = 55;   // PWM de arranque de la rampa
int           motorDirActual = 0;   // 0 = coast/parado, +1 adelante, -1 reversa
unsigned long motorDirMs     = 0;   // instante del último cambio de dirección

// PWM de la escala de mando (N20) -> PWM del motor real que da la misma
// velocidad. Debajo del arranque escala proporcional (PWM0 mando -> PWM0 motor),
// para que un PWM "de casi parado" siga siendo casi parado con el N30.
// Velocidad (mm/s) que significa un PWM de mando. <= 0 debajo del arranque.
float vMando(float pwm, int dir) {
  float k  = dir > 0 ? LAZO_K_FWD : LAZO_K_REV;
  float p0 = dir > 0 ? LAZO_PWM0_FWD : LAZO_PWM0_REV;
  if (dir > 0 && pwm > LAZO_CODO_PWM) {
    float vc = k * (LAZO_CODO_PWM - p0);
    return vc + (pwm - LAZO_CODO_PWM) * (LAZO_V_255 - vc) / (255.0f - LAZO_CODO_PWM);
  }
  return k * (pwm - p0);
}

// N30, medidas_20261117. Usa el voltaje de batería publicado por el ESP
// en el ACK (vb, milivoltios). Sin una medida reciente se usa el lazo anterior.
const bool MOTOR_CURVE_LIVE = true;
const int MOTOR_VBAT_ADC_PIN = -1;  // GPIO ADC1 del divisor calibrado; -1 permite muestras de la Pi.
const float MOTOR_VBAT_DIVIDER = 0.0f;  // V batería / V en el pin.
static float motorCurveVbat = 0.0f;
static unsigned long motorVbatMs = 0;
static unsigned long motorVbatPollMs = 0;
static unsigned long motorVbatAckMs = 0;

static void motorVbatSample(float voltage, unsigned long now) {
  if (!isfinite(voltage) || voltage < 9.0f || voltage > 13.5f) return;
  const unsigned long dt = now - motorVbatMs;
  if (motorCurveVbat <= 0.0f || dt > 1000) motorCurveVbat = voltage;
  else motorCurveVbat += (voltage - motorCurveVbat) * ((float)dt / (400.0f + dt));
  motorVbatMs = now;
}

static void motorVbatUpdate() {
  if (!MOTOR_CURVE_LIVE) return;
  const unsigned long now = millis();
  if (now - motorVbatPollMs >= 100) {
    motorVbatPollMs = now;
#if defined(FOX_SIL)
    motorVbatSample(sil_param("battery_voltage_v", 0.0), now);
#else
    if (MOTOR_VBAT_ADC_PIN >= 0 && MOTOR_VBAT_DIVIDER > 0.0f)
      motorVbatSample(analogReadMilliVolts(MOTOR_VBAT_ADC_PIN) * MOTOR_VBAT_DIVIDER / 1000.0f, now);
#endif
  }
  if (now - motorVbatMs > 1000) motorCurveVbat = 0.0f;
}

static float motorVbatUsed() {
  // Cuantiza una vez, en la misma unidad que recibe el perfil de la Pi.
  return roundf(motorCurveVbat * 1000.0f) / 1000.0f;
}
static const float motorCurvePwm[] = {11, 60, 100, 140, 150, 180, 220, 255};
static const float motorCurveLow[] = {0, 251.856f, 503, 739, 798, 1062, 1296.1333f, 1501};
static const float motorCurveFull[] = {2.91820061f, 265, 593, 809, 876, 1077, 1366, 1556};

static constexpr unsigned MOTOR_CURVE_N = sizeof(motorCurvePwm) / sizeof(motorCurvePwm[0]);

static float motorCurveSpeed(unsigned i) {
  const float voltage = motorVbatUsed();
  const float blend = constrain((voltage - 11.88f) / (12.5f - 11.88f), 0.0f, 1.0f);
  const float ref = 11.88f + blend * (12.5f - 11.88f);
  return (motorCurveLow[i] + blend * (motorCurveFull[i] - motorCurveLow[i]))
      * (voltage / ref);
}

static float motorCurvePwmFor(float speed) {
  float prev = motorCurveSpeed(0);
  if (speed <= prev) return motorCurvePwm[0];
  for (unsigned i = 1; i < MOTOR_CURVE_N; ++i) {
    const float next = motorCurveSpeed(i);
    if (speed <= next)
      return motorCurvePwm[i-1] + (motorCurvePwm[i] - motorCurvePwm[i-1]) * (speed - prev) / (next - prev);
    prev = next;
  }
  return 255.0f;
}

// El plan f40 conserva el control de sus pulsos de arranque a baja velocidad.
static bool motorCurveClosedLoop(int dir) {
  return dir > 0 && motorVbatUsed() > 0.0f &&
      !(estado == ESTACIONANDO && (parkFase == 40 || (parkFase >= 50 && parkFase <= 59)));
}

float pwmMotorEquiv(float pwm, int dir) {
  float p0 = dir > 0 ? LAZO_PWM0_FWD : LAZO_PWM0_REV;
  float km = dir > 0 ? MOTOR_K_FWD : MOTOR_K_REV;
  float pm = dir > 0 ? MOTOR_PWM0_FWD : MOTOR_PWM0_REV;
  if (motorCurveClosedLoop(dir)) {
    if (pwm <= p0) return pwm * motorCurvePwm[0] / p0;
    return motorCurvePwmFor(vMando(pwm, dir));
  }
  if (pwm <= p0) return pwm * pm / p0;
  return pm + vMando(pwm, dir) / km;
}

// PWM pedido (ya recortado y con rampa) -> PWM de salida para lograr la velocidad
// que ese PWM daría a ~12 V. Ver MOTOR_LAZO_VEL.
int lazoVelocidad(int pwm) {
  static unsigned long tPrev = 0;
  static int dirPrev = 0;
  unsigned long now = millis();
  float dt = (tPrev == 0) ? 0.0f : (now - tPrev) / 1000.0f;
  tPrev = now;
  int dir = motorDirActual;
  if (pwm <= 0 || dir == 0) { lazoI = 0.0f; dirPrev = dir; return pwm; }
  int pwmEq = constrain((int)lroundf(pwmMotorEquiv((float)pwm, dir)), 0, 255);
  if (dir != dirPrev || dt > 0.2f) {
    lazoI = 0.0f; dirPrev = dir;
    return pwmEq;
  }
  float v = (float)dir * encVelMmS;                 // velocidad en el sentido pedido
  if (v < -60.0f) { lazoI = 0.0f; return pwmEq; }   // frenando con contramarcha: sin lazo
  float km = dir > 0 ? MOTOR_K_FWD : MOTOR_K_REV;
  float pm = dir > 0 ? MOTOR_PWM0_FWD : MOTOR_PWM0_REV;
  float vObj = vMando((float)pwm, dir);
  if (vObj <= 0.0f) { lazoI = 0.0f; return pwmEq; } // por debajo del arranque: sin lazo
  // Vueltas 2-3 (tc 4..TURNS_PER_RACE-1): sin tope. Vuelta 1 y parking siguen con LAZO_V_MAX.
  bool sinTope = (turnsCompleted >= 4 && turnsCompleted < TURNS_PER_RACE);
  float vTope = (LAZO_V_MAX_L1 > 0.0f && turnsCompleted < 4 && estado != INICIO) ? LAZO_V_MAX_L1 : LAZO_V_MAX;   // vuelta 1 propia; 0 = como LAZO_V_MAX
  if (!sinTope && vTope > 0.0f && vObj > vTope) vObj = vTope;
  if (sinTope && LAZO_V_MAX_L23 > 0.0f && vObj > LAZO_V_MAX_L23) vObj = LAZO_V_MAX_L23;
  const bool carreraLazo = estado != ESTACIONANDO && estado != ESTACIONANDO_PUNTA;
  if (carreraLazo && dir > 0) vObj *= LAZO_V_ESCALA;
  if (motorCurveClosedLoop(dir)) vObj = min(vObj, motorCurveSpeed(MOTOR_CURVE_N - 1));
  // Ganancia del motor (pila): ventana en régimen, adelante, en carrera, con el PWM de salida de la ventana.
  static unsigned long kaT0 = 0; static float kaV0 = 0.0f, kaPwm = 0.0f; static int kaN = 0;
  const bool kaOk = LAZO_KA_TAU_S > 0.0f && dir > 0 && carreraLazo && !motorCurveClosedLoop(dir);
  if (!kaOk || kaT0 == 0 || lazoFrenando) { kaT0 = now; kaV0 = v; kaPwm = 0.0f; kaN = 0; }
  else if (now - kaT0 >= LAZO_KA_VENTANA_MS) {
    const float tw = (now - kaT0) / 1000.0f, pAvg = kaN > 0 ? kaPwm / kaN : 0.0f, vAvg = 0.5f * (v + kaV0);
    if (tw <= 0.2f && fabsf(v - kaV0) / tw <= LAZO_KA_ACC_MAX && pAvg >= 60.0f && pAvg <= 250.0f && vAvg >= 250.0f) {
      const float meas = constrain(vAvg / (km * (pAvg - pm)), LAZO_KA_MIN, LAZO_KA_MAX);
      lazoKA += (meas - lazoKA) * tw / (LAZO_KA_TAU_S + tw);
    }
    kaT0 = now; kaV0 = v; kaPwm = 0.0f; kaN = 0;
  }
  const float kmA = kaOk ? km * lazoKA : km;
  float ff = motorCurveClosedLoop(dir) ? motorCurvePwmFor(vObj) : vObj / kmA + pm;
  float g  = LAZO_K_FWD / km;                       // KP/KI afinados con el N20: misma ganancia en mm/s
  float e = vObj - v;
#if LAZO_FRENO_ACTIVO
  if (e < -LAZO_FRENO_E_MMS) {
    // Pasado de velocidad: freno proporcional, sin integrar (y sin I positivo que empuje).
    lazoFrenando = 1;
    if (lazoI > 0.0f) lazoI = 0.0f;
    float uf = ff + g * LAZO_KP_FRENO * (e + LAZO_FRENO_E_MMS) + g * LAZO_KP * e + lazoI;
    int piso = (v > LAZO_FRENO_LOCK_MMS) ? LAZO_FRENO_PWM_MIN_ALTO : 0;
    return constrain((int)lroundf(uf), piso, 255);
  }
  lazoFrenando = 0;
#endif
  float u = ff + g * LAZO_KP * e + lazoI;
  // anti-windup: integra solo si la salida no está saturada hacia el lado del error
  if (dt > 0.003f && !((u >= 255.0f && e > 0) || (u <= 0.0f && e < 0))) {
    lazoI = constrain(lazoI + g * LAZO_KI * e * dt, -LAZO_I_MAX, LAZO_I_MAX);
  }
  u = ff + g * LAZO_KP * e + lazoI;
  const int uOut = constrain((int)lroundf(u), 0, 255);
  kaPwm += uOut; kaN++;
  return uOut;
}

// setMotor con tope propio: la RUTA usa RUTA_PWM_MAX en vez de MOTOR_MAX. La
// rampa de reversa es la misma. setMotor(v) == setMotorTope(v, MOTOR_MAX).
int parkArranquePwm = 0, parkPisoMov = 0;   // != 0 solo dentro de un tramo del plan de estacionamiento (PARK_PL_ARRANQUE_PWM)
bool parkDespInicio = false; int parkDespPico = 0; int parkDespAprendido[2] = {0, 0};   // despegue aprendido (PARK_PL_DESPEGUE_*): [recto, a tope]

// ── Anti-atasco general por encoder (2026-11-23) ───────────────────────────
// orillas169 (park, volante a tope): reversa pedida y el encoder quieto ~0.9 s
// (pw 38 -> 125, 3 mm) hasta que la fricción estática cede y el carro sale de
// tirón (70 mm en 0.36 s, 2.5x la velocidad pedida) porque el integrador del lazo
// y el +PWM del plan siguen arriba. Igual en el arranque del cajón con la pila baja.
// Para TODO estado: si se pide movimiento (PWM de mando arriba del arranque) y
// |v| < ATASCO_V_MMS por más de ATASCO_T0_MS, se suma un empujón que sube a
// ATASCO_RAMPA PWM/s (hasta ATASCO_MAX). En cuanto el encoder ve movimiento el
// empujón se quita y el integrador se vacía (sin tirón). Si en ATASCO_RENDIR_MS
// no se movió (contra una pared), se rinde hasta que cambie el sentido o se mueva.
// ACK ax= (empujón actual). 0 en ATASCO_RAMPA = apagado.
const float         ATASCO_V_MMS     = 25.0f;
const unsigned long ATASCO_T0_MS     = 120;
// Golpe: con las llantas giradas la rampa tarda 0.3-0.5 s en despegar (orillas176); de entrada se suma
// ATASCO_GOLPE de un jalón y de ahí sigue la rampa.
const int           ATASCO_GOLPE     = 120;
const float         ATASCO_RAMPA     = 400.0f;   // PWM/s
const int           ATASCO_MAX       = 180;
const unsigned long ATASCO_RENDIR_MS = 2000;
// Tras despegar (orillas176, zigzag con volante a tope): soltar el empujón de golpe y vaciar el integrador
// dejaba el PWM en ~50-70, el carro avanzaba 1 cm y se volvía a pegar (stick-slip: 78->246->47->246...).
// Ahora queda un piso = ATASCO_PISO_FRAC x el PWM con el que despegó, mientras siga el mismo sentido;
// baja a ATASCO_PISO_BAJA PWM/s solo si va más rápido que ATASCO_PISO_V_MMS.
const float         ATASCO_PISO_FRAC   = 0.7f;
const float         ATASCO_PISO_BAJA   = 300.0f;  // PWM/s
const float         ATASCO_PISO_V_MMS  = 150.0f;
int atascoExtra = 0;
int atascoPiso = 0;

// Golpe y piso solo en la salida del cajón (INICIO): en el estacionamiento hacían maniobras bruscas
// (2026-11-23); ahí queda la rampa sola y se suelta en cuanto se mueve (como en orillas176).
int antiAtasco(int pedido, int salida) {
  const bool salidaCajon = (estado == INICIO);
  static unsigned long t0 = 0; static int dirPrev = 0; static bool rendido = false;
  unsigned long now = millis();
  int dir = motorDirActual;
  float p0 = dir > 0 ? LAZO_PWM0_FWD : LAZO_PWM0_REV;
  static unsigned long tPiso = 0; static float pisoF = 0.0f;
  if (ATASCO_RAMPA <= 0.0f || salida <= 0 || dir == 0 || (float)pedido <= p0 || dir != dirPrev) {
    t0 = now; dirPrev = dir; rendido = false; atascoExtra = 0; pisoF = 0.0f; atascoPiso = 0;
    return salida;
  }
  if (fabsf(encVelMmS) >= ATASCO_V_MMS) {
    if (atascoExtra > 0 && salidaCajon) {   // acaba de despegar: piso con lo que costó (no vuelve a pegarse)
      pisoF = max(pisoF, ATASCO_PISO_FRAC * (float)min(salida + atascoExtra, 255));
      if (lazoI > 0.0f) lazoI = 0.0f;   // el piso hace el trabajo; sin integrador acumulado que dé tirón
    } else if (atascoExtra > 0) {
      lazoI = 0.0f;   // fuera de INICIO: se suelta todo al despegar (sin tirón)
    }
    if (!salidaCajon) pisoF = 0.0f;
    float dtp = (tPiso == 0) ? 0.0f : (now - tPiso) / 1000.0f; tPiso = now;
    if (fabsf(encVelMmS) > ATASCO_PISO_V_MMS) pisoF = max(0.0f, pisoF - ATASCO_PISO_BAJA * dtp);
    t0 = now; rendido = false; atascoExtra = 0; atascoPiso = (int)pisoF;
    return max(salida, atascoPiso);
  }
  tPiso = now;
  salida = max(salida, (int)pisoF);
  unsigned long t = now - t0;
  if (rendido || t >= ATASCO_T0_MS + ATASCO_RENDIR_MS) { rendido = true; atascoExtra = 0; return salida; }
  if (t < (salidaCajon ? ATASCO_T0_MS : 150UL)) { atascoExtra = 0; return salida; }
  atascoExtra = min(salidaCajon ? ATASCO_MAX : 150, (salidaCajon ? ATASCO_GOLPE : 0) + (int)((t - ATASCO_T0_MS) * ATASCO_RAMPA / 1000.0f));
  return min(salida + atascoExtra, 255);
}

// Corte por choque (2026-12-01, orillas680: contra la roja 4.5 s a pw 255 con el encoder quieto; el antiatasco
// se rinde pero el lazo seguía subiendo). PWM >= CHOQUE_PWM_MIN sin moverse (|v| < ATASCO_V_MMS) por
// CHOQUE_MS => motor a 0 e integrador vacío, hasta que cambie el sentido o pidan PWM 0 (la recuperación sí sale).
const int           CHOQUE_PWM_MIN = 90;
const unsigned long CHOQUE_MS      = 1200;
bool choqueCortado = false;
int corteChoque(int velocidad) {
  static unsigned long t0 = 0; static int dirPrev = 0;
  const unsigned long now = millis();
  if (velocidad <= 0 || motorDirActual != dirPrev) { dirPrev = motorDirActual; t0 = now; choqueCortado = false; return velocidad; }
  if (choqueCortado) { lazoI = 0.0f; return 0; }
  if (velocidad < CHOQUE_PWM_MIN || fabsf(encVelMmS) >= ATASCO_V_MMS) { t0 = now; return velocidad; }
  if (now - t0 < CHOQUE_MS) return velocidad;
  choqueCortado = true; lazoI = 0.0f;
  Serial.println("[CHOQUE] motor cortado: PWM alto sin moverse");
  return 0;
}

void setMotorTope(int velocidad, int tope) {
  velocidad = constrain(velocidad, 0, tope);
  if (motorDirActual == -1 && MOTOR_REV_RAMPA_MS > 0 && velocidad > MOTOR_REV_RAMPA_MIN) {
    unsigned long t = millis() - motorDirMs;
    if (t < MOTOR_REV_RAMPA_MS) {
      velocidad = (int)map((long)t, 0, (long)MOTOR_REV_RAMPA_MS,
                           MOTOR_REV_RAMPA_MIN, velocidad);
    }
  }
#if MOTOR_LAZO_VEL && FOX_ENCODER
  {
    int pedido = velocidad;
    velocidad = lazoVelocidad(velocidad);
    if (parkArranquePwm > 0 && velocidad > 0) {
      const float v = max(0.0f, (float)motorDirActual * encVelMmS);   // en el sentido pedido: rodando al reves por la inercia del tramo anterior contaba como "ya se mueve" y el piso no entraba (orillas370: pw 31-48 parado al arrancar cada reversa)
      // el piso de movimiento solo mientras no llegue a la velocidad que el plan ya pide: no acelera de mas
      const int slotD = (parkPisoMov >= (PARK_PL_PISO_RECTO + PARK_PL_PISO_LOCK + 1) / 2) ? 1 : 0;
      if (parkDespInicio && v >= 25.0f) {   // despego: aprende con lo que costo
        if (PARK_PL_DESPEGUE_FRAC > 0.0f && parkDespPico > 0)
          parkDespAprendido[slotD] = min(max(parkDespAprendido[slotD], (int)lroundf(PARK_PL_DESPEGUE_FRAC * parkDespPico)), PARK_PL_DESPEGUE_MAX);
        parkDespInicio = false;
      }
      const bool despOn = parkDespInicio && PARK_PL_DESPEGUE_FRAC > 0.0f && (motorDirActual < 0 || (PARK_PL_DESPEGUE_FWD && tofMm[3] > PARK_PL_DESPEGUE_FWD_MM && millis() - PARK_S_TOFT(3) <= 80UL));
      if (v < 25.0f) velocidad = max(velocidad, despOn ? max(parkArranquePwm, parkDespAprendido[slotD]) : parkArranquePwm);
      else if (v < min(0.9f * vMando((float)pedido, motorDirActual), PARK_PL_PISO_VMAX)) velocidad = max(velocidad, parkPisoMov);
    }
    velocidad = antiAtasco(pedido, velocidad);
    if (parkArranquePwm > 0 && parkDespInicio) parkDespPico = max(parkDespPico, velocidad);
    velocidad = corteChoque(velocidad);
  }
#endif
#ifdef FOX_BANCO_SIN_MOTOR
  velocidad = 0;   // banco: probar el UART sin mover el motor
#endif
  ledcWrite(PWMA, velocidad);
  pwmActual = velocidad;
}

void setMotor(int velocidad) {
  setMotorTope(velocidad, MOTOR_MAX);
}

// Parking: PARK_R_PWM_LIBRE mientras rem (mm al corte) pase la zona de frenado; luego PWM 0 hasta la rapidez de
// base y base hasta el corte (cortes 591-602 a 82-114 mm/s, frenan 3-5 mm). Una vez en la zona no vuelve a acelerar.
int parkMandoLibre(int base, float rem, int dir, int tramo) {
  static int tramoPrev = -1; static bool lento = false, fue = false;
  if (tramo != tramoPrev) { tramoPrev = tramo; lento = false; fue = false; }
  const float v = fabsf(encVelMmS), vb = max(vMando((float)base, dir), 0.0f);
  const float zona = PARK_LIBRE_MARGEN_MM + v * PARK_LIBRE_LAT_S + max(0.0f, v * v - vb * vb) / (2.0f * PARK_LIBRE_DECEL);
  if (!lento && rem > zona) { fue = true; return max(base, tramo == 70 * 16 + 1 ? PARK_R_PWM_LIBRE_T1 : PARK_R_PWM_LIBRE); }
  lento = true;   // sin dato (rem < 0) tambien baja a base y no vuelve
  return (fue && v > vb + 20.0f) ? 0 : base;   // tramo que nunca fue rapido: igual que hoy
}

// Motor en coast (terminales flotando) — para frenar suave y dejar caer la
// back-EMF antes de invertir la dirección del puente H.
void motorCoast() {
  setMotor(0);
  digitalWrite(A1, LOW);
  digitalWrite(A2, LOW);
  motorDirActual = 0;
}

// El sello de tiempo solo se re-arma cuando la dirección CAMBIA de verdad; estas
// dos se llaman en cada vuelta del loop y si no, la rampa nunca avanzaría.
void motorAdelante() {
  digitalWrite(A1, HIGH); digitalWrite(A2, LOW);
  if (motorDirActual != 1) { motorDirActual = 1; motorDirMs = millis(); }
}
void motorReversa()  {
  digitalWrite(A1, LOW);  digitalWrite(A2, HIGH);
  if (motorDirActual != -1) { motorDirActual = -1; motorDirMs = millis(); }
}

// Mediana de las últimas 3 lecturas del sensor frontal. El HC-SR04 frontal
// tira picos (55 <-> 199) por multipath / eco perdido; la mediana los rechaza,
// el EMA no. Sin esto un pico espurio disparaba MANIOBRA antes de la esquina.
// 3 (no 5): con 5 el retraso de la mediana metía tarde el slowdown y el carro
// llegaba con poca pista a la esquina.
long med3(long a, long b, long c) {
  return max(min(a, b), min(max(a, b), c));
}

long medianaFront(long nueva) {
  static long buf[3] = {200, 200, 200};
  static int  idx = 0;
  buf[idx] = nueva;
  idx = (idx + 1) % 3;
  return med3(buf[0], buf[1], buf[2]);
}

// La MANIOBRA en curso es la 13 (la de la media vuelta para estacionar). Durante
// ella turnsCompleted todavía vale 12: finalizarManiobra() lo incrementa al cerrar.
bool esManiobra13() {
  return !MODO_CONTINUO
         && rondaObstaculos && PARK_MODO != PARK_NINGUNO && PARK_MEDIA_VUELTA
         && turnsCompleted == TURNS_PER_RACE;
}

// Decide dirección de giro (lado con hueco > umbralPared) y FORWARD vs REVERSE
// (según la distancia a la pared EXTERIOR, la que SÍ existe — el "sin pared"
// nunca se usa como número). La llama CRUCERO en el frame del trigger (para
// elegir el umbral frontal) y latchea con maniobraDecidida=true.
// Distancia a la pared EXTERIOR del giro que viene (la que SÍ existe) y de qué
// lado está. Misma lógica que usaba el preview de CRUCERO.
long distExteriorGiro(long distL, long distR, bool &extEsIzq) {
  if (primerGiro) {
    // Dirección ya latcheada -> la pared exterior es la del lado CONTRARIO
    // al giro (giro izq -> exterior = derecha/distR; giro der -> distL).
    // Su lectura DIRECTA, nunca un min(dL,dR): si el carro llega aplastado
    // contra la pared INTERIOR tras esquivar un cono (dL/dR interior corto)
    // el min tomaba esa interior -> preview FORWARD -> ventana frontal
    // ancha -> MANIOBRA ~35 cm antes de la pared (run 2026-09-09, vuelta 5).
    extEsIzq = !direccionIzquierda;
  } else if (direccionAproxLatch == 1) {
    extEsIzq = false;   // abrió IZQ -> giro a la izquierda -> exterior = derecha
  } else if (direccionAproxLatch == 2) {
    extEsIzq = true;    // abrió DER -> giro a la derecha -> exterior = izquierda
  } else {
    // 1ª esquina, dirección aún desconocida -> heurística por qué lado abre.
    bool _da = (distR > umbralPared), _ia = (distL > umbralPared);
    if      (_da && !_ia) extEsIzq = true;
    else if (_ia && !_da) extEsIzq = false;
    else                  extEsIzq = (distL < distR);
  }
  return extEsIzq ? distL : distR;
}

// Modo FORWARD/REVERSE con memoria de la aproximación: entra a FORWARD si la
// exterior estuvo pegada (<= HUG_CM) HUG_PEGADO_N lecturas seguidas, y solo lo
// suelta si se separa claro (>= HUG_CM + HUG_HIST_CM) HUG_SEPARADO_N lecturas.
// En la zona 21-25 cm se queda el modo previo: llegar a 21 tras venir a 15-18
// sigue siendo FORWARD, y el ruido de ±1 cm ya no voltea la decisión.
// Solo cuenta lecturas frescas del sonar exterior (el filtrado se repite
// entre pings y contaría doble).
void actualizarModoGiro(long de, bool fresca) {
  if (!fresca || de <= 0) return;
  if (de <= HUG_CM) {
    hugSeparadoStreak = 0;
    if (++hugPegadoStreak >= HUG_PEGADO_N) giroModoFwd = true;
  } else if (de >= HUG_CM + HUG_HIST_CM) {
    hugPegadoStreak = 0;
    if (++hugSeparadoStreak >= HUG_SEPARADO_N) giroModoFwd = false;
  } else {
    hugPegadoStreak   = 0;
    hugSeparadoStreak = 0;
  }
}

void resetModoGiro() {
  giroModoFwd       = false;
  hugPegadoStreak   = 0;
  hugSeparadoStreak = 0;
}

bool giroRapidoPermitido() {
  if (GIRO_RAPIDO_MODO == 0) return false;
  if (GIRO_RAPIDO_MODO == 1) return true;
  return piGr != 0;
}

float extWallTargetCrucero() {
  if (estado == CRUCERO && giroRapidoPermitido()) return GR_EXT_TARGET_CM;
  return EXT_WALL_TARGET_CM;
}

void latchDireccionGiro(long distL, long distR, bool &girarDer) {
  bool derAbierta = (distR > umbralPared);
  bool izqAbierta = (distL > umbralPared);
  if (primerGiro) {
    girarDer = !direccionIzquierda;
  } else {
    if      (direccionAproxLatch == 1) girarDer = false;
    else if (direccionAproxLatch == 2) girarDer = true;
    else if (derAbierta && !izqAbierta) girarDer = true;
    else if (izqAbierta && !derAbierta) girarDer = false;
    else                               girarDer = (distR > distL);
    primerGiro = true;
  }
  direccionIzquierda = !girarDer;
}

void entrarGiroRapido(long distL, long distR) {
  latchDireccionGiro(distL, distR, maniobraGirarDerGr);
  maniobraGirarDer = maniobraGirarDerGr;
  grIncl = constrain(anguloGyro, -MANIOBRA_INCL_ENTRADA_MAX_DEG, MANIOBRA_INCL_ENTRADA_MAX_DEG);
  anguloGyro = 0;
  float sg = maniobraGirarDerGr ? -1.0f : 1.0f;
  grObjetivo = sg * constrain(AngGiro - grIncl * sg, 70.0f, 110.0f);
  grHold     = 0;
  grEntryMs  = millis();
  integralGyro  = 0; prevErrorGyro = 0;
  piPurePursuit = false;
  estado        = GIRO_RAPIDO;
  Serial.print("-> GIRO_RAPIDO dir="); Serial.print(maniobraGirarDerGr ? "DER" : "IZQ");
  Serial.print(" obj="); Serial.println(grObjetivo, 1);
}

void actualizarOdometria() {
  float ds = 0.0f;
#if FOX_ENCODER
  int32_t cnt;
#if defined(FOX_SIL)
  cnt = sil_encoder_count();
#else
  cnt = leerEncoder();
#endif
  // Cuentas con signo (cuadratura x4): ds < 0 en reversa. 1/5.45 = 0.183 mm/cuenta.
  ds = (float)(cnt - encCountPrev) / ENC_CUENTAS_POR_MM;
  encCountPrev = cnt;
  {
    // Velocidad del encoder para el lazo: distancia acumulada / tiempo, con EMA.
    static unsigned long tv = 0;
    static float accV = 0.0f;
    unsigned long nowV = millis();
    accV += ds;
    if (tv == 0) { tv = nowV; accV = 0.0f; }
    else if (nowV - tv >= 5) {
      float dtv = (nowV - tv) / 1000.0f;
      float a = dtv / (LAZO_V_TAU_S + dtv);
      encVelMmS += (accV / dtv - encVelMmS) * a;
      tv = nowV; accV = 0.0f;
    }
  }
#else
  static unsigned long odomLastMs = 0;
  unsigned long now = millis();
  float dt = (odomLastMs == 0) ? 0.02f : (now - odomLastMs) / 1000.0f;
  odomLastMs = now;
  if (dt <= 0.0f) dt = 0.02f;
  float v_cmd = 0.0f;
  int dirOdom = motorDirActual;
  if (dirOdom == 0 && pwmActual > ODOM_PWM_0) {
    if (digitalRead(A1) && !digitalRead(A2))      dirOdom = 1;
    else if (!digitalRead(A1) && digitalRead(A2)) dirOdom = -1;
  }
  if (dirOdom != 0 && pwmActual > ODOM_PWM_0)
    v_cmd = ODOM_PWM_K * (float)(pwmActual - ODOM_PWM_0);
  if (dirOdom < 0) v_cmd = -v_cmd;
  float alpha = dt / ODOM_TAU_S;
  if (alpha > 1.0f) alpha = 1.0f;
  odomVfilt += (v_cmd - odomVfilt) * alpha;
  ds = odomVfilt * dt;
#endif
#if FOX_ENCODER
  // Rumbo medio del tick (punto medio): menos error que el rumbo final en curva.
  float yawMidRad = 0.5f * (anguloTotal + odomYawPrevDeg) * PI / 180.0f;
  odomYawPrevDeg = anguloTotal;
  odomMmF += ds;
  poseXf  += ds * cosf(yawMidRad);
  poseYf  += ds * sinf(yawMidRad);
  odomMm = (long)lroundf(odomMmF);
  poseX  = (long)lroundf(poseXf);
  poseY  = (long)lroundf(poseYf);
#else
  // Carro actual (modelo PWM): se deja idéntico a propósito mientras T8 afina
  // esquinas/parking sobre este comportamiento. Pierde el lateral de cada tick;
  // pasar a los acumuladores float de arriba cuando T8 cierre.
  odomMm += (long)lroundf(ds);
  float yawRad = anguloTotal * PI / 180.0f;
  poseX += (long)lroundf(ds * cos(yawRad));
  poseY += (long)lroundf(ds * sin(yawRad));
#endif
}

// Calibración estática de los laterales (2026-11-20, pared de la pista, carro paralelo, mediana de ~9
// lecturas de TofDiag con ROI 8 Short): leído -> real. Bien hasta 50 cm (−5..−20 mm); de 60 cm en
// adelante leen cada vez más corto (80 cm -> 669 / 695). Interpolación lineal; abajo del 1er punto
// se suma su error y arriba del último se sigue su pendiente, con tope en 1000 mm.
// Fuera del #if: el gemelo (sil_tof_mm) simula la misma lectura corta y pasa por aquí igual.
const bool TOF_LAT_CALIB = true;
const int  TOF_CAL_N = 8;
const int16_t TOF_CAL_REAL[TOF_CAL_N] = {100, 200, 300, 400, 500, 600, 700, 800};
const int16_t TOF_CAL_LEIDO[2][TOF_CAL_N] = {
  {95, 193, 292, 380, 481, 559, 626, 669},   // L (60 cm: media de 555 y 563)
  {97, 193, 295, 395, 488, 571, 653, 695},   // R
};
// Tabla en uso: la del firmware o la que mandó el dashboard (CALT, guardada en NVS "foxcal").
int16_t tofCalLeido[2][TOF_CAL_N] = {
  {95, 193, 292, 380, 481, 559, 626, 669},
  {97, 193, 295, 395, 488, 571, 653, 695},
};
bool tofCalNvs[2] = {false, false};
int corregirToF(int i, int mm) {
  if (!TOF_LAT_CALIB || i > 1 || mm < 0) return mm;
  const int16_t *l = tofCalLeido[i];
  if (mm <= l[0]) return mm + (TOF_CAL_REAL[0] - l[0]);
  int k = 1;
  while (k < TOF_CAL_N - 1 && mm > l[k]) k++;
  float r = TOF_CAL_REAL[k - 1] + (float)(mm - l[k - 1]) * (TOF_CAL_REAL[k] - TOF_CAL_REAL[k - 1]) / (float)(l[k] - l[k - 1]);
  return r > 1000.0f ? 1000 : (int)(r + 0.5f);
}

// ── Calibración de los ToF laterales desde el dashboard (solo antes del READY) ──
//   CALQ                     -> "CALQ L=.. R=.. src=fw|nvs"
//   CALT,<0|1>,v0,...,v7     -> lecturas CRUDAS a 100..800 mm; se guarda en NVS y se usa ya
//   CALT,<0|1>,FW            -> vuelve a la tabla del firmware (borra la de NVS)
// La tabla tiene que crecer estrictamente y quedar dentro de ±25 % de la distancia real.
#if !defined(FOX_SIL)
#include <Preferences.h>
#endif
void tofCalCargar() {
#if !defined(FOX_SIL)
  Preferences pr;
  if (!pr.begin("foxcal", true)) return;
  for (int i = 0; i < 2; i++) {
    int16_t t[TOF_CAL_N];
    char k[4] = {'t', (char)('0' + i), 0, 0};
    if (pr.getBytesLength(k) == sizeof(t) && pr.getBytes(k, t, sizeof(t)) == sizeof(t)) {
      memcpy(tofCalLeido[i], t, sizeof(t));
      tofCalNvs[i] = true;
    }
  }
  pr.end();
#endif
}
void tofCalResponder() {
  Serial2.print("CALQ");
  for (int i = 0; i < 2; i++) {
    Serial2.print(i == 0 ? " L=" : " R=");
    for (int k = 0; k < TOF_CAL_N; k++) { if (k) Serial2.print('/'); Serial2.print(tofCalLeido[i][k]); }
  }
  Serial2.print(" src="); Serial2.print(tofCalNvs[0] ? "nvs" : "fw"); Serial2.print('/'); Serial2.println(tofCalNvs[1] ? "nvs" : "fw");
}
void tofPerfilCargar() {
#if !defined(FOX_SIL)
  Preferences pr;
  if (!pr.begin("foxcal", true)) return;
  uint8_t v = pr.getUChar("pc", 0);
  pr.end();
  tofPerfil = v < TOF_N_PERFILES ? v : 0;
#endif
}
void tofPerfilAplicar() {
#if FOX_TOF && !defined(FOX_SIL)
  VL53L1X *dev[TOF_N] = {&tofL, &tofR, &tofB, &tofF};
  for (int i = 0; i < TOF_N; i++) {
    if (!tofOk[i]) continue;
    const uint16_t ms = i < 3 ? tofLatMs() : tofFrenteMs();
    dev[i]->stopContinuous();
    dev[i]->setMeasurementTimingBudget((uint32_t)ms * 1000UL);
    dev[i]->startContinuous(ms);
  }
#endif
}
void tofCalComando(const String &line) {
  if (line.startsWith("CALQ")) { tofCalResponder(); return; }
  if (line.startsWith("CALP")) {   // CALP? = consulta; CALP,n = cambia el perfil de los ToF
    if (line.startsWith("CALP,")) {
      int v = line.substring(5).toInt();
      if (v < 0 || v >= TOF_N_PERFILES) { Serial2.println("CALP error perfil"); return; }
      tofPerfil = (uint8_t)v;
#if !defined(FOX_SIL)
      Preferences pr;
      if (pr.begin("foxcal", false)) { pr.putUChar("pc", tofPerfil); pr.end(); }
#endif
      tofPerfilAplicar();
      Serial.print("ToF perfil "); Serial.println(TOF_PERFIL_NOM[tofPerfil]);
    }
    Serial2.print("CALP perfil="); Serial2.print(tofPerfil); Serial2.print(" nombre="); Serial2.print(TOF_PERFIL_NOM[tofPerfil]);
    Serial2.println(" fw=obs");
    return;
  }
  if (!line.startsWith("CALT,")) return;
  int p = 5, c = line.indexOf(',', p);
  if (c < 0) { Serial2.println("CALT error formato"); return; }
  int i = line.substring(p, c).toInt();
  if (i < 0 || i > 1) { Serial2.println("CALT error sensor"); return; }
  String resto = line.substring(c + 1);
  int16_t t[TOF_CAL_N];
  if (resto.startsWith("FW")) {
    memcpy(t, TOF_CAL_LEIDO[i], sizeof(t));
  } else {
    int n = 0; p = 0;
    while (n < TOF_CAL_N && p <= (int)resto.length()) {
      int c2 = resto.indexOf(',', p);
      t[n++] = (int16_t)resto.substring(p, c2 < 0 ? resto.length() : c2).toInt();
      if (c2 < 0) break;
      p = c2 + 1;
    }
    if (n != TOF_CAL_N) { Serial2.println("CALT error n"); return; }
    for (int k = 0; k < TOF_CAL_N; k++) {
      if ((k && t[k] <= t[k - 1]) || t[k] < TOF_CAL_REAL[k] * 3 / 4 || t[k] > TOF_CAL_REAL[k] * 5 / 4) {
        Serial2.print("CALT error tabla k="); Serial2.println(k); return;
      }
    }
  }
  memcpy(tofCalLeido[i], t, sizeof(t));
  bool fw = resto.startsWith("FW");
#if !defined(FOX_SIL)
  Preferences pr;
  if (pr.begin("foxcal", false)) {
    char k[4] = {'t', (char)('0' + i), 0, 0};
    if (fw) pr.remove(k); else pr.putBytes(k, t, sizeof(t));
    pr.end();
  }
#endif
  tofCalNvs[i] = !fw;
  Serial2.print("CALT ok "); Serial2.println(i);
  tofCalResponder();
}

#if FOX_TOF && !defined(FOX_SIL)
// Varios VL53 en el mismo I2C: todos en reset (XSHUT bajo) y se despiertan de a
// uno para darle a cada uno su dirección antes de despertar el siguiente.
// Tasa del ToF (VL53L1X). La librería de Pololu fija en init() un presupuesto de
// 50 ms y startContinuous(33) solo cambia el periodo entre mediciones, que no puede
// ser menor que el presupuesto: antes de este cambio el ToF corría a ~20 Hz, no a
// 30. Hay que fijar el presupuesto ANTES de startContinuous. Mínimo según ST:
// 20 ms en modo Short (hasta 50 Hz, alcance ~1.3 m, mejor con luz ambiente) y
// 33 ms en Long (30 Hz, hasta 4 m). El pasillo mide 1 m: laterales y trasero en
// Short; el frontal ve la pared del fondo, queda en Long. Más allá de ~1.3 m los
// laterales/trasero devuelven estado inválido (-1). El lazo principal debe tardar
// menos que el periodo para aprovecharlo (ver pulseIn bloqueante de los HC-SR04).
const bool TOF_LAT_TRAS_SHORT      = true;   // false = todos en Long como antes
const uint16_t TOF_LAT_TRAS_MS     = 20;     // presupuesto = periodo, modo Short (perfil 0; ver tofPerfil)
const uint16_t TOF_FRENTE_MS       = 33;     // presupuesto = periodo, modo Long (perfil 0)
uint16_t tofLatMs()    { return tofPerfil == 2 ? 50 : tofPerfil == 1 ? 33 : TOF_LAT_TRAS_MS; }
uint16_t tofFrenteMs() { return tofPerfil >= 1 ? 50 : TOF_FRENTE_MS; }
// ROI de los laterales/trasero (SPADs por lado, 4..16). El default de la librería es 16: con el
// sensor a la altura del carro el cono ve el piso y lee corto de lejos (estática 2026-10-21, ToF
// izq. contra pared negra: ROI 16 da −50 mm a 60 cm y −190 a 80; ROI 8 da −8 y −40). Corridas
// 35–42: tR −111..−214 y tL −68..−95 mm a 57–72 cm. RondaAbierta/SeguirRuta ya usaban 8.
// 0 = no tocar (default 16). El frontal (Long) se queda en 16.
const uint8_t  TOF_LAT_TRAS_ROI    = 8;
// Aceptar status 2 en los Short (ver leerToF). Tope por si sin pared (esquina abierta) da algo raro:
// el Short no alcanza mucho más de ~1.3 m y en estática a 80 cm aún daba la distancia buena.
const bool     TOF_LAT_ACEPTA_ST2  = true;
const uint16_t TOF_LAT_ST2_MAX_MM  = 900;

static bool initUnToF(VL53L1X &dev, int xshut, uint8_t addr, const char *nombre,
                      bool corto, uint8_t roi = TOF_LAT_TRAS_ROI) {
  digitalWrite(xshut, HIGH);
  delay(10);
  dev.setTimeout(500);
  if (!dev.init()) {
    // De vuelta a reset: si se queda despierto ocupa 0x29 y el siguiente que se arranque choca con él.
    digitalWrite(xshut, LOW);
    Serial.print("ToF "); Serial.print(nombre); Serial.println(" fail"); return false;
  }
  dev.setAddress(addr);
  const bool usaShort = corto && TOF_LAT_TRAS_SHORT;
  const uint16_t ms = usaShort ? tofLatMs() : (corto ? 33 : tofFrenteMs());
  dev.setDistanceMode(usaShort ? VL53L1X::Short : VL53L1X::Long);
  if (usaShort && roi > 0) dev.setROISize(roi, roi);
  if (!dev.setMeasurementTimingBudget((uint32_t)ms * 1000UL)) {
    Serial.print("ToF "); Serial.print(nombre); Serial.println(" presupuesto rechazado");
  }
  dev.startContinuous(ms);
  return true;
}

// ── Salud de los ToF (2026-11-20, runs 108/109) ──────────────────────────────
// En 108 y 109 el derecho arrancó, dio UNA lectura (660/690) y no volvió a tener
// dataReady() en toda la corrida: el carro manejó con ese valor congelado y chocó
// en la esquina 2. Con TofDiag (mismo modo/ROI) los 4 leen bien. Para saber la
// causa y que no vuelva a chocar:
//  - Cada ToF lleva la hora de su última lectura nueva. Si pasan TOF_STALE_MS sin
//    dato, tofMm = -1 (la localización deja de usar el valor viejo) y se mira el
//    bus: 'd' = contesta en su dirección pero no mide, 'z' = algo contesta en
//    0x29 (el sensor se reinició: bajón en su 3.3 V o pulso en XSHUT, perdió la
//    dirección), 'n' = nadie contesta, 'x' = no arrancó (init falló).
//  - Cada TOF_REINIT_MS se reintenta: XSHUT bajo de los caídos (libera 0x29) y
//    se arrancan de nuevo uno por uno. Bloquea ~15-25 ms por sensor, solo cuando
//    hay uno caído.
//  ACK: tfh=L/R/B/F estado (o = bien), tfa= mayor edad del dato en ms desde el ACK
//  anterior, tfr= reinicios acumulados, tfi= init al arrancar (1 = OK), rst= razón
//  del último reinicio del ESP (esp_reset_reason: 1 encendido, 3 software, 4 pánico,
//  5-7 watchdog, 9 brownout).
const unsigned long TOF_STALE_MS  = 250;
const unsigned long TOF_REINIT_MS = 1000;
const uint8_t TOF_LAT_ROI_PARK    = 16;     // ROI de los laterales en el parking (ver tofLatConoPark)
const uint8_t TOF_ADDR[TOF_N]  = {0x30, 0x31, 0x32, 0x33};
const int     TOF_XS[TOF_N]    = {TOF_XSHUT_L, TOF_XSHUT_R, TOF_XSHUT_B, TOF_XSHUT_F};
const char   *TOF_NOM[TOF_N]   = {"L", "R", "B", "F"};
char          tofEstado[TOF_N] = {'x', 'x', 'x', 'x'};
unsigned long tofUltimoMs[TOF_N]  = {0, 0, 0, 0};
unsigned long tofEdadMax[TOF_N]   = {0, 0, 0, 0};
uint16_t      tofReinicios[TOF_N] = {0, 0, 0, 0};
bool          tofInitBoot[TOF_N]  = {false, false, false, false};
unsigned long tofUltimoReintento = 0;
bool          tofRoiPark = false;   // tofLatConoPark() ya cambió la ROI de los laterales

static bool i2cContesta(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void initToF() {
  for (int i = 0; i < TOF_N; i++) { pinMode(TOF_XS[i], OUTPUT); digitalWrite(TOF_XS[i], LOW); }
  delay(10);
  // Si uno falla se sigue con los demás (antes un fallo dejaba a los siguientes
  // en reset); el que falló queda en -1.
  tofOk[0] = initUnToF(tofL, TOF_XSHUT_L, 0x30, "L", true);
  tofOk[1] = initUnToF(tofR, TOF_XSHUT_R, 0x31, "R", true);
  tofOk[2] = initUnToF(tofB, TOF_XSHUT_B, 0x32, "B", true);
  tofOk[3] = initUnToF(tofF, TOF_XSHUT_F, 0x33, "F", false);
  unsigned long ahora = millis();
  for (int i = 0; i < TOF_N; i++) {
    tofInitBoot[i] = tofOk[i];
    tofEstado[i]   = tofOk[i] ? 'o' : 'x';
    tofUltimoMs[i] = ahora;
  }
  tofUltimoReintento = ahora;
}

// Rearranca los ToF caídos (tofEstado != 'o'). Todos los caídos se ponen en reset
// primero para que ninguno ocupe 0x29 mientras se arranca otro.
static void reintentarToF() {
  VL53L1X *dev[TOF_N] = {&tofL, &tofR, &tofB, &tofF};
  bool caido[TOF_N];
  bool alguno = false;
  for (int i = 0; i < TOF_N; i++) {
    caido[i] = tofEstado[i] != 'o';
    if (caido[i]) { digitalWrite(TOF_XS[i], LOW); alguno = true; }
  }
  if (!alguno) return;
  delay(2);
  for (int i = 0; i < TOF_N; i++) {
    if (!caido[i]) continue;
    *dev[i] = VL53L1X();   // el objeto vuelve a 0x29, igual que el sensor recién despertado
    uint8_t roi = (i < 2 && tofRoiPark) ? TOF_LAT_ROI_PARK : TOF_LAT_TRAS_ROI;
    tofOk[i] = initUnToF(*dev[i], TOF_XS[i], TOF_ADDR[i], TOF_NOM[i], i < 3, roi);
    tofReinicios[i]++;
    tofEstado[i] = tofOk[i] ? 'o' : 'x';
    tofUltimoMs[i] = millis();
  }
}

void leerToF() {
  VL53L1X *dev[TOF_N] = {&tofL, &tofR, &tofB, &tofF};
  unsigned long ahora = millis();
  bool hayCaido = false;
  for (int i = 0; i < TOF_N; i++) {
    // El caído no se consulta (cada dataReady() a un sensor ausente son
    // transacciones I2C sin respuesta por loop): se reintenta abajo.
    if (!tofOk[i] || tofEstado[i] != 'o') { tofMm[i] = -1; hayCaido = true; continue; }
    unsigned long t0 = micros();
    if (dev[i]->dataReady()) {
      uint16_t mm = dev[i]->read(false);
      uint8_t st = dev[i]->ranging_data.range_status;
      tofRx[i]  = (int)mm;
      tofSt[i]  = st;
      tofSig[i] = (int)lroundf(dev[i]->ranging_data.peak_signal_count_rate_MCPS * 1000.0f);
      tofAmb[i] = (int)lroundf(dev[i]->ranging_data.ambient_count_rate_MCPS * 1000.0f);
      // Laterales/trasero (Short, i < 3): el status 2 (poca señal) también es la distancia correcta
      // (estática 2026-10-21, NOTAS_TOF.md: a 60-80 cm TODO sale status 2 con −8/−40 mm de error).
      // Solo status 0 dejaba 4-12 % de lecturas válidas con ROI 8 (2026-11-12). El frontal (Long)
      // sigue solo con 0: su status 2 lee ~+20 cm.
      bool corto = (i < 3) && TOF_LAT_TRAS_SHORT;
      bool ok = (st == 0) || (corto && TOF_LAT_ACEPTA_ST2 && st == 2 && mm <= TOF_LAT_ST2_MAX_MM);
      tofRaw[i] = ok ? (int)mm : -1;
      tofMm[i] = ok ? corregirToF(i, (int)mm) : -1;
      tofUltimoMs[i] = ahora;
    }
    unsigned long dt = micros() - t0;
    if (dt > tofUsMax[i]) tofUsMax[i] = dt;
    unsigned long edad = ahora - tofUltimoMs[i];
    if (edad > tofEdadMax[i]) tofEdadMax[i] = edad;
    if (edad > TOF_STALE_MS) {
      // Sin dato nuevo: no usar el último valor y anotar qué pasa en el bus.
      tofMm[i] = -1;
      if (i2cContesta(TOF_ADDR[i]))   tofEstado[i] = 'd';
      else if (i2cContesta(0x29))     tofEstado[i] = 'z';
      else                            tofEstado[i] = 'n';
      Serial.print("ToF "); Serial.print(TOF_NOM[i]); Serial.print(" sin datos: ");
      Serial.println(tofEstado[i]);
      hayCaido = true;
    }
  }
  if (hayCaido && ahora - tofUltimoReintento >= TOF_REINIT_MS) {
    tofUltimoReintento = ahora;
    reintentarToF();
  }
}
#endif
#if FOX_TOF && defined(FOX_SIL)
char tofEstado[4] = {'o', 'o', 'o', 'o'};   // gemelo: ToF sanos (la fase 70/1 lo lee)
#endif

// Vigilancia de la esquina de CRUCERO (caídas del lateral + latch de dirección
// de aproximación) desde cero. Se llama al entrar/salir de CRUCERO.
void resetVigilanciaEsquina() {
  contadorFront       = 0;
  contadorGrFront     = 0;
  lateralWatchActivo  = false;
  lateralOpenStreak   = 0;
  lateralDropCount    = 0;
  giroSucioArmado     = false;
  direccionAproxLatch = 0;
  aproxOpenStreakIzq  = 0;
  aproxOpenStreakDer  = 0;
  cruceroDfPrev       = 0;
}

// SIGUIENDO/RECUPERANDO -> CRUCERO.
void entrarCrucero() {
  resetVigilanciaEsquina();
  cruceroEntryMs = millis();
  cruceroCerca   = false;   // fuerza el edge-detect de la 1ª frame de CRUCERO
  estado         = CRUCERO;
}

void decidirManiobra(long distL, long distR) {
  bool girarDer;
  latchDireccionGiro(distL, distR, girarDer);
  maniobraGirarDer = girarDer;

  // ── FWD vs REVERSE ── el MISMO modo que eligió la ventana frontal del preview
  //    (giroModoFwd, con memoria de la aproximación), no la lectura instantánea:
  //    antes eran dos lecturas distintas y en el límite se contradecían
  //    (orillas1188 giro 4). distExt se sigue guardando para maniobraRetroceso.
  long distExt = maniobraGirarDer ? distL : distR;
  maniobraDistExt  = distExt;
  maniobraReversa  = !giroModoFwd;
  maniobraRetrocedeAntes = false;
  // Si toca FORWARD con la pared de enfrente ya encima, el arco no cabe (se
  // incrusta en fase 1): retrocede recto primero (ver FWD_REARMA_CM). Con
  // FWD_REARMA_CM = 0, comportamiento viejo: pivote en REVERSA.
  if (!maniobraReversa && distF_filtrada > 0 && distF_filtrada <= FWD_MIN_FRONT_CM) {
    Serial.print("[HUG] FORWARD sin espacio (dF="); Serial.print((long)distF_filtrada);
    if (FWD_REARMA_CM > 0) {
      maniobraRetrocedeAntes = true;
      Serial.println(") -> retrocede recto y arco FORWARD");
    } else {
      maniobraReversa = true;
      Serial.println(") -> REVERSE");
    }
  }

  // ── ¿RETROCEDER un poco DESPUÉS de la maniobra? ── solo si la pared exterior
  //    (la que sigo) tiene holgura: > MANIOBRA_BACKOFF_MIN_CM. Si voy pegado a
  //    ella, retroceder recto no me separa de la recta nueva, solo raspa.
  maniobraRetroceso = (maniobraDistExt > MANIOBRA_BACKOFF_MIN_CM);

  maniobraDecidida = true;
}

void servoRumboPark(float rumboRef) {
  float out = PARK_KP_ANG * (rumboRef - anguloGyro) - PARK_KD_RATE * gyroRate;
  out = constrain(out, (float)-PARK_SERVO_MAX, (float)PARK_SERVO_MAX);
  escribirServo(constrain(centroServo + (int)out, SERVO_MIN_DEG, SERVO_MAX_DEG));
}

// ── Trim de rumbo contra la pared (ver el bloque PARK_TRIM_*) ────────────────
void parkTrimReset() {
  parkCenterCnt    = 0;
  parkPoste1Ms     = 0;
  parkVelCmS       = 0.0f;
  parkAtoroDisparo = false;
  parkTrimMedN     = 0;
  parkTrimMedIdx   = 0;
  parkTrimPared = 0.0f;
  parkTrimListo = false;
  parkTrimUpd   = 0;
  parkTrimN     = 0;
  parkTrimIdx   = 0;
}

// Una muestra LIMPIA de pared (sin poste, sin eco perdido). Cuando la ventana
// se llena saca la pendiente por mínimos cuadrados y actualiza la estimación.
void parkTrimMuestra(long ext, float ang, unsigned long ahora, float haciaPared) {
  if (PARK_TRIM_VEL_CM_S <= 1.0f) return;
  parkTrimD[parkTrimIdx] = ext;
  parkTrimA[parkTrimIdx] = ang;
  parkTrimT[parkTrimIdx] = ahora;
  parkTrimV[parkTrimIdx] = (pwmActual - 42.1f) * 0.402f;   // cm/s, línea del gemelo
  parkTrimIdx = (parkTrimIdx + 1) % PARK_TRIM_N;   // ahora apunta a la MÁS VIEJA
  if (parkTrimN < PARK_TRIM_N) { parkTrimN++; return; }

  unsigned long t0 = parkTrimT[parkTrimIdx];
  float st = 0, sd = 0, stt = 0, std_ = 0, sa = 0, sv = 0;
  for (int i = 0; i < PARK_TRIM_N; i++) {
    float t = (float)(long)(parkTrimT[i] - t0) / 1000.0f;
    float d = (float)parkTrimD[i];
    st += t; sd += d; stt += t * t; std_ += t * d; sa += parkTrimA[i];
    sv += parkTrimV[i];
  }
  float n   = (float)PARK_TRIM_N;
  float den = n * stt - st * st;
  if (den < 1e-3f) return;                    // ventana sin span de tiempo
  float pend   = (n * std_ - st * sd) / den;  // cm/s (+ = alejándose de la pared)
  float angMed = sa / n;
  // phi = asin(pend/v). La constante está calibrada al escaneo lento; si la
  // ventana se llenó a PWM 255, v~86 y dividir por 31 satura phi: el candado
  // de armado tira el poste bueno. Ahí se usa la v media de la ventana.
  float vUse = sv / n;
  if (vUse < PARK_TRIM_VEL_CM_S + 20.0f) vUse = PARK_TRIM_VEL_CM_S;
  float sn  = constrain(pend / vUse, -0.6f, 0.6f);
  float phi = -haciaPared * degrees(asin(sn));
  float medido = constrain(angMed - phi, -PARK_TRIM_MAX_DEG, PARK_TRIM_MAX_DEG);

  parkTrimUpd++;
  if (parkTrimUpd == 1) parkTrimPared  = medido;                               // arranque directo
  else                  parkTrimPared += PARK_TRIM_ALPHA * (medido - parkTrimPared);
  if (parkTrimUpd >= PARK_TRIM_LISTO_N) parkTrimListo = true;

  parkTrimMed[parkTrimMedIdx] = parkTrimPared;
  parkTrimMedIdx = (parkTrimMedIdx + 1) % PARK_TRIM_MED_N;
  if (parkTrimMedN < PARK_TRIM_MED_N) parkTrimMedN++;
}

// Mediana de las últimas estimaciones (ver PARK_TRIM_MED_N). Con menos de 3
// muestras devuelve el valor vivo, así no hay hueco al arrancar.
float parkTrimMediana() {
  if (parkTrimMedN < 3) return parkTrimPared;
  float v[PARK_TRIM_MED_N];
  for (int i = 0; i < parkTrimMedN; i++) v[i] = parkTrimMed[i];
  for (int i = 0; i < parkTrimMedN; i++)
    for (int j = i + 1; j < parkTrimMedN; j++)
      if (v[j] < v[i]) { float t = v[i]; v[i] = v[j]; v[j] = t; }
  return v[parkTrimMedN / 2];
}

// Dispersión (max-min) de esas mismas estimaciones -> ACK tps=. Grande = el trim
// todavía no se asienta y el latch es una lotería.
float parkTrimSpread() {
  if (parkTrimMedN < 2) return 0.0f;
  float mn = parkTrimMed[0], mx = parkTrimMed[0];
  for (int i = 1; i < parkTrimMedN; i++) {
    if (parkTrimMed[i] < mn) mn = parkTrimMed[i];
    if (parkTrimMed[i] > mx) mx = parkTrimMed[i];
  }
  return mx - mn;
}

// Rumbo que hay que perseguir para ir PARALELO a la pared (0 si aún no se mide).
float parkRumboParalelo() { return parkTrimListo ? parkTrimPared : 0.0f; }

// ── Anti-atoro (ver el bloque PARK_ATORO_*) ─────────────────────────────────
// Llamar cada loop dentro de una fase de reversa, con el parkFaseMs de esa fase.
// true = el rumbo lleva PARK_ATORO_MS sin moverse PARK_ATORO_DEG => el carro topó.
// Mientras siga girando se re-arma sola, así que no necesita inicialización aparte.
bool giroAtorado(unsigned long faseMs, unsigned long graciaMs,
                 float &angRef, unsigned long &msRef) {
  if (PARK_ATORO_DEG <= 0.0f) return false;          // desactivado
  unsigned long ahora = millis();
  if (ahora - faseMs < graciaMs) {                   // gracia de entrada: solo arma
    angRef = anguloGyro;
    msRef  = ahora;
    return false;
  }
  if (fabs(anguloGyro - angRef) >= PARK_ATORO_DEG) { // sigue girando
    angRef = anguloGyro;
    msRef  = ahora;
    return false;
  }
  return (ahora - msRef >= PARK_ATORO_MS);
}
bool parkAtoroDetecta(unsigned long faseMs) {
  return giroAtorado(faseMs, PARK_ATORO_GRACIA_MS, parkAtoroAng, parkAtoroMs);
}

// Red de seguridad trasera de las reversas del paralelo (ver PARK_ATRAS_MIN_CM).
// Sin FOX_TOF, distB_filtrada se queda en -1 y esto siempre da false (inerte).
// Reversa del zigzag/centrado (2026-11-23, carro 4209/4402: tB crudo 15-17 mm, toca la madera de atrás):
// el corte usaba distB_filtrada (EMA, atrasado) contra 2 cm sin ver la inclinación. Ahora: holgura de la
// esquina de la cola con el ToF crudo, theta (tope PARK_PL_TOF_TH_MAX) y lo que avanza en la latencia.
const bool  PARK_PL_ATRAS_ESQ   = true;
const float PARK_PL_ATRAS_LAG_S = 0.25f;   // 12-09: 0.15 -> 0.25. La 52 corta a 154-173 mm/s y rueda 42-48 mm (tB 82-89 -> 37-41) en 235505/000403/000625: 0.15 contaba 26
float parkColaEsqMm(float th) {
  float dB = (tofMm[2] > 0 && tofMm[2] < 300) ? tofMm[2] / 10.0f : distB_filtrada;
  if (dB <= 0.0f) return 1e9f;
  float a = min(fabsf(th), PARK_PL_TOF_TH_MAX) * 0.0174533f;
  return 10.0f * (dB * cosf(a) - PARK_TOF_COLA_CM - 6.3f * sinf(a)) - fabsf(encVelMmS) * PARK_PL_ATRAS_LAG_S;
}

// Nariz contra la madera de enfrente medida por el ToF frontal (como parkColaEsqMm; esquina = 6.5 cm*sin). -1 sin lectura.
float parkNarizEsqMm(float th) {
  if (tofMm[3] <= 0 || tofMm[3] >= 300) return -1.0f;
  float a = fabsf(th) * 0.0174533f;
  return 10.0f * (tofMm[3] / 10.0f * cosf(a) - 0.7f - 6.5f * sinf(a)) - max(encVelMmS, 0.0f) * PARK_PL_FRENTE_LAG_S;
}

bool parkAtrasPegado() {
  return distB_filtrada > 0.0f && distB_filtrada <= PARK_ATRAS_MIN_CM;
}

// Red de seguridad propia de los swings A/C del PARK_PARALELO_REV (ver
// PARK_REV_ATRAS_MIN_CM): umbral más chico que parkAtrasPegado() porque el
// ToF trasero gira CON el carro y a medio swing ya no mira al fondo.
bool parkRevAtrasPegado() {
  return distB_filtrada > 0.0f && distB_filtrada <= PARK_REV_ATRAS_MIN_CM;
}

// Ruta A (T15b): ¿las fases de distancia van por encoder? y cuánto lleva la fase.
bool parkUsaEncoder() { return FOX_ENCODER && PARK_POR_ENCODER; }
float parkRecorridoMm() { return fabsf((float)(odomMm - parkOdom0)); }
// Fin de una fase de distancia: mm del encoder (con timeout) o el tiempo de antes.
bool parkFinTramo(float mm, unsigned long ms) {
  if (parkUsaEncoder())
    return parkRecorridoMm() >= mm || (millis() - parkFaseMs >= PARK_FASE_DIST_TIMEOUT_MS);
  return millis() - parkFaseMs >= ms;
}

// ── Cierre de ESTACIONANDO (apaga motor, centra servo y finaliza carrera) ─────
#if FOX_TOF && FOX_ENCODER
// ── Log del parking hacia la Pi (Serial2): sale en el "esp" del _tele.jsonl ─────────────────────────
// PL  cada PARK_PLOG_MS durante las fases 60/61/70/50-59:
//     PL,ms,fase,tramo,srv,dir,pwm,od(mm*10),v(mm/s),yaw(deg*100, anguloGyro),ref(deg*100),tL,tR,tB,tF,edadL,edadR,edadB,edadF,perdidos,pared(mm),integral(servo*10)
//     ... 22-28 acel. BNO; 29-32 (12-09): tF crudo (mm, cualquier status), status del tF, esquina de la cola y de la nariz SIN lag
//     (mm a la madera por geometria = parkColaEsqMm/parkNarizEsqMm + v*lag; 9999 / -1 = sin lectura)
// PEV en cada evento (madera, corte de tramo, fin): PEV,ms,fase,tramo,motivo,od(mm*10),yaw*100,tL,tR,tB,tF,v
// Solo escribe si cabe en el buffer de TX (no bloquea el loop); los que no caben cuentan en "perdidos".
const bool          PARK_PLOG    = true;
const unsigned long PARK_PLOG_MS = 20;
unsigned long parkPLogMs = 0, parkPLogPerd = 0;
int parkPLogTramo() {
  if (parkFase == 60 || parkFase == 61 || parkFase == 63) return parkGSub;
  if (parkFase == 70) return parkRLeg;
  if (parkFase >= 50 && parkFase <= 59) return parkSLeg;
  return -1;
}
int parkPLogEdad(int i) {
  const unsigned long e = millis() - PARK_S_TOFT(i);
  return e > 999UL ? 999 : (int)e;
}
void parkPLog() {
  if (!PARK_PLOG) return;
  if (!(parkFase == 60 || parkFase == 61 || parkFase == 62 || parkFase == 63 || parkFase == 70 || (parkFase >= 50 && parkFase <= 59))) return;
  if (millis() - parkPLogMs < PARK_PLOG_MS) return;
  parkPLogMs = millis();
  char b[280];
  // columnas 22-28 (12-08): acel. BNO desde el renglon anterior: n paquetes, x media/min/max, y media/min/max (mg)
  const int accN = parkAccN;
  const int axM = accN ? (int)(parkAxSum / accN) : 0, ayM = accN ? (int)(parkAySum / accN) : 0;
  const int axLo = accN ? parkAxMin : 0, axHi = accN ? parkAxMax : 0, ayLo = accN ? parkAyMin : 0, ayHi = accN ? parkAyMax : 0;
  parkAxSum = parkAySum = 0; parkAccN = 0; parkAxMin = parkAyMin = 32767; parkAxMax = parkAyMax = -32768;
  const float thL = anguloGyro - parkRumboRef;
  const float colaL = parkColaEsqMm(thL), narizL = parkNarizEsqMm(thL);
  const int cola0 = colaL > 1e8f ? 9999 : (int)lroundf(colaL + fabsf(encVelMmS) * PARK_PL_ATRAS_LAG_S);
  const int nariz0 = (tofMm[3] <= 0 || tofMm[3] >= 300) ? -1 : (int)lroundf(narizL + max(encVelMmS, 0.0f) * PARK_PL_FRENTE_LAG_S);
  const int n = snprintf(b, sizeof(b), "PL,%lu,%d,%d,%d,%d,%d,%ld,%d,%ld,%ld,%d,%d,%d,%d,%d,%d,%d,%d,%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
    millis(), parkFase, parkPLogTramo(), ultimoServo, motorDirActual, pwmActual,
    lroundf(odomMmF * 10.0f), (int)lroundf(encVelMmS), lroundf(anguloGyro * 100.0f), lroundf(parkRumboRef * 100.0f),
    tofMm[0], tofMm[1], tofMm[2], tofMm[3], parkPLogEdad(0), parkPLogEdad(1), parkPLogEdad(2), parkPLogEdad(3), parkPLogPerd,
    (int)lroundf(parkGPared), (int)lroundf(parkGI * 10.0f), accN, axM, axLo, axHi, ayM, ayLo, ayHi,
    tofRx[3], (int)tofSt[3], cola0, nariz0);
#if !defined(FOX_SIL)   // el shim SIL del gemelo no tiene Serial2.write/availableForWrite
  if (n > 0 && n < (int)sizeof(b) && Serial2.availableForWrite() > n) Serial2.write((const uint8_t *)b, n); else parkPLogPerd++;
#endif
}
void parkPEv(const char *motivo) {
  if (!PARK_PLOG) return;
  char b[180];
  const int n = snprintf(b, sizeof(b), "PEV,%lu,%d,%d,%s,%ld,%ld,%d,%d,%d,%d,%d\n",
    millis(), parkFase, parkPLogTramo(), motivo, lroundf(odomMmF * 10.0f), lroundf(anguloGyro * 100.0f),
    tofMm[0], tofMm[1], tofMm[2], tofMm[3], (int)lroundf(encVelMmS));
#if !defined(FOX_SIL)   // el shim SIL del gemelo no tiene Serial2.write/availableForWrite
  if (n > 0 && Serial2.availableForWrite() > n) Serial2.write((const uint8_t *)b, n); else parkPLogPerd++;
#endif
}

#endif
void parkPEvf(const char *fmt, ...) {   // motivo sin comas (PEV es CSV)
#if FOX_TOF && FOX_ENCODER
  char m[80]; va_list ap; va_start(ap, fmt); vsnprintf(m, sizeof(m), fmt, ap); va_end(ap); parkPEv(m);
#endif
}
void finalizarPark(const char *motivo) {
#if FOX_TOF && FOX_ENCODER
  parkPEv(motivo);
#endif
  motorCoast();
  escribirServo(centroServo);
  parkFase     = 7;
  parkGSesion = false; parkGHook = false;
  parkFinMotivo = motivo;
  raceFinished = true;
  Serial.println("==================================================");
  Serial.print  ("  ESTACIONAMIENTO PARALELO (10 pts) TERMINADO: ");
  Serial.println(motivo);
  Serial.print  ("  Heading final vs recta: "); Serial.print(anguloGyro, 2); Serial.println(" deg");
  Serial.print  ("  Base pared="); Serial.print(parkBase, 1);
  Serial.print  ("  Caida lectura="); Serial.println(parkCaidaLectura);
  Serial.print  ("  dL="); Serial.print(distL_filtrada);
  Serial.print  (" dR="); Serial.print(distR_filtrada);
  Serial.print  (" dF="); Serial.println(distF_filtrada);
  Serial.println("  RACE FINISHED -> STOP");
  Serial.println("==================================================");
}

// Cierre del plan con centrado longitudinal (fase 43); si no aplica, cierra ya.
PARK_AJ bool PARK_PL_CENTRAR_HOLGURA = true;
const char *parkCentrarMotivo = ""; int parkCentrarDir = 0; float parkCentrarMm = 0.0f;
void parkCerrarCentrando(const char *motivo, float th) {
  if (!PARK_PL_CENTRAR || fabsf(th) > PARK_PL_CENTRAR_TH_MAX) { finalizarPark(motivo); return; }
  parkCentrarMotivo = motivo; parkCentrarDir = 0;
  motorCoast(); escribirServo(centroServo);
  parkFase = 43; parkFaseMs = millis(); parkOdom0 = odomMm;
}

// Centrado del modo guiado (503-505 terminaban alineados pero cargados enfrente: tF 2-46 / tB 55-79):
// volante al centro y mover la mitad de (tF - tB) con los ToF directos.
PARK_AJ bool  PARK_G_CENTRAR        = true;
PARK_AJ float PARK_G_CENTRAR_TOL_MM = 8.0f;    // |tF - tB - OFF| que ya cuenta como centrado
PARK_AJ float PARK_G_CENTRAR_OFF_MM = 0.0f;    // tF - tB objetivo
PARK_AJ int   PARK_G_CENTRAR_MIN_MM = 25;      // corta si el ToF del lado al que va baja a esto
PARK_AJ float PARK_G_CENTRAR_TH_MAX = 5.0f;    // mas chueco no centra (el tramo recto se mete de lado)
PARK_AJ int   PARK_G_CENTRAR_HOLGURA_MM = 30;  // tF y tB ya con esto: paralelo y dentro basta, no centra (624-632: tB 38-61, tF 86-109, centrar costaba 0.5-0.66 s)
PARK_AJ float PARK_PAUSA_ADAPT_VMAX_MM_S = 0.0f;  // 0 conserva la pausa fija
void parkCentrarGuiado(const char *motivo, float th) {
  (void)th;   // el angulo se revisa ya parado, en la fase 62
  if (!PARK_G_CENTRAR) { finalizarPark(motivo); return; }
  parkCentrarMotivo = motivo; parkCentrarDir = 0;
  motorCoast(); escribirServo(centroServo);
  parkFase = 62; parkFaseMs = millis(); parkOdom0 = odomMm;
}

// Lado de la pared del lote (true = izquierda). El lote SIEMPRE está en la pared
// EXTERIOR de la recta de salida: yendo en el sentido de la carrera está del lado
// contrario al giro; al regresar tras la media vuelta queda del OTRO lado, que es
// justo hacia donde gira la media vuelta.
bool paredCajonEsIzq(bool retorno) {
#if defined(FOX_SIL)
  // Harness del twin (twin/prepark.py): el escenario dice de qué lado está.
  { double w = sil_param("pp_wall_left", -1.0); if (w >= 0.0) return retorno ? !(w > 0.5) : (w > 0.5); }
#endif
  if (PARK_EN_PRUEBA) return PARK_TEST_PARED_IZQ;
  bool ida = cajonParedDetectada ? cajonParedEsIzquierda : !direccionIzquierda;
  return retorno ? !ida : ida;
}

// Cono abierto de los ToF laterales solo para el parking (2026-11-17): el poste del cajón mide 10 cm y con
// ROI 8 el lateral apenas le roza el borde (orillas70: poste 1 en 1 lectura, poste 2 en ninguna). En la
// carrera se queda ROI 8 (de lejos el cono ancho ve el piso y lee corto); al escanear el cajón la pared
// está a ~27 cm y el cono ancho alcanza el poste. 0 = no cambiar.
// (TOF_LAT_ROI_PARK = 16 está arriba, junto a initToF: el reintento de un ToF caído lo usa.)
void tofLatConoPark() {
#if FOX_TOF && !defined(FOX_SIL)
  static bool hecho = false;
  if (hecho || TOF_LAT_ROI_PARK == 0 || TOF_LAT_ROI_PARK == TOF_LAT_TRAS_ROI) return;
  hecho = true;
  tofRoiPark = true;
  VL53L1X *lat[2] = {&tofL, &tofR};
  for (int i = 0; i < 2; i++) {
    if (!tofOk[i]) continue;
    lat[i]->stopContinuous();
    lat[i]->setROISize(TOF_LAT_ROI_PARK, TOF_LAT_ROI_PARK);
    lat[i]->startContinuous(tofLatMs());
  }
  Serial.println("ToF laterales: ROI de parking");
#endif
}

void resetParkScan() {
  parkM2ReversaActiva = false;
  tofLatConoPark();
  parkGSub = 0; parkGOd0 = odomMmF; parkGOdB1 = 0; parkGTofMs = 0; parkGPared = -1.0f; parkGBufN = 0; parkGCnt = 0;   // maderas por ToF (criterio fase 60)
  parkGQuieto = false; parkGAncOd = odomMmF; parkGAncAng = anguloGyro; parkGPI = false;
  parkSDisparo = false; parkSFallback = false;
  parkSinULinea = false;
  parkFase             = 0;
  parkFaseMs           = millis(); parkOdom0 = odomMm;
  parkEntryMs          = millis();
  parkCiclos           = 0;
  parkScanSubFase      = 0;
  parkOdomPoste1       = -1;
  parkP1Sonar          = false;
  parkP1ComoP2         = false;
  parkPoste2Pose       = 0;
  parkBase             = 0.0f;
  parkBaseN            = 0;
  parkIdaBase = 0.0f; parkIdaDrop = 0; parkIdaAncla = false;
  parkCaidaCnt         = 0;
  parkCaidaHuecos      = 0;
  parkAltasCnt         = 0;
  parkGapCnt           = 0;
  parkInvalidasCnt     = 0;
  parkFrenteCnt        = 0;
  parkRosaVisto        = false;
  parkErrPared         = 0.0f;
  parkRumboRef         = 0.0f;
  parkExtRaw           = 0;
  parkCaidaLectura     = 0;
  parkHuecoEntryMs     = 0;
  parkBajadaPre        = false;
  parkBajadaPreMs      = 0;
  parkOdomLastBajada   = -1;
  parkBaseLlegada      = 0.0f;
  parkRectoMs          = 0;
  parkAngObjetivo      = (float)PARK_ANG_IN_DEG;
  puntaIntPared       = 0.0f;
  puntaIntMs          = millis();
  parkTrimReset();
  motorAdelante();
  escribirServo(centroServo);
}

#if defined(FOX_SIL)
// Harness del twin (twin/prepark.py, solo SIL): arranca a la salida de la
// esquina 12 con la odometría que tendría el ESP tras 3 vueltas (marco del
// arranque en el cajón: x hacia la salida, y a la izquierda, yaw continuo).
void silPreParkSeed() {
  static bool hecho = false;
  if (hecho || sil_param("pp_on", 0.0) < 0.5) return;
  hecho = true;
#define SIL_AJ(n) n = (decltype(n))sil_param(#n, (double)n)
  SIL_AJ(PARK_ANG_IN_DEG); SIL_AJ(PARK_ANG_MIN_IN_DEG); SIL_AJ(PARK_OVERSHOOT_DEG);
  SIL_AJ(PARK_PARED_CM); SIL_AJ(PARK_RADIO_CM); SIL_AJ(PARK_FINAL_CM);
  PARK_RECTO_D0_CM = PARK_FINAL_CM + PARK_RADIO_CM;
  SIL_AJ(PARK_POSTE2_MM); SIL_AJ(PARK_RECTO_MAX_MM); SIL_AJ(PARK_ENDEREZA_TOL_DEG);
  SIL_AJ(PARK_FINAL_TOL_DEG); SIL_AJ(PARK_REV_FINAL_DF_CM); SIL_AJ(PARK_CENTER_HI_CM);
  SIL_AJ(PARK_ATRAS_MIN_CM); SIL_AJ(PARK_ATRAS_FINAL_CM);
  SIL_AJ(PARK_REV_AJUSTE_MM); SIL_AJ(PARK_REV_SWING_OVERSHOOT_DEG); SIL_AJ(PARK_REV_B_CM);
  SIL_AJ(PARK_REV_FINAL_TOL_DEG); SIL_AJ(PARK_REV_CENTER_HI_CM); SIL_AJ(PARK_PR_FINAL_DF_CM);
  SIL_AJ(PARK_REV_ATRAS_MIN_CM); SIL_AJ(PARK_REV_B_MAX_MM);
  SIL_AJ(PARK_UTURN_ARRANQUE_MM); SIL_AJ(PARK_UTURN_ESPERA_MM); SIL_AJ(PARK_UTURN_EXT_OBJ_CM);
  SIL_AJ(PARK_UTURN_ALEJAR_CM); SIL_AJ(PARK_UTURN_ALEJAR_ANG); SIL_AJ(PARK_UTURN_ALEJAR_MAX_MM);
  SIL_AJ(PARK_UTURN_FONDO_ALONG_MIN);  SIL_AJ(PARK_SINU_FORZAR_U); SIL_AJ(PARK_RESCATE_LENTO); SIL_AJ(PARK_UTURN_ENDEREZA); SIL_AJ(PARK_UTURN_ENDEREZA_REST_MM); SIL_AJ(PARK_UTURN_ENDEREZA_REST_TOL); SIL_AJ(PARK_UTURN_ALEJAR_PWM); SIL_AJ(PARK_UTURN_PWM); SIL_AJ(PARK_UTURN_SIN_SETTLE); SIL_AJ(PARK_PEGADO_CICLA); SIL_AJ(PARK_UTURN_TOPE); SIL_AJ(PARK_SCAN_TOPE);
  SIL_AJ(PARK_UNA_PASADA);
  SIL_AJ(PARK_SCAN_RAPIDO_PWM); SIL_AJ(PARK_SCAN_U_PWM); SIL_AJ(PARK_SCAN_RAPIDO_MM); SIL_AJ(PARK_SINU_GEOMETRIA);
  SIL_AJ(PARK_UTURN_RUTA_ALONG_MM); SIL_AJ(PARK_UTURN_RUTA_ANG_MAX); SIL_AJ(PARK_UTURN_RUTA_PKA_MM); SIL_AJ(PARK_UTURN_ADELANTO_MM); SIL_AJ(PARK_UTURN_ADELANTO_EXT_CM);
#undef SIL_AJ
  anguloTotal    = (float)sil_param("pp_yaw_total", 0.0);
  anguloGyro     = (float)sil_param("pp_ang", 0.0);
  odomYawPrevDeg = anguloTotal;
  poseXf = (float)sil_param("pp_x", 0.0);
  poseYf = (float)sil_param("pp_y", 0.0);
  poseX  = (long)lroundf(poseXf);
  poseY  = (long)lroundf(poseYf);
  Serial.print("SIL pre_park: pose=("); Serial.print(poseXf, 0); Serial.print(",");
  Serial.print(poseYf, 0); Serial.print(") yaw="); Serial.print(anguloTotal, 1);
  Serial.print(" ang="); Serial.println(anguloGyro, 1);
}

// Harness del twin (sim.py ruta_seed, solo SIL): arranca en modo RUTA en la recta
// del cajón tras el giro 12, con el estado que grabó una carrera completa
// (odometría del marco del cajón, tc=12 y la U pendiente).
void silRutaSeed() {
  if (sil_param("rp_on", 0.0) < 0.5) return;
  anguloTotal    = (float)sil_param("rp_yaw", 0.0);
  anguloGyro     = (float)sil_param("rp_ang", 0.0);
  odomYawPrevDeg = anguloTotal;
  poseXf = (float)sil_param("rp_x", 0.0);
  poseYf = (float)sil_param("rp_y", 0.0);
  poseX  = (long)lroundf(poseXf);
  poseY  = (long)lroundf(poseYf);
  odomMmF = (float)sil_param("rp_od", 0.0);
  odomMm  = (long)lroundf(odomMmF);
  direccionIzquierda = sil_param("rp_izq", 0.0) > 0.5;
  primerGiro     = true;
  turnsCompleted = TURNS_PER_RACE;
  lastTurnTime   = millis();
  if (PARK_MODO != PARK_NINGUNO && PARK_MEDIA_VUELTA) {
    parkUturnPendiente = true;
    parkUturnOdom0     = (long)sil_param("rp_od12", (double)odomMm);
    contadorEsquina13  = 0;
  }
  Serial.print("SIL ruta_seed: pose=("); Serial.print(poseXf, 0); Serial.print(",");
  Serial.print(poseYf, 0); Serial.print(") yaw="); Serial.print(anguloTotal, 1);
  Serial.print(" ang="); Serial.print(anguloGyro, 1); Serial.print(" od="); Serial.println(odomMm);
}
#endif

// ── Entrada a ESTACIONANDO ───────────────────────────────────────────────────
void iniciarEstacionando() {
  parkGHook = PARK_FINAL_GUIADO && FOX_TOF && FOX_ENCODER;   // entrada de frente: el escaneo arma el replay en la 2a madera
#if defined(FOX_SIL)
  silPreParkSeed();
#endif
  estado       = ESTACIONANDO;
  parkBuscando = false;
  parkParedEsIzquierda = paredCajonEsIzq(false);
  resetParkScan();

  if (PARK_TEST_DIRECTO) {
    motorCoast();
    escribirServo(centroServo);
    parkRumboRef = anguloGyro;
    parkFase     = 2;
    parkFaseMs   = millis(); parkOdom0 = odomMm;
    Serial.println("-> TEST DIRECTO: Iniciando en posicion de lanzamiento para reversa");
  } else if (PARK_TEST_MANO) {
    motorCoast();
    escribirServo(centroServo);
    Serial.println("-> TEST A MANO: Motor apagado, empuja el carro para ver deteccion y angulos");
  }

  Serial.println("==================================================");
  Serial.print("-> ESTACIONANDO EN PARALELO (10 pts): sigo pared ");
  Serial.print(parkParedEsIzquierda ? "IZQUIERDA" : "DERECHA");
  Serial.print(" a "); Serial.print(PARK_PARED_CM, 0); Serial.print(" cm");
  Serial.println(PARK_TEST_MANO ? " (PRUEBA A MANO, motor apagado)" : "");
  Serial.println("==================================================");
}

#if FOX_TOF && FOX_ENCODER
void parkGLog() {
  if (millis() - parkGLogMs < (unsigned long)PARK_G_LOG_MS) return;
  parkGLogMs = millis();
  Serial.print("G,"); Serial.print(millis()); Serial.print(','); Serial.print(parkFase); Serial.print(','); Serial.print(parkGSub);
  Serial.print(','); Serial.print(odomMmF - parkGOd0, 1); Serial.print(','); Serial.print(anguloGyro - parkGRef, 2);
  Serial.print(','); Serial.print(ultimoServo);
  for (int i = 0; i < TOF_N; i++) { Serial.print(','); Serial.print(tofMm[i]); }
  Serial.print(','); Serial.println(encVelMmS, 0);
}
// Rumbo PI de la fase 60 (servoRumboPark es solo P: quedaba ~2.5 grados chueco porque el recto real no es centroServo). Tambien fase 0 con parkGPI.
void parkGVolante() {
  const float haciaPared = parkParedEsIzquierda ? 1.0f : -1.0f;
  const float obj = (parkGSub == 0 || parkGSub == 2) ? parkGRef + haciaPared * constrain(PARK_G_KP * parkGErr, -PARK_G_ANG_MAX, PARK_G_ANG_MAX) : parkGRumbo;
  static unsigned long tI = 0;
  const float dt = (tI == 0 || millis() - tI > 100UL) ? 0.0f : (millis() - tI) * 0.001f; tI = millis();
  const float e = obj - anguloGyro;
  parkGI = constrain(parkGI + PARK_G_KI * e * dt, -PARK_G_I_MAX, PARK_G_I_MAX);
  float out = PARK_KP_ANG * e - PARK_KD_RATE * gyroRate + parkGI;
  out = constrain(out, (float)-PARK_SERVO_MAX, (float)PARK_SERVO_MAX);
  escribirServo(constrain(centroServo + (int)lroundf(out), SERVO_MIN_DEG, SERVO_MAX_DEG));
}
void iniciarParkGuiado() {
  estado = ESTACIONANDO; parkBuscando = false; parkGSesion = true; parkGHook = false;
  resetParkScan();
  const int l = tofMm[0], r = tofMm[1];
  parkParedEsIzquierda = (l > 0 && (r <= 0 || l < r));
  parkFase = 60; parkGSub = 0; parkGRef = anguloGyro; parkGRumbo = anguloGyro; parkGErr = 0; parkGPared = -1.0f; parkGI = 0.0f;
  parkGLadoOk = false;   // se decide a los 100 mm (ver fase 60)
  parkGOd0 = odomMmF; parkGOdB1 = 0; parkGSrv = centroServo; parkGMarca = 0; parkFaseMs = millis();
  Serial.print("G INICIO: pared "); Serial.print(parkParedEsIzquierda ? "IZQUIERDA" : "DERECHA");
  Serial.print(" tL="); Serial.print(l); Serial.print(" tR="); Serial.println(r);
  Serial.println("G cols: ms,fase,sub,od_mm,yaw_deg,servo,tL,tR,tB,tF,v");
}
// Carrera: el 2o poste del escaneo es la bajada de la madera 2 (mismo punto que la 445). Arranca el replay 70 desde ahi.
void iniciarParkGuiadoEnMadera2() {
  parkGHook = false; parkGSesion = true;
  parkRSep = -1.0f; parkRSepN = 0; parkRExtra0 = 0.0f; parkRT1 = PARK_S_T1 - PARK_R_T1_ANT_DEG;   // como la fase 60 de la prueba
  parkRSepBase = -1.0f;
  parkGPared = -1.0f;   // SEP del replay con todas las lecturas, como antes (gemelo: la pared del escaneo como filtro dejaba SEP n0 -> T1 61, 8 -> 5 estacionados)
  parkFase = 70; parkRLeg = 0; parkRMov = !PARK_R_T0_PARADO; parkROd0 = odomMmF; parkFaseMs = millis();
  // Carrera (sin U: directo o GEOM): anguloGyro ya es relativo al carril (0 = paralelo, lo fijan parkIniciarGeom/vigilarSinU).
  // Antes la ref era el rumbo del momento: la reversa GEOM llega con ~7-10 grados de nariz a la isla y el replay quedaba
  // alineado a ese eje chueco (orillas529: termino 7 grados chueco con 'SIMPLE alineado').
  const float ref = (PARK_G_REF_CARRIL && parkDirecto && piRuta && rutaTfOk && rutaSecSalida >= 0) ? 0.0f : anguloGyro;
  parkRumboRef = ref; parkGRef = ref; parkGRumbo = ref;
  // Pose del replay desde la madera 2 (como la prueba suelta, fase 60). Sin esto x seguia de la corrida anterior
  // (orillas531: x 16573 -> el tramo 0 corto al instante por XS, SEP con 1 lectura = 3 mm y la reversa salio de donde no era).
  parkPX = 0.0f; parkPY = 0.0f; parkPOd = odomMmF; parkRXs = PARK_R_XS_DEF_MM; parkRY0 = PARK_R_XS_DEF_MM;
  parkPEv("MADERA2 carrera");
  Serial.print("G CARRERA: 2a madera, pared "); Serial.println(parkParedEsIzquierda ? "IZQUIERDA" : "DERECHA");
}
#endif

void iniciarEstacionandoRetorno() {
  parkGHook = PARK_FINAL_GUIADO && FOX_TOF && FOX_ENCODER;
  estado       = ESTACIONANDO;
  parkBuscando = false;
  parkParedEsIzquierda = paredCajonEsIzq(true);
  parkRumboGiro0   = anguloGyro;
  parkSettleQuieto = 0;
  parkSettleSampMs = millis();
  parkFase         = 20;
  parkFaseMs       = millis(); parkOdom0 = odomMm;
  motorCoast();
  escribirServo(PARK_RETORNO_AVANCE_MS > 0 ? centroServo : (parkParedEsIzquierda ? SERVO_MAX_DEG : SERVO_MIN_DEG));
  Serial.println("==================================================");
  Serial.print("-> MEDIA VUELTA (giro 13), luego paralelo. Pared del regreso: ");
  Serial.println(parkParedEsIzquierda ? "IZQUIERDA" : "DERECHA");
  Serial.println("==================================================");
}

// T15b2 (PARK_PARALELO_USA_UTURN): tras la vuelta 12, U de 180° EN LA RECTA
// (igual que ESTACIONANDO_PUNTA fases 20-21, pegada a la pared exterior con
// PARK_UTURN_*) pero sin salir de ESTACIONANDO: al cerrar la U entrega directo
// al escaneo del paralelo (resetParkScan(), fase 0 de ESTACIONANDO), con
// parkParedEsIzquierda ya fijada a la pared del regreso. Fases 24-25, no
// pisan las 20-23 (media vuelta vieja).
void iniciarEstacionandoParaleloUturn() {
  parkGHook = PARK_FINAL_GUIADO && FOX_TOF && FOX_ENCODER;
  parkUReintento = false;
  parkDirecto = false;
  estado       = ESTACIONANDO;
  parkBuscando = false;
  parkParedEsIzquierda = paredCajonEsIzq(true);
  parkRumboGiro0   = anguloGyro;
  parkServoU       = 0;
  parkFase         = (PARK_UTURN_ALEJAR_CM > 0) ? 26 : 24;
  parkFaseMs       = millis(); parkOdom0 = odomMm;
  motorAdelante();
  escribirServo(centroServo);
  Serial.println("==================================================");
  Serial.print("-> MEDIA VUELTA (giro 13): U de 180 (de PUNTA), luego paralelo. Pared del regreso: ");
  Serial.println(parkParedEsIzquierda ? "IZQUIERDA" : "DERECHA");
  Serial.println("==================================================");
}

void iniciarParkBuscando() {
  // Sin espera a la Pi: a la fase 0 DIRECTO, sin pasar por SIGUIENDO. Así el
  // escaneo tiene toda la recta (y no se come el cooldownGiro de 3 s del gate de
  // SIGUIENDO, que a ~30 cm/s son ~90 cm). Ver PARK_ESPERA_PI.
  if (!PARK_ESPERA_PI) {
    Serial.println("-> Recta final: ESCANEO DE CAJON YA (sin esperar a la Pi)");
    iniciarEstacionando();
    return;
  }
  parkBuscando        = true;
  parkBuscandoEntryMs = millis();
  estado              = SIGUIENDO;
  Serial.println("-> Recta final: BUSCANDO ESTACIONAMIENTO MAGENTA");
}

// Fase 0 desde cero: base del sonar, timers de armado/timeout y contadores.
void arrancarSeguirPunta() {
  puntaFase         = 0;
  puntaFaseMs       = millis();
  puntaEntryMs      = millis();
  puntaBase         = 0.0f;
  puntaBaseN        = 0;
  puntaCaidaCnt     = 0;
  puntaCaidaHuecos  = 0;
  puntaInvalidasCnt = 0;
  puntaAltasCnt     = 0;
  puntaAltasTot     = 0;
  puntaFrenteCnt    = 0;
  puntaDfCnt        = 0;
  puntaErrPared     = 0.0f;
  puntaIntPared     = 0.0f;
  puntaIntMs        = millis();
  puntaMuros        = 0;
  puntaEnPoste      = false;
  puntaHueco        = false;
  Serial.print("PUNTA fase 0: sigo pared ");
  Serial.print(puntaParedIzq ? "IZQUIERDA" : "DERECHA");
  Serial.print(" a "); Serial.print(PARK_PUNTA_PARED_CM, 0); Serial.println(" cm");
}

// retorno=false: estaciona de frente tras el giro 12 (fase 0 directo).
// retorno=true : tras la MANIOBRA 13, media vuelta (fase 20) y estaciona regresando.
void iniciarEstacionandoPunta(bool retorno) {
#if defined(FOX_SIL)
  silPreParkSeed();
#endif
  estado         = ESTACIONANDO_PUNTA;
  parkBuscando   = false;
  puntaRosaVisto = false;
  puntaRetorno   = retorno;
  puntaParedIzq  = paredCajonEsIzq(retorno);
  Serial.println("==================================================");
  Serial.print("-> ESTACIONANDO DE PUNTA");
  Serial.print(retorno ? " (media vuelta, pared del regreso " : " (de frente, pared ");
  Serial.print(puntaParedIzq ? "IZQUIERDA)" : "DERECHA)");
  Serial.println(PARK_TEST_MANO ? " PRUEBA A MANO, motor apagado" : "");
  Serial.println("==================================================");
  if (retorno) {
    motorAdelante();
    escribirServo(centroServo);
    puntaRumboGiro0 = anguloGyro;
    puntaOdom0      = odomMm;
    puntaServoU     = 0;
    puntaFase       = 20;
    puntaFaseMs     = millis();
    Serial.println("PUNTA fase 20: U por encoder, sin reversa");
  } else {
    motorAdelante();
    escribirServo(centroServo);
    arrancarSeguirPunta();
  }
}

// Punto de entrada ÚNICO al estacionamiento según PARK_MODO (ver arriba del todo).
// retorno=true: tras la MANIOBRA 13 (media vuelta y estaciona regresando).
void iniciarEstacionamiento(bool retorno) {
  if (PARK_MODO == PARK_PUNTA) iniciarEstacionandoPunta(retorno);
  else if (retorno && PARK_PARALELO_USA_UTURN) iniciarEstacionandoParaleloUturn();
  else if (retorno)            iniciarEstacionandoRetorno();
  else                         iniciarParkBuscando();
}

// Tras la vuelta 12, en SIGUIENDO/CRUCERO. Reglamento 9.23: el cambio de
// sentido solo puede hacerse en la esquina 13 (la siguiente, al final de la
// recta de salida), no a mitad de la recta — antes esta función disparaba la
// U por un umbral fijo de `recorrido` (ver PARK_UTURN_ARRANQUE_MM arriba),
// que caía a mitad de la recta y a veces encima del cajón según el sentido.
// Ahora usa la MISMA señal que detectarEsquina() usa para las otras 12
// esquinas de la carrera (pared de enfrente cerca + un lateral que se abre:
// la isla interior retrocede en la esquina real, no en la recta) — así el
// disparo por construcción solo arma cerca de la esquina, sin importar el
// sentido. Contador propio (contadorEsquina13, ver declaración arriba): no
// se puede compartir contadorEsquina con detectarEsquina() porque esta
// función corre antes, en el mismo frame, en la rama "ronda cerrada" de más
// abajo (SIGUIENDO) — compartimes el contador lo movería dos veces por frame.
float alongSalidaMm();
extern float parkDetAlong, parkDetHPose, parkDetHSon, parkDetTh; float parkHPoseMm();
int rutaServo(float ruedaDeg);
float rutaErrCarrilDeg(); float rutaExtTapeteCm(); void rutaPoseTapete(float &x, float &y); int seccionTapete(float x, float y);
// Final sin U: dispara el escaneo del cajon (ver PARK_SINU_*). Corre en SIGUIENDO/CRUCERO desde que el carro sale de la
// esquina 12 (la cuenta de giros llega ~0.5 s tarde y el cajon puede estar ya a la entrada de la recta).
// No se entra al plan a ciegas. Sin haber visto la madera de adelante, primero se retrocede recto por el carril hasta verla (fase 42).
void parkRevCaeAU(const char *why) {
  if (parkFase == 41) {
    Serial.print("PARK REV: "); Serial.print(why); Serial.println(" -> retrocede a buscar la madera");
    parkFase = 42; parkFaseMs = millis(); parkOdom0 = odomMm; parkRevBase = 0.0f; parkRevDrop = 0; parkRevEnMadera = false; parkM2Cand = false; park42Lento = false;
    return;
  }
  Serial.print("PARK REV: "); Serial.print(why); Serial.println(" -> U");
  parkRevModo = false; parkUturnPendiente = false; parkUturnDisparoOdom = -1;
  anguloGyro = rutaErrCarrilDeg() + parkRevGyroOff;
  iniciarEstacionamiento(true);
  parkRumboGiro0 = anguloGyro - rutaErrCarrilDeg();
}

// Estima si aún cabe una alineación hacia la banda de escaneo. La ruta de la
// Pi sigue al mando y el escaneo sólo empieza al comprobar la pose real.
static bool parkCabeAlineacion(float along, float lateralCm, float rumboDeg) {
  // Usa el menor agarre lateral medido para una maniobra con ambos sentidos.
  const float velocidad = max(0.0f, encVelMmS);
  const float radio = max(RUTA_BATALLA_MM / tanf(53.0f * DEG_TO_RAD),
                          velocidad * velocidad / 2400.0f);
  const float rumbo = (direccionIzquierda ? rumboDeg : -rumboDeg) * DEG_TO_RAD;
  if (fabsf(rumbo) >= PI / 2.0f) return false;

  // El retardo sólo aplica si el servo todavía debe iniciar la corrección.
  const float retardo = rumboDeg * gyroRate < 0.0f ? 0.0f : velocidad * 0.10f;
  const float disponible = rutaPka - PARK_SINU_B2_OFF_MM - PARK_SINU_CORRE_MM - along;
  const float lateral0 = (lateralCm - PARK_PARED_CM) * 10.0f + retardo * sinf(rumbo);
  const float banda = PARK_SINU_TOL_CM * 10.0f;

  // Si basta un arco, sólo tiene que llegar al borde angular del escaneo.
  const float toleranciaRad = PARK_SINU_ANG_DEG * DEG_TO_RAD;
  const float rumboOk = min(fabsf(rumbo), toleranciaRad);
  const float lateralOk = lateral0 + copysignf(radio * (cosf(rumboOk) - cosf(rumbo)), rumbo);
  const float avanceOk = retardo * cosf(rumbo) + radio * (sinf(fabsf(rumbo)) - sinf(rumboOk));
  if (fabsf(lateralOk) <= banda && avanceOk < disponible) return true;

  // Si aún falta corrección lateral, primero endereza y luego cambia de línea.
  const float yArco = copysignf(radio * (1.0f - cosf(rumbo)), rumbo);
  const float lateral = lateral0 + yArco;
  // Dos arcos opuestos, más recta si el desplazamiento requiere más de 45°.
  const float delta = max(0.0f, fabsf(lateral) - banda);
  const float angMax = PI / 4.0f;
  const float deltaArcos = min(delta, 2.0f * radio * (1.0f - cosf(angMax)));
  const float ang = acosf(constrain(1.0f - deltaArcos / (2.0f * radio), -1.0f, 1.0f));
  const float avance = retardo * cosf(rumbo) + radio * fabsf(sinf(rumbo))
                     + 2.0f * radio * sinf(ang) + (delta - deltaArcos) / tanf(angMax);
  return avance < disponible;
}

// true = escaneo activo (vigilarSinU no decide DIRECTO/U/GEOM hasta pasar la madera 2 esperada) o ya entro el replay.
static bool parkM2ReversaRuta() {
  return FOX_TOF && FOX_ENCODER && PARK_M2_SOLO_REVERSA && PARK_FINAL_GUIADO && PARK_SIN_U
      && PARK_MODO != PARK_NINGUNO && piRuta && rutaTfOk && rutaSecSalida >= 0
      && PARK_UTURN_RUTA_ALONG_MM > 0 && isfinite(rutaPka);
}

static bool parkCtHold = false;   // escaneo ToF activo con pared a la vista: retiene GEOM y REV (no la decision DIRECTO/U)
static bool parkTofCarrera() {
  parkCtHold = false;
#if FOX_TOF && FOX_ENCODER
  static bool activo = false;
  if (!PARK_CT_ON || !PARK_FINAL_GUIADO || PARK_MODO == PARK_NINGUNO || !PARK_SIN_U
      || !(piRuta && rutaTfOk && rutaSecSalida >= 0 && PARK_UTURN_RUTA_ALONG_MM > 0 && isfinite(rutaPka))) return activo = false;
  float x, y;
  rutaPoseTapete(x, y);
  const float along = alongSalidaMm(), rel = along - rutaPka, err = rutaErrCarrilDeg();
  const bool pre = turnsCompleted == TURNS_PER_RACE - 1 && seccionTapete(x, y) == rutaSecSalida && along >= (float)PARK_SINU_PRE_MM;
  if (!(parkUturnPendiente || pre) || rel > PARK_CT_M2_REL + 200.0f) return activo = false;   // pasada la madera 2 esperada: DIRECTO/GEOM/U de respaldo
  const float pref = rutaExtTapeteCm() * 10.0f + PARK_S_TOF_LAT_OFS_MM;
  if ((!activo || parkGSub == 0) && !(pref <= 550.0f)) return false;   // carril interior: pared fuera del alcance del ToF
  const int sd = paredCajonEsIzq(false) ? 0 : 1;
  if (!activo) {
    activo = true;
    parkGSub = 0; parkGOd0 = odomMmF; parkGOdB1 = 0; parkGPared = -1.0f; parkGBufN = 0; parkGCnt = 0; parkGTofMs = 0;
    Serial.print("PARK ToF carrera: escaneo along="); Serial.print(along, 0); Serial.print(" pka="); Serial.println(rutaPka, 0);
    parkPEvf("CT ini al%d pka%d ref%d err%.1f", (int)along, (int)rutaPka, (int)pref, err);
  }
  parkCtHold = true;
  const float r = (float)tofMm[sd];
  if (PARK_S_TOFT(sd) == parkGTofMs || r <= 0.0f) return false;
  parkGTofMs = PARK_S_TOFT(sd);
  if (!parkGMaderas(r, odomMmF - parkGOd0, fabsf(err) <= (parkGSub == 0 ? 1.0f : 3.0f) * PARK_CT_ANG_DEG, rel,
                    pref, err, sd == 0)) return false;
  activo = false; parkCtHold = false;
  parkSinUDec = 1; parkRevDir = false; parkUturnPendiente = false; parkUturnDisparoOdom = -1;
  parkDirecto = true; turnsCompleted = TURNS_PER_RACE;
  iniciarEstacionando();
  iniciarParkGuiadoEnMadera2();
  parkRumboRef = parkGRef = parkGRumbo = anguloGyro - err;   // recto = rumbo del carril (BNO contra la recta), no el del carro
  return true;
#else
  return false;
#endif
}

void vigilarSinU() {
  if (parkM2ReversaRuta()) { parkCtHold = false; return; }
  if (parkTofCarrera()) return;
  if (parkRevDir && piRuta && rutaTfOk && rutaSecSalida >= 0) {
    if (parkCtHold) return;
    float along = alongSalidaMm();
    if (isnan(rutaPka) || along < rutaPka - 264.0f + PARK_REV_W_TOMA) return;
    if (parkHPoseMm() > PARK_REV_HMAX) { parkRevDir = false; return; }   // muy lejos de la pared: mejor la U
    parkRevDir = false; parkUturnPendiente = false; parkUturnDisparoOdom = -1;
    parkDirecto = true;
    turnsCompleted = TURNS_PER_RACE;
    iniciarEstacionando();                                 // estado ESTACIONANDO, pared del cajon, escaneo en fase 0
    parkRevGyroOff = anguloGyro - rutaErrCarrilDeg();
    anguloGyro = rutaErrCarrilDeg();                       // 0 = paralelo al carril
    parkRumboRef = 0.0f;
    parkDetAlong = rutaPka - 64.0f;                        // w = 200 en pka - 64 (marco del plan); pka sale de la Pi
    parkDetHPose = parkHPoseMm(); parkDetHSon = parkDetHPose; parkDetTh = 0.0f;
    parkFase = 41; parkFaseMs = millis(); parkOdom0 = odomMm;
    parkRevBase = 0.0f; parkRevDrop = 0; parkRevAnc = false; parkRevModo = true;
    motorAdelante();
    parkPEvf("REV pka%d al%d", (int)rutaPka, (int)along);
    Serial.print("PARK REV: sigo recto, pka="); Serial.print(rutaPka, 0); Serial.print(" along="); Serial.print(along, 0);
    Serial.print(" h="); Serial.println(parkDetHSon, 0);
    return;
  }
  if (!sinUActivo() && parkSinUDec == 2) return;
  if (PARK_MODO == PARK_NINGUNO || !PARK_SIN_U) return;
  if (!(piRuta && rutaTfOk && rutaSecSalida >= 0 && PARK_UTURN_RUTA_ALONG_MM > 0)) return;
  float x, y;
  rutaPoseTapete(x, y);
  float along = alongSalidaMm();
  bool pre = (turnsCompleted == TURNS_PER_RACE - 1) && seccionTapete(x, y) == rutaSecSalida && along >= (float)PARK_SINU_PRE_MM;
  if (!(parkUturnPendiente || pre)) return;
  const float extCm = rutaExtTapeteCm();
  const float rumboDeg = rutaErrCarrilDeg();
  if (!isnan(rutaPka) && rutaPka < (float)PARK_SINU_PKA_MIN_MM && parkSinUDec == 0) {
    // Cajon al inicio de la recta: directo solo si la ruta ya lo trae pegado a su pared (la senal de la entrada se paso por afuera).
    if (along < (float)PARK_SINU_DEC_MM) return;
    bool lin = fabsf(extCm - PARK_PARED_CM) <= PARK_SINU_DEC_TOL_CM && fabsf(rumboDeg) <= PARK_SINU_DEC_ANG_DEG
               && (rutaPka - PARK_SINU_B2_OFF_MM - along) >= (float)PARK_SINU_CORRE_MM;   // y queda recta suficiente para armar el sonar antes de la madera
    if (!lin && PARK_SINU_GEOMETRIA && parkCabeAlineacion(along, extCm, rumboDeg)) return;
    parkSinUDec = lin ? 1 : 2;
    parkGeomVeniaLejos = PARK_GEOM_ROJO && !lin && extCm >= PARK_PARED_CM + 17.0f;  // sync no-llega +17
    parkRevDir = !lin && PARK_REV_DIR;
    parkPEvf("DEC inicio %s ext%.0f err%.1f al%d", lin ? "DIRECTO" : "U", extCm, rumboDeg, (int)along);
    Serial.print("PARK decision cajon al inicio: "); Serial.print(lin ? "DIRECTO" : "CON U"); Serial.print(" ext="); Serial.print(rutaExtTapeteCm(), 1); Serial.print(" err="); Serial.print(rutaErrCarrilDeg(), 1); Serial.print(" along="); Serial.print(along, 0); Serial.print(" pka="); Serial.println(rutaPka, 0);
    if (!lin) return;
  }
  float alongIni = isnan(rutaPka) ? along : rutaPka - PARK_CAJON_LARGO_MM - (float)PARK_SINU_ADELANTO_MM;
  if (along < alongIni || along < (float)PARK_SINU_MIN_MM) return;
  // Ya sobre la linea de escaneo (la ruta del final la lleva a ~PARK_PARED_CM de la pared): si no, espera hasta PARK_SINU_FORZAR_MM antes de la madera.
  bool enLinea = fabsf(extCm - PARK_PARED_CM) <= PARK_SINU_TOL_CM && fabsf(rumboDeg) <= PARK_SINU_ANG_DEG;
  // Final (usuario 11-29): solo la senal de la entrada (along -500) pide lado; pasada con cola (+150), las demas solo piden no tocarlas
  // (h >= 600, el carro va a ~300): si cabe la alineacion, a la pared ya y sostenerla hasta la madera 2 (orillas527/528: la ruta iba por
  // adentro de la verde T2 en pka, no llegaba a la linea y la U pegaba con ella).
  const bool aPared = !enLinea && PARK_SINU_GEOMETRIA && !isnan(rutaPka) && along >= -350.0f && fabsf(rumboDeg) <= 30.0f   // entrando ya muy chueco a la pared la ruta lo endereza mejor (s39: 44 grados pego en la madera 1)
                    && parkCabeAlineacion(along - (float)PARK_SINU_CORRE_MM, extCm, rumboDeg);   // el ToF no necesita la recta del sonar: basta llegar antes de la madera 2
  if (aPared) enLinea = true;
  if (!enLinea && !isnan(rutaPka) && along < rutaPka - (float)PARK_SINU_FORZAR_MM) return;
  if (!enLinea && PARK_SINU_GEOMETRIA && !isnan(rutaPka) && parkCabeAlineacion(along, extCm, rumboDeg)) return;
  if (!enLinea && PARK_SINU_FORZAR_U && !isnan(rutaPka)) {
    parkSinUDec = 2;
    // Sync park_legado: cajón mid-recta no pasa por "cajón al inicio"; latch si venía lejos.
    // +18 fallaba n2/s39: print(,0) redondea 40.6→41 pero 40.6<41.
    if (PARK_GEOM_ROJO && extCm >= PARK_PARED_CM + 17.0f) parkGeomVeniaLejos = true;
    parkPEvf("U no llega ext%.0f err%.1f al%d", extCm, rumboDeg, (int)along);
    Serial.print("PARK: no llega en linea (ext="); Serial.print(rutaExtTapeteCm(), 0); Serial.print(" err="); Serial.print(rutaErrCarrilDeg(), 0); Serial.print(" along="); Serial.print(along, 0); Serial.println(") -> U"); return;
  }
  // Lejos de la pared (paso por adentro, senal cerca del cajon): el escaneo con seguidor de pared no ancla bien desde ahi; reversa en S.
  if (!enLinea && PARK_REV_DIR && !isnan(rutaPka) && rutaExtTapeteCm() > PARK_REV_EXT_CM) { parkRevDir = true; parkPEvf("REV lejos ext%.0f al%d", extCm, (int)along); Serial.print("PARK: lejos de la pared ext="); Serial.print(rutaExtTapeteCm(), 0); Serial.println(" -> reversa en S"); return; }
  parkUturnPendiente = false;
  parkDirecto = true;
  turnsCompleted = TURNS_PER_RACE;
  parkPEvf("DIRECTO %s ext%.0f err%.1f al%d", aPared ? "a pared" : "en linea", extCm, rumboDeg, (int)along);
  Serial.print(aPared ? "PARK sin U (a la pared): along=" : "PARK sin U: along="); Serial.print(along, 0); Serial.print(" pka="); Serial.println(rutaPka, 0);
  iniciarEstacionamiento(false);
  parkSinULinea = aPared;   // seguidor de pared desde ya, sin la ruta
  anguloGyro = rutaErrCarrilDeg();   // 0 = paralelo al carril, como tras la U
}

static float parkM2Along0 = 0.0f;   // along al entrar a la fase 45 (tope del acercamiento de M2)
static uint8_t parkM2Reint = 0;     // 965: 1 = tras frenar retrocede enderezando (fase 47), 2 = ya se uso
const float PARK_M2_REINT_REL_MM = 0.0f;    // frente topado antes de esto (rel): el ToF no ha pasado la madera 2, la 42 solo veria la 1
const float PARK_M2_REINT_MM     = 250.0f;  // tope del retroceso de la fase 47
// M2 fase 45/44 (de ida, ~300 mm/s): along de la ultima lectura de madera del ToF lateral (la madera 2) para frenar la 42 antes de ella.
#if FOX_TOF
static int parkUnaMuestras = 0;
#if FOX_ENCODER
static bool parkUnaFuerte = false;
static float parkUnaOd = 0.0f;

float parkM2SesgoCm();

static bool parkM2UnaPasada(float r) {
  const float err = rutaErrCarrilDeg();
  if (!isfinite(err) || fabsf(err) > PARK_UNA_YAW_MAX_DEG || encVelMmS <= 0.0f) {
    parkUnaMuestras = 0;
    return false;
  }
  const float yaw = err * DEG_TO_RAD;
  const float lado = parkParedEsIzquierda ? -1.0f : 1.0f;
  const float rel = alongSalidaMm() - rutaPka;
  const float eco = rel + PARK_S_TOF_EJE_MM * cosf(yaw) + lado * (r + 35.2f) * sinf(yaw);
  const float normal = (r + 35.2f) * cosf(yaw) - 35.2f - lado * PARK_S_TOF_EJE_MM * sinf(yaw);
  const float pose = (rutaExtTapeteCm() + parkM2SesgoCm()) * 10.0f + PARK_S_TOF_LAT_OFS_MM;
  // Limita el sesgo de la base: mientras se acerca, una pared vieja y lejana
  // puede parecer madera. El punto del eco también debe caer cerca de M2.
  const float base = constrain(parkM2FwdBase, pose - 70.0f, pose + 70.0f);
  const float caida = base - normal;
  const float avance = odomMmF - parkUnaOd;
  if (!isfinite(eco) || !isfinite(base)) return false;
  if (avance > PARK_UNA_BORDE_MAX_MM) {
    parkUnaMuestras = 0;
  }
  if (parkUnaMuestras > 0 && fabsf(caida) <= PARK_G_SUBIDA_MM) {
    const bool confirmado = parkUnaFuerte || parkUnaMuestras >= 2;
    parkUnaMuestras = 0;
    // La primera lectura fija el origen de tramo 0. Ya se avanzó hasta
    // pared limpia, así que el replay sólo recorre el resto antes de invertir.
    if (confirmado && avance > 0.0f && fabsf(err) <= PARK_UNA_ENTREGA_YAW_DEG
        && !(distF_filtrada > 0 && distF_filtrada <= PARK_UTURN_DF_FORZAR_CM)
        && normal >= 220.0f && normal <= 400.0f && fabsf(eco) <= PARK_UNA_ECO_WIN_MM + PARK_UNA_BORDE_MAX_MM) {
      parkPEvf("M2 UNA rel%d avance%d pared%d yaw%.1f", (int)rel, (int)avance, (int)r, err);
      parkM2ReversaActiva = false;
      iniciarParkGuiadoEnMadera2();
      parkROd0 = parkUnaOd;
      parkPX = avance;
      parkRSepBase = r;
      return true;
    }
  } else if (fabsf(eco) <= PARK_UNA_ECO_WIN_MM && caida >= PARK_UNA_BAJADA_MM) {
    if (parkUnaMuestras++ == 0) {
      parkUnaOd = odomMmF;
      parkUnaFuerte = false;
    }
    parkUnaFuerte = parkUnaFuerte || caida >= PARK_UNA_BAJADA_FUERTE_MM;
    if (parkUnaMuestras == 1) {
      parkPEvf("M2 UNA eco%d r%d base%d caida%d yaw%.1f", (int)eco, (int)r, (int)base, (int)caida, err);
    }
  } else {
    parkUnaMuestras = 0;
  }
  return false;
}
#endif
#endif

static bool parkM2FwdTrack() {
#if FOX_TOF && FOX_ENCODER
  const int sd = parkParedEsIzquierda ? 0 : 1;
  if (PARK_S_TOFT(sd) == parkM2FwdMs) return false;
  parkM2FwdMs = PARK_S_TOFT(sd);
  const float r = (float)tofMm[sd];
  if (r <= 0.0f || r >= 700.0f) {
    parkUnaMuestras = 0;
    return false;
  }
#if FOX_ENCODER
  if (PARK_UNA_PASADA && parkFase == 45 && parkM2Reint == 0 && parkM2FwdBase > 0.0f
      && millis() - parkM2FwdMs <= 80UL && parkM2UnaPasada(r)) return true;
#endif
  if (parkM2FwdBase <= 0.0f || r >= parkM2FwdBase - 85.0f) parkM2FwdBase = parkM2FwdBase <= 0.0f ? r : 0.7f * parkM2FwdBase + 0.3f * r;   // pared
  else if (r <= parkM2FwdBase - PARK_G_BAJADA_MM) parkM2FwdAl = alongSalidaMm();
#endif
  return false;
}

static void parkIniciarGeom(float errorCarril, bool acercar) {
  parkUturnPendiente = false; parkUturnDisparoOdom = -1;
  parkDirecto = true;
  turnsCompleted = TURNS_PER_RACE;
  iniciarEstacionando();
  parkRevGyroOff = anguloGyro - errorCarril;
  anguloGyro = errorCarril;                                      // 0 = paralelo al carril
  parkRumboRef = 0.0f;
  parkDetAlong = rutaPka - 64.0f;                        // prior de la Pi hasta que el sonar vea la madera
  parkDetHPose = parkHPoseMm(); parkDetHSon = parkDetHPose; parkDetTh = 0.0f;
  parkRevBase = 0.0f; parkRevDrop = 0; parkRevAnc = false; parkRevEnMadera = false; parkRevModo = true; parkGeomModo = true;
  parkFase = acercar ? 45 : 44; parkFaseMs = millis(); parkOdom0 = odomMm;
  parkM2FwdAl = NAN; parkM2FwdBase = 0.0f;
#if FOX_TOF
  parkUnaMuestras = 0;
#endif
  parkM2Along0 = alongSalidaMm();
  parkM2Reint = 0;
}

const float PARK_M2_AVANCE_REL_MM = -450.0f;   // 698-701: arrancando en rel-50 se pegaba a la pared hasta rel+550..+690 y reversaba 830-1120 mm; antes -80
const float PARK_M2_FORZADA_EXT_MAX_CM = 100.0f;   // sin entrada al carril: reversa forzada solo si la pared exterior está a <= esto
// orillas680 (CW W@1000, llega a ext 59): el corte a pka+400 entregaba la reversa a 41 cm y 34° -> vio la madera a r393 y estacionó lejos.
// Con esto la fase 45 de M2 sigue cerrando a la pared pasado pka+400 hasta ext y rumbo de reversa (675/644: ~30 cm, <10°), con topes.
PARK_AJ bool  PARK_M2_PARED_AVANZA    = false;    // false = como antes (corte pka+400 / 3 s, entrada ext<=60)
PARK_AJ float PARK_M2_PARED_MAX_MM    = 1000.0f;  // tope del avance: rel (along - pka)
PARK_AJ long  PARK_M2_PARED_MS        = 4000;     // tope de tiempo de la fase 45 de M2
PARK_AJ float PARK_M2_PARED_ANG_DEG   = 12.0f;    // |rumbo| para entregar a la reversa pasado pka+400
PARK_AJ float PARK_M2_PARED_ANG_REL_MM = 400.0f;  // ...desde rel > esto (antes, PARK_GEOM_ANG_DEG como siempre)
PARK_AJ float PARK_M2_PARED_EXT_MAX_CM = 90.0f;   // entrada del avance M2 hasta esta ext (antes 60)
PARK_AJ float PARK_M2_PARED_OBJ_CM     = 28.0f;    // M2 fase 45: se acerca/aleja a esta ext antes de la reversa (orillas688: 20-23 rozó la madera). 12-08: 30±4 llegaba desde afuera a 32-34 = SEP 330-360, arriba del tope y0 170 (SEP 320): la maniobra no se ajustaba y quedaba lejos de la pared 26±2 (224114/224409): la fase 45 se quedo en 29 sin entregar, avanzo el tope 900 mm y reverseo 1 m
PARK_AJ float PARK_M2_PARED_OBJ_TOL_CM = 3.0f;    // llega desde afuera: se queda en OBJ+TOL (~31)
PARK_AJ float PARK_M2_ACERCA_MM       = 900.0f;   // M2 llega lejos (orillas689: rel 434, ext 73): avanza hasta esto más buscando OBJ antes de la reversa
PARK_AJ long  PARK_M2_ACERCA_MS       = 0;     // 0 = sin tope de tiempo (692: a 4 s cortó en ext36); queda el de distancia     // |ext - OBJ| para entregar a la reversa
static void parkM2Detener(const char *motivo) {
  parkPEvf("M2 REV sin entrega: %s", motivo);
  Serial.print("PARK M2 REV sin entrega: "); Serial.println(motivo);
  parkM2ReversaActiva = false;
  parkFase = 8;
  motorCoast();
  escribirServo(centroServo);
}

static void parkRecuperarEscaneo(const char *motivo) {
  Serial.print("PARK escaneo sin entrada: "); Serial.println(motivo);
  parkPEvf("RECUP %s", motivo);
  if (parkDirecto && piRuta && rutaTfOk && rutaSecSalida >= 0) {
    if (PARK_GEOM_RESCATE && isfinite(rutaPka)
        && alongSalidaMm() >= rutaPka + PARK_GEOM_DET_MM) {
      parkSinUDec = 2;
      parkIniciarGeom(rutaErrCarrilDeg(), rutaExtTapeteCm() > PARK_PARED_CM + PARK_LEJOS_CM);
      return;
    }
    if (PARK_GEOM_RESCATE && PARK_RESCATE_LENTO && isfinite(rutaPka)) {
      // Volver a SIGUIENDO acelera la ruta y el GEOM frena resbalando: la odometria pierde la madera (orillas358).
      parkSinUDec = 2;
      parkIniciarGeom(rutaErrCarrilDeg(), false);
      parkFase = 41; parkFaseMs = millis(); parkOdom0 = odomMm;
      motorAdelante();
      Serial.println("PARK rescate lento: sigue por el carril (fase 41)");
      return;
    }
    parkSinUDec = 2;
    parkDirecto = false;
    parkUturnPendiente = true;
    parkUturnOdom0 = odomMm;
    parkUturnDisparoOdom = -1;
    contadorEsquina13 = 0;
    estado = SIGUIENDO;
    return;
  }
  // Tras agotar el escaneo de regreso, detenerse sin declarar éxito.
  parkFase = 8;
  motorCoast();
  escribirServo(centroServo);
}

// PARK_GEOM_EXT: con la U ya decidida, toma el mando sobre la linea de escaneo pasado el cajon. true = tomo el mando.
bool vigilarGeomExt(float along, long distF) {
  if (parkCtHold) return false;   // GEOM no es primario mientras el escaneo ToF ve la pared
  if ((!PARK_GEOM_EXT && !PARK_GEOM_ROJO) || isnan(rutaPka) || parkGeomModo) return false;
  // s35 sticky temprano: ROJO; cerca de pka (along>=pka-80) vuelve sticky verde (s36@138).
  const bool stickyEarly = parkGeomVeniaLejos && rutaPge && along < rutaPka - 80.0f;
  const bool pgeEff = rutaPge && !stickyEarly;
  // ROJO: pka<<0 alarga max (U@~500); pka alto baja pasa (si no, U dispara antes de pka+150).
  float geomMax = PARK_GEOM_MAX_MM, geomPasa = PARK_GEOM_PASA_MM;
  if (PARK_GEOM_ROJO && parkGeomVeniaLejos && !pgeEff) {
    geomMax = max(geomMax, 520.0f - rutaPka);
    if (rutaPge)
      geomPasa = min(geomPasa, -200.0f);  // sticky: no −450 (s36)
    else if (rutaPka > 50.0f && rutaPka < 250.0f)
      geomPasa = min(geomPasa, -450.0f);
    else
      geomPasa = min(geomPasa, max(50.0f, 500.0f - rutaPka));
  }
  // verde s16: pge early; tomar ~200 mm antes de pka (aún cerca; -450 chocaba magenta).
  if (pgeEff) geomPasa = min(geomPasa, -200.0f);
  // s32: no_llega cerca sin pge — misma ventana early (veniaLejos no aplica).
  if (PARK_GEOM_ROJO && !pgeEff && !parkGeomVeniaLejos) geomPasa = min(geomPasa, -350.0f);
  if (along < rutaPka + geomPasa || along > rutaPka + geomMax) return false;
  const float ext = rutaExtTapeteCm(), err = rutaErrCarrilDeg();
  const bool lejos = ext > PARK_PARED_CM + PARK_GEOM_TOL_CM;
  // ROJO: gate en anguloGyro (mismo que U por pose); err carril ≠ gyro dejaba s39@−11.5.
  // angLim 23 solo banda s37 (pka 50..250) + lejos; else 15 (s22 early crook +1–2s).
  const bool rojoLatch = PARK_GEOM_ROJO && !pgeEff && parkGeomVeniaLejos;
  const float eGate = rojoLatch ? fabsf(anguloGyro) : fabsf(err);
  const bool s37banda = rutaPka > 50.0f && rutaPka < 250.0f;
  // s32 cerca: err~16 > ANG 10; 18 abre sin el angLim35 que caía.
  const float angLim = rojoLatch ? ((s37banda && lejos) ? 23.0f : 15.0f)
                       : ((PARK_GEOM_ROJO && !pgeEff && !lejos) ? 18.0f : PARK_GEOM_ANG_DEG);
  if (eGate > angLim) return false;
  // Banda libre en ventana (sin pka+250). f45 solo si along<420.
  // distF>50 bloqueaba n2/s39 (toma @530 con frente ya cerca; gyro ya ≤15).
  const bool rojoFar = PARK_GEOM_ROJO && !pgeEff && parkGeomVeniaLejos
                    && ext >= PARK_PARED_CM - 10.0f && ext <= 90.0f
                    && distF > 25
                    && !(lejos && along >= 420.0f);   // lejos y sin fase 45 (along>=420): la reversa llega con h>350 y falla (n5/s26, n6/s26)
  // s32: no_llega cerca (ext en TOL) sin pge/veniaLejos — GEOM en vez de U.
  const bool rojoCerca = PARK_GEOM_ROJO && !pgeEff && !parkGeomVeniaLejos
                         && fabsf(ext - PARK_PARED_CM) <= PARK_GEOM_TOL_CM && distF > 25;
  const bool rojo = rojoFar || rojoCerca;
  // La reversa arranca donde para el coche: si la frenada deja el arranque ya pasada la madera (nominal pka-105), la
  // busqueda retrocede lejos de ella y acaba en U desde atras (n1/s21 ROJO cerca: tomado a pka-388 frena a pka-202).
  // Solo ROJO cerca: el de lejos (banda) ya toma antes a proposito.
  if (rojoCerca && !rojoFar && along + fabsf(encVelMmS) * PARK_GEOM_FRENO_S < rutaPka + PARK_GEOM_DET_MM) return false;
  if (!rojo && (!PARK_GEOM_EXT || !pgeEff || fabsf(ext - PARK_PARED_CM) > PARK_GEOM_TOL_CM)) return false;
  // Verde/pge: a ext > PARED+5 (real: DIRECTO a 29-31 cm) acerca a la pared con f45 antes de la reversa; con 33-35 cm la reversa llegaba con h>350 y chocaba.
  const bool acercar = (rojoFar && lejos && along < 420.0f)
                    || (pgeEff && ext > PARK_PARED_CM + PARK_LEJOS_CM && along < 420.0f);  // s26@501+f45 pegaba al fondo
  // La senal de la salida lejana (roja en CW) tapa el lado de la pared: acercar con la nariz a la pared choca con ella.
  if (acercar && isfinite(rutaPgn) && rutaPgn > along && along + PARK_GEOM_ACERCA_MM > rutaPgn) return false;
  parkIniciarGeom(err, acercar);
  parkPEvf("GEOM %s al%d ext%.0f err%.1f", rojo ? "rojo" : "ext", (int)along, ext, err);
  Serial.print(rojo ? "PARK GEOM ROJO: toma el mando, along=" : "PARK GEOM: pared exterior sin U, along="); Serial.print(along, 0); Serial.print(" pka="); Serial.print(rutaPka, 0);
  Serial.print(" ext="); Serial.print(ext, 1); Serial.print(" err="); Serial.print(err, 1); Serial.print(" v="); Serial.println(encVelMmS, 0);
  return true;
}

void vigilarUturn(long distL, long distR, long distF) {
  if (!parkUturnPendiente || PARK_MODO == PARK_NINGUNO || (sinUActivo() && !parkM2ReversaRuta())) return;
  // La naranja de la vuelta 12 es la esquina que ACABAS de tomar; no cuenta
  // para esta U (que es la de la esquina 13, la siguiente).
  long recorrido = odomMm - parkUturnOdom0;
  // Modo RUTA: la Pi manda prio=1 todo el tiempo (sigue la ruta), no es una esquiva. El modo ruta es solo 3 vueltas
  // sin estacionar; estacionar en ruta es función nueva y va detrás de PARK_UTURN_RUTA_ALONG_MM > 0 (apagado = como antes).
  bool ocupado = !(piRuta && PARK_UTURN_RUTA_ALONG_MM > 0) && (piPriority || (piMemoryFrames > 0));
  if (ocupado) {
    if (estado == CRUCERO) estado = SIGUIENDO;
    // No dejes historia de "esquina" armándose a medias mientras se esquiva
    // un obstáculo de la recta — un hueco lateral visto ahí no es la esquina.
    contadorEsquina13 = max(contadorEsquina13 - 1, 0);
    parkUturnDisparoOdom = -1;   // se esquiva algo: la espera de la U se rearma después
    return;
  }
  // Piso de seguridad: nada más saliendo de la esquina 12, el lateral puede
  // leer "abierto" un instante por la geometría de esa esquina misma, antes
  // de asentarse en la recta — no lo confundas con la esquina 13.
  if (recorrido <= PARK_UTURN_ARRANQUE_MM) return;
  if (piRuta && rutaTfOk && rutaSecSalida >= 0 && PARK_UTURN_RUTA_ALONG_MM > 0) {
    float along = alongSalidaMm();
    bool fondoR = distF > 0 && distF <= PARK_UTURN_DF_FORZAR_CM && along >= (float)PARK_UTURN_FONDO_ALONG_MIN;   // una senal de frente a mitad de recta no es la pared del fondo
    float umbralU = (float)PARK_UTURN_RUTA_ALONG_MM;
    bool huecoU = min(distL, distR) >= PARK_UTURN_ADELANTO_EXT_CM
                  || (PARK_UTURN_ADELANTO_POSE_CM > 0.0f && rutaExtTapeteCm() >= PARK_UTURN_ADELANTO_POSE_CM);
    if (PARK_UTURN_ADELANTO_MM > 0 && huecoU) umbralU = min(umbralU, (float)PARK_UTURN_ADELANTO_MM);
    if (PARK_UTURN_RUTA_PKA_MM > 0 && !isnan(rutaPka)) umbralU = max(umbralU, rutaPka + (float)PARK_UTURN_RUTA_PKA_MM);   // la U no cae encima de la madera del cajón
    if (parkM2ReversaRuta()) {
      const float rel = along - rutaPka;
      const float ext = rutaExtTapeteCm(), err = rutaErrCarrilDeg();
      const bool senal = isfinite(rutaPgn) && rutaPgn > along && rutaPgn < rutaPka + 300.0f;
      if (rel >= PARK_M2_AVANCE_REL_MM && along >= -350.0f && !senal
          && ext >= PARK_PARED_CM - 10.0f && ext <= (PARK_M2_PARED_AVANZA ? PARK_M2_PARED_EXT_MAX_CM : PARK_M2_FORZADA_EXT_MAX_CM) && fabsf(err) <= 40.0f
          && distF > PARK_UTURN_DF_FORZAR_CM) {
        parkIniciarGeom(err, true);
        parkM2ReversaActiva = true;
        parkPEvf("M2 REV avance rel%d ext%.0f err%.1f", (int)rel, ext, err);
      } else if (fondoR || rel > 425.0f) {
        // fase 44: frena y busca la madera en reversa (antes: se paraba, fase 8); lejos de la pared, primero se acerca (fase 45)
        parkIniciarGeom(err, (PARK_M2_PARED_AVANZA ? ext > PARK_PARED_CM + PARK_GEOM_TOL_CM : ext > PARK_M2_PARED_OBJ_CM + PARK_M2_PARED_OBJ_TOL_CM) && ext <= PARK_M2_FORZADA_EXT_MAX_CM);
        // barrido 12-01: con ext <= 87 la reversa vio la 2a madera 7/7; con ext >= 125 (pose del lado de la isla) chocó la isla 6/6
        if (ext > PARK_M2_FORZADA_EXT_MAX_CM) { parkM2Detener("sin entrada al carril"); return; }
        parkM2ReversaActiva = true;
        parkPEvf("M2 REV entrega forzada sin carril rel%d ext%.0f err%.1f", (int)rel, ext, err);
        Serial.print("PARK M2 REV sin carril -> reversa: rel="); Serial.print(rel, 0); Serial.print(" ext="); Serial.print(ext, 0); Serial.print(" err="); Serial.print(err, 1); Serial.print(" senal="); Serial.println(senal ? 1 : 0);
      }
      return;
    }
    if (vigilarGeomExt(along, distF)) return;
    if (!fondoR && along < umbralU) return;
    if (!fondoR && PARK_UTURN_RUTA_ANG_MAX > 0 && fabs(anguloGyro) > (float)PARK_UTURN_RUTA_ANG_MAX) return;
    parkUturnDisparoOdom = -1;
    parkUturnPendiente = false;
    parkPEvf("U pose al%d", (int)along);
    Serial.print("PARK U por pose: along="); Serial.print(along, 0);
    Serial.print(" ang="); Serial.println(anguloGyro, 1);
    iniciarEstacionamiento(true);
    parkRumboGiro0 = anguloGyro - rutaErrCarrilDeg();   // la U y el alejarse miden contra el carril, no contra el rumbo girado de la ruta
    Serial.print("PARK U carril ref="); Serial.println(parkRumboGiro0, 1);
    return;
  }
  bool paredFrente = (distF > 0 && distF < FRONT_ESQUINA_MAX);
  bool apertura    = paredFrente && ((distL > umbralPared) || (distR > umbralPared));
  contadorEsquina13 = apertura ? min(contadorEsquina13 + 1, (int)esquinaDebounce)
                                : max(contadorEsquina13 - 1, 0);
  bool enEsquina13 = contadorEsquina13 >= esquinaDebounce;
  // Red de seguridad: frontal ya muy cerca (va a chocar) aunque el lateral no
  // haya armado (p.ej. el lado de la U lee corto porque el poste/pared de la
  // esquina quedó justo ahí) — dispara igual, antes de pegarse a la pared.
  bool fondo = distF > 0 && distF <= PARK_UTURN_DF_FORZAR_CM;
  if (!(enEsquina13 || fondo || parkUturnDisparoOdom >= 0)) return;   // ya armada: la espera sigue aunque el lateral vuelva a cerrarse
  // Espera extra antes de cerrar la U: la esquina ya está detectada, se sigue
  // recto PARK_UTURN_ESPERA_MM más (el frontal muy cerca fuerza el disparo).
  if (parkUturnDisparoOdom < 0) parkUturnDisparoOdom = odomMm;
  if (!fondo && (odomMm - parkUturnDisparoOdom) < PARK_UTURN_ESPERA_MM) return;
  parkUturnDisparoOdom = -1;
  parkUturnPendiente = false;
  // Antes llamaba a iniciarEstacionandoPunta(true) directo, sin consultar
  // PARK_MODO: con PARK_MEDIA_VUELTA=true la carrera completa SIEMPRE
  // terminaba estacionando DE PUNTA, sin importar PARK_PARALELO/_REV (bug
  // encontrado en otra verificación; prepark no lo veía porque entra por
  // iniciarEstacionamiento(), no por aquí). El despacho único ya vive en
  // iniciarEstacionamiento(): con PARALELO/PARALELO_REV cae en
  // iniciarEstacionandoRetorno() (fase 20 de ESTACIONANDO); con PUNTA queda
  // igual que antes.
  iniciarEstacionamiento(true);
}

// Servo "recto" hacia un heading (gyro PD) para ESTACIONANDO_PUNTA. Convención
// del proyecto: servo > centro = izquierda; anguloGyro/gyroRate > 0 = CCW (izq).
void servoRumboPunta(float rumboRef, float kpAng = PARK_PUNTA_KP_ANG, float kd = PARK_PUNTA_KD_RATE) {
  float out = kpAng * (rumboRef - anguloGyro) - kd * gyroRate;
  out = constrain(out, (float)-PARK_PUNTA_SERVO_MAX, (float)PARK_PUNTA_SERVO_MAX);
  escribirServo(constrain(centroServo + (int)out, SERVO_MIN_DEG, SERVO_MAX_DEG));
}

void finalizarPunta(const char *motivo) {
  motorCoast();
  escribirServo(centroServo);
  puntaFase    = 6;
  raceFinished = true;
  Serial.println("==================================================");
  Serial.print  ("  ESTACIONANDO DE PUNTA terminado: ");
  Serial.println(motivo);
  Serial.print  ("  ang="); Serial.print(anguloGyro, 1);
  Serial.print  (" girado="); Serial.print(anguloGyro - puntaRumboArco0, 1);
  Serial.print  (" base="); Serial.print(puntaBase, 1);
  Serial.print  (" caida="); Serial.println(puntaCaidaLectura);
  Serial.println("==================================================");
}

// Arranca el regreso al área de salida. Se llama al completar la última vuelta
// EN LUGAR de frenar en seco (raceFinished=true): el carro sigue manejando como
// en SIGUIENDO durante TERMINANDO_MS y después frena (ver terminando()).
void iniciarTerminando() {
  estado            = TERMINANDO;
  terminandoEntryMs = millis();
  Serial.print("-> TERMINANDO ");
  Serial.print(turnsCompleted);
  Serial.print("/");
  Serial.print(TURNS_PER_RACE);
  Serial.print(" (");
  Serial.print(TERMINANDO_MS);
  Serial.println(" ms hacia el area de salida)");
}

// Cierre de MANIOBRA / GIRO_RAPIDO: bookkeeping compartido (sin coast/backoff/settle).
void completarTurnoObstaculos() {
  if (!piRuta) {   // Modo RUTA: la cuenta es solo contabilidad; servo al centro y motor 0 a media curva abrían el arco
    motorAdelante();
    escribirServo(centroServo);
    setMotor(0);
  }
  velocidadMotor = MOTOR_MAX;
  integralWall = 0; prevErrorWall = 0;
  integralGyro = 0; prevErrorGyro = 0;
  if (esManiobra13() && MANIOBRA_13_CUADRAR_MS > 0) {
    Serial.print("MANIOBRA 13: cuadrado contra la pared, residual descartado=");
    Serial.println(anguloGyro - maniobraIdealRot, 1);
    anguloGyro = 0.0f;
  } else if (piRuta) {
    // Modo RUTA: residual entero (sin tope), la cuenta alcanza al giro real y la Pi suma 90 exactos por tc.
    anguloGyro -= maniobraIdealRot;
  } else {
    anguloGyro     = constrain(anguloGyro - maniobraIdealRot,
                               -MANIOBRA_RESIDUAL_MAX_DEG, MANIOBRA_RESIDUAL_MAX_DEG);
  }
  anguloObjetivo   = maniobraGirarDer ? +MANIOBRA_BIAS_AFUERA_DEG
                                      : -MANIOBRA_BIAS_AFUERA_DEG;
  lastTurnTime     = millis();
  maniobraDecidida = false;
  maniobraFase     = -1;
  estado           = SIGUIENDO;
  resetModoGiro();
  turnsCompleted++;
  if (MODO_CONTINUO) {
  } else if (turnsCompleted >= TURNS_PER_RACE) {
    if (PARK_MODO == PARK_NINGUNO) iniciarTerminando();
    else if (!PARK_MEDIA_VUELTA)   iniciarEstacionamiento(false);
    else {
      parkUturnPendiente = true;
      parkUturnOdom0     = odomMm;
      contadorEsquina13  = 0;
    }
  }
  Serial.print("MANIOBRA completada ");
  Serial.print(turnsCompleted);
  Serial.print("/");
  Serial.println(TURNS_PER_RACE);
}

// Cierre de MANIOBRA: endereza, deja el puente en adelante, resetea ángulos
// (recta nueva desde 0) y vuelve a SIGUIENDO. Cuenta el giro.
void finalizarManiobra() {
  completarTurnoObstaculos();
}

// Entra a la fase 6 (SETTLE): coast + servo centro, y NO cierra la maniobra
// hasta que el carro deje de rotar (o venza MANIOBRA_SETTLE_TIMEOUT_MS). Se
// llama donde antes se llamaba finalizarManiobra() directo (fin de fase 2 REV
// pegada, y fin de fase 5 tras el retroceso).
void iniciarSettleManiobra() {
  motorCoast();
  escribirServo(centroServo);
  maniobraFase          = 6;
  maniobraSettleMs      = millis();
  maniobraSettleSampMs  = millis();
  maniobraSettleAngPrev = anguloGyro;
  maniobraSettleQuieto  = 0;
}

// Cierre de INICIO: endereza, deja el puente en adelante, resetea integrales y
// entrega el volante a SIGUIENDO. NO zera anguloGyro (la fase 6 ya esperó a que
// el carro dejara de rotar, la lectura es fiable): anguloGyro se puso en 0 al
// INIT con el carro paralelo a la pared exterior = alineado con la recta, así
// que apuntar a anguloObjetivo=0 es correcto y si la contravuelta quedó corta el
// gyro PID de SIGUIENDO termina de cuadrar. NO toca turnsCompleted: salir del
// cajón NO es una de las 12 vueltas.
void finalizarInicio() {
  motorAdelante();
  escribirServo(centroServo);
  if (!INICIO_SETTLE_MOTOR) setMotor(0);   // con settle a motor, no cortar: SIGUIENDO toma la velocidad en el mismo loop
  velocidadMotor = MOTOR_MAX;
  integralWall = 0; prevErrorWall = 0;
  integralGyro = 0; prevErrorGyro = 0;
  anguloObjetivo = 0;
  // No anclar lastTurnTime: el hueco de 6 s entre giros contaría desde aquí
  // y la primera esquina (~4 s después, a mitad de recta) ya está a <40 cm
  // cuando abre, así que el arco no dispara. La holgura corta de abajo cubre
  // el eco falso al salir del cajón.
  inicioFinMs    = millis();
  timeStart      = millis();   // el grace de arranque cuenta desde acá
  inicioFase     = -1;
  estado         = SIGUIENDO;
  Serial.print("INICIO completado -> SIGUIENDO  ang=");
  Serial.print(anguloGyro, 1);
  Serial.print(" dirPista=");
  Serial.println(!primerGiro ? "?" : (direccionIzquierda ? "IZQ" : "DER"));
}

// ── Heading-hold en REVERSA (fase 4 de la MANIOBRA) ──────────────────────────
// Retroceder con el servo fijo al centro NO sale recto: la asimetría mecánica
// + el yaw residual del pivote giran el chasis -7±2° "hacia adentro" cada
// maniobra (run 745). Antes se tapaba cortando el retroceso a los 4° (reversa
// cortísima); ahora se cierra el lazo sobre anguloGyro.
//
// OJO: en reversa el servo actúa INVERTIDO respecto a marcha adelante — con el
// servo a la IZQUIERDA (>centro) el chasis rota a la DERECHA. Lo confirman los
// pivotes de la fase 1 ("servo CONTRARIO al giro": maniobraGirarDer -> servo
// 150/izq para cerrar un giro a la derecha). Por eso el término de control va
// con signo NEGADO respecto al PID de gyro de controlPID().
//
// Gains no-const a propósito: se tunean en pista igual que KpGyro/KpWall.
float KpRev = 2.4f;
float KiRev = 0.6f;   // ataca el sesgo sistemático; se resetea al entrar a fase 4
float KdRev = 0.30f;
float integralRev  = 0;
float prevErrorRev = 0;
unsigned long lastRevHoldMs = 0;
const float REV_HOLD_I_CLAMP  = 20.0f;  // tope del integral (grados·s)
const float REV_HOLD_OUT_MAX  = 34.0f;  // tope de |servo - centro| durante la fase 4

// ── Pivote de reversa en LAZO CERRADO ───────────────────────────────────────
// El pivote de la MANIOBRA (fase 1 en reversa) usa aplicarReversaHoldClamp hacia
// el objetivo REAL (maniobraIdealRot, con signo) en vez de tope fijo + corte
// anticipado: el servo se satura al inicio (error grande) y se centra al llegar,
// así el chasis CONVERGE al ángulo y ya no depende de que la inercia complete un
// MANIOBRA_OVERSHOOT_DEG adivinado (esa apuesta era lo que dejaba el carro chueco).
const float MANIOBRA_PIVOTE_OUT_MAX  = 60.0f;  // tope de |servo-centro| en el pivote (casi lock completo)
const float MANIOBRA_PIVOTE_TOL_DEG  = 3.0f;   // |objetivo - anguloGyro| para darlo por bueno
const int   MANIOBRA_PIVOTE_HOLD_N   = 3;      // loops seguidos dentro de tol (~60 ms) => convergido
const float MANIOBRA_PIVOTE_SLOW_DEG = 30.0f;  // dentro de esto del objetivo baja a VEL_MIN (crawl fino)

// Núcleo del heading-hold de reversa con tope de salida parametrizable. La fase 4
// (y demás usos) llaman al wrapper con REV_HOLD_OUT_MAX (correcciones suaves); el
// pivote de reversa llama con MANIOBRA_PIVOTE_OUT_MAX para girar casi a tope.
void aplicarReversaHoldClamp(float headingRef, float outMax) {
  unsigned long now = millis();
  float dt = (now - lastRevHoldMs) / 1000.0f;
  lastRevHoldMs = now;
  if (dt < 0.001f || dt > 0.2f) dt = 0.02f;   // arranque de fase / hueco de loop

  float err   = headingRef - anguloGyro;      // >0 => falta rotar a la IZQ (CCW)
  integralRev = constrain(integralRev + err * dt, -REV_HOLD_I_CLAMP, REV_HOLD_I_CLAMP);
  float deriv = (err - prevErrorRev) / dt;    // headingRef fijo -> sin patada de setpoint
  prevErrorRev = err;

  // Signo NEGADO vs el PID de adelante: en reversa, servo izq -> el chasis va der.
  float out = -(KpRev * err + KiRev * integralRev + KdRev * deriv);
  out = constrain(out, -outMax, outMax);
  escribirServo(constrain(centroServo + (int)out, SERVO_MIN_DEG, SERVO_MAX_DEG));
}
// Mantiene anguloGyro en headingRef mientras el carro retrocede recto en fase 4.
// Escribe el servo directo (como escribirServo(centroServo) al que reemplaza).
void aplicarReversaHold(float headingRef) {
  aplicarReversaHoldClamp(headingRef, REV_HOLD_OUT_MAX);
}


// ═══════════════════════════════════════════════════════════════════════════════
// Sensores
// ═══════════════════════════════════════════════════════════════════════════════

// Carro v2 (2026-11-07): todavía no tiene HC-SR04; los pines TRIG/ECHO quedan al
// aire y pulseIn siempre daba 200 (sin eco) -> la salida del cajón no sabía de qué
// lado estaba la pared y giraba siempre a la izquierda. Con FOX_US_DE_TOF las
// lecturas L/R/F salen del ToF (tofMm, lo llena leerToF() al inicio de loop()),
// pasadas a la distancia que vería el sonar desde SU montaje para que los umbrales
// en cm sigan igual: config.SENSOR_MOUNTS pone los ToF laterales en x=±35.2 y los
// sonares en ±63.5 (28.3 mm más afuera); el ToF frontal en y=141.4 y el sonar en
// 147.6 (6.2 mm más adelante). Sin lectura válida (-1: fuera de rango, estado
// malo o sensor caído) = 200, igual que "sin eco". El twin (SIL) pasa por aquí
// con sil_tof_mm, así que carro y twin leen lo mismo.
#ifndef FOX_US_DE_TOF
#define FOX_US_DE_TOF FOX_TOF
#endif
#if FOX_US_DE_TOF && FOX_TOF
const float US_TOF_OFF_LAT_MM    = 63.5f - 35.2f;
const float US_TOF_OFF_FRENTE_MM = 147.6f - 141.4f;
#endif

long leerDistancia(int trig, int echo) {
#if FOX_US_DE_TOF && FOX_TOF
  (void)echo;
  int idx = (trig == TRIG_L) ? 0 : (trig == TRIG_R) ? 1 : 3;
  float off = (idx == 3) ? US_TOF_OFF_FRENTE_MM : US_TOF_OFF_LAT_MM;
  int mm = tofMm[idx];
  if (mm <= 0) return 200;
  long dist = lroundf((mm - off) / 10.0f);
  if (dist < 1) dist = 1;
  if (dist > 200) dist = 200;
  return dist;
#else
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  // Timeout 7000 us ≈ 119 cm: cubre todo el rango útil (umbralPared = 100 cm =
  // 5882 us). El caso "sin eco" es justo el de la esquina y quema el timeout
  // completo cada loop; bajarlo a 6000 haría respirar un poco el loop (el
  // comentario viejo decía 6000 pero el código siempre tuvo 7000).
  long dur  = pulseIn(echo, HIGH, 7000);
  long dist = dur * 0.034 / 2;
  if (dist == 0 || dist > 200) dist = 200;
  return dist;
#endif
}

float filtroEMA(float nueva, float anterior) {
  return alpha * nueva + (1.0 - alpha) * anterior;
}

#if FOX_BNO && !defined(FOX_SIL)
// Lee todos los bytes disponibles de Serial1 (BNO085 en UART-RVC). Copia de BnoRvcTest.ino.
void leerBNO() {
  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    if (bnoN == 0 && b != 0xAA) continue;              // busca el primer 0xAA
    if (bnoN == 1 && b != 0xAA) { bnoN = 0; continue; } // el segundo también debe ser 0xAA
    bnoBuf[bnoN++] = b;
    if (bnoN < 19) continue;
    bnoN = 0;
    uint8_t suma = 0;
    for (int i = 2; i < 18; i++) suma += bnoBuf[i];
    if (suma != bnoBuf[18]) { bnoMalos++; continue; }   // checksum malo: resincroniza
    float bnoYawNuevo = (int16_t)(bnoBuf[3] | (bnoBuf[4] << 8)) * 0.01f;
    {
      int16_t ax = (int16_t)(bnoBuf[9]  | (bnoBuf[10] << 8));
      int16_t ay = (int16_t)(bnoBuf[11] | (bnoBuf[12] << 8));
      int16_t az = (int16_t)(bnoBuf[13] | (bnoBuf[14] << 8));
      bnoAxSum += ax; bnoAySum += ay; bnoAzSum += az; bnoAccN++;
      if (abs(ax) > bnoAxMax) bnoAxMax = abs(ax);
      if (abs(ay) > bnoAyMax) bnoAyMax = abs(ay);
      if (parkAccN >= 60000) { parkAxSum = parkAySum = 0; parkAccN = 0; }   // fuera del parking nadie lo vacia
      parkAxSum += ax; parkAySum += ay; parkAccN++;
      if (ax < parkAxMin) parkAxMin = ax; if (ax > parkAxMax) parkAxMax = ax;
      if (ay < parkAyMin) parkAyMin = ay; if (ay > parkAyMax) parkAyMax = ay;
    }
    // Acumula el delta de CADA paquete (llegan a 100 Hz y el loop tarda más de 10 ms:
    // con solo los dos últimos se perdería casi todo el giro).
    uint32_t ahora = millis();
    if (bnoYawValid) {
      float dd = bnoYawNuevo - bnoYaw;
      while (dd > 180) dd -= 360;
      while (dd < -180) dd += 360;
      bnoDeltaAcc += dd;
      bnoDtAccMs += ahora - bnoLastMs;
    }
    bnoYaw = bnoYawNuevo; bnoYawValid = true; bnoLastMs = ahora;
  }
}
#endif

// Una sola estimación estacionaria en el cajón, antes de READY.
const bool GYRO_ZUPT = true;
#if FOX_ENCODER
static float gyroBiasDps = 0;

struct GyroZuptFit {
  double sumT = 0, sumY = 0, sumTT = 0, sumTY = 0, sumYY = 0;
  float duration = 0, yaw = 0, lastSample = 0;
  // La primera observación fija el origen (t=0, yaw relativo=0).
  int n = 1;

  void sample(float delta, float dt) {
    duration += dt;
    yaw += delta;
    // Espacia las observaciones para reducir la correlación entre paquetes RVC.
    if (duration - lastSample < 0.099f) return;
    double t = duration, y = yaw;
    sumT += t;
    sumY += y;
    sumTT += t * t;
    sumTY += t * y;
    sumYY += y * y;
    lastSample = duration;
    ++n;
  }

  float estimate() const {
    if (lastSample < 2.99f || n < 25) return 0;
    double tt = sumTT - sumT * sumT / n;
    double ty = sumTY - sumT * sumY / n;
    double yy = sumYY - sumY * sumY / n;
    double slope = ty / tt;
    double residual = fmax(0.0, yy - slope * ty);
    // Piso empírico para la deriva correlacionada del twin a 3 s.
    double sigma = fmax(0.09, sqrt(residual / ((n - 2) * tt)));
    return fabs(slope) > 3 * sigma && fabs(slope) <= 1.2 ? slope : 0;
  }
};

#if defined(FOX_SIL)
extern "C" float sil_gyro_zupt(const float *deltas, int n, float dt) {
  if (!GYRO_ZUPT) return 0;
  GyroZuptFit fit;
  for (int i = 0; i < n; ++i) fit.sample(deltas[i], dt);
  return gyroBiasDps = fit.estimate();
}
#elif FOX_BNO
static GyroZuptFit gyroZuptFit;

void muestrearGyroZupt(float delta, float dt) {
  static int32_t lastCount = leerEncoder();
  int32_t count = leerEncoder();
  if (pwmActual != 0 || count != lastCount || dt > 0.15f) {
    gyroZuptFit = GyroZuptFit{};
  } else {
    gyroZuptFit.sample(delta, dt);
  }
  lastCount = count;
}
#endif
#endif

void actualizarGyro() {
#if FOX_BNO && !defined(FOX_SIL)
  // Consume lo acumulado por leerBNO() desde la última llamada (varios paquetes por loop).
  if (bnoDtAccMs == 0) return;
  float d = bnoDeltaAcc * BNO_YAW_SIGN;
  float dt = bnoDtAccMs / 1000.0f;
  bnoDeltaAcc = 0; bnoDtAccMs = 0;
#if FOX_ENCODER
  if (GYRO_ZUPT) {
    if (!piReadyReceived) {
      muestrearGyroZupt(d, dt);
      return;
    }
    d -= gyroBiasDps * dt;
  }
#endif
  anguloGyro += d;
  anguloTotal += d;
  float gz = d / dt;
  gyroRate = 0.7f * gyroRate + 0.3f * gz;   // EMA ligera: quita ruido, conserva el latigazo
#else
  unsigned long now = millis();
  float dt = (now - lastGyroTime) / 1000.0;
  lastGyroTime = now;

  float gz = mpu.getGyroZ() / gyroScale;
  if (abs(gz) < 1.0) gz = 0;
#if FOX_ENCODER && defined(FOX_SIL)
  gz -= gyroBiasDps;
#endif
  anguloGyro += gz * dt;
  anguloTotal += gz * dt;
  gyroRate = 0.7f * gyroRate + 0.3f * gz;   // EMA ligera: quita ruido, conserva el latigazo
#endif
}

bool detectarEsquina(long distL, long distR, long distF) {
  bool paredFrente = (distF > 0 && distF < FRONT_ESQUINA_MAX);
  bool apertura = paredFrente && ((distL > umbralPared) || (distR > umbralPared));
  // Histéresis en vez de reset duro; satura en esquinaDebounce.
  if (apertura) contadorEsquina = min(contadorEsquina + 1, (int)esquinaDebounce);
  else          contadorEsquina = max(contadorEsquina - 1, 0);
  return contadorEsquina >= esquinaDebounce;
}


// ═══════════════════════════════════════════════════════════════════════════════
// Protocolo serial con Raspberry Pi
// ═══════════════════════════════════════════════════════════════════════════════

// Valor del campo `clave` (p.ej. "prio=") de un mensaje V1/V2: puntero dentro de la línea, sin copiarla
// (antes un substring por campo). Primera aparición, como el indexOf de antes. false = el campo no viene.
// El número se lee con strtol/strtod, lo mismo que String::toInt/toFloat, y se para en la coma.
bool campoPi(const String &line, const char *clave, const char *&valor) {
  const char *p = strstr(line.c_str(), clave);
  if (!p) return false;
  valor = p + strlen(clave);
  return true;
}
static inline long  campoInt(const char *v)   { return strtol(v, NULL, 10); }
static inline float campoFloat(const char *v) { return (float)strtod(v, NULL); }

// Pose del eje trasero en el tapete (modo RUTA): mundo = (rtx,rty) + px·F + py·L.
void rutaPoseTapete(float &x, float &y) {
  float th = rutaTh * DEG_TO_RAD;
  float Fx = sinf(th), Fy = cosf(th), Lx = -cosf(th), Ly = sinf(th);
  x = rutaTx + poseXf * Fx + poseYf * Lx;
  y = rutaTy + poseXf * Fy + poseYf * Ly;
}

// Sección del tapete (cuadrante partido por las diagonales): 0=N 1=E 2=S 3=W.
int seccionTapete(float x, float y) {
  return fabsf(x) >= fabsf(y) ? (x > 0 ? 1 : 3) : (y > 0 ? 0 : 2);
}

// Modo RUTA: mm a lo largo de la sección de salida (rutaSecSalida) desde su centro,
// en el sentido de la marcha. CCW (direccionIzquierda): S va a +x, E a +y, N a -x, W a -y.
float alongSalidaMm() {
  float x, y;
  rutaPoseTapete(x, y);
  float a = (rutaSecSalida == 2) ? x : (rutaSecSalida == 1) ? y : (rutaSecSalida == 0) ? -x : -y;
  return direccionIzquierda ? a : -a;
}

// Modo RUTA: error de rumbo contra el carril de la sección de salida, en convención de anguloGyro (+ = izquierda).
// Rumbo del carril en unidades de anguloGyro = anguloGyro - rutaErrCarrilDeg().
float rutaErrCarrilDeg() {
  float carril = (rutaSecSalida == 2) ? 90.0f : (rutaSecSalida == 1) ? 0.0f : (rutaSecSalida == 0) ? 270.0f : 180.0f;
  if (!direccionIzquierda) carril += 180.0f;
  float e = carril - (rutaTh - anguloTotal);
  while (e > 180.0f) e -= 360.0f;
  while (e < -180.0f) e += 360.0f;
  return e;
}

// Modo RUTA: cm del costado del carro a la pared exterior de la sección de salida (pose del tapete; 6.5 cm = medio ancho).
float rutaExtTapeteCm() {
  float x, y;
  rutaPoseTapete(x, y);
  float perp = (rutaSecSalida == 2) ? -y : (rutaSecSalida == 1) ? x : (rutaSecSalida == 0) ? y : -x;
  return (1500.0f - perp) / 10.0f - 6.5f;
}

// M2 fase 45: ext de la pose corregida con el ToF del lado de la pared. Se sigue
// manejando con la pose (suave, sin el sobregiro del PID de ToF viejo que se iba
// de paso contra el cajón); el ToF solo corrige CUÁNTO falta, con un sesgo
// filtrado. orillas817 CW: pose 31 cm, ToF 45-48 → se dio por alineado lejos
// y la maniobra arrancó con SEP 479 (CCW 288-315).
PARK_AJ bool  PARK_M2_PARED_TOF        = true;
PARK_AJ float PARK_M2_TOF_ANG_DEG      = 8.0f;   // aprende solo casi paralelo al carril
PARK_AJ float PARK_M2_TOF_SESGO_MAX_CM = 20.0f;
float parkM2Sesgo = 0.0f, parkM2TofBase = 0.0f;
int   parkM2SesgoN = 0;
unsigned long parkM2SesgoMs = 0, parkM2SesgoFase = 0;

float parkM2SesgoCm() { return (PARK_M2_PARED_TOF && parkM2SesgoN >= 2) ? parkM2Sesgo : 0.0f; }

float parkM2ExtCm() {
  const float ext = rutaExtTapeteCm();
#if FOX_TOF
  if (!PARK_M2_PARED_TOF) return ext;
  if (parkM2SesgoFase != parkFaseMs) {   // entrada a la fase: sesgo nuevo
    parkM2SesgoFase = parkFaseMs; parkM2Sesgo = 0.0f; parkM2TofBase = 0.0f; parkM2SesgoN = 0;
  }
  const int sd = parkParedEsIzquierda ? 0 : 1;
  const unsigned long ms = PARK_S_TOFT(sd);
  const float r = (float)tofMm[sd], yaw = rutaErrCarrilDeg();
  if (ms != parkM2SesgoMs && millis() - ms <= 80UL && r > 0.0f && r < 900.0f
      && isfinite(ext) && isfinite(yaw) && fabsf(yaw) <= PARK_M2_TOF_ANG_DEG) {
    parkM2SesgoMs = ms;
    bool pared = true;
    if (parkM2TofBase <= 0.0f || r > parkM2TofBase + 60.0f) { parkM2TofBase = r; parkM2SesgoN = 0; }   // la madera lee más cerca: lo más lejos es pared
    else if (r < parkM2TofBase - PARK_G_BAJADA_MM) pared = false;                                    // bajada = madera
    else parkM2TofBase = 0.6f * parkM2TofBase + 0.4f * r;
    if (pared) {
      const float extTof = ((r + 35.2f) * cosf(yaw * DEG_TO_RAD) - 62.5f) / 10.0f;
      const float s = constrain(extTof - ext, -PARK_M2_TOF_SESGO_MAX_CM, PARK_M2_TOF_SESGO_MAX_CM);
      parkM2Sesgo = (parkM2SesgoN == 0) ? s : 0.7f * parkM2Sesgo + 0.3f * s;
      parkM2SesgoN++;
    }
  }
  return ext + parkM2SesgoCm();
#else
  return ext;
#endif
}

// Marco local de la esquina 13: s crece en el sentido original,
// h mide desde la pared exterior hacia la isla. Ángulo positivo hacia la pared.
static int parkUFrenteMm() {
  const int frente = tofMm[3];
  return frente > 0 && millis() - PARK_S_TOFT(3) <= 80UL ? frente : -1;
}

static bool parkUPruebaArco(float rueda, float limiteFrente, float &tiempo) {
  constexpr float dt = 0.02f;
  constexpr float margen = 25.0f;
  const float signo = parkParedEsIzquierda ? -1.0f : 1.0f;
  float ang = signo * (anguloGyro - parkRumboGiro0) * DEG_TO_RAD;
  float s = alongSalidaMm();
  float h = parkHPoseMm();
  float v = encVelMmS;
  // La tasa IMU aproxima la curvatura efectiva antes de cambiar el mando.
  float actual = atanf(signo * gyroRate * DEG_TO_RAD * RUTA_BATALLA_MM / v);
  const float mando = rueda * DEG_TO_RAD;
  bool cambio = false;
  for (int i = 0; i < 100; ++i) {
    for (float largo : {-21.8f, 154.2f}) {
      for (float ancho : {-62.5f, 62.5f}) {
        const float a = s + largo * cosf(ang) + ancho * sinf(ang);
        const float b = h - largo * sinf(ang) + ancho * cosf(ang);
        // Pared exterior y frontal, y límite con la recta siguiente.
        if (b < margen || b > 1000.0f - margen || a > limiteFrente - margen
            || a < -500.0f + margen) return false;
        // Reserva las maderas y todo el carril posible de señales de la
        // recta. La salida toma la banda exterior libre de señales.
        if (fabsf(a - rutaPka + 145.0f) < 175.0f && b < 200.0f + margen) return false;
        if (fabsf(a) <= 550.0f && b > 350.0f && b < 650.0f) return false;
      }
    }
    if (!cambio && ang >= PI / 2.0f) {
      if (s < 500.0f + 62.5f + margen) return false;
      cambio = true;
    }
    if (ang >= 176.0f * DEG_TO_RAD) {
      tiempo = i * dt + max(0.0f, s - rutaPka) / v;
      return cambio && h >= 270.0f && h <= 360.0f && s > rutaPka + 150.0f;
    }
    const float objetivo = ang < PARK_UTURN_DEG * DEG_TO_RAD ? mando : 0.0f;
    actual += (objetivo - actual) * (1.0f - expf(-dt / RUTA_LAG_S));
    const float k = min(tanf(actual) / RUTA_BATALLA_MM, 2400.0f / (v * v));
    const float dAng = v * dt * k;
    s += v * dt * cosf(ang + dAng / 2.0f);
    h -= v * dt * sinf(ang + dAng / 2.0f);
    ang += dAng;
  }
  return false;
}

// Si queda poco fondo, simula también la caída de velocidad de la rampa.
static bool parkUPruebaArcoLargo(float rueda, float limiteFrente, float &tiempo) {
  constexpr float dt = 0.02f;
  constexpr float margen = 25.0f;
  const float signo = parkParedEsIzquierda ? -1.0f : 1.0f;
  float ang = signo * (anguloGyro - parkRumboGiro0) * DEG_TO_RAD;
  float s = alongSalidaMm();
  float h = parkHPoseMm();
  float v = encVelMmS;
  // La tasa IMU aproxima la curvatura efectiva antes de cambiar el mando.
  float actual = atanf(signo * gyroRate * DEG_TO_RAD * RUTA_BATALLA_MM / v);
  const float mando = rueda * DEG_TO_RAD;
  const int pwmMax = PARK_UTURN_TOPE > 0 ? (int)PARK_UTURN_TOPE : MOTOR_MAX;
  const int pwmArco = PARK_UTURN_PWM > 0 ? (int)PARK_UTURN_PWM : PARK_RETORNO_PWM;
  const float agarre = signo > 0.0f ? 2400.0f : 2750.0f;
  const float alphaServo = 1.0f - expf(-dt / RUTA_LAG_S);
  const float alphaMotor = 1.0f - expf(-dt / 0.28f);
  bool cambio = false;
  for (int i = 0; i < 100; ++i) {
    const float ca = cosf(ang), sa = sinf(ang);
    const float centroS = s + 66.2f * ca;
    const float centroH = h - 66.2f * sa;
    const float semiS = 88.0f * fabsf(ca) + 62.5f * fabsf(sa);
    const float semiH = 88.0f * fabsf(sa) + 62.5f * fabsf(ca);
    const float aMin = centroS - semiS, aMax = centroS + semiS;
    const float bMin = centroH - semiH, bMax = centroH + semiH;
    if (bMin < margen || bMax > 1000.0f - margen || aMax > limiteFrente - margen
        || aMin < -500.0f + margen) return false;
    if (aMax > rutaPka - 320.0f && aMin < rutaPka + 30.0f &&
        bMin < 200.0f + margen) return false;
    // Cada asiento posible ocupa 50 mm. En la recta del cajón las
    // señales de h=400 mm se sortean en los asientos de h=600 mm.
    for (float poste : {-500.0f, 0.0f, 500.0f}) {
      if (aMax > poste - 50.0f && aMin < poste + 50.0f &&
          bMax > 550.0f && bMin < 650.0f) return false;
    }
    if (!cambio && ang >= PI / 2.0f) {
      if (aMin < 500.0f + margen) return false;
      cambio = true;
    }
    if (ang >= 176.0f * DEG_TO_RAD) {
      const float regreso = s - rutaPka;
      tiempo = i * dt + max(0.0f, regreso) / v;
      // Reserva margen tanto al entregar el arco como al llegar a la madera.
      const float hMadera = h - regreso * 0.07f;
      return cambio && h >= 285.0f && h <= 365.0f && regreso > 150.0f &&
             hMadera >= 255.0f;
    }
    const float objetivo = ang < PARK_UTURN_DEG * DEG_TO_RAD ? mando : 0.0f;
    actual += (objetivo - actual) * alphaServo;
    const int pwm = min(pwmMax, rampaPWM((unsigned long)(i * dt * 1000.0f),
                                        PARK_RETORNO_RAMP_MS, PARK_RETORNO_PWM_MIN, pwmArco));
    const float ruedaRel = actual / (RUEDA_TOPE_DEG * DEG_TO_RAD);
    float vObj = vMando(pwm, 1);
    if (motorVbatUsed() > 0.0f) vObj = min(vObj, motorCurveSpeed(MOTOR_CURVE_N - 1));
    vObj *= 1.0f - 0.12f * ruedaRel * ruedaRel;
    v += (vObj - v) * alphaMotor;
    const float k = constrain(tanf(actual) / RUTA_BATALLA_MM, -agarre / (v * v), agarre / (v * v));
    const float dAng = v * dt * k;
    s += v * dt * cosf(ang + dAng / 2.0f);
    h -= v * dt * sinf(ang + dAng / 2.0f);
    ang += dAng;
  }
  return false;
}

// Selecciona el arco más rápido desde la pose actual. Sin candidato válido,
// el llamador conserva la preparación y vuelve a evaluar en el próximo ciclo.
static bool parkUContinua(long ext) {
  if (!PARK_UTURN_CONTINUA || !piRuta || !rutaTfOk || rutaSecSalida < 0
      || !isfinite(rutaPka) || encVelMmS < 250.0f || (ext > 0 && ext < 20)) return false;
  const float signo = parkParedEsIzquierda ? -1.0f : 1.0f;
  const float along = alongSalidaMm();
  const float error = anguloGyro - parkRumboGiro0;
  float limiteFrente = 1500.0f;
  const int frente = parkUFrenteMm();
  if (frente > 0 && fabsf(error) < 45.0f) {
    // Proyecta el retorno al eje de la recta desde el sensor, a 141.4 mm del eje trasero.
    // Un obstáculo antes de la pared también limita el barrido.
    limiteFrente = min(limiteFrente, along + (141.4f + frente) * cosf(error * DEG_TO_RAD));
  }
  // Tras pasar las dos maderas, reserva espacio para la nariz y la
  // aproximación de estacionamiento antes de la línea de la otra esquina.
  const float finEscaneo = rutaPka - PARK_CAJON_LARGO_MM - 154.2f - 100.0f;
  const bool pocoFondo = parkFase == 27 && along > 890.0f
                      && along - rutaPka > 780.0f && finEscaneo > -500.0f
                      && signo * (anguloGyro - parkRumboGiro0) < -22.0f;
  // La salida rodante y la salida con coast tienen estados de entrega distintos.
  // Conserva la preparación original cuando el escaneo necesita asentamiento.
  if (!PARK_UTURN_SIN_SETTLE || (direccionIzquierda && PARK_UTURN_CCW_SETTLE)) return false;
  float mejorTiempo = INFINITY;
  float mejorRueda = 0.0f;
  for (float rueda = 20.0f; rueda <= (pocoFondo ? 47.0f : 38.0f); rueda += 1.0f) {
    float tiempo;
    bool cabe = pocoFondo ? parkUPruebaArcoLargo(rueda, limiteFrente, tiempo)
                          : parkUPruebaArco(rueda, limiteFrente, tiempo);
    // En el arco nominal, comprueba también la pose con la rampa real
    // del motor. Una U más lenta puede cerrar más cerca de la madera.
    float tiempoRampa;
    if (cabe && !pocoFondo) cabe = parkUPruebaArcoLargo(rueda, limiteFrente, tiempoRampa);
    if (cabe && tiempo < mejorTiempo) {
      mejorTiempo = tiempo;
      mejorRueda = rueda;
    }
  }
  if (mejorRueda == 0.0f) return false;
  parkServoU = rutaServo(parkParedEsIzquierda ? mejorRueda : -mejorRueda);
  parkFase = 24;
  parkFaseMs = millis();
  parkOdom0 = odomMm;
  escribirServo(parkServoU);
  Serial.print("PARK U continua rueda="); Serial.println(mejorRueda, 1);
  return true;
}

// ── Geometria del cajon para el plan de entrada (fase 40) ───────────────────
// Marco canonico: w = mm a lo largo de la marcha desde la cara interior de la madera de atras (hueco 264, madera 2 en
// [264, 284]); h = mm desde la pared exterior (las maderas llegan a h = 200); theta = nariz hacia la isla (grados).
// La pose sale de la odometria del tapete anclada al instante en que el sonar ve la madera de adelante.
bool parkPlanRectaOn = false;
float parkPlanExtraMm0 = -1.0f;   // odometria donde la recta pasaria a INT con la nariz pegada al poste 2
PARK_AJ int          PARK_PL_RECTA_EXT_CM        = 3;   // el sonar salta 2-3 entre corridas casi iguales: con <= 2 solo se activaba a veces
PARK_AJ float        PARK_PL_RECTA_EXTRA_MM      = 15.0f;   // 0 = apagado
bool parkDetPorPose = false, parkIgnOk = false;
float parkIgnAlong = 0.0f;
float parkDetAlong = 0.0f, parkDetHPose = 0.0f, parkDetHSon = 350.0f;
float parkHPoseMm() {
  float x, y;
  rutaPoseTapete(x, y);
  float perp = (rutaSecSalida == 2) ? -y : (rutaSecSalida == 1) ? x : (rutaSecSalida == 0) ? y : -x;
  return 1500.0f - perp;
}
// Rumbo del carro respecto a la pared del cajon (+ = nariz hacia la isla) desde el carril de la pose del tapete; NAN si no hay ruta.
float parkThCarril() {
  if (!(piRuta && rutaTfOk && rutaSecSalida >= 0)) return NAN;
  float e = rutaErrCarrilDeg();                         // + = nariz a la izquierda del carril
  if (!parkDirecto) { e -= 180.0f; if (e < -180.0f) e += 360.0f; }   // tras la U va en sentido contrario y la pared queda al otro lado
  return (direccionIzquierda == parkDirecto) ? e : -e;
}
PARK_AJ bool PARK_GEOM_ANCLA_LOCAL = true;
static float parkGeomAnclaX, parkGeomAnclaY, parkGeomAnclaTh, parkGeomAnclaW;
static int parkGeomAnclaSec = -1;

float parkDetTh = 0.0f;   // theta al detectar el poste 2
void parkPlanPose(float &w, float &h) {
  w = (parkDirecto ? PARK_PL_W_DET : PARK_PL_W_DET_U) + (parkDirecto ? 1.0f : -1.0f) * (alongSalidaMm() - parkDetAlong);
  // El sonar mira a la pared: con la nariz inclinada theta el haz cruza la madera (a h=200) corrido (h_sonar-200)*tan(theta).
  if (PARK_PL_TILT) w -= (parkDetHSon - 200.0f) * tanf(parkDetTh * 0.0174533f);
  // El cono del sonar ve la madera antes cuanto mas lejos pasa: W_DET se midio a h~350.
  w -= PARK_PL_CONO * (parkDetHSon - 350.0f);
  h = parkDetHSon + (parkHPoseMm() - parkDetHPose);
  if (PARK_GEOM_ANCLA_LOCAL && parkGeomModo && parkDirecto && parkGeomAnclaSec >= 0
      && (parkFase == 41 || parkFase == 2 || parkFase == 40)) {
    // El borde de la madera fija un origen local. Las correcciones del mapa
    // no deben mover el borde después de haberlo observado.
    const float c = cosf(parkGeomAnclaTh), s = sinf(parkGeomAnclaTh);
    const float dx = poseXf - parkGeomAnclaX, dy = poseYf - parkGeomAnclaY;
    const float x = dx * s - dy * c, y = dx * c + dy * s;
    const float along = parkGeomAnclaSec == 2 ? x : parkGeomAnclaSec == 1 ? y : parkGeomAnclaSec == 0 ? -x : -y;
    const float outward = parkGeomAnclaSec == 2 ? -y : parkGeomAnclaSec == 1 ? x : parkGeomAnclaSec == 0 ? y : -x;
    w = parkGeomAnclaW + (direccionIzquierda ? along : -along);
    h = parkDetHSon - outward;
  }
}
// Reancla la reversa con el centro de la segunda madera medido en el escaneo final.
PARK_AJ bool PARK_PL_TOF_ANCLA = true;
#if FOX_TOF
// 1: altura, 2: rumbo, 3: ambos. Solo corrige la pose del plan, al entrar a f40.
PARK_AJ int PARK_PL_REF_PARED = 0;
struct ParkWallSample {
  float along, h, theta;
  unsigned long ms;
};
static ParkWallSample parkWallFirst{}, parkWallLast{};
static unsigned long parkWallSensorMs;

static void parkPlMidePared(float sign) {
  if (parkFase != 1 && parkFase != 2) {
    parkWallFirst = {}; parkWallLast = {}; parkWallSensorMs = 0;
    return;
  }
  if (!piRuta || !rutaTfOk || rutaSecSalida < 0 || parkRevModo || parkGeomModo) return;
  const unsigned long now = millis();
  if (parkWallLast.ms && now - parkWallLast.ms < 25) return;
  const int side = parkParedEsIzquierda ? 0 : 1;
#if !defined(FOX_SIL)
  if (tofUltimoMs[side] == parkWallSensorMs || now - tofUltimoMs[side] > 70) return;
  parkWallSensorMs = tofUltimoMs[side];
#endif
  const float theta = -sign * (anguloGyro - parkRumboRef);
  const int range = tofMm[side];
  if (range < 190 || range > 420 || fabsf(theta) > 8.0f) return;
  const float rad = theta * DEG_TO_RAD;
  const float height = (range + 35.2f) * cosf(rad) - 110.6f * sinf(rad);
  float w, h;
  parkPlanPose(w, h);
  // Un eco de la madera o de una señal queda mucho más cerca que el plano de pared.
  if (fabsf(height - h) > 22.0f) return;
  const float along = (parkDirecto ? 1.0f : -1.0f) * alongSalidaMm();
  if (parkWallLast.ms && fabsf(along - parkWallLast.along) < 5.0f) return;
  const ParkWallSample sample{along, height, theta, now};
  if (!parkWallFirst.ms || now - parkWallFirst.ms > 800 || along - parkWallFirst.along > 125.0f)
    parkWallFirst = sample;
  parkWallLast = sample;
}

static void parkPlFusionPared(float sign) {
  if (!parkWallFirst.ms || !parkWallLast.ms || millis() - parkWallLast.ms > 220) return;
  const float signAlong = parkDirecto ? 1.0f : -1.0f;
  const float moved = signAlong * alongSalidaMm() - parkWallLast.along;
  const float span = parkWallLast.along - parkWallFirst.along;
  const float theta = -sign * (anguloGyro - parkRumboRef);
  if (span < 42.0f || moved < -4.0f || moved > 25.0f ||
      fabsf(parkWallLast.theta - parkWallFirst.theta) > 1.5f ||
      fabsf(theta - parkWallLast.theta) > 1.5f) return;
  const float slope = (parkWallLast.h - parkWallFirst.h) / span;
  const float meanTheta = 0.5f * (parkWallFirst.theta + parkWallLast.theta);
  const float innovationTheta = atanf(slope) / DEG_TO_RAD - meanTheta;
  float w, h;
  parkPlanPose(w, h);
  const float innovationH = parkWallLast.h + moved * slope - h;
  if (fabsf(innovationH) > 18.0f || fabsf(innovationTheta) > 4.0f) return;
  // Varianzas relativas conservadoras: las dos lecturas comparten el sesgo del ToF.
  if (PARK_PL_REF_PARED & 1) {
    parkDetHSon += innovationH * 0.25f;
    float newW, newH;
    parkPlanPose(newW, newH);
    parkDetAlong += signAlong * (newW - w);  // conserva el ancla longitudinal
  }
  if (PARK_PL_REF_PARED & 2) parkRumboRef += sign * innovationTheta * 0.25f;
  Serial.print("PARK ref pared dh="); Serial.print(innovationH, 1);
  Serial.print(" dth="); Serial.println(innovationTheta, 2);
}

PARK_AJ bool PARK_PL_REF_FRENTE = false;
PARK_AJ float PARK_PL_REF_FRENTE_INNOV_MM = 24.0f;

static bool parkPlFrenteHabilitado() {
  return PARK_PL_REF_FRENTE || rutaPfr;
}
static float parkFrontAlong, parkFrontOffset;
static unsigned long parkFrontMs;
static int parkFrontN;

static void parkPlMideFrente(float sign) {
  if (parkFase != 1 && parkFase != 2 && parkFase != 41) {
    parkFrontMs = 0; parkFrontN = 0;
    return;
  }
  if (!piRuta || !rutaTfOk || rutaSecSalida < 0 || !isfinite(rutaPka)) return;
  const int range = tofMm[3];
  const float theta = -sign * (anguloGyro - parkRumboRef);
  if (range < 420 || range > 1200 || fabsf(theta) > 6.0f) return;
  const unsigned long now = millis();
#if !defined(FOX_SIL)
  if (now - tofUltimoMs[3] > 70) return;
#endif
  const float signAlong = parkDirecto ? 1.0f : -1.0f;
  const float along = signAlong * alongSalidaMm();
  if (parkFrontN && now - parkFrontMs <= 650 && along - parkFrontAlong < 12.0f) return;
  if (now - parkFrontMs > 650) parkFrontN = 0;
  // Misma calibración del frontal Long que ROUTE_FIX_TOF_CAL en carrera_bench.
  const float rangeMm = range <= 787 ? 300.0f + (range - 332) * (300.0f / 455.0f)
                                     : 600.0f + (range - 787) * (400.0f / 430.0f);
  const float wallAlong = 1500.0f - (rangeMm + 141.4f) * cosf(theta * DEG_TO_RAD);
  if (fabsf(wallAlong - along) > 75.0f) return;
  const float woodInner = parkDirecto ? rutaPka - 284.0f : -rutaPka + 20.0f;
  float w, h;
  parkPlanPose(w, h);
  const float innovation = wallAlong - woodInner - w;
  if (fabsf(innovation) > PARK_PL_REF_FRENTE_INNOV_MM) return;
  // Corroboración al avanzar: las obstrucciones y cambios de cara rompen la
  // consistencia entre el desplazamiento del encoder y el cambio de rango.
  const float offset = wallAlong - woodInner - along;
  if (parkFrontN && fabsf(offset - parkFrontOffset) > 14.0f) parkFrontN = 0;
  parkFrontOffset = parkFrontN ? 0.5f * (parkFrontOffset + offset) : offset;
  ++parkFrontN;
  parkFrontAlong = along;
  parkFrontMs = now;
}

static void parkPlFusionFrente() {
  if (parkFrontN < 3 || millis() - parkFrontMs > 250) return;
  const float sign = parkDirecto ? 1.0f : -1.0f;
  float w, h;
  parkPlanPose(w, h);
  const float innovation = sign * alongSalidaMm() + parkFrontOffset - w;
  if (fabsf(innovation) < 8.0f || fabsf(innovation) > 32.0f) return;
  // Prior de ~6 mm RMS. El frontal mas el mapa se ponderan a ~20 mm.
  parkDetAlong -= sign * 0.08f * innovation;
  Serial.print("PARK ref frente dw="); Serial.println(innovation, 1);
}

static float parkPlHitMin, parkPlHitMax, parkPlSampleAlong;
static unsigned long parkPlSampleMs;
static int parkPlHits;
static void parkPlMideMadera() {
  if (parkFase == 0 && parkBaseN < PARK_BASE_N) {
    parkPlHits = 0;
    parkPlSampleMs = 0;
    parkPlSampleAlong = NAN;
  }
  float th = parkThCarril();
  if (!isfinite(th) || fabsf(th) > 15.0f || !isfinite(rutaPka)) return;
  const int side = parkParedEsIzquierda ? 0 : 1;
  const float along = alongSalidaMm() * (parkDirecto ? 1.0f : -1.0f);
  const float range = tofMm[side];
  if (range < 20.0f || range > 175.0f) return;
#if !defined(FOX_SIL)
  if (tofUltimoMs[side] == parkPlSampleMs) return;
  parkPlSampleMs = tofUltimoMs[side];
#endif
  if (isfinite(parkPlSampleAlong) && fabsf(along - parkPlSampleAlong) < 3.0f) return;
  const float yaw = th * DEG_TO_RAD;
  const float hit = along + 110.6f * cosf(yaw) + (35.2f + range) * sinf(yaw);
  const float prior = parkDirecto ? rutaPka - 10.0f : -rutaPka + 294.0f;
  if (fabsf(hit - prior) > 105.0f) return;
  if (!parkPlHits || hit > parkPlHitMax + 55.0f) {
    parkPlHits = 0;
    parkPlHitMin = parkPlHitMax = hit;
  }
  parkPlHitMin = min(parkPlHitMin, hit);
  parkPlHitMax = max(parkPlHitMax, hit);
  ++parkPlHits;
  parkPlSampleAlong = along;
}

static void parkPlAnclaMadera() {
  if (parkPlHits < 2 || parkPlHitMax - parkPlHitMin > 75.0f) return;
  float w, h;
  parkPlanPose(w, h);
  const float along = alongSalidaMm() * (parkDirecto ? 1.0f : -1.0f);
  const float measuredW = along - 0.5f * (parkPlHitMin + parkPlHitMax) + 274.0f;
  const float delta = measuredW - w;
  if (fabsf(delta) < 12.0f || fabsf(delta) > 95.0f) return;
  parkDetAlong -= (parkDirecto ? 1.0f : -1.0f) * delta;
  Serial.print("PARK ancla ToF lateral delta=");
  Serial.println(delta, 1);
}

PARK_AJ bool PARK_PL_ZZ_ANCLA_TB = true;   // tramo adelante del zigzag: ancla el along con el ToF trasero
static void parkPlZzReancla(float th) {
  // orillas418: tras la entrada la cola quedo a ~0-14 mm de la madera de atras (tB 42-57 a 25-36 grados) y la pose
  // creia la nariz pegada a la de enfrente: 4 tramos adelante de 10-16 mm, las reversas sin moverse, legs agotados a 20 grados.
  if (PARK_PL_ZZ_ANCLA_TB && parkPlanDir > 0 && tofMm[2] > 0 && tofMm[2] < 150 && fabsf(th) <= PARK_PL_TOF_TH_MAX) {
    float w, h;
    parkPlanPose(w, h);
    const float a = fabsf(th) * DEG_TO_RAD;
    const float gap = tofMm[2] * cosf(a) - 2.2f - 63.0f * sinf(a);          // esquina de la cola a la madera de atras (como parkColaEsqMm)
    const float measuredW = gap + 21.8f * cosf(a) + 62.5f * sinf(a);       // eje trasero (huella de parkPlanHolgura)
    const float delta = measuredW - w;
    if (fabsf(delta) >= 8.0f && fabsf(delta) <= 60.0f) {
      if (PARK_GEOM_ANCLA_LOCAL && parkGeomModo && parkDirecto && parkGeomAnclaSec >= 0) parkGeomAnclaW += delta;   // GEOM: la pose sale del origen local (parkPlanPose)
      else parkDetAlong -= (parkDirecto ? 1.0f : -1.0f) * delta;
      Serial.print("PARK zz ancla ToF trasero delta="); Serial.println(delta, 1);
    }
  }
  if (!PARK_PL_ZZ_ANCLA) return;
  parkDetHPose = parkHPoseMm();
  const int side = parkParedEsIzquierda ? 0 : 1;
  const float range = tofMm[side];
  if (range < 25.0f || range > 160.0f || fabsf(th) > 22.0f) return;
  float w, h;
  parkPlanPose(w, h);
  const float yaw = th * DEG_TO_RAD;
  const float along = alongSalidaMm() * (parkDirecto ? 1.0f : -1.0f);
  const float hit = along + 110.6f * cosf(yaw) + (35.2f + range) * sinf(yaw);
  const float measuredW = along - hit + 274.0f;
  const float delta = measuredW - w;
  if (fabsf(delta) < 8.0f || fabsf(delta) > 55.0f) return;
  parkDetAlong -= (parkDirecto ? 1.0f : -1.0f) * delta;
  Serial.print("PARK zz ancla delta="); Serial.println(delta, 1);
}
#endif

// Termina el ajuste si la huella barrida hasta detenerse cabe en el cajon.
PARK_AJ bool PARK_PL_CIERRE_HUELLA = true;
PARK_AJ bool PARK_PL_ARCO_CALIBRADO = true;
// Radio efectivo del contravolante en reversa, incluido el transitorio del servo.
PARK_AJ float PARK_PL_RI_INT_MM = 200.0f;   // 11-28: radio INT efectivo real con el retraso del volante (~190-220 mm, 98 corridas)
PARK_AJ int PARK_PL_RECTA_TB_MM = 105;   // fondo mínimo (ToF trasero crudo, mm) al terminar la recta; 0 = apagado (2026-11-25 orillas254)
PARK_AJ float PARK_PL_ARCO_H_MM = 112.0f;
PARK_AJ float PARK_PL_ARCO_W_MM = 48.0f;
PARK_AJ float PARK_PL_T1_ANT_S = 0.20f;   // anticipo del paso a recto (s x grados/s del BNO)
PARK_AJ bool PARK_PL_ZZ_REAR_GUARD = true; // corte de huella solo si el ToF trasero no ve la madera
PARK_AJ bool PARK_PL_ZZ_FRONT_GUARD = true; // proyecta la esquina de la nariz aunque el ToF mida otra cara
PARK_AJ float PARK_PL_T1_MAX = 32.0f;   // tope del T1 (grados). Reales 391/395/409/413 (3.5-3.9 s): EXT hasta 23-30 y el INT tuvo 66-90 mm; 417-428 (7-11 s): T1 34-54, el INT topaba fondo a 23-46 mm y seguian 6-8 tramos de zigzag

static bool parkPlHuellaDentro(float w, float h, float th, float avance) {
  if (fabsf(th) > PARK_PL_TOK) return false;
  const float c = cosf(th * DEG_TO_RAD), s = sinf(th * DEG_TO_RAD);
  // Envolvente del chasis. Deja margen para el error residual del ancla y el giro al soltar.
  for (float a : {-34.0f, 155.0f}) {
    for (float b : {-65.0f, 65.0f}) {
      const float x = w + a * c - b * s, y = h + a * s + b * c;
      if (min(x, x + avance * c) < 18.0f || max(x, x + avance * c) > 246.0f
          || min(y, y + avance * s) < 15.0f || max(y, y + avance * s) > 185.0f)
        return false;
    }
  }
  return true;
}

static float parkPtSeg(float px, float py, float ax, float ay, float bx, float by) {
  float dx = bx - ax, dy = by - ay, t = ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy);
  t = constrain(t, 0.0f, 1.0f);
  float cx = ax + t * dx - px, cy = ay + t * dy - py;
  return sqrtf(cx * cx + cy * cy);
}
// Holgura minima (mm) de la huella del carro a las dos maderas (negativa = dentro) para el eje trasero en (w, h, th).
float parkPlanHolgura(float w, float h, float thDeg, bool soloFrente = false) {
  float c = cosf(thDeg * 0.0174533f), s = sinf(thDeg * 0.0174533f);
  const float A[4] = {154.2f, 154.2f, -21.8f, -21.8f}, B[4] = {62.5f, -62.5f, -62.5f, 62.5f};
  float px[4], py[4];
  for (int k = 0; k < 4; k++) { px[k] = w + A[k] * c - B[k] * s; py[k] = h + A[k] * s + B[k] * c; }
  const float R[2][2] = {{-20.0f, 0.0f}, {264.0f, 284.0f}};   // [w0, w1] de cada madera, h de 0 a 200
  float best = 1e9f;
  for (int r = soloFrente ? 1 : 0; r < 2; r++) {
    for (int k = 0; k < 4; k++) {   // esquinas del carro a la madera
      float dx = max(max(R[r][0] - px[k], px[k] - R[r][1]), 0.0f), dy = max(py[k] - 200.0f, 0.0f);
      float d = sqrtf(dx * dx + dy * dy);
      if (dx == 0.0f && dy == 0.0f) d = -1.0f;
      best = min(best, d);
    }
    for (int t = 0; t < 2; t++) {   // puntas de la madera a los lados del carro
      float tx = R[r][t], ty = 200.0f;
      for (int k = 0; k < 4; k++) best = min(best, parkPtSeg(tx, ty, px[k], py[k], px[(k + 1) % 4], py[(k + 1) % 4]));
    }
  }
  return best;
}

// Marco de entrada por el borde de la madera visto en reversa (GEOM CW).
static bool parkGeomCwEntrada() {
  return PARK_G_GEOM_CW_PLAN && PARK_GEOM_ANCLA_LOCAL && parkGeomModo
      && parkDirecto && !direccionIzquierda && parkGeomAnclaSec >= 0
      && PARK_PL_RECTA && PARK_PL_WF > 0.0f;
}

static constexpr float PARK_GEOM_CW_RADIO_MM = 160.0f;
static constexpr float PARK_GEOM_CW_ANG_DEG = 58.0f;
static constexpr float PARK_GEOM_CW_W_MM = 43.0f;   // objetivo longitudinal al salir del arco INT
static constexpr float PARK_GEOM_CW_H_MM = 110.0f;  // reserva recorrido lateral para enderezar en el zigzag
static constexpr float PARK_GEOM_CW_COAST_MM = 25.0f;

// Retroceso longitudinal de EXT, recta e INT, hasta el corte de T2.
static float parkGeomCwRetroceso(float h, float t0, float t) {
  const float r = PARK_GEOM_CW_RADIO_MM;
  const float t2 = PARK_PL_T2 * DEG_TO_RAD;
  const float rectaH = h - PARK_GEOM_CW_H_MM - r * (cosf(t0) + cosf(t2) - 2.0f * cosf(t));
  return r * (2.0f * sinf(t) - sinf(t0) - sinf(t2)) + max(rectaH, 0.0f) / tanf(t);
}

static float parkGeomCwMaxT1(float h, float t0, float lo) {
  const float t2 = PARK_PL_T2 * DEG_TO_RAD;
  const float cosMax = (cosf(t0) + cosf(t2) - (h - PARK_GEOM_CW_H_MM) / PARK_GEOM_CW_RADIO_MM) * 0.5f;
  return acosf(constrain(cosMax, cosf(80.0f * DEG_TO_RAD), cosf(lo)));
}

// Angulo th1 del plan RECTA: arco EXT (radio RI) hasta th1, recta, arco INT de vuelta a 0; desde (w0,h0) llega a (wf,hf).
float parkPlanT1Solve(float w0, float h0, float th0Deg, float wf, float hf, float rExt, float rInt) {
  float dW = w0 - wf, dH = h0 - hf, t0 = th0Deg * DEG_TO_RAD, th = 1.05f;
  for (int k = 0; k < 12; k++)
    th = atan2f(dH - rExt * (cosf(t0) - cosf(th)) - rInt * (1.0f - cosf(th)), dW - rExt * (sinf(th) - sinf(t0)) - rInt * sinf(th));
  return constrain(th * RAD_TO_DEG, 25.0f, 80.0f);
}

// Servo para un ángulo de rueda (+ = derecha), sin wallPanic. Acota a ±RUEDA_TOPE_DEG
// (R 134 mm) y usa la ganancia de cada lado.
int rutaServo(float ruedaDeg) {
  // Tabla medida 2026-10-24 (twin/params.py table_right/left, arcos PWM 150): grados de rueda -> unidades
  // de servo desde el centro (la lineal de 0.552/0.588 se queda corta 15 % a la derecha en curvas suaves).
  // 2026-10-27: tope 53° parejo (usuario), igual que twin/params.py.
  static const float DER_W[] = {0.0f, 8.7f, 18.2f, 53.0f};
  static const float DER_U[] = {0.0f, 13.5f, 28.5f, 72.5f};
  static const float IZQ_W[] = {0.0f, 7.6f, 15.6f, 53.0f};
  static const float IZQ_U[] = {0.0f, 13.5f, 28.5f, 71.5f};
  ruedaDeg = constrain(ruedaDeg, -RUEDA_TOPE_DEG, RUEDA_TOPE_DEG);
  bool der = ruedaDeg >= 0.0f;
  const float *W = der ? DER_W : IZQ_W, *U = der ? DER_U : IZQ_U;
  int n = 4;
  float w = fabsf(ruedaDeg), u = U[n - 1];
  for (int i = 1; i < n; i++) {
    if (w <= W[i]) { u = U[i - 1] + (U[i] - U[i - 1]) * (w - W[i - 1]) / (W[i] - W[i - 1]); break; }
  }
  return constrain((int)lroundf(RUTA_CENTRO_SERVO + (der ? -u : u)), SERVO_MIN_DEG, SERVO_MAX_DEG);
}

// Error de seguimiento del ESP (mm, distancia de su pose a la ruta cerca de rutaI) y deteccion de subviraje.
static float rutaCteMm(float x, float y) {
  float best = 1e18f;
  for (int o = -1; o <= 0; o++) {
    int a = ((rutaI + o) % rutaN + rutaN) % rutaN, b = (a + 1) % rutaN;
    float sx = rutaX[b] - rutaX[a], sy = rutaY[b] - rutaY[a], sl = sx * sx + sy * sy;
    float u = sl > 1.0f ? constrain(((x - rutaX[a]) * sx + (y - rutaY[a]) * sy) / sl, 0.0f, 1.0f) : 0.0f;
    float dx = rutaX[a] + u * sx - x, dy = rutaY[a] + u * sy - y;
    best = min(best, dx * dx + dy * dy);
  }
  return sqrtf(best);
}
// cte con signo (mm, + = carro a la IZQUIERDA de la ruta), lado según el tramo en rutaI.
static float rutaCteSigno(float x, float y) {
  const int a = ((rutaI % rutaN) + rutaN) % rutaN, b = (a + 1) % rutaN;
  const float cr = (rutaX[b] - rutaX[a]) * (y - rutaY[a]) - (rutaY[b] - rutaY[a]) * (x - rutaX[a]);
  return rutaCteMm(x, y) * (cr >= 0.0f ? 1.0f : -1.0f);
}
float rutaSubWheelDeg = 0.0f;   // ultimo volante pedido (lo escribe el caller antes del motor)
void rutaSubvirajeActualiza(float x, float y) {
  static unsigned long tRef = 0, tHold = 0;
  static float cteRef = 0.0f;
  unsigned long now = millis();
  float cte = rutaCteMm(x, y);
  if (now - tRef >= RUTA_SUB_VENT_MS) {
    bool crece = (cte - cteRef) > RUTA_SUB_RISE_MM;
    bool sat = fabsf(rutaSubWheelDeg) >= RUTA_SUB_SAT * RUEDA_TOPE_DEG;
    bool enLaps = turnsCompleted >= 1 && turnsCompleted < TURNS_PER_RACE && estado != INICIO;
    if (enLaps && sat && crece && cte > RUTA_SUB_CTE_MM) tHold = now + RUTA_SUB_HOLD_MS;
    cteRef = cte; tRef = now;
  }
  rutaSubCap = (now < tHold) ? RUTA_SUB_PWM : -1;

}

#if FOX_TOF
static void rutaAnclaParedSalida(float &x, float &y, float h) {
  static unsigned long muestreo = 0;
  static float anterior = 0.0f, ajuste = 0.0f;
  static int lecturas = 0;
  if (turnsCompleted != 0 || estado == INICIO || rutaSecSalida < 0) {
    lecturas = 0;
    ajuste = 0.0f;
    return;
  }
  // En la primera curva la pared que cierra la sección de salida es
  // perpendicular al carril de salida. Corrige solo su coordenada normal.
  const bool paredX = rutaSecSalida == 0 || rutaSecSalida == 2;
  const bool positivoCCW = rutaSecSalida == 1 || rutaSecSalida == 2;
  const float sentido = positivoCCW == direccionIzquierda ? 1.0f : -1.0f;
  const int lateral = direccionIzquierda ? 1 : 0;
  const float sh = sinf(h), ch = cosf(h);
  const float avance = sentido * (paredX ? sh : ch);
  const float cosInc = sentido * (lateral == 1 ? 1.0f : -1.0f) * (paredX ? ch : -sh);
  const float coord = sentido * (paredX ? x : y);
  const float origen = coord + 110.6f * avance + 35.2f * cosInc;
  const float rango = tofMm[lateral];
  const unsigned long ahora = millis();
  bool nuevaLectura = ahora - muestreo >= 24;
#if !defined(FOX_SIL)
  static unsigned long sensorMs = 0;
  const unsigned long lecturaMs = tofUltimoMs[lateral];
  if (ahora - lecturaMs > 70) {
    lecturas = 0;
    ajuste = 0.0f;
    return;
  }
  nuevaLectura = nuevaLectura && lecturaMs != sensorMs;
  if (nuevaLectura) sensorMs = lecturaMs;
#endif
  if (nuevaLectura) {
    muestreo = ahora;
    const float innov = 1500.0f - origen - rango * cosInc;
    // El rayo sale más allá del carril de señales, apunta a la pared
    // y necesita dos medidas coherentes antes de mover el control.
    if (origen > 1135.0f && avance > 0.2f && cosInc > 0.48f &&
        rango > 55.0f && rango < 540.0f && innov > 18.0f && innov < 140.0f) {
      lecturas = fabsf(innov - anterior) < 28.0f ? lecturas + 1 : 1;
      anterior = innov;
      if (lecturas >= 2) ajuste += (0.80f * (innov - 18.0f) - ajuste) * 0.65f;
    } else {
      lecturas = 0;
      ajuste *= 0.5f;
    }
  }
  (paredX ? x : y) += sentido * ajuste;
}
#endif

// Cambio de rumbo entre dos segmentos separados dos pasos de ruta.
static float rutaCurvatura(int a) {
  const int b = (a + 1) % rutaN, c = (a + 2) % rutaN, d = (a + 3) % rutaN;
  const float h1 = atan2f(rutaX[b] - rutaX[a], rutaY[b] - rutaY[a]);
  const float h2 = atan2f(rutaX[d] - rutaX[c], rutaY[d] - rutaY[c]);
  return fabsf(remainderf(h2 - h1, 2.0f * PI)) / (2.0f * rutaPaso);
}

// Lookahead adaptativo (RUTA_LOOK_ADAPT): largo a velocidad planeada alta, acotado por la curva más cerrada.
float rutaLookAdapt(float base) {
  float v = (rutaVel >= 0) ? vMando((float)rutaVel, 1) : fabsf(encVelMmS);
  if (LAZO_V_MAX_L1 > 0.0f && turnsCompleted < 4) v = min(v, LAZO_V_MAX_L1);
  float L = constrain(RUTA_LOOK_T_S * v, base, RUTA_LOOK_MAX_MM);
  const bool v23 = turnsCompleted >= 4 && turnsCompleted < TURNS_PER_RACE;
  const int n = (int)(RUTA_LOOK_CURV_WIN_MM / rutaPaso + 0.5f);
  float kMax = 0.0f;
  if (rutaN > 4) {
    int back = 0;
    if (v23 && RUTA_LOOK_CURV_BACK_MM > 0.0f)
      back = min(rutaN - 3, (int)(RUTA_LOOK_CURV_BACK_MM / rutaPaso + 0.5f));
    for (int o = -back; o + 3 <= n; o++)
      kMax = max(kMax, rutaCurvatura((rutaI + o + rutaN) % rutaN));
  }
  if (kMax > 1e-5f) L = min(L, max(base, RUTA_LOOK_R_K / kMax));

  if (v23 && RUTA_EXIT_HOLD_MM > 0.0f && rutaN > 4) {
    constexpr float kCerrada = 1.0f / 600.0f;
    constexpr float rampaMm = 150.0f;
    // Busca la muestra cerrada más reciente en la ruta activa, incluso tras un replan.
    // Su centro está a medio paso detrás de rutaI para la primera muestra.
    for (int pasos = 2; pasos < rutaN && (pasos - 1.5f) * rutaPaso < RUTA_EXIT_HOLD_MM + rampaMm; pasos++) {
      if (rutaCurvatura((rutaI - pasos + rutaN) % rutaN) <= kCerrada) continue;
      const float desdeCurva = (pasos - 1.5f) * rutaPaso;
      const float f = constrain((desdeCurva - RUTA_EXIT_HOLD_MM) / rampaMm, 0.0f, 1.0f);
      const float corto = min(L, RUTA_LOOKAHEAD_MM);
      L = corto + f * (L - corto);
      break;
    }
  }
  return L;
}

// ── Log de diagnóstico del volante en modo RUTA (2026-12-01, rama ruta-seguimiento) ──
// Solo registra, no cambia el manejo. Línea "RL" a la Pi (va al _tele.jsonl en "esp"):
//   RL,ms,modo,tc,x,y,h10,cte,look,i,pp10,isla10,refl10,rueda10,panic,srv,v,w10,tL,tR,perdidas
//   modo  : E = pure pursuit del ESP, P = rueda que mandó la Pi (ruta nueva subiendo)
//   x,y   : pose del tapete que usa el ESP (mm, eje trasero, ya con el ancla a la pared), h10 = rumbo°x10
//   cte   : error lateral con signo (mm, + = carro a la IZQUIERDA de la ruta), look = lookahead (mm)
//   pp10  : rueda del pure pursuit (°x10, + = derecha); isla10 / refl10: lo que suman el amortiguador de
//           isla y el reflejo ToF; rueda10 = rueda final; panic = wallPanic (unidades de servo); srv = servo escrito
//   v = encoder (mm/s), w10 = gyroRate (°/s x10), tL/tR = ToF laterales (mm)
const bool RUTA_LOG_DIAG = true;
const unsigned long RUTA_LOG_MS = 40;   // 25 Hz (~2 kB/s en el UART)
struct RutaDbg { float x, y, h, pp, isla, refl; int look; };
RutaDbg rutaDbg = {0, 0, 0, 0, 0, 0, 0};
unsigned long rutaLogPerd = 0;
void rutaLogDiag(char modo, float rueda, float panic, int servo) {
  if (!RUTA_LOG_DIAG || rutaN < 2) return;
  static unsigned long last = 0;
  const unsigned long now = millis();
  if (now - last < RUTA_LOG_MS) return;
  last = now;
  float cte = 0.0f;
  if (modo == 'E') cte = rutaCteSigno(rutaDbg.x, rutaDbg.y);
  char b[200];
  const int n = snprintf(b, sizeof(b), "RL,%lu,%c,%d,%ld,%ld,%ld,%ld,%d,%d,%ld,%ld,%ld,%ld,%d,%d,%d,%ld,%d,%d,%lu,%d,%ld\n",
    now, modo, turnsCompleted, lroundf(rutaDbg.x), lroundf(rutaDbg.y), lroundf(rutaDbg.h * 10.0f), lroundf(cte),
    rutaDbg.look, rutaI, lroundf(rutaDbg.pp * 10.0f), lroundf(rutaDbg.isla * 10.0f), lroundf(rutaDbg.refl * 10.0f),
    lroundf(rueda * 10.0f), (int)panic, servo, (int)lroundf(encVelMmS), lroundf(gyroRate * 10.0f),
    tofMm[0], tofMm[1], rutaLogPerd, piEsquiveTarde ? 1 : 0, lroundf(rutaTardeAntes * 10.0f));
#if !defined(FOX_SIL)   // el shim SIL del gemelo no tiene Serial2.write/availableForWrite
  if (n > 0 && n < (int)sizeof(b) && Serial2.availableForWrite() > n) Serial2.write((const uint8_t *)b, n); else rutaLogPerd++;
#endif
}

// Pure pursuit sobre la ruta (modo RUTA) con la pose del eje trasero.
// Devuelve false si no aplica. ruedaDeg: + = derecha.
// Cambio de quién gira (P = rueda de la Pi con la ruta nueva subiendo, E = pure pursuit del ESP). orillas723-728
// (log RL): 14-16 cambios por corrida y cada uno saltaba el servo 60-80 unidades de golpe (728 t=4.4: 62->122,
// t=6.9: 83->17). Al cambiar de modo, la diferencia de rueda se reparte linealmente en RUTA_MODO_MEZCLA_MS.
const unsigned long RUTA_MODO_MEZCLA_MS = 60;    // 0 = salto directo. 150 en 738 sostuvo +12° a la derecha 80 ms cuando el ESP ya pedía -22° y pegó en la pared N
float rutaEsquiveTarde(float rueda) {
  rutaTardeAntes = rueda;
  if (!piEsquiveTarde || RUTA_TARDE_GANANCIA <= 1.0f) return rueda;
  return constrain(rueda * RUTA_TARDE_GANANCIA, -RUEDA_TOPE_DEG, RUEDA_TOPE_DEG);
}

float rutaMezclaModo(char modo, float rueda) {
  static char modoAnt = 0;
  static float salidaAnt = 0.0f, offset = 0.0f;
  static unsigned long tAnt = 0, t0 = 0;
  const unsigned long ahora = millis();
  if (RUTA_MODO_MEZCLA_MS == 0) return rueda;
  if (modoAnt != 0 && modo != modoAnt && ahora - tAnt < 200) {   // cambio en marcha (no al reanudar la ruta)
    offset = salidaAnt - rueda;
    t0 = ahora;
  }
  const unsigned long dt = ahora - t0;
  const float k = dt < RUTA_MODO_MEZCLA_MS ? 1.0f - (float)dt / RUTA_MODO_MEZCLA_MS : 0.0f;
  const float out = rueda + offset * k;
  modoAnt = modo; salidaAnt = out; tAnt = ahora;
  return out;
}

// Pose del eje trasero para seguir la ruta (tapete, rumbo en rad): transformación suavizada, ancla de pared a la
// salida y predicción del retraso de la rueda (RUTA_LAG_S). x0,y0 = antes de la predicción. La usan rutaSteer (E) y
// rutaSteerPuntos (P), así las dos siguen con la misma pose y el mismo filtro al cambiar de modo.
void rutaPoseSeguir(float &x, float &y, float &h, float &x0, float &y0) {
  rutaPoseTapete(x, y);
  h = (rutaTh - anguloTotal) * DEG_TO_RAD;
  if (RUTA_TF_SUAVE_S > 0.0f) {
    // Transformación suavizada (ver RUTA_TF_SUAVE_S): misma fórmula que rutaPoseTapete.
    static bool tfIni = false;
    static float sTx = 0.0f, sTy = 0.0f, sTh = 0.0f;
    static unsigned long tfMs = 0;
    unsigned long nowMs = millis();
    float dth = rutaTh - sTh;
    while (dth > 180.0f) dth -= 360.0f;
    while (dth < -180.0f) dth += 360.0f;
    float sx, sy;
    {
      float th = sTh * DEG_TO_RAD;
      sx = sTx + poseXf * sinf(th) - poseYf * cosf(th);
      sy = sTy + poseXf * cosf(th) + poseYf * sinf(th);
    }
    if (!tfIni || hypotf(x - sx, y - sy) > RUTA_TF_SALTO_MM) {
      sTx = rutaTx; sTy = rutaTy; sTh = rutaTh; tfIni = true;
    } else {
      float dt = (nowMs - tfMs) / 1000.0f;
      float a = (dt > 0.0f && dt < 0.5f) ? 1.0f - expf(-dt / RUTA_TF_SUAVE_S) : 1.0f;
      sTx += (rutaTx - sTx) * a;
      sTy += (rutaTy - sTy) * a;
      sTh += dth * a;
    }
    tfMs = nowMs;
    float th = sTh * DEG_TO_RAD;
    x = sTx + poseXf * sinf(th) - poseYf * cosf(th);
    y = sTy + poseXf * cosf(th) + poseYf * sinf(th);
    h = (sTh - anguloTotal) * DEG_TO_RAD;
  }
#if FOX_TOF
  if (RUTA_SALIDA_ANCLA_PARED) rutaAnclaParedSalida(x, y, h);
#endif
  x0 = x; y0 = y;
  rutaDbg.x = x; rutaDbg.y = y; rutaDbg.h = h * RAD_TO_DEG;   // log RL: pose antes de la predicción del retraso
  if (RUTA_LAG_S > 0.0f) {
    // La rueda tarda RUTA_LAG_S en seguir al servo (medido 0.10 s): se apunta desde la pose donde el
    // carro estará cuando el comando haga efecto (velocidad y giro filtrados, arco a rumbo medio).
    static unsigned long tPrev = 0;
    static float odomPrev = 0.0f, yawPrev = 0.0f, vF = 0.0f, wF = 0.0f;
    unsigned long nowMs = millis();
    float dtS = (nowMs - tPrev) / 1000.0f;
    if (tPrev != 0 && dtS > 0.002f && dtS < 0.2f) {
      vF += ((odomMmF - odomPrev) / dtS - vF) * 0.3f;
      wF += ((anguloTotal - yawPrev) / dtS - wF) * 0.3f;
    }
    tPrev = nowMs; odomPrev = odomMmF; yawPrev = anguloTotal;
    float hm = h - 0.5f * wF * DEG_TO_RAD * RUTA_LAG_S;
    x += vF * RUTA_LAG_S * sinf(hm);
    y += vF * RUTA_LAG_S * cosf(hm);
    h -= wF * DEG_TO_RAD * RUTA_LAG_S;
  }
}

// Modo 'Q' (ps=1 con pq=): pure pursuit del ESP hacia los puntos de la ruta nueva que manda la Pi. Objetivo = el punto de
// la polilínea a rutaLookMm (el último lookahead del modo E) de la pose predicha, adelante del carro.
bool rutaSteerPuntos(float &ruedaDeg) {
  if (piPqN < 2 || !rutaTfOk) return false;
  float x, y, h, x0, y0;
  rutaPoseSeguir(x, y, h, x0, y0);
  const float sh = sinf(h), ch = cosf(h);
  const float L = rutaLookMm > 0.0f ? rutaLookMm : RUTA_LOOKAHEAD_MM;
  float tx = piPqX[piPqN - 1], ty = piPqY[piPqN - 1];
  for (int k = 1; k < piPqN; k++) {
    const float d1 = hypotf(piPqX[k] - x, piPqY[k] - y);
    if (d1 < L || (piPqX[k] - x) * sh + (piPqY[k] - y) * ch <= 0.0f) continue;
    // Entre el punto anterior y este, el que queda a L (bisección sobre el segmento).
    float lo = 0.0f, hi = 1.0f;
    const float ax = piPqX[k - 1], ay = piPqY[k - 1], bx = piPqX[k] - ax, by = piPqY[k] - ay;
    if (hypotf(ax - x, ay - y) < L) {
      for (int it = 0; it < 12; it++) {
        const float m = 0.5f * (lo + hi);
        if (hypotf(ax + bx * m - x, ay + by * m - y) < L) lo = m; else hi = m;
      }
    } else {
      hi = 0.0f;
    }
    tx = ax + bx * hi; ty = ay + by * hi;
    break;
  }
  const float dx = tx - x, dy = ty - y;
  const float fwd = dx * sh + dy * ch, right = dx * ch - dy * sh;
  float ld2 = fwd * fwd + right * right;
  if (ld2 < 1.0f) ld2 = 1.0f;
  ruedaDeg = atanf(RUTA_BATALLA_MM * 2.0f * right / ld2) * RAD_TO_DEG;
  rutaDbg.pp = ruedaDeg; rutaDbg.look = (int)lroundf(L); rutaDbg.isla = 0.0f; rutaDbg.refl = 0.0f;
  return true;
}

bool rutaSteer(float &ruedaDeg) {
  if (!piRuta || rutaN < 10 || !rutaTfOk) return false;
  float x, y, h, x0, y0;
  rutaPoseSeguir(x, y, h, x0, y0);
  float sh = sinf(h), ch = cosf(h);
  if (rutaI < 0 || rutaI >= rutaN) {
    // Primera vez: el punto más cercano que va para donde mira el carro.
    float best = 1e18f;
    for (int i = 0; i < rutaN; i++) {
      int k = (i + 1) % rutaN;
      float tx = rutaX[k] - rutaX[i], ty = rutaY[k] - rutaY[i];
      if (tx * sh + ty * ch < 0.3f * rutaPaso) continue;      // más de ~70° de diferencia
      float dx = rutaX[i] - x, dy = rutaY[i] - y;
      float d2 = dx * dx + dy * dy;
      if (d2 < best) { best = d2; rutaI = i; }
    }
    if (rutaI < 0) return false;
  } else {
    // Después: ventana hacia adelante, sin saltos hacia atrás.
    int besti = rutaI;
    float best = 1e18f;
    for (int o = -5; o < 60; o++) {
      int i = ((rutaI + o) % rutaN + rutaN) % rutaN;
      float dx = rutaX[i] - x, dy = rutaY[i] - y;
      float d2 = dx * dx + dy * dy;
      if (d2 < best) { best = d2; besti = i; }
    }
    rutaI = besti;
  }
  if (RUTA_SUB_CTE_MM > 0.0f) rutaSubvirajeActualiza(x0, y0);
  float lookMm = (RUTA_LOOKAHEAD_L23_MM > 0.0f && turnsCompleted >= 4 && turnsCompleted < TURNS_PER_RACE) ? RUTA_LOOKAHEAD_L23_MM : RUTA_LOOKAHEAD_MM;
  if (RUTA_LOOKAHEAD_L1_MM > 0.0f && turnsCompleted < 4 && estado != INICIO) lookMm = RUTA_LOOKAHEAD_L1_MM;
  if (RUTA_LOOK_ADAPT && estado != INICIO && turnsCompleted >= RUTA_LOOK_ADAPT_TC) lookMm = rutaLookAdapt(lookMm);
  {   // orillas574: W/T2 rojo confirmado a 500 mm saliendo de S->W; al pasar a tc=4 el L 340 dejo el volante a la mitad
      // con el carro 150 mm fuera de la ruta y se lo llevo. Lejos de la ruta, el lookahead corto (histeresis 60/30 mm).
      // orillas723-725 (log RL): el brinco 340<->200 pasaba 16-36 veces por corrida y cada uno movía la rueda ~8°
      // (vs ~3° normal); en 723 coincidió con una corrección de pose a media esquina y mandó +34° a la pared.
      // Ahora es una rampa: L23 completo hasta 0.5*MAX de cte, el corto desde 1.5*MAX, lineal en medio.
      // orillas842: el adaptativo iba DESPUÉS de esta rampa y volvía a alargar L (232->340 mm) con el carro a cte 70-86
      // pasando el rojo W/T2 (tc=4, todavía la recta del cajón de la vuelta 1); el PP apuntó al regreso a la pared por
      // el verde W/T1 y metió el volante hacia la lata. Ahora la rampa va después del adaptativo y acota cualquier L.
    if (lookMm > RUTA_LOOKAHEAD_MM && RUTA_L23_CTE_MAX_MM > 0.0f) {
      const float cte = rutaCteMm(x, y);
      const float f = constrain((cte - 0.5f * RUTA_L23_CTE_MAX_MM) / RUTA_L23_CTE_MAX_MM, 0.0f, 1.0f);
      lookMm -= f * (lookMm - RUTA_LOOKAHEAD_MM);
    }
  }
  rutaLookMm = lookMm;
  int j = (rutaI + (int)(lookMm / rutaPaso + 0.5f)) % rutaN;
  float dx = rutaX[j] - x, dy = rutaY[j] - y;
  float fwd = dx * sh + dy * ch;
  float right = dx * ch - dy * sh;
  float ld2 = fwd * fwd + right * right;
  if (ld2 < 1.0f) ld2 = 1.0f;
  ruedaDeg = atanf(RUTA_BATALLA_MM * 2.0f * right / ld2) * RAD_TO_DEG;
  if (RUTA_AMORT_K > 0.0f) {
    // Giro medido (rumbo del tapete = rutaTh - anguloTotal: + = derecha), filtrado ~50 ms.
    static unsigned long amMs = 0;
    static float amYaw = 0.0f, amW = 0.0f;
    unsigned long nowMs = millis();
    float dtS = (nowMs - amMs) / 1000.0f;
    if (amMs != 0 && dtS > 0.002f && dtS < 0.2f) {
      float w = -(anguloTotal - amYaw) / dtS;                 // °/s, + = derecha
      amW += (w - amW) * (1.0f - expf(-dtS / 0.05f));
    } else if (amMs == 0 || dtS >= 0.2f) {
      amW = 0.0f;
    }
    amMs = nowMs; amYaw = anguloTotal;
    float v = fabsf(encVelMmS);
    if (v > RUTA_AMORT_V_MIN && estado != INICIO && estado != ESTACIONANDO) {
      int a = rutaI, b = (rutaI + 1) % rutaN, c = (j + rutaN - 1) % rutaN;
      float h1 = atan2f(rutaX[b] - rutaX[a], rutaY[b] - rutaY[a]);
      float h2 = atan2f(rutaX[j] - rutaX[c], rutaY[j] - rutaY[c]);
      float kRuta = remainderf(h2 - h1, 2.0f * PI) / max(lookMm, rutaPaso);   // 1/mm, + = derecha
      float ruedaRuta = atanf(RUTA_BATALLA_MM * kRuta) * RAD_TO_DEG;
      float ruedaReal = atanf(RUTA_BATALLA_MM * (amW * DEG_TO_RAD) / v) * RAD_TO_DEG;
      ruedaDeg -= constrain(RUTA_AMORT_K * (ruedaReal - ruedaRuta), -RUTA_AMORT_MAX_DEG, RUTA_AMORT_MAX_DEG);
    }
  }
  rutaDbg.pp = ruedaDeg; rutaDbg.look = (int)lroundf(lookMm); rutaDbg.isla = 0.0f; rutaDbg.refl = 0.0f;
#if FOX_TOF
  if (turnsCompleted > 0 && turnsCompleted < 4 && estado == SIGUIENDO) {
    // Al recuperar una recta, amortiguar el giro que ya acerca el carro a la isla.
    const int inside = tofMm[direccionIzquierda ? 0 : 1];
    const float spin = direccionIzquierda ? gyroRate : -gyroRate;
    const int ahead = (j + 1) % rutaN, next = (rutaI + 1) % rutaN;
    const float tx = rutaX[next] - rutaX[rutaI], ty = rutaY[next] - rutaY[rutaI];
    const float ux = rutaX[ahead] - rutaX[j], uy = rutaY[ahead] - rutaY[j];
    if (inside > 0 && inside < 400 && spin > 25.0f &&
        tx * ux + ty * uy > 0.94f * hypotf(tx, ty) * hypotf(ux, uy)) {
      const float damp = min((spin - 25.0f) * 0.12f, 9.0f);
      ruedaDeg += direccionIzquierda ? damp : -damp;
      rutaDbg.isla = direccionIzquierda ? damp : -damp;
    }
  }
  if (RUTA_REFLEJO_MM > 0.0f && estado != INICIO && estado != ESTACIONANDO && fabsf(encVelMmS) > 150.0f) {
    const int l = tofMm[0], r = tofMm[1];
    float c = 0.0f;
    if (l > 0 && l < RUTA_REFLEJO_MM) c += (RUTA_REFLEJO_MM - l) * RUTA_REFLEJO_K;   // algo a la izquierda: a la derecha (+)
    if (r > 0 && r < RUTA_REFLEJO_MM) c -= (RUTA_REFLEJO_MM - r) * RUTA_REFLEJO_K;
    rutaDbg.refl = constrain(c, -RUTA_REFLEJO_MAX_DEG, RUTA_REFLEJO_MAX_DEG);
    ruedaDeg += rutaDbg.refl;
  }
#endif
  rutaSubWheelDeg = constrain(ruedaDeg, -RUEDA_TOPE_DEG, RUEDA_TOPE_DEG);
  return true;
}

// RTB / RTP / RTE (ver modo RUTA arriba).
void parseRuta(const String &line) {
  if (line.startsWith("RTB,")) {
    int c1 = line.indexOf(',', 4);
    rutaCarga = constrain(line.substring(4, c1 < 0 ? line.length() : c1).toInt(), 0, RUTA_MAX);
    if (c1 >= 0) rutaPasoB = line.substring(c1 + 1).toFloat();
    if (rutaPasoB < 1.0f) rutaPasoB = 20.0f;
    rutaRecib = 0;
    return;
  }
  if (line.startsWith("RTP,")) {
    int p = 4;
    int c = line.indexOf(',', p);
    if (c < 0) return;
    int i = line.substring(p, c).toInt();
    p = c + 1;
    while (p < (int)line.length() && i < rutaCarga) {
      int c2 = line.indexOf(',', p);
      if (c2 < 0) break;
      int c3 = line.indexOf(',', c2 + 1);
      float x = line.substring(p, c2).toFloat();
      float y = line.substring(c2 + 1, c3 < 0 ? line.length() : c3).toFloat();
      rutaXb[i] = x;
      rutaYb[i] = y;
      i++;
      rutaRecib++;
      if (c3 < 0) break;
      p = c3 + 1;
    }
    return;
  }
  if (line.startsWith("RTE,")) {
    int n = line.substring(4).toInt();
    Serial.print("RTE n="); Serial.print(n); Serial.print(" carga="); Serial.print(rutaCarga);
    Serial.print(" recib="); Serial.println(rutaRecib);
    rutaUltRte = n;
    if (n == rutaCarga && rutaRecib == n && n >= 10) {
      // Doble buffer: hasta aquí el ESP siguió la ruta anterior completa.
      memcpy(rutaX, rutaXb, sizeof(float) * n);
      memcpy(rutaY, rutaYb, sizeof(float) * n);
      rutaPaso = rutaPasoB;
      rutaN = n;
      rutaI = -1;
    }
    return;
  }
}

#if !defined(FOX_SIL)
// El ACK se arma en RAM y sale con un solo write: eran ~150 write() al driver del UART (cada uno toma su lock).
// Mismos bytes: el formato lo hace el mismo Print del core. Si se llena, vacía y sigue.
struct AckBuf : public Print {
  uint8_t b[512];
  size_t n = 0;
  size_t write(uint8_t c) override { if (n == sizeof(b)) enviar(); b[n++] = c; return 1; }
  void enviar() { Serial2.write(b, n); n = 0; }
};
static AckBuf ackOut;
#else
#define ackOut Serial2   // el shim del SIL no tiene Print; los bytes son los mismos
#endif

#if FOX_TOF && !defined(FOX_SIL)
// ToF crudos y corregidos al Pi (dashboard / journal). Antes del botón y también ya TERMINADO.
void enviarPRE() {
  Serial2.print("PRE L="); Serial2.print(tofMm[0]);
  Serial2.print(" R=");    Serial2.print(tofMm[1]);
  Serial2.print(" B=");    Serial2.print(tofMm[2]);
  Serial2.print(" F=");    Serial2.print(tofMm[3]);
  Serial2.print(" h=");
  for (int i = 0; i < TOF_N; i++) { if (i) Serial2.print('/'); Serial2.print(tofEstado[i]); }
  Serial2.print(" i=");
  for (int i = 0; i < TOF_N; i++) Serial2.print(tofInitBoot[i] ? '1' : '0');
  Serial2.print(" r=");
  for (int i = 0; i < TOF_N; i++) { if (i) Serial2.print('/'); Serial2.print(tofReinicios[i]); }
  Serial2.print(" rst="); Serial2.print((int)esp_reset_reason());
  Serial2.print(" rl=");   // crudas (sin la tabla de calibración)
  for (int i = 0; i < TOF_N; i++) { if (i) Serial2.print('/'); Serial2.print(tofRaw[i]); }
  // Calidad (dashboard "Calidad de pared"): crudo con cualquier status, señal, luz de fondo, status, perfil.
  Serial2.print(" rx=");
  for (int i = 0; i < TOF_N; i++) { if (i) Serial2.print('/'); Serial2.print(tofRx[i]); }
  Serial2.print(" sq=");
  for (int i = 0; i < TOF_N; i++) { if (i) Serial2.print('/'); Serial2.print(tofSig[i]); }
  Serial2.print(" am=");
  for (int i = 0; i < TOF_N; i++) { if (i) Serial2.print('/'); Serial2.print(tofAmb[i]); }
  Serial2.print(" ts=");
  for (int i = 0; i < TOF_N; i++) { if (i) Serial2.print('/'); Serial2.print(tofSt[i]); }
  Serial2.print(" tp="); Serial2.print(tofPerfil);
#if FOX_ENCODER
  Serial2.print(" enc="); Serial2.print(leerEncoder());   // banco: escala del encoder empujando a mano
#endif
  // Qué firmware trae el ESP (el dashboard distingue open / obstáculos) y de cuándo es el build.
  Serial2.print(" git="); Serial2.print(FOX_GIT);              // commit del build (arduino-cli: -DFOX_GIT=...); "nogit" desde el IDE
  Serial2.print(" pf="); Serial2.print(PARK_TEST_FINAL ? 1 : 0);  // 1 = build de prueba del parking (FINAL), no de carrera
  Serial2.print(" fw=obs bld=");
  { const char* d = __DATE__; Serial2.print(d[0]); Serial2.print(d[1]); Serial2.print(d[2]);
    if (d[4] != ' ') Serial2.print(d[4]); Serial2.print(d[5]); Serial2.print('-');
    for (int i = 0; i < 5; i++) Serial2.print(__TIME__[i]); }
  Serial2.println();
}
#endif

void parsePiMessage(String &line) {   // por referencia: el único llamador (readPiSerial) ya no usa la línea después
  line.trim();

  // Calibración de ToF desde el dashboard: también tras TERMINADO (sin reiniciar el ESP), nunca rodando.
  if (line.startsWith("CAL")) {
    if (raceFinished || !marchaIniciada) tofCalComando(line);
    return;
  }

  if (line.startsWith("RT")) {
    parseRuta(line);
    return;
  }

  // ── Handshake ──────────────────────────────────────────────────────────────
  if (line.startsWith("READY")) {
    piReadyReceived = true;
    lastPiMsgMs     = millis();
    if (readyMs == 0) readyMs = millis();
    Serial2.println("ACK:READY");
    return;
  }

  // ── Protocolo V2 (Pure Pursuit) y V1 (obstáculo) ─────────────────────────
  // Formato: V2,obs=+0.350,turn=0,state=pp_follow,prio=0,mem=0,pp=1
  //      o:  V1,obs=+0.123,turn=0,state=avoid_red,prio=1,mem=18,pp=0
  //          (ambos se parsean igual — solo difiere el campo pp=)
  if (line.startsWith("V1,") || line.startsWith("V2,")) {
    const char *v;
    if (campoPi(line, "obs=", v))  obsBiasNorm = constrain(campoFloat(v), -1.0, 1.0);
    if (campoPi(line, "turn=", v)) { int t = campoInt(v); turnHint = (t > 0) ? 1 : (t < 0) ? -1 : 0; }
    if (campoPi(line, "prio=", v)) piPriority = (campoInt(v) != 0);
    if (campoPi(line, "mem=", v))  piMemoryFrames = max(0L, campoInt(v));

    // Marca del último frame CON obstáculo activo -> grace post-esquiva de
    // SIGUIENDO->CRUCERO (deja aterrizar el pulso `pasado`).
    if (piPriority || piMemoryFrames > 0) ultimoObstaculoMs = millis();

    // Campos que, si NO vienen (V1), valen false:
    //   pp     : la Pi está en Pure Pursuit (",pp=" con coma para no confundirlo)
    //   pasado : evento de UN frame, el robot ya atravesó físicamente el obstáculo
    //   intr   : el obstáculo se pasa por el mismo lado hacia el que gira la pista
    //            (corner_lines.py); sin dirección confirmada -> sigue bloqueando
    piPurePursuit  = campoPi(line, ",pp=", v)    && campoInt(v) != 0;
    piPasado       = campoPi(line, "pasado=", v) && campoInt(v) != 0;
    piInteriorPass = campoPi(line, "intr=", v)   && campoInt(v) != 0;

    // inicio — la Pi vio rosa MAYORITARIO al arrancar (está en el estacionamiento)
    // -> maniobra de salida (case INICIO). Debe venir ya en el PRIMER V2. SOLO se
    // setea a true (sticky); el one-shot de loop() lo consume una sola vez.
    if (campoPi(line, "inicio=", v)) {
      const long mode = campoInt(v);
      if (mode != 0) piInicioEstacionamiento = true;
      // 2 conserva el significado de 1 para el firmware anterior.
      rutaPfr = mode == 2;
    }
    // isal — lado de paso de la 1ª señal adelante del cajón (solo durante INICIO)
    if (campoPi(line, ",isal=", v) && campoInt(v) != 0) piSalida = campoInt(v);
    // isen — hay señal a <~1.3 m adelante de la salida: INICIO a INICIO_PWM_SENAL (sticky)
    if (campoPi(line, ",isen=", v) && campoInt(v) != 0) piSenalSalida = true;

    // park — etapa del cajón vista por la Pi en la recta final
    if (campoPi(line, "park=", v)) piPark = campoInt(v);
    if (campoPi(line, ",gr=", v))  piGr = campoInt(v);
    if (campoPi(line, ",gf=", v))  piGf = campoInt(v);
    piGv           = campoPi(line, ",gv=", v) && campoInt(v) != 0;
    piEsquina      = campoPi(line, ",es=", v)    && campoInt(v) != 0;
    // Modo RUTA: rt=1 y la transformación odometría -> tapete.
    piRuta         = campoPi(line, ",rt=", v) && campoInt(v) != 0;
    piSteerPi      = campoPi(line, ",ps=", v) && campoInt(v) != 0;
    if (campoPi(line, ",pw=", v)) piWheelDeg = campoFloat(v);
    piPqN = 0;
    if (piSteerPi && campoPi(line, ",pq=", v)) {
      const char *q = v;
      while (piPqN < PI_PQ_MAX) {
        char *e1; const float px = strtof(q, &e1);
        if (e1 == q || *e1 != ';') break;
        char *e2; const float py = strtof(e1 + 1, &e2);
        if (e2 == e1 + 1) break;
        piPqX[piPqN] = px; piPqY[piPqN] = py; piPqN++;
        if (*e2 != ';') break;
        q = e2 + 1;
      }
    }
    piEsquiveTarde = campoPi(line, ",ld=", v) && campoInt(v) != 0;
    rutaVel        = campoPi(line, ",rv=", v) ? (int)campoInt(v) : -1;
    if (campoPi(line, ",rtx=", v)) {
      rutaTx = campoFloat(v);
      if (campoPi(line, ",rty=", v)) rutaTy = campoFloat(v);
      if (campoPi(line, ",rth=", v)) rutaTh = campoFloat(v);
      rutaTfOk = true;
      if (rutaSecSalida < 0) rutaSecSalida = seccionTapete(rutaTx, rutaTy);   // odometría (0,0) = pose de salida
    }
    if (campoPi(line, ",pkr=", v)) rutaPkr = campoFloat(v);
    if (campoPi(line, ",pkl=", v)) { rutaPkl = campoFloat(v); rutaPklMs = millis(); }
    if (MOTOR_CURVE_LIVE && MOTOR_VBAT_ADC_PIN < 0 && campoPi(line, ",bv=", v))
      motorVbatSample(campoFloat(v) / 1000.0f, millis());
    if (campoPi(line, ",pka=", v)) {
      // Conserva la referencia del escaneo durante la maniobra de estacionamiento.
      const bool actualizarPka = estado != ESTACIONANDO || parkFase == 0;
      if (actualizarPka || !isfinite(rutaPka)) rutaPka = campoFloat(v) + PARK_PKA_OFS_MM;
      // pko viene de maderas observadas. Solo corrige un prior tardío con
      // una innovación plausible y antes de decidir la entrada al cajón.
      if (turnsCompleted >= TURNS_PER_RACE - 1 && actualizarPka
          && campoPi(line, ",pko=", v)) {
        const float observada = campoFloat(v);
        const float atraso = rutaPka - observada;
        // La Pi marca los ecos corroborados por separado de la referencia visual.
        const bool tofCorroborado = campoPi(line, ",pktof=", v) && campoInt(v) == 1;
        const float minAtraso = tofCorroborado ? 10.0f : 100.0f;
        if (atraso >= minAtraso && atraso <= 260.0f) rutaPka = observada;
      }
      if (campoPi(line, ",pge=", v)) rutaPge = campoInt(v) != 0;
      rutaPgn = campoPi(line, ",pgn=", v) ? campoFloat(v) : NAN;
    }
    if (campoPi(line, ",pgf=", v)) rutaPgf = campoFloat(v);
    if (campoPi(line, ",gsq=", v)) { const int q = campoInt(v); if (campoPi(line, ",gsv=", v) && q != parkGPiSeq) { parkGPiSeq = q; parkGPiCmd = campoInt(v); } }   // PARK_TEST_GUIADO por WiFi

    piFirstV2Received  = true;   // desde aquí el carro ya puede rodar
    lastPiMsgMs = millis();
    if (Serial2.available() > 0
        && (ACK_SALTA_VIEJOS == 2
            || (ACK_SALTA_VIEJOS == 1 && (estado == ESTACIONANDO || estado == ESTACIONANDO_PUNTA))
            || (PARK_ACK_SALTA_BYTES > 0 && Serial2.available() >= PARK_ACK_SALTA_BYTES
                && estado == ESTACIONANDO && parkFase >= 1 && parkFase <= 59)
            || (PARK_ACK_SALTA_BYTES > 0 && Serial2.available() >= PARK_ACK_SALTA_BYTES
                && estado == ESTACIONANDO_PUNTA && puntaFase >= 1))) {
      return;   // ver ACK_SALTA_VIEJOS / PARK_ACK_SALTA_BYTES
    }
    if (ACK_E_MIN_MS > 0 && (estado == ESTACIONANDO || estado == ESTACIONANDO_PUNTA)) {
      if (millis() - ackEUltimoMs < (unsigned long)ACK_E_MIN_MS) return;   // ver ACK_E_MIN_MS
      ackEUltimoMs = millis();
    }
    // Regresamos el heading integrado del gyro para que la Pi pueda mantener
    // su mapa rodante de obstáculos alineado al doblar (obstacle_memory.py).
    ackOut.print("ACK:V2,ang=");
    ackOut.print(anguloGyro, 2);
    ackOut.print(",est=");
    // MANIOBRA -> "G" (la Pi hace su manejo de giro: borra memoria, resetea
    // line_tracker). CRUCERO -> "C" (la Pi lo trata igual que "S"; solo sirve
    // para verlo en el journalctl). RECUPERANDO -> "R". SIGUIENDO -> "S".
    // INICIO -> "I" (la Pi debe quedarse en stand-down).
    // ESTACIONANDO -> "E" (la Pi queda en stand-down mientras el ESP ejecuta la reversa).
    // TERMINANDO -> "T".
    ackOut.print(estado == INICIO ? "I"
                  : (estado == GIRANDO || estado == MANIOBRA || estado == GIRO_RAPIDO) ? "G"
                  : (estado == RECUPERANDO ? "R"
                     : (estado == CRUCERO ? "C"
                        : ((estado == ESTACIONANDO || estado == ESTACIONANDO_PUNTA) ? "E"
                           : (estado == TERMINANDO ? "T" : "S")))));
    // Dirección de giro de la pista: '?' hasta el 1er GIRANDO, luego L/R
    // (direccionIzquierda se fija ahí con distL>distR). La Pi la usa para el
    // manejo de conos exteriores de esquina — fiable de la esquina 2 en
    // adelante (la 1 la sigue estimando por visión). primerGiro arranca en
    // false cada corrida porque el ESP se resetea entre runs.
    ackOut.print(",dir=");
    ackOut.print(!primerGiro ? "?" : (direccionIzquierda ? "L" : "R"));
    // ── DEBUG: estado interno del ESP para verlo en el journalctl de la Pi ──
    // (la Pi loguea el ACK crudo; sus parsers ignoran campos que no conocen).
    //   fase  : maniobraFase  (-1 sin init, 0 frenar-antes, 1 pivote, 2 frenar-desp, 3 frenar-y-fwd)
    //   rev   : maniobraReversa (1 = pivote en reversa)
    //   gd    : maniobraGirarDer (1 = giro a la derecha)
    //   dL/dR : ultrasónicos laterales filtrados (cm)
    //   dF    : ultrasónico frontal filtrado (cm)  — 0 si rondaObstaculos=false
    //   drop  : lateralDropCount (CRUCERO: caídas del lateral vigilado, ver LATERAL_WATCH_CM)
    //   sucio : giroSucioArmado (1 = esquina "sucia" armada, el giro va a disparar sin paredAbierta)
    //   alat  : direccionAproxLatch (0 nada, 1 abrió IZQ, 2 abrió DER — hueco leído en la aproximación)
    ackOut.print(",fase="); ackOut.print(maniobraFase);
    ackOut.print(",rev=");  ackOut.print(maniobraReversa ? 1 : 0);
    ackOut.print(",hug=");  ackOut.print(giroModoFwd ? 1 : 0);   // modo del PRÓXIMO giro (1 = FORWARD)
    ackOut.print(",gd=");   ackOut.print(maniobraGirarDer ? 1 : 0);
    ackOut.print(",dL=");   ackOut.print((long)distL_filtrada);
    ackOut.print(",dR=");   ackOut.print((long)distR_filtrada);
    ackOut.print(",dF=");   ackOut.print((long)distF_filtrada);
    ackOut.print(",cerca="); ackOut.print(cruceroCerca ? 1 : 0);  // CRUCERO: 1 = gyro+wall (sin visión)
    ackOut.print(",drop=");  ackOut.print(lateralDropCount);
    ackOut.print(",sucio="); ackOut.print(giroSucioArmado ? 1 : 0);
    ackOut.print(",alat=");  ackOut.print(direccionAproxLatch);
    // ── DEBUG heading/control (2026-09-07: "heading es mi pata de palo") ──
    //   ao   : anguloObjetivo — el TARGET de heading que persigue el gyro PID
    //   eg   : errorGyro (anguloObjetivo - anguloGyro, capado ±20 en controlPID)
    //   srv  : último ángulo escrito al servo (centroServo = centro; menor der, mayor izq)
    //   tc   : turnsCompleted — qué esquina física va (0..12)
    ackOut.print(",ao=");   ackOut.print(anguloObjetivo, 1);
    ackOut.print(",eg=");   ackOut.print(errorGyro, 1);
    ackOut.print(",srv=");  ackOut.print(ultimoServo);
    ackOut.print(",tc=");   ackOut.print(turnsCompleted);
    //   tpr  : TURNS_PER_RACE. La Pi busca el rosa del cajón cuando tc >= tpr, así
    //          que probar con 4 vueltas o correr 12 funciona sin tocar la Pi.
    ackOut.print(",tpr=");  ackOut.print(TURNS_PER_RACE);
    ackOut.print(",pb=");   ackOut.print(parkBuscando ? 1 : 0);
    //   pnf/pnx/pnb : ESTACIONANDO(_PUNTA) — fase, sonar exterior, línea base (pns = subfase del scan paralelo)
    if (estado == ESTACIONANDO) {
      ackOut.print(",pnf="); ackOut.print(parkFase);
      ackOut.print(",pns="); ackOut.print(parkScanSubFase);
      ackOut.print(",pnx="); ackOut.print(parkExtRaw);   // sonar exterior (mediana 3) que ve la detección
      ackOut.print(",pnb="); ackOut.print((int)parkBase);
      //   pnd/pnt : altura lateral latcheada al llegar al cajón y el tramo recto
      //             (fase 14) que se calculó para compensarla
      ackOut.print(",pnd="); ackOut.print((int)parkBaseLlegada);
      ackOut.print(",pnt="); ackOut.print(parkRectoMs);
      //   pnq : ángulo de entrada calculado para esta llegada (antes fijo en 60)
      ackOut.print(",pnq="); ackOut.print((int)parkAngObjetivo);
      //   pntr : rumbo PARALELO medido contra la pared (ver PARK_TRIM_*); 999 = aún sin medir
      ackOut.print(",pntr="); ackOut.print(parkTrimListo ? parkTrimPared : 999.0f, 1);
    }
    if (estado == ESTACIONANDO_PUNTA) {
      ackOut.print(",pnf="); ackOut.print(puntaFase);
      ackOut.print(",pnx="); ackOut.print(puntaExtRaw);
      ackOut.print(",pnb="); ackOut.print((long)puntaBase);
      ackOut.print(",pna="); ackOut.print(puntaAltasTot);   // lecturas altas descartadas (eco perdido/rebote)
    }
    //   rr   : rerefCount — cuántas veces corrió el re-referenciado de CRUCERO.
    //          Si deja de crecer en una recta, el gate nuevo está bloqueando.
    ackOut.print(",rr=");   ackOut.print(rerefCount);
    //   tp   : parkTrimPared — lo que marca el gyro cuando el carro va PARALELO a
    //          la pared, medido con la pendiente del sonar lateral. Si crece a lo
    //          largo de la fase 0, ESO es la deriva del gyro (1141: +12 -> +21).
    //   tl   : parkTrimListo — 0 = la medición NO convergió y todo se cae al gyro.
    //   at   : la última fase 8 se cortó por ATORO (el carro topó) en vez de por
    //          rumbo o por timeout.
    ackOut.print(",tp=");   ackOut.print(parkTrimPared, 1);
    ackOut.print(",tl=");   ackOut.print(parkTrimListo ? 1 : 0);
    ackOut.print(",at=");   ackOut.print(parkAtoroDisparo ? 1 : 0);
    //   tps  : dispersión de las últimas PARK_TRIM_MED_N estimaciones. Chica = el
    //          trim ya se asentó; grande = todavía se está moviendo.
    ackOut.print(",tps=");  ackOut.print(parkTrimSpread(), 1);
    //   vel  : velocidad de avance medida entre poste 1 y poste 2 (cm/s).
    //          0 = no se pudo medir -> la fase 1 usó el tiempo nominal.
    ackOut.print(",vel=");  ackOut.print(parkVelCmS, 1);
    ackOut.print(",yaw=");  ackOut.print(anguloTotal, 2);
    ackOut.print(",od=");   ackOut.print(odomMm);
    ackOut.print(",px=");   ackOut.print(poseX);
    ackOut.print(",py=");   ackOut.print(poseY);
    ackOut.print(",rn=");   ackOut.print(rutaN);
    ackOut.print(",ld=");   ackOut.print(piEsquiveTarde ? 1 : 0);
    ackOut.print(",enc=");  ackOut.print(FOX_ENCODER ? 1 : 0);
#if FOX_TOF
    ackOut.print(",tL=");   ackOut.print(tofMm[0]);
    ackOut.print(",tR=");   ackOut.print(tofMm[1]);
    ackOut.print(",tB=");   ackOut.print(tofMm[2]);
    ackOut.print(",tF=");   ackOut.print(tofMm[3]);
#else
    // Sin tF a propósito: el ACK del carro actual queda byte a byte igual (el
    // largo del ACK mueve los tiempos de UART). La Pi trata tF ausente = sin lectura.
    ackOut.print(",tL=-1,tR=-1,tB=-1");
#endif
#if FOX_BNO && !defined(FOX_SIL)
    ackOut.print(",bno=");  ackOut.print(bnoYaw, 1);
    ackOut.print(",bnoM="); ackOut.print(bnoMalos);
#endif
    ackOut.print(",gr=");   ackOut.print(giroRapidoPermitido() ? 1 : 0);
#if FOX_ENCODER && !defined(FOX_SIL)
    ackOut.print(",ei=");   ackOut.print(leerEncoder());   // cuentas crudas del PCNT (adelante +)
#endif
    ackOut.print(",p2o=");  ackOut.print(parkPoste2Pose);
    ackOut.print(",ax=");   ackOut.print(atascoExtra);   // empujón anti-atasco (PWM)
    ackOut.print(",fr=");   ackOut.print(lazoFrenando);   // 1 = lazo frenando activo
    ackOut.print(",pw=");   ackOut.print(pwmActual);      // PWM real al motor
    ackOut.print(",ue=");   ackOut.print(uartErrs);
    ackOut.print(",uf=");   ackOut.print(uartErrTipo[3]);   // FIFO_OVF
    ackOut.print(",ut=");   ackOut.print(uartErrTipo[4]);   // FRAME
    ackOut.print(",ub=");   ackOut.print(uartErrTipo[1] + uartErrTipo[2]);   // BREAK + BUFFER_FULL
    ackOut.print(",lc=");   ackOut.print(lineasMalas);
    ackOut.print(",lv=");   ackOut.print(lineasV2);
    ackOut.print(",lr=");   ackOut.print(lineasRT);
    ackOut.print(",lo=");   ackOut.print(lineasOtras);
    ackOut.print(",rc=");   ackOut.print(rutaCarga);    // diagnóstico de la subida de ruta:
    ackOut.print(",rk=");   ackOut.print(rutaRecib);    //   puntos esperados / recibidos / último RTE
    ackOut.print(",re=");   ackOut.print(rutaUltRte);
    // Diagnóstico del parking (solo lectura): pkf = parkFase, pal = along actual,
    // pkp = pka de la Pi, pkd/pkh/pks = ancla (along, h por pose, h por sonar),
    // pk1 = odomMm en el poste 1 (-1 = sin poste 1).
    ackOut.print(",pkf=");  ackOut.print(parkFase);
    ackOut.print(",pli=");  ackOut.print(parkPlanI); ackOut.print(",pwy="); ackOut.print(parkPlanWhy); ackOut.print(",pfm="); ackOut.print(parkFinMotivo);
    ackOut.print(",pal=");  ackOut.print(alongSalidaMm(), 0);
    ackOut.print(",pkp=");  if (isnan(rutaPka)) ackOut.print('x'); else ackOut.print(rutaPka, 0);
    ackOut.print(",pkd=");  ackOut.print(parkDetAlong, 0);
    ackOut.print(",pkh=");  ackOut.print(parkDetHPose, 0);
    ackOut.print(",pks=");  ackOut.print(parkDetHSon, 0);
    ackOut.print(",pk1=");  ackOut.print(parkOdomPoste1);
#if FOX_BNO && !defined(FOX_SIL)
    // bax/bay/baz = aceleración media (mg) desde el ACK anterior, bxm/bym = pico |x|,|y|, ban = paquetes.
    if (bnoAccN > 0) {
      ackOut.print(",bax="); ackOut.print(bnoAxSum / (int32_t)bnoAccN);
      ackOut.print(",bay="); ackOut.print(bnoAySum / (int32_t)bnoAccN);
      ackOut.print(",baz="); ackOut.print(bnoAzSum / (int32_t)bnoAccN);
    } else {
      ackOut.print(",bax=x,bay=x,baz=x");
    }
    ackOut.print(",bxm="); ackOut.print(bnoAxMax);
    ackOut.print(",bym="); ackOut.print(bnoAyMax);
    ackOut.print(",ban="); ackOut.print(bnoAccN);
    bnoAxSum = bnoAySum = bnoAzSum = 0; bnoAxMax = bnoAyMax = 0; bnoAccN = 0;
#endif
    ackOut.print(",lpm=");  ackOut.print(loopMaxUs / 1000.0f, 1);   // loop más largo desde el ACK anterior (ms)
    loopMaxUs = 0;
    ackOut.print(",lps=");
    for (int i = 0; i < 4; i++) {
      if (i) ackOut.print('/');
      ackOut.print(lpsMaxUs[i] / 1000.0f, 1);
      lpsMaxUs[i] = 0;
    }
#if FOX_TOF && !defined(FOX_SIL)
    // ltf=L/R/B/F: lectura I2C más larga de cada ToF desde el ACK anterior (ms); x = no arrancó.
    ackOut.print(",ltf=");
    for (int i = 0; i < TOF_N; i++) {
      if (i) ackOut.print('/');
      if (tofOk[i]) ackOut.print(tofUsMax[i] / 1000.0f, 1); else ackOut.print('x');
      tofUsMax[i] = 0;
    }
    ackOut.print(",tfh=");
    for (int i = 0; i < TOF_N; i++) { if (i) ackOut.print('/'); ackOut.print(tofEstado[i]); }
    ackOut.print(",tfa=");
    for (int i = 0; i < TOF_N; i++) { if (i) ackOut.print('/'); ackOut.print(tofEdadMax[i]); tofEdadMax[i] = 0; }
    ackOut.print(",tfr=");
    for (int i = 0; i < TOF_N; i++) { if (i) ackOut.print('/'); ackOut.print(tofReinicios[i]); }
    ackOut.print(",tfi=");
    for (int i = 0; i < TOF_N; i++) ackOut.print(tofInitBoot[i] ? '1' : '0');
    ackOut.print(",rst="); ackOut.print((int)esp_reset_reason());
#endif
    if (MOTOR_CURVE_LIVE && millis() - motorVbatAckMs >= 100) {
      motorVbatAckMs = millis();
      ackOut.print(",vb="); ackOut.print((int)roundf(motorCurveVbat * 1000.0f));
    }
    ackOut.println();
#if !defined(FOX_SIL)
    ackOut.enviar();
#endif
    return;
  }

  // ── Modo legado: solo píxel X (controlPI.py original) ─────────────────────
  bool numeric = true;
  for (unsigned int i = 0; i < line.length(); i++) {
    char c = line.charAt(i);
    if (!(c >= '0' && c <= '9')) { numeric = false; break; }
  }
  if (numeric && line.length() > 0) {
    int x = line.toInt();
    if (x >= 0 && x <= 640) {
      obsBiasNorm   = constrain((float(x) - 320.0) / 320.0, -1.0, 1.0);
      piPurePursuit = false;
      lastPiMsgMs   = millis();
      Serial2.println("ACK:X");
    }
  }
}

// Diagnóstico del UART de la Pi (ue/lv/lr/lo en el ACK): errores del driver
// (overflow de FIFO o de buffer), líneas V2, líneas RT y otras (basura).
#if !defined(FOX_SIL)
void onPiUartError(hardwareSerial_error_t e) {
  uartErrs++;
  if ((int)e >= 0 && (int)e < 8) uartErrTipo[(int)e]++;
  if (uartErrs <= 5 || uartErrs % 50 == 0) {
    // 1 BREAK, 2 BUFFER_FULL, 3 FIFO_OVF, 4 FRAME, 5 PARITY
    Serial.printf("UARTERR n=%d tipos brk=%d buf=%d fifo=%d frame=%d par=%d\n", uartErrs,
                  uartErrTipo[1], uartErrTipo[2], uartErrTipo[3], uartErrTipo[4], uartErrTipo[5]);
  }
}
#endif

// Checksum de línea de la Pi: "<texto>*HH" con HH = XOR (hex) de los bytes de <texto>.
// Devuelve 1 = válida (y quita el sufijo), 0 = sin checksum (se acepta: twin/firmware viejo),
// -1 = checksum malo (la línea llegó dañada: se descarta; con ruido del motor el UART
// perdía/cambiaba bytes y un V2 cortado podía leerse con números equivocados).
int checaLineaPi(String &line) {
  int n = line.length();
  if (n < 3 || line.charAt(n - 3) != '*') return 0;
  uint8_t ck = 0;
  for (int i = 0; i < n - 3; i++) ck ^= (uint8_t)line.charAt(i);
  long hh = strtol(line.c_str() + n - 2, NULL, 16);   // los 2 últimos chars, sin copiar
  if ((long)ck != hh) return -1;
  line = line.substring(0, n - 3);
  return 1;
}

void procesarLineaPi(String &line) {
  if (line.endsWith("\r")) line = line.substring(0, line.length() - 1);
  if (line.length() == 0) return;
  if (checaLineaPi(line) < 0) { lineasMalas++; return; }
  if (line.startsWith("V2,")) lineasV2++;
  else if (line.startsWith("RT")) lineasRT++;
  else {
    lineasOtras++;
    Serial.print("PI? len="); Serial.print(line.length()); Serial.print(" ");
    Serial.println(line.substring(0, 60));
  }
  parsePiMessage(line);
}

// EXPERIMENTO (apagado): 1 = junta los bytes en un buffer fijo y procesa solo líneas completas, sin esperar
// en readStringUntil a que llegue el resto de una línea a medias (hasta ~3 ms por V2 a 460800).
#ifndef FOX_SERIAL_NOBLOQ
#define FOX_SERIAL_NOBLOQ 0   // 1 en carro si la cola UART bloquea; en SIL rompe n1/s36
#endif

void readPiSerial() {
#if FOX_SERIAL_NOBLOQ
  static char buf[1024];
  static int n = 0;
  static bool larga = false;   // no cupo: se tira entera (cuenta como línea mala)
  while (Serial2.available() > 0) {
    int c = Serial2.read();
    if (c < 0) break;
    if (c != '\n') {
      if (n < (int)sizeof(buf) - 1) buf[n++] = (char)c; else larga = true;
      continue;
    }
    buf[n] = '\0';
    bool tirar = larga;
    n = 0; larga = false;
    if (tirar) { lineasMalas++; continue; }
    String line(buf);
    procesarLineaPi(line);
  }
#else
  while (Serial2.available() > 0) {
    String line = Serial2.readStringUntil('\n');
    procesarLineaPi(line);
  }
#endif
}


// ═══════════════════════════════════════════════════════════════════════════════
// PID + control de servo
// ═══════════════════════════════════════════════════════════════════════════════

void controlPID(long distL, long distR) {
  unsigned long now = millis();
  float dt = (now - lastPIDTime) / 1000.0;
  lastPIDTime = now;
  if (dt < 0.01) dt = 0.01;

  // Marca de esquiva activa: la usa el gate del re-referenciado de CRUCERO.
  if (piPriority || piMemoryFrames > 0 || estado == RECUPERANDO) lastDodgeMs = now;

  // ── Siempre calculamos wall y gyro (se usan en fallback y logs) ───────────
  bool wallHold = (!rondaObstaculos && primerGiro);

  // Ventana entre "se perdió la pared que venía siguiendo" y "entra GIRANDO"
  // (~esquinaDebounce frames): la distancia de ese lado ya vale 200 (saturada),
  // así que si dejamos el wall PID trabajando, errorWall se clava en el clamp
  // ±50 y suelta un steerazo (+ golpe de derivada KdWall) ANTES de girar ->
  // GIRANDO arranca desde una pose perturbada. En la ronda abierta congelamos
  // el término de pared en esa ventana; el gyro PID mantiene el rumbo hasta el
  // giro. (En la de obstáculos NO se toca: RECUPERANDO/CRUCERO usan errorWall.)
  bool esquinaInminente = !rondaObstaculos
                          && ((distL > umbralPared) || (distR > umbralPared));

  if (esquinaInminente) {
    errorWall     = 0;
    prevErrorWall = 0;   // sin patada de derivada al congelar
  } else if (wallHold) {
    // Ronda abierta con sentido de giro ya conocido: seguir la pared INTERIOR a
    // WALL_HOLD_CM en vez de centrar. Giro izq -> interior = distL; giro der ->
    // interior = distR. El signo se elige para que quede IGUAL que distL-distR:
    // errorWall > 0 -> el carro vira y distL baja / distR sube.
    //   giro izq (interior=distL): errorWall = distL - HOLD
    //       distL > HOLD (abierto) -> +  -> vira a la interior (izq), distL baja. OK
    //   giro der (interior=distR): errorWall = HOLD - distR
    //       distR > HOLD (abierto) -> -  -> vira a la interior (der), distR baja. OK
    long  distInt = direccionIzquierda ? distL : distR;
    float e       = direccionIzquierda ? (distInt - WALL_HOLD_CM)
                                       : (WALL_HOLD_CM - distInt);
    errorWall = e * WALL_HOLD_GAIN;   // compensa la mitad de ganancia de 1 pared
  } else {
    // Antes del 1er giro (dirección aún desconocida) o ronda de obstáculos:
    // comportamiento de siempre, centrar entre ambas paredes.
    errorWall = distL - distR;
  }
  errorWall = constrain(errorWall, -50, 50);

  // Ronda abierta en hold: el heading de referencia (anguloObjetivo) que dejó el
  // último giro continuo está viciado — el giro se pasa por inercia, así que el
  // gyro PID se pasa la recta "corrigiéndolo" y empuja al carro hacia la pared
  // de AFUERA. Mientras las DOS paredes existan, re-referencia anguloObjetivo
  // poco a poco al heading actual: el gyro pasa a ser solo amortiguador y la
  // pared interior manda. (Mismo truco que usa CRUCERO en la ronda de obstáculos.)
  if (wallHold && distL <= umbralPared && distR <= umbralPared) {
    anguloObjetivo += (anguloGyro - anguloObjetivo) * 0.05f;
  }
  integralWall += errorWall * dt;
  integralWall  = constrain(integralWall, -40, 40);
  float derivWall  = (errorWall - prevErrorWall) / dt;
  float outputWall = KpWall * errorWall + KiWall * integralWall + KdWall * derivWall;
  prevErrorWall = errorWall;

  errorGyro = anguloObjetivo - anguloGyro;
  errorGyro = constrain(errorGyro, -20, 20);
  integralGyro += errorGyro * dt;
  integralGyro  = constrain(integralGyro, -30, 30);
  float derivGyro  = (errorGyro - prevErrorGyro) / dt;
  float outputGyro = KpGyro * errorGyro + KiGyro * integralGyro + KdGyro * derivGyro;
  prevErrorGyro = errorGyro;

  // ── Wall panic (ver consts) — se suma al final en cualquier branch de servo.
  // Convención "centroServo + X": X positivo = izquierda.
  float wallPanic = 0.0;
  if (rondaObstaculos) {
    // ── Guardia del cajón (2026-09-16) ────────────────────────────────────
    // Medido en las runs 1016 y 1018: en la recta del estacionamiento el carro
    // pasa a 2-5 cm de la pared EXTERIOR, las tres vueltas, las dos corridas.
    // En las otras rectas va a 6-27. Ahí es donde roza el cajón (y muy
    // probablemente también lo que frena el pivote de esa esquina).
    // A 5 cm el panic normal ya da (18-5)*2.4 = 31 -> TOPADO en 30: no le falta
    // fuerza, le falta arrancar antes. Por eso se sube el umbral, no la
    // ganancia ni el tope.
    // Solo la pared EXTERIOR y solo en los giros 4/8/12 — el 0 se excluye a
    // propósito: ahí el carro acaba de salir del cajón y estar cerca es normal.
    bool rectaCajon = (turnsCompleted == 4 || turnsCompleted == 8 || turnsCompleted == 12);
    bool extEsIzq   = !direccionIzquierda;   // giro a la DER => exterior a la IZQ
    int panicL = (rectaCajon &&  extEsIzq) ? WALL_PANIC_EXT_CM : WALL_PANIC_CM;
    int panicR = (rectaCajon && !extEsIzq) ? WALL_PANIC_EXT_CM : WALL_PANIC_CM;
    contadorPanicL = (distL > 0 && distL < panicL) ? min(contadorPanicL + 1, WALL_PANIC_DEB) : 0;
    contadorPanicR = (distR > 0 && distR < panicR) ? min(contadorPanicR + 1, WALL_PANIC_DEB) : 0;
    // No dejes que wallPanic pelee contra un esquive ACTIVO de la Pi: el lateral
    // crítico del lado hacia el que la Pi vira suele ser el POSTE que rodea, no
    // una pared -> empujarlo al centro tira el carro contra/al lado equivocado
    // del poste (verde de recta 3, run 2026-09-07). El lado opuesto (overshoot
    // contra la pared de enfrente) sí queda protegido.
    // Modo ruta: la Pi manda prio=1/mem=1 siempre y obs = su propia rueda -> esto apagaba el lado hacia el que
    // el carro ya gira y dejaba prendido el que suma volante de más (12-04 orillas911). Solo el modo visión viejo.
    bool piEsquivando = !piRuta && (piPriority || piMemoryFrames > 0);
    bool dodgeIzq = piEsquivando && obsBiasNorm < -0.15f;   // Pi vira izquierda (p.ej. verde)
    bool dodgeDer = piEsquivando && obsBiasNorm >  0.15f;   // Pi vira derecha  (p.ej. rojo)
    float holdX = 0.0f, holdY = 0.0f;
    if (piPurePursuit) rutaPoseTapete(holdX, holdY);
    if (piPurePursuit && min(fabsf(holdX), fabsf(holdY)) < WALL_HOLD_RECTA_MM) {
      int sec = seccionTapete(holdX, holdY);
      float carril = (sec == 2) ? 90.0f : (sec == 1) ? 0.0f : (sec == 0) ? 270.0f : 180.0f;
      if (!direccionIzquierda) carril += 180.0f;
      float e = carril - (rutaTh - anguloTotal);   // + = apunta a la izquierda del carril
      while (e > 180.0f) e -= 360.0f;
      while (e < -180.0f) e += 360.0f;
      float v = max(fabsf(encVelMmS) / 10.0f, 20.0f);   // cm/s
      // Modo ruta: defiende lo que pide la ruta (a lo sumo WALL_HOLD_RUTA_MARGEN_CM más cerca), no SEG fijo.
      // 12-04 910-919: la ruta iba a 6-8 cm de la isla, el hold a 12 sacaba al carro 30-50 mm, la rampa de cte
      // acortaba el lookahead y el PP regresaba de golpe -> vaivén de tope a tope en las rectas pegadas.
      float segL = WALL_HOLD_SEG_CM, segR = WALL_HOLD_SEG_CM;
      if (piRuta && rutaN >= 2) {
        const float cteCm = rutaCteSigno(holdX, holdY) / 10.0f;   // + = carro a la izq de la ruta
        segL = constrain(distL + cteCm - WALL_HOLD_RUTA_MARGEN_CM, WALL_HOLD_MIN_CM, (float)WALL_HOLD_SEG_CM);
        segR = constrain(distR - cteCm - WALL_HOLD_RUTA_MARGEN_CM, WALL_HOLD_MIN_CM, (float)WALL_HOLD_SEG_CM);
      }
      if (contadorPanicL >= WALL_PANIC_DEB && !dodgeIzq) {
        float ePerm = asinf(constrain(WALL_HOLD_KV * (distL - segL) / v, -0.35f, 0.35f)) * RAD_TO_DEG;
        if (e > ePerm) wallPanic -= (e - ePerm) * WALL_HOLD_KH;     // va de más hacia la IZQ -> der
      }
      if (contadorPanicR >= WALL_PANIC_DEB && !dodgeDer) {
        float ePerm = asinf(constrain(WALL_HOLD_KV * (distR - segR) / v, -0.35f, 0.35f)) * RAD_TO_DEG;
        if (-e > ePerm) wallPanic += (-e - ePerm) * WALL_HOLD_KH;   // va de más hacia la DER -> izq
      }
    } else {
      if (contadorPanicR >= WALL_PANIC_DEB && !dodgeDer) wallPanic += (panicR - distR) * WALL_PANIC_GAIN;  // cerca DER -> izq
      if (contadorPanicL >= WALL_PANIC_DEB && !dodgeIzq) wallPanic -= (panicL - distL) * WALL_PANIC_GAIN;  // cerca IZQ -> der
    }
    wallPanic = constrain(wallPanic, -30.0f, 30.0f);
    if (piRuta) {   // sin escalones: rampa de WALL_PANIC_RAMPA al entrar y al salir
      static float wpPrev = 0.0f;
      static unsigned long wpMs = 0;
      const unsigned long ahora = millis();
      const bool sale = fabsf(wallPanic) < fabsf(wpPrev) && wallPanic * wpPrev >= 0.0f;
      const float paso = (sale ? WALL_PANIC_RAMPA_SALE : WALL_PANIC_RAMPA) * min(ahora - wpMs, 100UL) / 1000.0f;
      wallPanic = constrain(wallPanic, wpPrev - paso, wpPrev + paso);
      wpPrev = wallPanic; wpMs = ahora;
    }
  }

  // ── Decisión según modo ───────────────────────────────────────────────────
  bool piAlive = (millis() - lastPiMsgMs) <= piTimeoutMs;
  bool rutaSola = !piAlive && RUTA_SOLA_PWM > 0 && rondaObstaculos && piPurePursuit && piRuta && rutaN >= 10 && rutaTfOk
                  && estado != INICIO && estado != ESTACIONANDO;
  float outputVision = 0.0;
  float outputFinal  = 0.0;

  if (!piAlive && !rutaSola) {
    // Pi desconectada → fallback autónomo: paredes + gyro
    piPriority    = false;
    piMemoryFrames = 0;
    piPurePursuit = false;
    turnHint      = 0;
    obsBiasNorm   = 0.0;
    outputFinal   = outputWall + outputGyro;

  } else if (!rondaObstaculos) {
    // ── Ronda ABIERTA (sin obstáculos) ─────────────────────────────────────
    // Se ignora por completo la visión / Pure Pursuit de la Pi: el carro se
    // maneja con wall PID (centra entre paredes) + gyro PID (mantiene el
    // heading hacia anguloObjetivo). Los giros los dispara el propio ESP32 con
    // detectarEsquina(); la Pi solo se usa para el ACK del heading.
    piPurePursuit  = false;
    piPriority     = false;
    piMemoryFrames = 0;
    turnHint       = 0;
    obsBiasNorm    = 0.0;
    // ANTES del 1er giro -> SOLO gyro (heading recto hacia anguloObjetivo=0),
    // SIN wall PID: así el carro no "cazapared" ni se ladea en la aproximación
    // a la esquina 1. Es un test para aislar si la inclinación del centrado es
    // lo que traba/retrasa el giro 1. DESPUÉS del 1er giro -> wall + gyro normal.
    outputFinal    = primerGiro ? (outputWall + outputGyro) : outputGyro;

  } else if (estado == RECUPERANDO
             || (estado == CRUCERO && cruceroCerca)
             || (estado == SIGUIENDO && !piPriority && piMemoryFrames <= 0)) {
    // RECUPERANDO, CRUCERO cerca de la pared, y SIGUIENDO en recta LIMPIA (sin
    // obstáculo mío): el RUMBO lo maneja el gyro hacia anguloObjetivo (NO la
    // visión — el centerline curva hacia la esquina y enchueca el carro). La
    // visión solo maneja el rumbo para esquivar (piPriority/memoria) -> branch
    // piPurePursuit de abajo. En SIGUIENDO se suma un centrado lateral por visión
    // capado (visCorr, más abajo) que NO toca el rumbo.
    // Recalcular error SIN el cap de ±20 usado en controlPID general.
    float errorGyroRecup = anguloObjetivo - anguloGyro;
    errorGyroRecup = constrain(errorGyroRecup, -60, 60);   // más margen real

    float outputRecup = KpGyro * errorGyroRecup + KdGyro * ((errorGyroRecup - prevErrorGyro) / dt);
    prevErrorGyro = errorGyroRecup;
    outputRecup = constrain(outputRecup, -60, 60);   // más rango de servo

    // CRUCERO y SIGUIENDO: además CENTRA en el carril con el wall PID (KiWall=0, así
    // que outputWall es solo P+D, sin integral rancio). PERO solo mientras AMBAS
    // paredes existen; en cuanto una se abre (esquina) errorWall = distL - distR
    // se dispararía y clavaría el servo -> ahí, pura gyro.
    float wallCorr = 0.0;
    if (estado != RECUPERANDO && distL <= umbralPared && distR <= umbralPared) {
      wallCorr = constrain(outputWall * CRUCERO_WALL_BLEND, -25.0f, 25.0f);
      // El heading de referencia post-MANIOBRA está viciado (no gira exacto 90°).
      // Mientras las paredes centran, re-referencia anguloObjetivo hacia el heading
      // ACTUAL poco a poco. SOLO en CRUCERO, SOLO si el chasis ya está casi recto
      // (|anguloGyro| < 12) y con clamp ±12: el offset de maniobra es de pocos
      // grados. Sin ese gate, un CRUCERO largo tras una esquiva dejaba que
      // anguloObjetivo persiguiera un yaw que se iba de mano -> el carro terminaba
      // a −30° y clasificaba el rojo del final de la recta como "beyond" -> lo
      // ignoraba (orillas684). En SIGUIENDO anguloObjetivo ES la recta y queda fijo.
      // 2026-09-12: NO ratificar un chasis que todavía está girando (ver
      // REREF_RATE_MAX_DEG_S). El gate viejo era solo |anguloGyro| < 12, y el
      // latigazo de la esquiva pasa por esa ventana rotando a ~20 °/s.
      bool _yawQuieto      = fabs(gyroRate) < REREF_RATE_MAX_DEG_S;
      bool _lejosDeEsquiva = (now - lastDodgeMs) >= REREF_QUIET_MS;
      if (estado == CRUCERO && fabs(anguloGyro) < 12.0f
          && _yawQuieto && _lejosDeEsquiva) {
        anguloObjetivo += (anguloGyro - anguloObjetivo) * 0.05f;
        anguloObjetivo  = constrain(anguloObjetivo, -MANIOBRA_AO_CLAMP_DEG, MANIOBRA_AO_CLAMP_DEG);
        rerefCount++;
      }
    }

    // Centrado lateral por VISIÓN, SOLO en SIGUIENDO (recta). El centerline centra
    // en el carril y NO depende de los ultrasónicos -> cubre el caso de un lateral
    // muerto (lee 200) que deja al wall PID sin centrar y el carro se va contra la
    // pared tras una esquiva (orillas690, giro 6). En CRUCERO NO: ahí el centerline
    // ya curva hacia la esquina. Capado (±15) para que centre pero no maneje el rumbo.
    float visCorr = 0.0;
    if (estado == SIGUIENDO && piAlive && piPurePursuit) {
      visCorr = constrain(-(obsBiasNorm * ppSteerGain) * 0.5f, -15.0f, 15.0f);
    }

    // Seguir la pared EXTERIOR (ver EXT_WALL_* arriba). Solo cuando wallCorr
    // (ambas paredes) NO actúa: interior ausente. Convención "centroServo + X":
    // X>0 = izquierda. Exterior a la IZQ (giro der): si dL > target (lejos),
    // steer izq (+) para acercarse.
    float extWallCorr = 0.0f;
    if (rondaObstaculos && primerGiro && wallCorr == 0.0f) {
      long distExt = direccionIzquierda ? distR : distL;
      long distIntW = direccionIzquierda ? distL : distR;
      bool intAbierta = (distIntW <= 0 || distIntW > umbralPared);
      if (distExt > 0 && distExt <= umbralPared && intAbierta) {
        float err  = (float)distExt - extWallTargetCrucero();   // >0 = lejos del exterior
        float corr = constrain(err * EXT_WALL_GAIN, -EXT_WALL_MAX_DEG, EXT_WALL_MAX_DEG);
        extWallCorr = direccionIzquierda ? -corr : +corr;
      }
    }

    int servoRecup = constrain(centroServo + (int)(outputRecup + wallCorr + visCorr + wallPanic + extWallCorr), SERVO_MIN_DEG, SERVO_MAX_DEG);
    escribirServo(servoRecup);
    setMotor(velocidadMotor);

    Serial.print(estado == CRUCERO ? " | Mode:CRUCERO"
                 : (estado == SIGUIENDO ? " | Mode:SIG-GYRO" : " | Mode:RECUPERANDO"));
    Serial.print(" | ErrGyro:"); Serial.print(errorGyroRecup);
    Serial.print(" | Wall:");    Serial.print(wallCorr);
    Serial.print(" | Vis:");     Serial.print(visCorr);
    Serial.print(" | Servo:");   Serial.print(servoRecup);
    return;

  } else if (piPurePursuit) {
    // ── Modo RUTA: el ESP sigue la vuelta con su odometría ───────────────────
    float ruedaDeg;
    if (piSteerPi && piRuta && !rutaSola) {
      // ps=1 (ruta nueva subiendo): rueda que calculó la Pi con la ruta nueva, mismo mapeo que la ruta.
      // Con pq= el ESP sigue los puntos de la ruta nueva con su pose (modo Q); si no, la rueda de la Pi (P).
      float ruedaQ;
      const bool puntos = rutaSteerPuntos(ruedaQ);
      const char modoPi = puntos ? 'Q' : 'P';
      const float ruedaPi = rutaMezclaModo(modoPi, rutaEsquiveTarde(puntos ? ruedaQ : piWheelDeg));
      int servoAngle = constrain(rutaServo(ruedaPi) + (int)wallPanic, SERVO_MIN_DEG, SERVO_MAX_DEG);
      escribirServo(servoAngle);
      rutaLogDiag(modoPi, ruedaPi, wallPanic, servoAngle);
      if (RUTA_PWM_MAX > 0 && rutaVel >= 0 && velocidadMotor >= MOTOR_MAX) {
        setMotorTope(rutaVel, min(RUTA_PWM_MAX, 255));
      } else {
        setMotor(rutaVel >= 0 ? min(rutaVel, velocidadMotor) : velocidadMotor);
      }
      Serial.print(" | Mode:RUTA-PI"); Serial.print(" | Servo:"); Serial.print(servoAngle);
      return;
    }
    if (rutaSteer(ruedaDeg)) {
      ruedaDeg = rutaMezclaModo('E', rutaEsquiveTarde(ruedaDeg));
      int servoAngle = constrain(rutaServo(ruedaDeg) + (int)wallPanic, SERVO_MIN_DEG, SERVO_MAX_DEG);
      escribirServo(servoAngle);
      rutaLogDiag('E', ruedaDeg, wallPanic, servoAngle);
      // Tope extra de la RUTA solo si la velocidad base no está reducida a propósito
      // (velocidadMotor >= MOTOR_MAX), también en la última sección: con TERMINANDO_MS = 0
      // el carro se para al cruzar la meta. Si no, igual que antes: min(rutaVel, velocidadMotor).
      if (RUTA_PWM_MAX > 0 && rutaVel >= 0 && velocidadMotor >= MOTOR_MAX) {
        int cap = rutaSubCap >= 0 ? min(rutaVel, rutaSubCap) : rutaVel;
        if (rutaSola) cap = min(cap, RUTA_SOLA_PWM);
        setMotorTope(cap, min(RUTA_PWM_MAX, 255));
      } else {
        int vm = rutaVel >= 0 ? min(rutaVel, velocidadMotor) : velocidadMotor;
        if (rutaSubCap >= 0) vm = min(vm, rutaSubCap);
        if (rutaSola) vm = min(vm, RUTA_SOLA_PWM);
        setMotor(vm);
      }
      Serial.print(" | Mode:RUTA i="); Serial.print(rutaI);
      Serial.print(" | Servo:");  Serial.print(servoAngle);
      return;
    }
    // ── Modo Pure Pursuit ────────────────────────────────────────────────────
    // La Pi ya calculó el ángulo de dirección óptimo siguiendo la centerline.
    // obs = steer_deg / ppSteerGain  →  steerDeg = obs * ppSteerGain = steer_deg
    //   steerDeg > 0 = derecha,  steerDeg < 0 = izquierda  (convención de la Pi).
    float steerDeg = obsBiasNorm * ppSteerGain;
    steerDeg = constrain(steerDeg, -ppSteerGain, ppSteerGain);

    // Corrección de heading SOLO en recta limpia (sin obstáculo activo ni en
    // memoria) — cancela la deriva del centerline sin pelear contra PP
    // cuando sí está esquivando algo.
    float headingCorr = 0.0;
    float wallCorr     = 0.0;

    if (!piPriority && piMemoryFrames <= 0) {
        headingCorr = outputGyro * PP_GYRO_BLEND;   // peso bajo, no domina
        wallCorr    = outputWall * PP_WALL_BLEND;
    }

    int servoAngle = centroServo - (int)((steerDeg * ppServoGain) - headingCorr - wallCorr);
    servoAngle = constrain(servoAngle + (int)wallPanic, SERVO_MIN_DEG, SERVO_MAX_DEG);
    escribirServo(servoAngle);
    setMotor(velocidadMotor);

    // ── Debug UART ────────────────────────────────────────────────────────────
    Serial.print(" | Mode:PP");
    Serial.print(" | Steer:");  Serial.print(steerDeg);
    Serial.print(" | Servo:");  Serial.print(servoAngle);
    return;

  } else {
    // ── Modo V1: obstáculo / fallback PID ────────────────────────────────────
    // Comportamiento idéntico a Controller_PI.ino
    float localGain = visionSteerGain;
    if (piPriority) localGain *= 1.20;
    outputVision = (obsBiasNorm * localGain) + (float(turnHint) * turnHintGain);
    outputFinal  = outputWall + outputGyro + outputVision;
  }

  outputFinal = constrain(outputFinal, -25, 25);
  escribirServo(constrain(centroServo + (int)outputFinal + (int)wallPanic, SERVO_MIN_DEG, SERVO_MAX_DEG));
  setMotor(velocidadMotor);

  // ── Debug UART ────────────────────────────────────────────────────────────
  Serial.print(" | Mode:");
  Serial.print(!rondaObstaculos ? "ABIERTA"
               : (piPurePursuit ? "PP" : (piAlive ? "V1" : "FALLBACK")));
  Serial.print(" | Wall:");   Serial.print(outputWall);
  Serial.print(" | eWall:");  Serial.print(errorWall);
  Serial.print(esquinaInminente ? "(esq)" : (wallHold ? "(hold)" : "(center)"));
  Serial.print(" | Gyro:");   Serial.print(outputGyro);
  Serial.print(" | Vis:");    Serial.print(outputVision);
  Serial.print(" | Servo:");  Serial.print(centroServo + (int)outputFinal);
}


// ═══════════════════════════════════════════════════════════════════════════════
// Terminando — regreso al área de salida tras la última vuelta
// ═══════════════════════════════════════════════════════════════════════════════
// Mismo control que SIGUIENDO (controlPID: PP/visión + wall/gyro PID) pero SIN
// detectarEsquina() y acotado a TERMINANDO_MS. Al vencer el tiempo frena y marca
// la carrera como terminada (raceFinished) — el loop() ya deja el carro parado.
void terminando(long distL, long distR) {
  velocidadMotor = MOTOR_MAX;
  controlPID(distL, distR);

  unsigned long dt = millis() - terminandoEntryMs;
  bool listo = dt >= TERMINANDO_MS;
  float x, y;
  if (listo && piRuta && rutaTfOk && rutaSecSalida >= 0 && dt < TERMINANDO_RUTA_MAX_MS) {
    rutaPoseTapete(x, y);
    // |(|x|-|y|)|/√2 = distancia a la diagonal más cercana.
    listo = seccionTapete(x, y) == rutaSecSalida
            && fabsf(fabsf(x) - fabsf(y)) >= TERMINANDO_RUTA_MARGEN_MM * 1.41421f;
  }
  if (listo) {
    raceFinished = true;
    setMotor(0);
    if (!piRuta) escribirServo(centroServo);   // Modo RUTA: el servo lo sigue llevando la ruta hasta parar (ver loop)
    Serial.println("TERMINANDO completado -> STOP");
  }
}


// ═══════════════════════════════════════════════════════════════════════════════
// Setup
// ═══════════════════════════════════════════════════════════════════════════════

// Twin (pb92): a 921600 el loop sube de ~18 a ~64 Hz y la ronda baja ~1.8 s.
// PI_BAUD debe coincidir con BAUDRATE en config.py de la Pi.
#ifndef PI_BAUD
#define PI_BAUD 115200
#endif
#ifndef USB_BAUD
#define USB_BAUD 921600
#endif

void setup() {
  // Sin buffer TX el log de cada loop (~150 B) esperaba en la FIFO de 128 B del UART0 (~3 ms por línea a 460800).
  Serial.setTxBufferSize(1024);
  Serial.begin(USB_BAUD);
#if !defined(FOX_SIL)
  // El RX por defecto es de 256 B: a 460800 se llena en ~5 ms y un V2 + 2 líneas de
  // ruta son ~450 B. Con el loop real (ToF/BNO por I2C) se perdían bytes: la ruta
  // nunca cuadraba en RTE (rn=0) y faltaban V2/ACK (carro v2, 2026-11-07). El twin
  // lo modela (sil_core serial2_apply_overflow). Debe ir ANTES de begin().
  Serial2.setRxBufferSize(4096);
  // Sin buffer TX el ACK (~330 B) bloqueaba el loop ~6 ms mientras salía por la FIFO.
  Serial2.setTxBufferSize(1024);
  Serial2.onReceiveError(onPiUartError);
  // begin() desde una tarea en el núcleo 0: la interrupción del UART queda en el núcleo que
  // la pide, lejos del I2C de los ToF y del encoder (núcleo 1). Con todo en el núcleo 1 la
  // FIFO de 128 B se desbordaba (UART_FIFO_OVF, carro v2 2026-11-07; mismo arreglo que
  // reportan en arduino-esp32 #10420 / esp32.com).
  {
    static volatile bool listo = false;
    xTaskCreatePinnedToCore([](void *) {
      Serial2.begin(PI_BAUD, SERIAL_8N1, 17, 16);   // RX=17, TX=16 → Raspberry Pi
      listo = true;
      vTaskDelete(NULL);
    }, "uartPi", 4096, NULL, 5, NULL, 0);
    while (!listo) delay(1);
  }
#else
  // Twin: mismos buffers y timeout que el carro (el SIL modela el RX lleno y el TX que bloquea).
  Serial2.setRxBufferSize(4096);
  Serial2.setTxBufferSize(1024);
  Serial2.begin(PI_BAUD, SERIAL_8N1, 17, 16);
  Serial2.setTimeout(10);
#endif
#if !defined(FOX_SIL)
  // Arriba de 57600 el core (3.3.4) deja el umbral de la FIFO de HW en 120 de 128 B:
  // 8 B de margen = 0.17 ms a 460800. Con el encoder/I2C/BNO metiendo interrupciones
  // la FIFO se desbordaba (ue=312 en 25 s, líneas cortadas, ruta rechazada). Con 32 B
  // el ISR la vacía antes y hay ~2 ms de margen.
  Serial2.setRxFIFOFull(32);
  // readStringUntil esperaba hasta 1 s (default) si se perdía el '\n' de una línea; a
  // 460800 una línea entera llega en <15 ms. La incompleta la tira el checksum.
  Serial2.setTimeout(10);
#endif

  Wire.begin();
#if FOX_BNO && !defined(FOX_SIL)
  // Carro v2: sin MPU6050. El yaw viene del BNO085 (Serial1 se abre al final de setup).
#else
  mpu.begin();
  mpu.calcGyroOffsets(true);

  float oz = mpu.getGyroZoffset();
  Serial.print("Offset Z: ");
  Serial.println(oz);
  gyroScale = (abs(oz) > 7.0) ? 2.0 : 1.0;
  Serial.println(gyroScale == 2.0 ? "Offset sucio → /2" : "Offset limpio");
#endif

  pinMode(TRIG_L, OUTPUT); pinMode(ECHO_L, INPUT);
  pinMode(TRIG_R, OUTPUT); pinMode(ECHO_R, INPUT);
  pinMode(TRIG_F, OUTPUT); pinMode(ECHO_F, INPUT);

  pinMode(A1, OUTPUT); pinMode(A2, OUTPUT);
  digitalWrite(A1, HIGH); digitalWrite(A2, LOW);
  motorDirActual = 1;
  motorDirMs     = millis();

  ledcAttach(PWMA,      freqMotor, resMotor);
  ledcAttach(SERVO_PIN, freqServo, resServo);
  escribirServo(centroServo);
  delay(200);

  distL_filtrada = leerDistancia(TRIG_L, ECHO_L);
  distR_filtrada = leerDistancia(TRIG_R, ECHO_R);
  distF_filtrada = leerDistancia(TRIG_F, ECHO_F);

  lastPIDTime  = millis();
  lastGyroTime = millis();
  lastPiMsgMs  = 0;
  anguloObjetivo = 0;

#if FOX_ENCODER && !defined(FOX_SIL)
  if (!iniciarEncoder()) Serial.println("ENCODER: PCNT no arrancó (odometría en 0)");
  encCountPrev = leerEncoder();
#endif
#if FOX_ENCODER && defined(FOX_SIL)
  encCountPrev = sil_encoder_count();
#endif
#if FOX_TOF && !defined(FOX_SIL)
  Wire.setClock(400000);
  tofPerfilCargar();
  Serial.print("ToF perfil "); Serial.println(TOF_PERFIL_NOM[tofPerfil]);
  initToF();
#endif

  // Esperar READY de la Pi (igual que Controller_PI.ino). Bloquea SIN timeout:
  // loop() siempre arranca con piReadyReceived = true.
  tofCalCargar();
  Serial.println("Esperando READY desde Pi...");
  piReadyReceived = false;
#if FOX_BNO && !defined(FOX_SIL)
  if (GYRO_ZUPT) {
    Serial1.setRxBufferSize(1024);
    Serial1.begin(115200, SERIAL_8N1, BNO_RX_PIN, -1);
  }
#endif
#if FOX_TOF && !defined(FOX_SIL)
  unsigned long preMs = 0;
#endif
  while (!piReadyReceived) {
#if FOX_TOF && !defined(FOX_SIL)
    // Antes del botón: los ToF cada 500 ms al Pi (journal "[SERIAL] RX: PRE ...") para revisarlos sin arrancar.
    // Claves distintas a las del ACK para que nadie lo lea como ACK.
    leerToF();
    {   // servo a tope hacia la salida mientras espera el botón (el cajón toca la pared: lateral cerca <200, el otro lejos)
      const int l = tofMm[0], r = tofMm[1];
      int lado = 0;
      if (l > 0 && l < 200 && (r <= 0 || r > 350)) lado = 1;          // pared a la izq -> sale a la DER (= INIT dL<dR)
      else if (r > 0 && r < 200 && (l <= 0 || l > 350)) lado = -1;
      if (!INICIO_PRE_SERVO) lado = 0;
      if (lado != preServoLado) {
        preServoLado = lado; preServoMs = millis();
        escribirServo(lado == 0 ? centroServo : (lado > 0 ? SERVO_MIN_DEG : SERVO_MAX_DEG));
      }
    }
    if (millis() - preMs >= 250) {   // 500 -> 250 (2026-11-24): el dashboard calibra con estas lecturas
      preMs = millis();
      enviarPRE();
    }
#endif
#if FOX_ENCODER && !defined(FOX_SIL)
    // Banco (2026-11-21): por USB, cuentas del encoder y mm con ENC_CUENTAS_POR_MM para medir la escala
    // empujando el carro a mano junto a un flexómetro, sin arrancar.
    {
      static unsigned long usbMs = 0;
      if (millis() - usbMs >= 500) {
        usbMs = millis();
        int32_t c = leerEncoder();
        Serial.print("BANCO enc="); Serial.print(c);
        Serial.print(" mm="); Serial.print((float)c / ENC_CUENTAS_POR_MM, 1);
#if FOX_TOF
        Serial.print(" L="); Serial.print(tofMm[0]); Serial.print(" R="); Serial.print(tofMm[1]);
        Serial.print(" B="); Serial.print(tofMm[2]); Serial.print(" F="); Serial.print(tofMm[3]);
#endif
        Serial.println();
      }
    }
#endif
#if FOX_BNO && FOX_ENCODER && !defined(FOX_SIL)
    if (GYRO_ZUPT) {
      leerBNO();
      actualizarGyro();
    }
#endif
    if (Serial2.available()) {
      String line = Serial2.readStringUntil('\n');
      line.trim();
      if (line.startsWith("CAL")) {
        tofCalComando(line);
      } else if (line.indexOf("READY") >= 0) {
        piReadyReceived = true;
        timeStart = millis();
        readyMs   = millis();
        Serial.println("Recibido READY. Esperando primer V2...");
      }
    }
#if FOX_BNO && FOX_ENCODER && !defined(FOX_SIL)
    if (GYRO_ZUPT) {
      if (piReadyReceived) {
        // 2026-12-04: el bias se calcula pero NO se aplica. Real 922-929: 7 corridas estimaron 0 y 2 metieron
        // un bias falso (925 0.49 °/s, 929 1.2 °/s, carro movido en el cajón) con el BNO crudo bien: el yaw
        // se fue 19-32° y la 929 chocó con la verde. El RVC del BNO085 ya compensa su deriva.
        Serial.print("[ZUPT] estimado (no aplicado) bias_dps=");
        Serial.println(bnoYawValid && millis() - bnoLastMs <= 150 ? gyroZuptFit.estimate() : 0.0f, 3);
      } else {
        delay(10);
        continue;
      }
    }
#endif
    delay(50);
  }
  Serial.println("Sistema listo (PurePursuit)");
#if FOX_BNO && !defined(FOX_SIL)
  // Se abre al final de setup: con el buffer grande no se pierden paquetes RVC mientras loop() se tarda.
  if (!GYRO_ZUPT) {
    Serial1.setRxBufferSize(1024);
    Serial1.begin(115200, SERIAL_8N1, BNO_RX_PIN, -1);
  }
#endif
}


// ═══════════════════════════════════════════════════════════════════════════════
// Loop
// ═══════════════════════════════════════════════════════════════════════════════

void loop() {
  servoFlush();
  {   // duración del loop anterior -> lpm= en el ACK
    static unsigned long prevUs = 0;
    unsigned long nowUs = micros();
    if (prevUs != 0 && nowUs - prevUs > loopMaxUs) loopMaxUs = nowUs - prevUs;
    static unsigned long finSerialUs = 0;   // el "resto" del loop anterior: de readPiSerial al fin
    if (finSerialUs != 0 && nowUs - finSerialUs > lpsMaxUs[3]) lpsMaxUs[3] = nowUs - finSerialUs;
    prevUs = nowUs;
    lpsT = nowUs;
    lpsFinSerial = &finSerialUs;
  }
#if defined(FOX_SIL)
  { static bool sembrado = false; if (!sembrado) { sembrado = true; silRutaSeed(); } }   // antes del 1er ACK
#endif
  logEsteLoop = (LOG_MIN_MS == 0 || (estado != ESTACIONANDO && estado != ESTACIONANDO_PUNTA)
                 || millis() - logUltimoMs >= (unsigned long)LOG_MIN_MS);
  if (logEsteLoop) logUltimoMs = millis();
#if FOX_BNO && !defined(FOX_SIL)
  leerBNO();
#else
  mpu.update();
#endif
  actualizarGyro();
  lpsMarca(0, lpsT);
#if FOX_TOF
#if defined(FOX_SIL)
  for (int _ti = 0; _ti < TOF_N; _ti++) { tofRaw[_ti] = sil_tof_mm(_ti); tofMm[_ti] = corregirToF(_ti, tofRaw[_ti]); }
#else
  leerToF();
#endif
  // Trasero (índice 2) en cm, EMA igual que los HC-SR04 (ver distB_filtrada).
  if (tofMm[2] > 0)
    distB_filtrada = filtroEMA(tofMm[2] / 10.0f, distB_filtrada < 0 ? tofMm[2] / 10.0f : distB_filtrada);
#endif

  motorVbatUpdate();
  lpsMarca(1, lpsT);
  readPiSerial();
  lpsMarca(2, lpsT);
#if FOX_TOF && FOX_ENCODER
  if (estado == ESTACIONANDO) parkPLog();
  // PARK_TEST_GUIADO a mano (fase 61): el volante se atiende aqui, antes de cualquier return del loop que centre el servo.
  if (PARK_TEST_GUIADO && estado == ESTACIONANDO && parkFase == 61) {
    motorCoast();
    while (Serial.available() > 0 || parkGPiCmd > 0) {
      const char c = parkGPiCmd > 0 ? "idcmz"[constrain(parkGPiCmd, 1, 5) - 1] : (char)Serial.read();
      if (parkGPiCmd > 0) { parkGPiCmd = 0; Serial.print("G (wifi) "); }
      if (c == 'i' || c == 'I')      { parkGSrv = SERVO_MAX_DEG; Serial.println("G VOLANTE izquierda"); }
      else if (c == 'd' || c == 'D') { parkGSrv = SERVO_MIN_DEG; Serial.println("G VOLANTE derecha"); }
      else if (c == 'c' || c == 'C') { parkGSrv = centroServo;   Serial.println("G VOLANTE centro"); }
      else if (c == 'm' || c == 'M') { Serial.print("G MARCA "); Serial.println(++parkGMarca); }
      else if (c == 'z' || c == 'Z') { parkGOd0 = odomMmF; parkGRef = anguloGyro; Serial.println("G CERO"); }
    }
    escribirServo(parkGSrv);
    actualizarOdometria();
    parkGLog();
    delay(5);
    return;
  }
#endif
  *lpsFinSerial = lpsT;

  // READY llegó PERO todavía no el primer V2 -> NO rodar. Si no, controlPID()
  // cae en el fallback wall-PID y el carro avanza ~0.5 s sin ver el obstáculo.
  // Con la Pi mandando el primer V2 justo tras READY, esto son unos ms; el
  // timeout evita quedar atorado para siempre si la Pi muere tras el READY.
  if (!piFirstV2Received && (millis() - readyMs) < FIRST_V2_TIMEOUT_MS) {
    if (preServoLado == 0) escribirServo(centroServo);   // pre-girado: no regresarlo al centro
    setMotor(0);
    Serial.println(" | Estado:WAIT_FIRST_V2");
    delay(10);
    return;
  }

  if (raceFinished) {
    setMotor(0);
#if FOX_TOF && !defined(FOX_SIL)
    { static unsigned long preFinMs = 0; if (millis() - preFinMs >= 250) { preFinMs = millis(); enviarPRE(); } }
#endif
    // Modo RUTA: rodando hasta parar sigue la ruta; con el servo al centro a la salida de la curva iba recto a la isla.
    // En el cajón no: la ruta deja el volante cruzado y el coast de la fase 13 mete la esquina trasera (n7 s9, n10 s14).
    float ruedaDeg;
    bool enCajon = (parkFase == 7 || puntaFase == 6);
    if (!enCajon && piRuta && rutaSteer(ruedaDeg)) {
      escribirServo(rutaServo(ruedaDeg));
      actualizarOdometria();
    } else {
      escribirServo(centroServo);
    }
    Serial.print(" | TERMINADO giros="); Serial.print(turnsCompleted);
    Serial.print("/"); Serial.println(TURNS_PER_RACE);
    delay(20);
    return;
  }

  // Arranque REAL del carro (ya pasó WAIT_FIRST_V2): re-ancla timeStart
  // aquí para que (millis()-timeStart) mida desde que empieza a rodar, no desde
  // el READY -> el grace de arranque (millis()-timeStart > 500) y el cooldownGiro
  // cuentan desde la marcha real. Contra el giro-falso en la zona de salida queda
  // ese grace + el gate de pared de frente de detectarEsquina() (paredFrente).
  if (!marchaIniciada) {
    marchaIniciada = true;
    timeStart      = millis();
  }

  // One-shot (ya pasados los gates de boot): si es ronda de obstáculos y la Pi
  // vio rosa mayoritario al arrancar (inicio=1 en el V2), el carro NO arranca en
  // SIGUIENDO sino que hace la maniobra de salida del estacionamiento. Se evalúa
  // una sola vez; inicio=0 / ronda abierta -> no cambia nada.
  if (!inicioEvaluado) {
    inicioEvaluado = true;
    // MODO_CONTINUO ignora los arranques de PRUEBA de estacionamiento, pero NO la
    // maniobra de salida del cajón (INICIO): esa es del arranque, no del final.
    if (MODO_CONTINUO) {
      Serial.println("-> MODO CONTINUO: sin estacionamiento ni parada");
    }
    // Las pruebas arrancan en el modo que diga PARK_MODO (punta o paralelo).
    bool pruebaPark = !MODO_CONTINUO && PARK_MODO != PARK_NINGUNO;
#if FOX_TOF && FOX_ENCODER
    if (pruebaPark && PARK_TEST_GUIADO) {
      iniciarParkGuiado();
    } else
#endif
    if (pruebaPark && PARK_TEST_FINAL) {
      turnsCompleted = TURNS_PER_RACE;   // igual que al cerrar la esquina 12 (finalizarManiobra)
      poseX = 0; poseY = 0; poseXf = 0.0f; poseYf = 0.0f;   // la Pi falsa ancla la pose de arranque a este (0,0)
      if (!PARK_MEDIA_VUELTA) iniciarEstacionamiento(false);
      else { parkUturnPendiente = true; parkUturnOdom0 = odomMm; contadorEsquina13 = 0; }
      Serial.println("-> PARK_TEST_FINAL: ultima recta (tc 12)");
    } else
    if (pruebaPark && PARK_MODO == PARK_PARALELO && PARK_TEST_DIRECTO) {
      iniciarEstacionando();
    } else if (pruebaPark && PARK_TEST_RETORNO) {
      turnsCompleted = TURNS_PER_RACE + 1;   // tc=13 -> la Pi busca el rosa
      iniciarEstacionamiento(true);
    } else if (pruebaPark && (PARK_TEST_MANO || PARK_TEST_RECTA_COMPLETA)) {
      turnsCompleted = TURNS_PER_RACE;       // tc=12 -> la Pi busca el rosa
      iniciarEstacionamiento(false);
    } else if (rondaObstaculos && piInicioEstacionamiento) {
      estado     = INICIO;
      inicioFase = -1;
      Serial.println("-> INICIO (rosa mayoritario: salir del estacionamiento)");
    }
  }

  // PARK_PUNTA_SOLO_EXTERIOR: en la búsqueda del cajón solo el sonar exterior (sin
  // crosstalk del interior ni del frontal). Aplica a ESTACIONANDO_PUNTA fase 0 y al
  // scan paralelo (ESTACIONANDO fase 0). Al pasar a fase >= 1 vuelven los tres.
  bool parkSoloExterior = PARK_PUNTA_SOLO_EXTERIOR && !PARK_TEST_MANO
                          && ((estado == ESTACIONANDO_PUNTA && puntaFase == 0)
                           || (estado == ESTACIONANDO && parkFase == 0));
  bool paredExtIzq = (estado == ESTACIONANDO_PUNTA) ? puntaParedIzq : parkParedEsIzquierda;
  bool leerL = !parkSoloExterior || paredExtIzq;
  bool leerR = !parkSoloExterior || !paredExtIzq;
  bool leerF = !parkSoloExterior;
  if (parkSoloExterior) {
    static unsigned long ultPingPuntaMs = 0;
    unsigned long desdePing = millis() - ultPingPuntaMs;
    if (desdePing < PARK_PUNTA_PING_MIN_MS) delay(PARK_PUNTA_PING_MIN_MS - desdePing);
    ultPingPuntaMs = millis();
  }

#if FOX_BNO && !defined(FOX_SIL)
  // BNO: leerBNO() y actualizarGyro() ya corrieron al inicio de loop() (sin paquete nuevo no integran).
#else
  mpu.update();
  actualizarGyro();
#endif

  long distL_raw = leerL ? leerDistancia(TRIG_L, ECHO_L) : (long)distL_filtrada;
  long distR_raw = leerR ? leerDistancia(TRIG_R, ECHO_R) : (long)distR_filtrada;
  distL_filtrada = filtroEMA(distL_raw, distL_filtrada);
  distR_filtrada = filtroEMA(distR_raw, distR_filtrada);

  long distL = (long)distL_filtrada;
  long distR = (long)distR_filtrada;

  // Sensor frontal: en ronda de obstáculos alimenta CRUCERO/MANIOBRA; en ronda
  // cerrada sirve para frenar un poco al acercarse a la pared de enfrente
  // (FRONT_SLOWDOWN_CM). Mediana de 3 (rechaza picos) + un EMA suave encima.
  // Apagado = 200 ("nada enfrente") para la lógica; el filtrado conserva su valor.
  long distF_med = leerF ? medianaFront(leerDistancia(TRIG_F, ECHO_F)) : 200;
  if (leerF) distF_filtrada = filtroEMA(distF_med, distF_filtrada);
  long distF = (long)distF_filtrada;

  // Modo FORWARD/REVERSE del próximo giro: se alimenta durante toda la
  // aproximación (SIGUIENDO/RECUPERANDO/CRUCERO) con el sonar exterior.
  if (rondaObstaculos && (estado == SIGUIENDO || estado == RECUPERANDO || estado == CRUCERO)) {
    bool _extIzq;
    long _de = distExteriorGiro(distL, distR, _extIzq);
    actualizarModoGiro(_de, _extIzq ? leerL : leerR);
  }

  switch (estado) {

    // ═══════════════════════════════════════════════════════════════════════════
    // INICIO — solo ronda de obstáculos, solo si la Pi vio rosa mayoritario al
    // arrancar (piInicioEstacionamiento). Maniobra pre-programada en "S" para
    // salir del estacionamiento y entregar el carro a SIGUIENDO alineado con la
    // recta (heading ~0) y con la dirección de giro de la pista ya latcheada.
    //
    // Fases (mismos coast obligatorios que MANIOBRA — invertir el puente H con el
    // motor girando frió un TB6612, 2026-09-01):
    //   -1 INIT   : lee dL/dR (mediana de 3, frescas) y latchea el lado de
    //               salida; si la lectura es decisiva, latchea también la
    //               dirección de giro de TODA la pista (el cajón siempre está en
    //               la pared exterior). anguloGyro := 0 = referencia de la recta.
    //    1 SWING  : servo full hacia el lado de salida, avanza (rampa de PWM)
    //               hasta |anguloGyro| >= INICIO_ANG_OUT_DEG - INICIO_OVERSHOOT_DEG
    //               (INICIO_ANG_ADENTRO_DEG si la Pi mandó isal=2).
    //    2 RECTO  : servo centro, avanza hasta que lateral + R·(1-cos ang) llegue a
    //               INICIO_LAT_AFUERA_MM / INICIO_LAT_ADENTRO_MM (con
    //               INICIO_REVERSA: tramo fijo INICIO_MID_MS). isal=2 aquí -> fase 1.
    //    3 CONTRA : servo full al lado CONTRARIO hasta |ang| <= INICIO_CONTRA_FIN_DEG
    //               y a la fase 6. Con INICIO_REVERSA: solo corrige
    //               INICIO_CONTRA_CORRIGE_DEG y el residuo lo cierra la reversa (4-8).
    //    4 COAST  : motorCoast + servo centro, MANIOBRA_FRENO_MS (antes de reversa).
    //    5 REV-CORRIGE: reversa con hold a 0 y servo saturado, hasta |ang| <=
    //               INICIO_REV_CORR_TOL_DEG (o timeout).
    //    7 PAUSA  : motorCoast + servo centro INICIO_REV_PAUSA_MS (mata la inercia).
    //    8 REV-RECTA: reversa con hold suave el resto de INICIO_REV_MS (presupuesto
    //               total de reversa — colchón por si hay un obstáculo pegado a
    //               la salida del cajón).
    //    6 SETTLE : motorCoast, espera a que deje de rotar, luego finalizarInicio().
    // ═══════════════════════════════════════════════════════════════════════════
    case INICIO: {
      // ── Fase -1: INIT (una vez) ─────────────────────────────────────────────
      if (inicioFase < 0) {
        // Lecturas frescas (mediana de 3): un solo eco perdido devuelve 200 y
        // podría voltear la dirección latcheada para toda la carrera.
        long l1 = leerDistancia(TRIG_L, ECHO_L);
        long l2 = leerDistancia(TRIG_L, ECHO_L);
        long l3 = leerDistancia(TRIG_L, ECHO_L);
        long r1 = leerDistancia(TRIG_R, ECHO_R);
        long r2 = leerDistancia(TRIG_R, ECHO_R);
        long r3 = leerDistancia(TRIG_R, ECHO_R);
        long dL0 = med3(l1, l2, l3);
        long dR0 = med3(r1, r2, r3);

        // El cajón SIEMPRE está sobre la pared exterior. El lateral más corto es
        // esa pared: si es dL, la pared está a la izquierda -> el carro sale
        // girando a la DERECHA (y la pista entera gira a la derecha).
        if (INICIO_REINT_ECO > 0 && min(dL0, dR0) > INICIO_PARED_MAX_CM && inicioReint < INICIO_REINT_ECO) {
          inicioReint++;
          break;
        }
        long dc = dL0 - dR0;                 // <0 => pared a la izq => salir/girar DERECHA
        inicioGirarDer = (dc < 0);

        // Latch de dirección de PISTA para toda la carrera (igual que GIRANDO en
        // la 1ª esquina) — SOLO si la lectura del cajón fue decisiva.
        if (abs(dc) >= INICIO_DIR_MIN_GAP_CM) {
          cajonParedEsIzquierda = (dL0 < dR0);
          cajonParedDetectada   = true;
          direccionIzquierda    = (dL0 > dR0);
          primerGiro            = true;
        }

        anguloGyro     = 0;                  // referencia de la recta / de la maniobra
        anguloObjetivo = 0;
        integralGyro   = 0; prevErrorGyro = 0;
        integralWall   = 0; prevErrorWall = 0;
        inicioFaseMs   = millis();
        inicioFase     = 1;
        inicioAngPico  = 0.0f;
        inicioAdentro  = false;
        inicioTarde    = false;
        inicioY0       = poseYf;
        inicioOdom0    = odomMmF;
        inicio3pHecho  = false; inicioMiraHecho = false;
        motorAdelante();
        // El servo llega a tope ANTES de rodar (una sola vez: con delay en cada
        // loop el chequeo de ángulo corría cada ~100 ms y la fase 1 se pasaba ~25°).
        const bool yaGirado = preServoLado == (inicioGirarDer ? 1 : -1) && millis() - preServoMs >= INICIO_SERVO_ESPERA_MS;
        escribirServo(inicioGirarDer ? SERVO_MIN_DEG : SERVO_MAX_DEG);
        if (yaGirado) inicioFaseMs = millis() - INICIO_SERVO_ESPERA_MS;   // servo ya a tope desde antes del botón: rueda de una vez
        else delay(100);
        Serial.print("INICIO fase 1 SWING salida=");
        Serial.print(inicioGirarDer ? "DER" : "IZQ");
        Serial.print(" dL="); Serial.print(dL0);
        Serial.print(" dR="); Serial.print(dR0);
        Serial.print(" cajonPared=");
        Serial.print(cajonParedEsIzquierda ? "IZQ" : "DER");
        Serial.print(" dirPista=");
        Serial.println(!primerGiro ? "?(ambiguo)" : (direccionIzquierda ? "IZQ" : "DER"));
        break;
      }

      float deltaIni = fabs(anguloGyro);
      if (inicioFase <= 3 && deltaIni > inicioAngPico) inicioAngPico = deltaIni;   // pico (incluye la inercia)

      // ── Fase 1: SWING — saca la nariz hacia el interior ────────────────────
      // isal=2 llega a medio swing (la Pi asienta la lata a ~28°): la S se abre.
      // Tarde (ya en la contravuelta, fase 3, con rumbo aún abierto): vuelve al recto y sigue hasta el lateral de isal=2.
      if (inicioFase == 3 && piSalida == 2 && !inicioAdentro && INICIO_TARDE_MIN_DEG > 0 && deltaIni >= (float)INICIO_TARDE_MIN_DEG) {
        inicioAdentro   = true;
        // Seguir recto a ~72° corre el carro ~0.3 mm a lo largo por cada mm de lateral (n1/s2 y s43 rozan la T1 roja);
        // mejor terminar el giro a ~90° y ahí sí recto.
        inicioTarde     = INICIO_TARDE_OVERSHOOT_DEG >= 0;
        inicioFase      = inicioTarde ? 1 : 2;
        inicioFaseMs    = inicioTarde ? millis() - INICIO_RAMP_MS - INICIO_SERVO_ESPERA_MS : millis();
        inicioOdomRecto = odomMmF;
        Serial.print("INICIO isal=2 TARDE: vuelve al recto ang="); Serial.println(anguloGyro, 1);
        break;
      }
      if (inicioFase <= 2 && piSalida == 2 && !inicioAdentro) {
        inicioAdentro = true;
        Serial.print("INICIO isal=2 (adentro) en fase "); Serial.print(inicioFase);
        Serial.print(" ang="); Serial.println(anguloGyro, 1);
        if (inicioFase == 2 && deltaIni < (float)(INICIO_ANG_ADENTRO_DEG - INICIO_OVERSHOOT_DEG)) {
          inicioFase   = 1;                       // vuelve a tope hasta ~90°
          inicioFaseMs = millis() - INICIO_RAMP_MS - INICIO_SERVO_ESPERA_MS;
        }
      }

      if (inicioFase == 1) {
        unsigned long tSw = millis() - inicioFaseMs;
        bool lento3p = (!inicioGirarDer && INICIO_3P_ANG_IZQ_DEG > 0 && !inicio3pHecho && inicioPwm() > INICIO_3P_PWM);
        unsigned long espera = inicio3pHecho ? INICIO_3P_ESPERA2_MS : INICIO_SERVO_ESPERA_MS;
        int vel = tSw < espera ? 0
                : rampaPWM(tSw - espera, INICIO_RAMP_MS, INICIO_PWM_MIN, lento3p ? INICIO_3P_PWM : inicioPwm());
        motorAdelante();
        escribirServo(inicioGirarDer ? SERVO_MIN_DEG : SERVO_MAX_DEG);   // full hacia el lado de salida
        inicioMotor(vel);
        int angSwing = inicioAdentro ? INICIO_ANG_ADENTRO_DEG : INICIO_ANG_OUT_DEG;
        bool swingListo   = (deltaIni >= (float)(angSwing - (inicioAdentro ? (inicioTarde ? INICIO_TARDE_OVERSHOOT_DEG : inicioGirarDer ? INICIO_ADENTRO_OVERSHOOT_DEG : INICIO_ADENTRO_OVERSHOOT_IZQ_DEG) : INICIO_OVERSHOOT_DEG)));
        bool swingTimeout = (millis() - inicioFaseMs >= INICIO_SWING_TIMEOUT_MS);
        float ang3p = inicioGirarDer ? INICIO_3P_ANG_DEG : INICIO_3P_ANG_IZQ_DEG;
        if (!swingListo && !inicio3pHecho && ang3p > 0 && deltaIni >= ang3p) {
          inicio3pHecho   = true;
          inicioFase      = 11;
          inicioFaseMs    = millis();
          inicioOdomRecto = odomMmF;
          Serial.print("INICIO fase 1: reversa de correccion ang="); Serial.println(anguloGyro, 1);
          break;
        }
        bool mira = !inicioAdentro && piSalida == 0 && INICIO_MIRA_DEG > 0 && !inicioMiraHecho && !swingTimeout;
        bool miraYa = deltaIni >= (float)INICIO_MIRA_DEG
                   || (INICIO_MIRA_TAU_S > 0.0f && deltaIni >= (float)INICIO_MIRA_MIN_DEG
                       && deltaIni + fabsf(gyroRate) * INICIO_MIRA_TAU_S >= (float)INICIO_MIRA_OBJ_DEG);
        if (mira && swingListo && !miraYa) break;   // sigue a tope hasta el mirador
        if (mira && miraYa && (swingListo || INICIO_MIRA_TAU_S > 0.0f)) {
          inicioMiraHecho = true;
          motorCoast();
          escribirServo(centroServo);   // sin seguir girando en el coast
          inicioFase   = 13;
          inicioFaseMs = millis();
          Serial.print("INICIO fase 13: mirador ang="); Serial.print(anguloGyro, 1); Serial.print(" w="); Serial.println(gyroRate, 0);
          break;
        }
        if (swingListo || swingTimeout) {
          escribirServo(centroServo);
          inicioFase      = 2;
          inicioFaseMs    = millis();
          inicioOdomRecto = odomMmF;
          if (swingTimeout) Serial.println("INICIO fase 1: timeout de swing");
        }
        break;
      }

      // ── Fase 13: MIRADOR — detenido a ~60 grados esperando isal; verde adentro sigue a ~90, si no sale por afuera
      if (inicioFase == 13) {
        motorCoast();
        if (piSalida == 2) {
          inicioAdentro = true;
          inicioFase    = 1;
          inicioFaseMs  = millis() - (INICIO_SERVO_ESPERA_MS - INICIO_MIRA_SERVO_MS);   // el servo viene del centro
          Serial.print("INICIO mirador: isal=2 ang="); Serial.println(anguloGyro, 1);
        } else if (piSalida == 1 || millis() - inicioFaseMs >= INICIO_MIRA_MS) {
          escribirServo(centroServo);
          inicioFase      = 2;
          inicioFaseMs    = millis();
          inicioOdomRecto = odomMmF;
          Serial.print("INICIO mirador: afuera isal="); Serial.println(piSalida);
        }
        break;
      }

      // ── Fase 11: reversa corta con el servo al otro tope, y de vuelta al arco ──
      if (inicioFase == 11) {
        motorReversa();
        escribirServo(inicioGirarDer ? SERVO_MAX_DEG : SERVO_MIN_DEG);
        inicioMotor(inicioPwm());
        if (odomMmF > inicioOdomRecto) inicioOdomRecto = odomMmF;   // la reversa cuenta desde donde paró
        if (inicioOdomRecto - odomMmF >= INICIO_3P_REV_MM || millis() - inicioFaseMs >= INICIO_SWING_TIMEOUT_MS) {
          motorCoast();
          inicioFase   = 1;
          inicioFaseMs = millis();   // espera de servo y rampa otra vez
        }
        break;
      }

      // ── Fase 2: RECTO — avanza hasta que el lateral (odometría) más el de la
      //   contravuelta, R·(1-cos ang), llegue al objetivo. Sin reversa ya no hace
      //   falta el tramo fijo de antes (INICIO_MID_MS queda solo para INICIO_REVERSA).
      if (inicioFase == 2) {
        static bool cercaContra = false;   // lazo anterior: latPred a <= INICIO_RECTO_SUELTA_MM del objetivo
        if (millis() - inicioFaseMs < 30) cercaContra = false;
        motorAdelante();
        if (inicioAdentro && INICIO_RECTO_HOLD_KP > 0.0f) {
          float corr = constrain(INICIO_RECTO_HOLD_KP * (INICIO_RECTO_HOLD_DEG - deltaIni),
                                 -INICIO_RECTO_HOLD_MAX, INICIO_RECTO_HOLD_MAX);   // >0: falta girar hacia el lado de salida
          if (cercaContra && corr > INICIO_RECTO_SUELTA_DEG) corr = INICIO_RECTO_SUELTA_DEG;   // no llega a la contravuelta con el servo a tope hacia la isla
          escribirServo((int)lroundf(centroServo + (inicioGirarDer ? -corr : corr)));
        } else {
          escribirServo(centroServo);
        }
        inicioMotor(INICIO_RECTO_PWM > 0 ? INICIO_RECTO_PWM : inicioPwm());
        // Velocidad por odometría (EMA) para el adelanto de frenado.
        static float odomPrev = 0.0f; static unsigned long msPrev = 0; static float vMmS = 0.0f;
        if (millis() - inicioFaseMs < 30) { odomPrev = odomMmF; msPrev = millis(); vMmS = 0.0f; }
        else if (millis() - msPrev >= 30) {
          vMmS += 0.4f * ((odomMmF - odomPrev) * 1000.0f / (float)(millis() - msPrev) - vMmS);
          odomPrev = odomMmF; msPrev = millis();
        }
        bool fin;
        if (INICIO_REVERSA) {
          fin = (millis() - inicioFaseMs >= INICIO_MID_MS);
        } else {
          float lat = fabs(poseYf - inicioY0);
          // Afuera, lead completo cierra la recta en el pico y la contravuelta nace sobre la fila (isen=1). Sin señal cerca, 0.9 no alarga la recta hasta rozar la pared en el 180.
          float kLead = inicioAdentro ? 1.0f : (piSenalSalida ? 0.75f : 0.9f);
          float ls = kLead * INICIO_RECTO_LEAD_S;
          float lead = ls * fabsf(vMmS) * sinf(deltaIni * PI / 180.0f);
          float latPred = lat + INICIO_R_CONTRA_MM * (1.0f - cosf(deltaIni * PI / 180.0f)) + lead;
          float objetivo = inicioAdentro ? INICIO_LAT_ADENTRO_MM : INICIO_LAT_AFUERA_MM;
          const int tf = tofMm[3];
          const unsigned long tfEdad = millis() - PARK_S_TOFT(3);
          const bool tfCorta = inicioAdentro && INICIO_TF_CONTRA_MM > 0 && latPred >= objetivo - INICIO_TF_VENTANA_MM && tf > 0 && tf < 1000 && tfEdad <= 80UL
                               && (float)tf - fabsf(vMmS) * (tfEdad / 1000.0f + INICIO_TF_LEAD_S) <= (float)INICIO_TF_CONTRA_MM;
          const bool dfCorta = inicioAdentro && distF > 0 && distF < INICIO_RECTO_DF_MIN_CM;
          bool tope = (odomMmF - inicioOdomRecto >= INICIO_RECTO_MAX_MM)
                      || (millis() - inicioFaseMs >= INICIO_RECTO_TIMEOUT_MS)
                      || dfCorta || tfCorta;
          fin = (latPred >= objetivo) || tope;
          cercaContra = inicioAdentro && latPred >= objetivo - INICIO_RECTO_SUELTA_MM;
          if (fin) {
            parkPEvf("INICIO2 %s lat%d pred%d tF%d dF%d v%d", latPred >= objetivo ? "LAT" : tfCorta ? "TF" : dfCorta ? "DF" : "TOPE",
                     (int)lat, (int)latPred, tf, (int)distF, (int)vMmS);
            Serial.print("INICIO fase 2 fin: lat="); Serial.print(lat, 0);
            Serial.print(" pred="); Serial.print(latPred, 0);
            Serial.print(" obj="); Serial.print(objetivo, 0);
            Serial.print(" ang="); Serial.print(anguloGyro, 1);
            Serial.print(" dF="); Serial.println(distF);
          }
        }
        if (fin) {
          inicioFase   = 3;
          inicioFaseMs = millis();
        }
        break;
      }

      // ── Fase 3: CONTRA — contravuelta para re-alinear con la recta ─────────
      if (inicioFase == 3) {
        motorAdelante();
        escribirServo(inicioGirarDer ? SERVO_MAX_DEG : SERVO_MIN_DEG);   // full al lado CONTRARIO
        inicioMotor(inicioPwm());
        // Corrige solo INICIO_CONTRA_CORRIGE_DEG desde el pico (o llega al piso de
        // margen si el pico fue chico); el residuo lo cierra la reversa (fase 5).
        // Sin reversa la contravuelta cierra sola hasta ~0 (INICIO_CONTRA_FIN_DEG).
        float angFin  = INICIO_REVERSA
                        ? max((float)INICIO_ENDEREZA_MARGEN_DEG,
                              inicioAngPico - (float)INICIO_CONTRA_CORRIGE_DEG)
                        : (float)INICIO_CONTRA_FIN_DEG;
        // isen y heading negativo: el tick salta de ~7° a ~2° y el asentamiento queda a +12° (cajón).
        // Al otro lado y sin señal cerca, soltar en 7° mete la pared o el cajón.
        if (!INICIO_REVERSA && !inicioAdentro && piSenalSalida && anguloGyro < 0.0f && angFin < 7.0f)
          angFin = 7.0f;
        if (!INICIO_REVERSA && inicioAdentro && anguloGyro * gyroRate < 0.0f) {
          float porInercia = fabsf(gyroRate) * INICIO_CONTRA_CIERRE_S;
          if (porInercia > 18.0f) porInercia = 18.0f;
          if (porInercia > angFin) angFin = porInercia;
        }
        bool alineado = (deltaIni <= angFin);
        bool timeout  = (millis() - inicioFaseMs >= INICIO_CONTRA_TIMEOUT_MS);
        if (alineado || timeout) {
          Serial.print("INICIO fase 3 fin: pico="); Serial.print(inicioAngPico, 1);
          Serial.print(" ang="); Serial.print(anguloGyro, 1);
          Serial.print(" lat="); Serial.println(fabs(poseYf - inicioY0), 0);
          escribirServo(centroServo);
          if (INICIO_REVERSA || !INICIO_SETTLE_MOTOR) motorCoast();
          inicioFaseMs = millis();
          if (INICIO_REVERSA) {
            inicioFase = 4;
          } else {
            inicioFase          = 6;              // settle y a SIGUIENDO
            inicioSettleAngPrev = anguloGyro;
            inicioSettleSampMs  = millis();
            inicioSettleQuieto  = 0;
          }
          if (timeout) Serial.println("INICIO fase 3: timeout de contravuelta");
        }
        break;
      }

      // ── Fase 4: COAST antes de invertir a reversa (protege el TB6612) ──────
      if (inicioFase == 4) {
        motorCoast();
        escribirServo(centroServo);
        if (millis() - inicioFaseMs >= MANIOBRA_FRENO_MS) {
          motorReversa();
          integralRev   = 0; prevErrorRev = 0;
          lastRevHoldMs = millis();
          inicioFase    = 5;
          inicioFaseMs  = millis();
          inicioRevMs   = millis();   // presupuesto total de reversa (fases 5 + 8)
        }
        break;
      }

      // ── Fase 5: REVERSA-CORRIGE — cierra el residuo hasta ~0° ──────────────
      //   Retrocede con el servo saturado hacia el lado que endereza. En cuanto
      //   |anguloGyro| entra a INICIO_REV_CORR_TOL_DEG (o timeout) corta: el
      //   volante NO se deja puesto, si no la inercia de giro lo pasa de 0.
      if (inicioFase == 5) {
        motorReversa();
        aplicarReversaHoldClamp(0.0f, INICIO_REV_OUT_MAX);
        setMotor(INICIO_REV_PWM);
        bool enCero  = (deltaIni <= INICIO_REV_CORR_TOL_DEG);
        bool tCorrig = (millis() - inicioFaseMs >= INICIO_REV_CORR_TIMEOUT_MS);
        if (enCero || tCorrig) {
          Serial.print("INICIO fase 5 fin: ang="); Serial.print(anguloGyro, 1);
          Serial.println(tCorrig && !enCero ? " (timeout)" : "");
          motorCoast();
          escribirServo(centroServo);
          inicioFase   = 7;
          inicioFaseMs = millis();
        }
        break;
      }

      // ── Fase 7: PAUSA — coast con volante al centro, mata la inercia ───────
      //   Motor flotando + servo recto: el carro deja de rotar y de rodar antes
      //   de arrancar la reversa recta (que rampea desde PWM bajo).
      if (inicioFase == 7) {
        motorCoast();
        escribirServo(centroServo);
        if (millis() - inicioFaseMs >= INICIO_REV_PAUSA_MS) {
          motorReversa();
          integralRev   = 0; prevErrorRev = 0;
          lastRevHoldMs = millis();
          inicioFase    = 8;
          inicioFaseMs  = millis();
          Serial.print("INICIO fase 8 REVERSA RECTA: ang="); Serial.println(anguloGyro, 1);
        }
        break;
      }

      // ── Fase 8: REVERSA RECTA con heading-hold suave ───────────────────────
      //   Completa el colchón de INICIO_REV_MS (descontando lo ya retrocedido en
      //   la fase 5, con piso INICIO_REV_RECTO_MIN_MS). Aquí el error es chico,
      //   así que el hold usa el tope normal (REV_HOLD_OUT_MAX).
      if (inicioFase == 8) {
        motorReversa();
        aplicarReversaHold(0.0f);
        setMotor(INICIO_REV_PWM);
        unsigned long yaRev = inicioFaseMs - inicioRevMs;   // ms de reversa en fase 5 + pausa
        unsigned long durRecto = (INICIO_REV_MS > yaRev + INICIO_REV_RECTO_MIN_MS)
                                 ? (INICIO_REV_MS - yaRev) : INICIO_REV_RECTO_MIN_MS;
        if (millis() - inicioFaseMs >= durRecto) {
          motorCoast();
          escribirServo(centroServo);
          inicioFase          = 6;
          inicioFaseMs        = millis();
          inicioSettleAngPrev = anguloGyro;
          inicioSettleSampMs  = millis();
          inicioSettleQuieto  = 0;
        }
        break;
      }

      // ── Fase 6: SETTLE — espera a que deje de rotar y cierra ───────────────
      if (inicioFase == 6) {
        if (INICIO_SETTLE_MOTOR) { motorAdelante(); setMotor(inicioPwm()); } else motorCoast();  // motorCoast deja A1/A2 en LOW
        escribirServo(centroServo);
        unsigned long nowMs = millis();
        if (nowMs - inicioSettleSampMs >= MANIOBRA_SETTLE_SAMPLE_MS) {
          float dtS  = (nowMs - inicioSettleSampMs) / 1000.0f;
          float rate = fabs(anguloGyro - inicioSettleAngPrev) / (dtS > 0.001f ? dtS : 0.001f);
          inicioSettleAngPrev = anguloGyro;
          inicioSettleSampMs  = nowMs;
          if (rate < MANIOBRA_SETTLE_RATE_DPS) inicioSettleQuieto++;
          else                                 inicioSettleQuieto = 0;
        }
        if (inicioSettleQuieto >= INICIO_SETTLE_QUIETO_N
            || nowMs - inicioFaseMs >= MANIOBRA_SETTLE_TIMEOUT_MS) {
          finalizarInicio();
        }
        break;
      }

      break;
    }

    case SIGUIENDO: {
      vigilarSinU();
      if (estado != SIGUIENDO) break;
      if (parkUturnPendiente) {
        vigilarUturn(distL, distR, distF);
        if (estado != SIGUIENDO) break;
      }
      velocidadMotor = (turnsCompleted == 0) ? VEL_INICIAL : MOTOR_MAX;
      if (parkBuscando) velocidadMotor = PARK_APPROACH_PWM;

      // Ronda cerrada: si la pared de ENFRENTE ya está cerca, baja la velocidad
      // en la aproximación para que detectarEsquina() alcance a confirmar qué
      // lado se abre antes de que el carro se pase la esquina.
      if (!rondaObstaculos && distF > 0 && distF < FRONT_SLOWDOWN_CM) {//(millis() - lastTurnTime > 1500)) {
        velocidadMotor = min(velocidadMotor, VEL_APROX_CERRADA);
      }

      // Giro 1 nada más: ya muy cerca de la pared de enfrente -> crawl, para
      // absorber la detección tardía de detectarEsquina (paredFrente) sin raspar.
      if (!rondaObstaculos && turnsCompleted == 0
          && distF > 0 && distF < FRONT_SLOWDOWN2_CM) {
        velocidadMotor = min(velocidadMotor, VEL_APROX2);
      }

      // La Pi confirma que el robot ya atravesó físicamente el obstáculo
      // (evento de un solo frame) -> entrar a RECUPERANDO. Ya no depende de
      // que la cámara simplemente haya dejado de verlo.
      // En ronda ABIERTA (!rondaObstaculos) no hay obstáculos: se ignora el
      // pulso y el carro sigue en puro wall+gyro PID.
      if (piPasado && rondaObstaculos) {
        estado = RECUPERANDO;
        recuperandoEntryMs = millis();
        headingOkSinceMs   = 0;   // el dwell arranca recién cuando se alcance el heading
        integralWall  = 0; prevErrorWall  = 0;
        integralGyro  = 0; prevErrorGyro  = 0;

        // Consumir el pulso.  piPasado es un evento de UN frame en la Pi, pero
        // en el ESP32 se queda en 1 hasta que llega el siguiente mensaje V2
        // (~70-150 ms) y el loop() corre cientos de veces en ese lapso.  Sin
        // esto, si RECUPERANDO sale rápido (headingOk ya se cumple porque el
        // rebase fue casi recto), SIGUIENDO vuelve a entrar a RECUPERANDO en la
        // iteración siguiente con el MISMO pulso viejo -> rebote de estado y
        // reseteo repetido de integrales / patada en la derivada del servo.
        // Un rebase nuevo real llega en otro mensaje y vuelve a poner piPasado=1.
        piPasado = false;

        controlPID(distL, distR);   // ya toma el branch RECUPERANDO (estado ya cambió)
        break;
      }

      controlPID(distL, distR);

      // La Pi dobló la esquina con su línea (prio=1 todo el arco): contarla.
      // Sin esto turnsCompleted no sube y el mapa/estacionamiento se desfasan.
      if (GIRO_PI_CUENTA_DEG > 0.0f && rondaObstaculos && primerGiro
          && !parkBuscando && !parkUturnPendiente && piPriority
          && (lastTurnTime == 0 || (millis() - lastTurnTime) > (piRuta ? GR_GAP_RUTA_MS : GR_GAP_MS))) {
        float sgPi = direccionIzquierda ? 1.0f : -1.0f;
        if (anguloGyro * sgPi >= GIRO_PI_CUENTA_DEG) {
          maniobraGirarDer = !direccionIzquierda;
          maniobraIdealRot = sgPi * (float)AngGiro;
          Serial.print("-> GIRO PI contado ang="); Serial.println(anguloGyro, 1);
          completarTurnoObstaculos();
          break;
        }
      }
      if (GIRO_POSE_CUENTA_DEG > 0.0f && piRuta && rondaObstaculos && primerGiro && !parkBuscando && !parkUturnPendiente
          && turnsCompleted == TURNS_PER_RACE - 1 && isfinite(rutaPka)
          && (lastTurnTime == 0 || (millis() - lastTurnTime) > GR_GAP_RUTA_MS)) {
        float sgPi = direccionIzquierda ? 1.0f : -1.0f, x, y;
        rutaPoseTapete(x, y);
        if (anguloGyro * sgPi >= GIRO_POSE_CUENTA_DEG && seccionTapete(x, y) == rutaSecSalida && alongSalidaMm() >= GIRO_POSE_CUENTA_ALONG_MM) {
          maniobraGirarDer = !direccionIzquierda;
          maniobraIdealRot = sgPi * (float)AngGiro;
          Serial.print("-> GIRO 12 contado por pose ang="); Serial.print(anguloGyro, 1); Serial.print(" along="); Serial.println(alongSalidaMm(), 0);
          completarTurnoObstaculos();
          break;
        }
      }

      // No girar si hay obstáculo activo en Pi.  (El gate de heading ya no
      // hace falta aquí — mientras el chasis sigue desalineado, ese trabajo
      // lo hace el estado RECUPERANDO, que ni siquiera llega a evaluar
      // detectarEsquina() porque vive en otro case del switch.)
      // Excepción: si el obstáculo se pasa por el mismo lado hacia el que
      // ya se sabe que va a girar la pista (piInteriorPass), el giro mismo
      // resuelve el paso — no tiene caso seguir bloqueando. piInteriorPass
      // es false por defecto (sin dirección confirmada aún, o exterior),
      // así que sin eso el comportamiento es idéntico al de siempre.
      bool bloqueadoPorObstaculo = (piPriority || (piMemoryFrames > 0)) && !piInteriorPass;

      // (Limpieza 2026-09-26: aquí había un `chasisAlineado = |ang| < 25°` que se
      //  calculaba pero NUNCA se usaba en la condición de giro; se quitó.)

      if ((millis() - lastTurnTime > cooldownGiro)
          && millis() - timeStart > 500)
      {
        if (rondaObstaculos) {
          if (parkBuscando) {
            // Buscando el cajón de estacionamiento tras el giro 12:
            // NO se entra a CRUCERO ni a MANIOBRA de esquina.
            // Se activa cuando la Pi confirma que el cajón quedó a nuestro lado (piPark == 2)
            // o por timeout de seguridad si la Pi no vio el magenta.
            bool timeoutPark = (millis() - parkBuscandoEntryMs >= PARK_BUSCANDO_TIMEOUT_MS);
            bool piParkReady = (piPark == 2);
            if (piParkReady || timeoutPark) {
              if (timeoutPark && !piParkReady) {
                Serial.println("-> PARK BUSCANDO: Disparo por TIMEOUT (Pi no vio cajon)");
              } else {
                Serial.println("-> PARK BUSCANDO: Disparo por Pi (cajon alineado)");
              }
              iniciarEstacionando();
            }
          } else if (!piPriority && piMemoryFrames <= 0
              && (millis() - ultimoObstaculoMs > POST_DODGE_CRUCERO_GRACE_MS)
              && distF > 0 && distF < FRONT_CRUCERO_CM) {
            contadorFront++;
            if (contadorFront >= esquinaDebounce) {
              entrarCrucero();
              Serial.println("-> CRUCERO");
            }
          } else {
            contadorFront = 0;
          }
        } else {
          // Ronda cerrada: giro continuo de siempre.
          bool giroNormal  = !bloqueadoPorObstaculo && detectarEsquina(distL, distR, distF);
          // Red de seguridad SOLO giro 1: detectarEsquina no disparó y ya
          // estás pegado a la pared de enfrente -> girá igual hacia el hueco.
          // Debounce duro: un glitch de 1-2 frames no alcanza a forzar el giro.
          bool forzadoCond = (turnsCompleted == 0 && !primerGiro
                              && distF > 0 && distF < FRONT_FORCE_GIRO_CM);
          contadorForzado  = forzadoCond ? min(contadorForzado + 1, FORZADO_DEBOUNCE) : 0;
          bool giroForzado = (contadorForzado >= FORZADO_DEBOUNCE);

          if (giroNormal || giroForzado) {
            estado     = GIRANDO;
            anguloGyro = 0;
            if (!primerGiro) {
              direccionIzquierda = (distL > distR);
              primerGiro         = true;
            }
            piPurePursuit = false;   // suspender PP durante el giro
            if (giroForzado && !giroNormal)
              Serial.println("Giro 1 FORZADO (pared de enfrente)");
            Serial.println(direccionIzquierda ? "Giro izquierda" : "Giro derecha");
          }
        }
      }
      break;
    }

    case RECUPERANDO: {
      velocidadMotor = MOTOR_MAX;
      controlPID(distL, distR);   // toma el branch RECUPERANDO de controlPID()

      // Prioridad absoluta durante la recta final: si la Pi ya confirmó que el
      // cajón quedó a nuestro lado (piPark==2), estacionar de inmediato aunque
      // estemos a media esquiva. Nunca dejar que una esquiva desemboque en otra
      // vuelta cuando el objetivo es estacionar.
      if (parkBuscando && piPark == 2) {
        iniciarEstacionando();
        break;
      }

      bool headingOk = abs(errorGyro) < headingSettleDeg;
      // El dwell arranca cuando el heading YA se alcanzó (no desde que entró a
      // RECUPERANDO). Si se pierde, se re-arma.
      if (headingOk) { if (headingOkSinceMs == 0) headingOkSinceMs = millis(); }
      else           { headingOkSinceMs = 0; }
      bool timedOut  = (millis() - recuperandoEntryMs) > recuperandoTimeoutMs;
      bool dwellOk   = (headingOkSinceMs != 0)
                       && (millis() - headingOkSinceMs > recuperandoMinMs);

      // NO se aborta por piPriority: primero recuperar la recta (heading hacia
      // anguloObjetivo). Un obstáculo visto con el chasis todavía chueco suele ser
      // el que ya se pasó, o uno de la recta siguiente por encima de la esquina —
      // abortar aquí mandaba el carro hacia él. Con el chasis derecho, SIGUIENDO/
      // visión lo maneja bien. timedOut acota por si headingOk no llega (esquina
      // real: un lado lee "sin pared" y errorGyro nunca baja del umbral).
      // Sale cuando llevás recuperandoMinMs SEGUIDOS ya alineado (dwellOk implica
      // headingOk), o cuando vence el timeout (esquina real: un lado lee "sin
      // pared" y errorGyro nunca baja del umbral).
      if (dwellOk || timedOut) {
        // A CRUCERO SOLO si hay pared adelante (distF < FRONT_CRUCERO_CM); sin
        // eso -> SIGUIENDO. Antes bastaba piMemoryFrames<=0: cuando `pasado=1`
        // disparaba a media recta (memoria se limpia, sin pared enfrente) el
        // carro commiteaba a CRUCERO->MANIOBRA y giraba contra la pared
        // (recta 3, run 2026-09-07).
        bool paredAdelante = (distF > 0 && distF < FRONT_CRUCERO_CM);
        // parkBuscando: en la recta final NUNCA se entra a CRUCERO (que
        // compromete otra esquina/vuelta). Se vuelve a SIGUIENDO, donde el
        // chequeo de piPark==2 dispara el estacionamiento.
        if (rondaObstaculos && !piPriority && paredAdelante && !parkBuscando) {
          entrarCrucero();
        } else {
          estado = SIGUIENDO;
        }
      }
      break;
    }

    case GIRANDO: {
      float delta = abs(anguloGyro);

      if (turnsCompleted == 0) {
        velocidadMotor = VEL_INICIAL;   // primera curva: lento todo el arco, sin salto
      } else if (delta < 45) velocidadMotor = 145;
      else if (delta < 70)   velocidadMotor = 135;
      else                   velocidadMotor = 115;

      setMotor(velocidadMotor);
      escribirServo(direccionIzquierda ? SERVO_MAX_DEG : SERVO_MIN_DEG);

      if (delta >= AngGiro) {
        escribirServo(centroServo);
        velocidadMotor = 160;

        // Resetear integrales
        integralWall = 0; prevErrorWall = 0;
        integralGyro = 0; prevErrorGyro = 0;

        anguloObjetivo = anguloGyro;
        lastTurnTime   = millis();
        estado         = SIGUIENDO;
        turnsCompleted++;

        if (!MODO_CONTINUO && turnsCompleted >= TURNS_PER_RACE) {
          iniciarTerminando();
        }

        Serial.print("Giro completado ");
        Serial.print(turnsCompleted);
        Serial.print("/");
        Serial.println(TURNS_PER_RACE);
      }
      break;
    }

    // ═══════════════════════════════════════════════════════════════════════════
    // CRUCERO — solo ronda de obstáculos. Recta ya limpia + esquina cerca:
    // va DERECHO por ángulo (mismo control que RECUPERANDO en controlPID) hasta
    // ~FRONT_TURN_CM de la pared, luego MANIOBRA. Si aparece un obstáculo mío,
    // vuelve a SIGUIENDO para esquivarlo.
    // ═══════════════════════════════════════════════════════════════════════════
    case CRUCERO: {
      vigilarSinU();
      if (estado != CRUCERO) break;
      if (parkUturnPendiente) {
        vigilarUturn(distL, distR, distF);
        if (estado != CRUCERO) break;
      }
      velocidadMotor = MOTOR_MAX;
      piPasado = false;   // pulso viejo/rezagado: CRUCERO ya mantiene heading
      // Cerca de la pared -> pura gyro+wall (controlPID lo enruta con cruceroCerca).
      // Lejos -> visión (el centerline todavía va recto).
      // TAMBIÉN gyro-hold si el chasis está chueco (> CRUCERO_STRAIGHTEN_DEG): hay
      // que enderezar antes de la esquina sin importar dF.
      bool _cercaAntes    = cruceroCerca;
      bool _cercaPorFrente = (distF > 0 && distF <= CRUCERO_GYRO_CM);
      bool _cercaPorChueco = (fabs(anguloGyro) > CRUCERO_STRAIGHTEN_DEG);
      cruceroCerca = _cercaPorFrente || _cercaPorChueco;
      if (cruceroCerca && !_cercaAntes && _cercaPorFrente
          && fabs(anguloGyro) < CRUCERO_STRAIGHTEN_DEG) {
        // Cortamos visión por el frontal CON el chasis ~recto: adopta el heading
        // actual como referencia (lo que visión dejó, recto) y no vuelvas al
        // anguloObjetivo viejo. Si entramos a gyro-hold por estar CHUECO, NO
        // hacer esto -> ese heading es justo el que hay que corregir.
        // Clamp: sin él este adopt llegó a +14.8° (run 747) -> acumulación.
        anguloObjetivo = constrain(anguloGyro, -MANIOBRA_AO_CLAMP_DEG, MANIOBRA_AO_CLAMP_DEG);
        integralGyro   = 0;
        prevErrorGyro  = 0;
      }
      controlPID(distL, distR);

      // Sale a SIGUIENDO por un obstáculo SOLO si NO hay pared adelante
      // (distF >= FRONT_CRUCERO_CM: la entrada a CRUCERO fue un eco falso, ya
      // pasó). Con pared adelante estás comprometido con la esquina: la lata es
      // de la recta siguiente mal clasificada o ruido, y esquivarla en la boca
      // mata la maniobra (orillas696 g5).
      bool _paredAdelanteCru = (distF > 0 && distF < FRONT_CRUCERO_CM);
      bool _hayLataMia = (piPriority || piMemoryFrames > 0);
      // Salida normal (orillas696 intacto): lata mía y NO hay pared adelante ->
      // la entrada a CRUCERO fue un eco ya pasado, a esquivar.
      bool _saleClaro = _hayLataMia && !_paredAdelanteCru;
      // Salida run-2026-09-07: lata mía CON "pared adelante", pero recién entré a
      // CRUCERO y el chasis está recto -> NO es una esquina en la que esté
      // comprometido (esas se aproximan con tiempo y enderezando); ese dF corto
      // es la lata. Devolver a SIGUIENDO para esquivarla. La ventana + el gate de
      // ángulo dejan el commit de orillas696 (carro ya aproximando, chueco) intacto.
      bool _saleLata  = _hayLataMia && _paredAdelanteCru
                        && (millis() - cruceroEntryMs) < CRUCERO_YIELD_LATA_MS
                        && fabs(anguloGyro) < CRUCERO_YIELD_ANG_DEG;
      if (_saleClaro || _saleLata) {
        estado = SIGUIENDO;             // apareció obstáculo mío -> a esquivarlo
        resetVigilanciaEsquina();
        break;
      }

      bool paredAbierta = (distL > umbralPared || distR > umbralPared);

      // ── Vigilancia de "caídas" del lateral (ver comentario junto a
      // LATERAL_WATCH_CM más arriba) ── arranca al entrar a la ventana y ya no
      // se desactiva por jitter de dF; solo se resetea al entrar a CRUCERO o
      // al disparar la maniobra. Vigila el lateral hacia el que YA se sabe que
      // gira la pista (primerGiro latcheado desde la curva 1); si aún no se
      // sabe (curva 1), usa paredAbierta (cualquier lado) como fallback.
      if (!lateralWatchActivo && distF > 0 && distF <= LATERAL_WATCH_CM) {
        lateralWatchActivo = true;
        lateralOpenStreak  = 0;
      }
      if (lateralWatchActivo) {
        // ── Latch de dirección de aproximación ── el PRIMER lado que sostenga
        // apertura APROX_DIR_LATCH_FRAMES frames seguidos. Se lee aquí (dF ~70->50)
        // donde el lateral aún da el hueco real, antes de que el cono de sonido
        // se lockee en un obstáculo cercano de la esquina. No se re-evalúa.
        if (direccionAproxLatch == 0) {
          aproxOpenStreakIzq = (distL > umbralPared) ? aproxOpenStreakIzq + 1 : 0;
          aproxOpenStreakDer = (distR > umbralPared) ? aproxOpenStreakDer + 1 : 0;
          if (primerGiro) {
            // Dirección ya conocida (misma en toda la pista): basta con confirmar
            // que ESTA es una esquina (cualquier lado sostuvo apertura).
            if (aproxOpenStreakIzq >= APROX_DIR_LATCH_FRAMES
                || aproxOpenStreakDer >= APROX_DIR_LATCH_FRAMES)
              direccionAproxLatch = direccionIzquierda ? 1 : 2;
          } else {
            // 1ª esquina: la dirección SÍ sale de qué lado abrió.
            if      (aproxOpenStreakIzq >= APROX_DIR_LATCH_FRAMES) direccionAproxLatch = 1;
            else if (aproxOpenStreakDer >= APROX_DIR_LATCH_FRAMES) direccionAproxLatch = 2;
          }
        }

        bool ladoVigilado = primerGiro
            ? (direccionIzquierda ? (distL > umbralPared) : (distR > umbralPared))
            : paredAbierta;
        if (ladoVigilado) {
          lateralOpenStreak++;
          // Cuenta la caída UNA vez, al confirmarse (no en cada frame que sigue
          // abierto) — LATERAL_OPEN_DEBOUNCE frames seguidos, no 1 solo, porque
          // distL/distR solo tienen EMA (sin mediana como distF) y un eco malo
          // aislado puede cruzar umbralPared en un único frame.
          if (lateralOpenStreak == LATERAL_OPEN_DEBOUNCE) {
            lateralDropCount++;
            if (lateralDropCount >= LATERAL_DROP_MIN) giroSucioArmado = true;
          }
        } else {
          lateralOpenStreak = 0;
        }
      }

      // Preview de la decisión para elegir el UMBRAL frontal: REVERSE dispara ya
      // pegado a la pared (FRONT_TURN_REV_CM), FORWARD necesita espacio para el
      // arco (FRONT_TURN_FWD_CM, ancho). `_de` = distancia a la pared EXTERIOR
      // del giro (la que SÍ existe), igual que la calcula decidirManiobra().
      // El modo sale de giroModoFwd (actualizarModoGiro, con histéresis y memoria
      // de la aproximación) y decidirManiobra usa ESE mismo modo.
      bool _revPrev = !giroModoFwd;
      int _umbralFront = _revPrev ? FRONT_TURN_REV_CM : FRONT_TURN_FWD_CM;

      // Esquina del cajón de estacionamiento (turno 4/8/12): el obstáculo chico
      // + el borde del cajón generan eco errático del lateral entre 60-100cm
      // (a veces el sonido pasa por el hueco, a veces rebota en el borde) --
      // por debajo de 40cm el frontal salió limpio y monotónico en los logs, así
      // que ahí se ignora la lateral por completo y se depende solo del
      // frontal con el umbral REV fijo. Resto de los giros: la maniobra sigue
      // exigiendo pared lateral ABIERTA, o giroSucioArmado como red de
      // seguridad si el cajón tapara el lateral en otra esquina no prevista.
      bool esquinaConCajon = ((turnsCompleted % 4) == 3);
      // _laAprox / _muyCerca: subidos del else — ahora la rama del cajón también
      // los usa (ver ECO DE REOJO abajo).
      bool _laAprox  = (direccionAproxLatch != 0);
      bool _muyCerca = (distF > 0 && distF <= FRONT_TURN_REV_CM);
      long _dfPrevLoop = cruceroDfPrev;   // continuidad del frontal (ver FWD_SIN_LATERAL_CM)
      cruceroDfPrev    = distF;
      bool enLaPared;
      int  debounceNecesario;
      if (esquinaConCajon) {
        // Umbral según el preview FWD/REV, igual que las demás esquinas. Antes era
        // FRONT_TURN_REV_CM fijo: orillas948 giro 4 llegó pegado a la exterior
        // (dL=14 -> FORWARD), esperó a dF=17 y el arco de frente se incrustó en la
        // pared (fase 1 sin salida). En la ventana ancha de FORWARD se exige
        // !_hayLataMia (un cono a 50-75 cm no es la pared); REVERSE queda como estaba.
        //
        // ECO DE REOJO (orillas1040 giro 4): la ventana ancha de FORWARD NO puede
        // confiar en el frontal sola, y no es mala suerte: es geometría. El preview
        // solo elige FORWARD cuando la pared exterior está a _de < HUG_CM (20 cm).
        // A esa distancia el haz del HC-SR04 (+-15°) raspa ESA MISMA pared y
        // devuelve un eco a _de/sin(15°) = _de*3.86, o sea < 77 cm: SIEMPRE dentro
        // de la ventana de 75. Medido en 1040: tras esquivar el rojo el carro quedó
        // a dR=12-18 de la exterior; dF leyó 200 con el chasis chueco, saltó a 80 en
        // el frame exacto en que se puso paralelo (ang=-1.02) y volvió a 197 en
        // cuanto la maniobra lo rotó 20°. Disparó a dF=62 con la esquina a ~2 m y la
        // cámara sin ver NADA adelante (0 detecciones, drop=0 sucio=0 alat=0).
        // Por eso FORWARD exige evidencia lateral de que la esquina existe. REVERSE
        // (<= 25 cm) queda igual: ahí el fantasma ya no alcanza y el borde del cajón
        // sí puede tapar el lateral. _muyCerca queda como última red.
        enLaPared         = (distF > 0 && distF <= _umbralFront
                             && (_revPrev || _muyCerca
                                 || (!_hayLataMia
                                     && (paredAbierta || giroSucioArmado || _laAprox))));
        debounceNecesario = CRUCERO_FRONT_DEBOUNCE;
      } else {
        // !_hayLataMia: si la cámara ve una lata `mia`, ese dF corto ES la lata
        // (cono del tramo), no la pared de la esquina -> no dispares el giro por
        // el frontal (run 2026-09-07: 6+ MANIOBRA falsas encadenadas, cada una a
        // dF~25 con un rojo/verde enfrente). El _saleLata de arriba ya la mandó
        // a SIGUIENDO a esquivar; cruceroLargo sigue como red anti-atasco.
        // _laAprox: en la aproximación (dF ~70->50) SÍ vimos el hueco de la
        // esquina abrirse de forma sostenida (APROX_DIR_LATCH_FRAMES) -> es una
        // esquina real aunque AHORA el lateral esté tapado por un obstáculo
        // cercano. Habilita el disparo por el frontal sin exigir paredAbierta en
        // este frame. Sigue exigiendo distF <= _umbralFront y !_hayLataMia.
        // (_laAprox se declara arriba, fuera del if)
        // PEGADO A LA PARED DE FRENTE: gira aunque el lateral NUNCA confirme la
        // apertura de la esquina. Pasa cuando el carro llega aplastado contra la
        // pared INTERIOR tras esquivar (el lateral interior no se despega ->
        // paredAbierta/_laAprox/giroSucioArmado nunca se arman) -> antes el carro
        // se metía de frente hasta la pared y solo lo sacaba cruceroLargo 7 s
        // después, ya incrustado (run 2026-09-09 giro 2, dF=2). Mismo criterio
        // que la rama del cajón: frontal <= REV_CM, debounce CRUCERO_FRONT.
        // !_hayLataMia sigue: si es una lata, _saleLata ya la mandó a esquivar.
        // (_muyCerca se declara arriba, fuera del if)
        // FORWARD sin evidencia lateral: pared de enfrente cerca y CONTINUA
        // (ver FWD_SIN_LATERAL_CM). Un salto de la lectura corta la racha.
        bool _frenteContinuo = (_dfPrevLoop > 0 && labs(distF - _dfPrevLoop) <= FWD_FRENTE_SALTO_CM);
        bool _fwdFrente      = !_revPrev && FWD_SIN_LATERAL_CM > 0
                               && distF <= FWD_SIN_LATERAL_CM && _frenteContinuo;
        enLaPared         = (distF > 0 && distF <= _umbralFront
                             && (paredAbierta || giroSucioArmado || _laAprox || _muyCerca || _fwdFrente)
                             && !_hayLataMia);
        debounceNecesario = (paredAbierta || _laAprox) ? CRUCERO_PARED_DEBOUNCE
                                                       : CRUCERO_FRONT_DEBOUNCE;
      }
      // Ya en la ventana de la pared (dF <= REV_CM): el debounce de 3-5 lecturas son
      // ~150-250 ms = 6-9 cm a la velocidad de crucero, o sea el carro disparaba a
      // dF ~15 en vez de a 25 y el pivote arrancaba tarde/incrustado. Aquí ya no
      // hay fantasma posible (el eco de reojo cae a >75), así que se confirma rápido.
      if (_muyCerca && debounceNecesario > CRUCERO_MUY_CERCA_DEBOUNCE)
        debounceNecesario = CRUCERO_MUY_CERCA_DEBOUNCE;
      bool cruceroLargo = (millis() - cruceroEntryMs) > CRUCERO_TIMEOUT_MS;  // red de seguridad
      // gapOk: dos MANIOBRA reales nunca caen < MANIOBRA_MIN_GAP_MS (la maniobra
      // + aproximación ya tarda varios s). Si el trigger por frontal quiere
      // disparar antes, es fantasma (run 2026-09-07). NO gatea cruceroLargo.
      bool gapOk = (millis() - lastTurnTime) > MANIOBRA_MIN_GAP_MS;

      // La Pi puede pedir girar ANTES de la última fila; no después.
      int grUmbral = GR_FRONT_CM;
      if (piGf > grUmbral) grUmbral = piGf;
      int grMin    = max(GR_MIN_FRONT_CM, grUmbral - GR_VENTANA_CM);
      bool enLaParedGr = false;
      if (giroRapidoPermitido()) {
        // Recto según la IMU y ya pasada la última fila (+5 cm): no hace falta
        // la naranja ni que el lateral se abra.
        bool _recto = fabs(anguloGyro) <= GR_RECTO_DEG;
        bool _piEsquina = piEsquina && (millis() - lastPiMsgMs) < GR_PI_ESQUINA_MS;
        enLaParedGr = (distF > 0 && distF <= grUmbral && distF >= grMin
                       && !_hayLataMia
                       && (_recto || paredAbierta || giroSucioArmado || _laAprox
                           || _muyCerca || _piEsquina));
      }
      if (enLaParedGr) contadorGrFront++;
      else             contadorGrFront = 0;

      // lastTurnTime queda en 0 hasta la primera vuelta: si no, los 6 s
      // cuentan desde el arranque y la esquina 1 (≈4.5 s) nunca entra.
      bool gapGr = (lastTurnTime == 0) || ((millis() - lastTurnTime) > GR_GAP_MS);
      bool holguraInicio = (inicioFinMs == 0)
                           || ((millis() - inicioFinMs) > INICIO_HOLGURA_GIRO_MS);
      if (!parkUturnPendiente
          && giroRapidoPermitido() && gapGr && holguraInicio
          && contadorGrFront >= CRUCERO_PARED_DEBOUNCE) {
        bool _fueSucioGr = giroSucioArmado;
        entrarGiroRapido(distL, distR);
        resetVigilanciaEsquina();
        if (_fueSucioGr) Serial.println(" GIRO_RAPIDO SUCIO");
        break;
      }
      // Pegado a la exterior (que es como llega el giro rápido) la MANIOBRA de
      // frente abre su ventana a ~75 cm y le ganaba al arco antes de los 50: con
      // giro rápido, MANIOBRA solo entra si ya se pasó su ventana sin confirmar.
      bool _grPendiente = giroRapidoPermitido() && distF > grMin;

      if (enLaPared) contadorFront++;
      else           contadorFront = 0;

      // Ida normal con giro rápido: la esquina es el arco de frente. No hay
      // reversa de acomodo (MANIOBRA) ni por timeout.
      // Con giro rápido y la ventana ya pasada (la Pi soltó tarde, dF < grMin):
      // sin esto el carro seguía de frente hasta la pared. Cae a la MANIOBRA.
      bool _grPerdido = giroRapidoPermitido() && distF > 0 && distF < grMin
                        && contadorFront >= debounceNecesario && gapOk;
      if ((!giroRapidoPermitido() || _grPerdido)
          && ((contadorFront >= debounceNecesario && gapOk && !_grPendiente) || cruceroLargo)) {
        bool _fueSucio = giroSucioArmado;
        decidirManiobra(distL, distR);   // decisión DEFINITIVA, latcheada (usa direccionAproxLatch)
        resetVigilanciaEsquina();        // latch consumido; la próxima esquina lo re-latchea
        maniobraFase  = -1;              // MANIOBRA hará el phase-init
        piPurePursuit = false;
        estado        = MANIOBRA;
        Serial.print("-> MANIOBRA dir="); Serial.print(maniobraGirarDer ? "DER" : "IZQ");
        Serial.print(maniobraReversa ? " REVERSA" : " FORWARD");
        Serial.print(" distExt="); Serial.print(maniobraDistExt);
        Serial.print(" distF=");   Serial.print(distF);
        Serial.print(_fueSucio ? " SUCIO" : "");
        Serial.println(cruceroLargo ? " TIMEOUT" : "");
      }
      break;
    }

    // ═══════════════════════════════════════════════════════════════════════════
    // GIRO_RAPIDO — pivote adelante en lazo cerrado (sin coast/backoff/settle).
    // ═══════════════════════════════════════════════════════════════════════════
    case GIRO_RAPIDO: {
      maniobraGirarDer = maniobraGirarDerGr;
      float err = grObjetivo - anguloGyro;
      int pwmGr = (fabs(err) > 20.0f) ? GR_PWM : GR_PWM_FIN;
      motorAdelante();
      int servoGr = constrain(centroServo + (int)(GR_KP * err - GR_KD * gyroRate), SERVO_MIN_DEG, SERVO_MAX_DEG);
      // Giro a la derecha + verde adelante: el lado de paso es la izquierda
      // (exterior). El servo no baja del piso, así el arco no se mete en la lata.
      bool verdeAdelante = piGv && (millis() - lastPiMsgMs < 500);
      if (verdeAdelante && maniobraGirarDerGr) {
        int piso = centroServo - GR_VERDE_ABRE;
        if (servoGr < piso) servoGr = piso;
      }
      escribirServo(servoGr);
      setMotor(pwmGr);

      if (fabs(err) <= GR_TOL_DEG) grHold++;
      else                         grHold = 0;

      bool grTimeout = (millis() - grEntryMs) >= GR_TIMEOUT_MS;
      if (grHold >= GR_HOLD_N || grTimeout) {
        maniobraIdealRot = grObjetivo;
        maniobraGirarDer  = maniobraGirarDerGr;
        completarTurnoObstaculos();
        Serial.print("GIRO_RAPIDO completada");
        if (grTimeout) Serial.print(" TIMEOUT");
        Serial.println();
      }
      break;
    }

    // ═══════════════════════════════════════════════════════════════════════════
    // MANIOBRA — solo ronda de obstáculos. Reemplaza al giro continuo.
    //   decide (1 vez): dirección = lado con hueco (>umbralPared). FORWARD vs
    //   REVERSE según la distancia a la pared EXTERIOR (la que SÍ existe).
    //   Máquina de fases (los coast evitan freír el puente H por "plugging",
    //   reventó un TB6612 así 2026-09-01):
    //     0 COAST         : (solo REV) frena — venía de frente de CRUCERO —
    //                       MANIOBRA_FRENO_MS, luego arranca reversa -> fase 1
    //     1 PIVOTE        : servo (contrario si REV) + motor, con rampa, hasta EXIT_DEG
    //                       (REV atascada -> fase 3: frena y termina de frente)
    //     2 COAST-FIN     : frena tras el pivote -> fase 4.
    //     4 RETROCESO-POST: motor en reversa — MANIOBRA_BACKOFF_MS si venía REV
    //                       con holgura (maniobraRetroceso), MANIOBRA_BACKOFF_FWD_MS
    //                       si FWD. -> fase 5
    //     5 COAST         : frena tras el retroceso, luego cierra
    //     3 FRENAR-Y-FWD  : coast, luego re-arranca el pivote de frente
    //     7 REV-RECTA     : (FORWARD sin espacio) reversa recta hasta FWD_REARMA_CM -> 3
    //   Fin: endereza, resetea (recta nueva desde 0), turnsCompleted++, SIGUIENDO.
    // ═══════════════════════════════════════════════════════════════════════════
    case MANIOBRA: {
      if (!maniobraDecidida) decidirManiobra(distL, distR);   // safety (normalmente CRUCERO ya decidió)

      if (maniobraFase < 0) {   // phase-init (una vez por maniobra)
        // Clamp: en la aproximación a la esquina el wall-panic (dR~2-6, servo a
        // tope) mete un pico de +6-10° en anguloGyro en 2-3 frames, y fase-0 lo
        // captura como si fuera la inclinación real (run 748: chasis venía a ~+8,
        // capturó +18.7). Eso envenena maniobraIdealRot -> el residual sale ~10°
        // mal -> finalizarManiobra deja el heading mal -> la recta siguiente
        // arranca chueca -> pico más grande la próxima -> muere en ~8 vueltas.
        // El chasis real entrando a la esquina no pasa de ~±8 (mantuvo eso toda
        // la recta). Un pico transitorio se recorta; una entrada REAL chueca se
        // recorta también pero ahí el residual + RECUPERANDO terminan de cuadrar.
        maniobraInclinacionEntrada = constrain(anguloGyro,
                                     -MANIOBRA_INCL_ENTRADA_MAX_DEG,
                                      MANIOBRA_INCL_ENTRADA_MAX_DEG);
        // Rotación ideal (con signo) para cuadrar con la recta nueva = 90° menos
        // lo que ya venías inclinado hacia el giro. Se usa AngGiro (90), NO el
        // ANG_GIRO_MANIOBRA_FWD (84): ese 84 es un ajuste de inercia para el
        // TIMING del pivote fwd, no la geometría real de la recta.
        {
          float _sg = maniobraGirarDer ? -1.0f : 1.0f;
          maniobraIdealRot = _sg * constrain(AngGiro - maniobraInclinacionEntrada * _sg, 70.0f, 110.0f);
        }
        // REV -> coast (0) -> pivote en reversa (1)
        // FWD -> pivote de frente (1) directo (mismo sentido que CRUCERO, sin coast)
        if (maniobraReversa || maniobraRetrocedeAntes) {
          maniobraFase   = 0;
          maniobraFaseMs = millis();
          motorCoast();
        } else {
          motorAdelante();
          anguloGyro       = 0;
          maniobraPivoteMs = millis();
          maniobraFase     = 1;
        }
      }

      float delta = abs(anguloGyro);
      // Ángulo objetivo ajustado por la inclinación de entrada: derecha=negativo,
      // izquierda=positivo (empírico). Ya inclinado hacia el giro -> gira menos.
      float signoGiro = maniobraGirarDer ? -1.0f : 1.0f;
      int   angBaseManiobra = maniobraReversa ? AngGiro : ANG_GIRO_MANIOBRA_FWD;   // fwd gira menos (más inercia)
      float anguloObjetivoManiobra = constrain(angBaseManiobra - maniobraInclinacionEntrada * signoGiro, 70.0f, 110.0f);
      const float EXIT_DEG = anguloObjetivoManiobra - MANIOBRA_OVERSHOOT_DEG;   // sale antes: la inercia completa

      // ── Fase 0: FRENAR (el motor viene de frente de CRUCERO) antes de invertir ─
      if (maniobraFase == 0) {
        motorCoast();
        escribirServo(centroServo);
        if (millis() - maniobraFaseMs >= MANIOBRA_FRENO_MS) {
          motorReversa();                 // motor parado -> arranca en reversa
          anguloGyro       = 0;
          integralRev      = 0;           // PID de reversa limpio para el pivote de lazo cerrado
          prevErrorRev     = 0;
          lastRevHoldMs    = millis();
          maniobraPivoteHold = 0;
          maniobraPivoteMs = millis();
          maniobraFaseMs   = millis();
          // FORWARD sin espacio -> reversa recta (7); si no, pivote en reversa (1)
          maniobraFase     = maniobraRetrocedeAntes ? 7 : 1;
        }
        break;
      }

      // ── Fase 7: REVERSA RECTA para hacer espacio al arco FORWARD ──────────
      //   Heading-hold a 0 (rumbo de entrada) hasta dF >= FWD_REARMA_CM o
      //   timeout; luego fase 3 (coast) -> arco FORWARD (fase 1).
      if (maniobraFase == 7) {
        motorReversa();
        aplicarReversaHold(0.0f);
        setMotor(MANIOBRA_BACKOFF_VEL);
        bool espacio = (distF_filtrada >= FWD_REARMA_CM);
        bool tout    = (millis() - maniobraFaseMs >= FWD_REARMA_TIMEOUT_MS);
        if (espacio || tout) {
          Serial.print("MANIOBRA: reversa recta hecha dF="); Serial.print((long)distF_filtrada);
          Serial.print(" ang="); Serial.print(anguloGyro, 1);
          Serial.println(tout && !espacio ? " (TIMEOUT) -> arco FORWARD" : " -> arco FORWARD");
          motorCoast();
          escribirServo(centroServo);
          maniobraFase   = 3;
          maniobraFaseMs = millis();
        }
        break;
      }

      // ── Fase 1: PIVOTE ───────────────────────────────────────────────────
      if (maniobraFase == 1) {
        // Pivote REV atorado o timeout (ver MANIOBRA_PIVOTE_ACEPTA_DEG): cerca
        // del objetivo se acepta; lejos, frena y termina de frente.
        if (maniobraReversa) {
          bool tout    = (millis() - maniobraPivoteMs) > MANIOBRA_REV_TIMEOUT_MS;
          bool atorado = giroAtorado(maniobraPivoteMs, MANIOBRA_ATORO_GRACIA_MS,
                                     maniobraAtoroAng, maniobraAtoroMs);
          if (tout || atorado) {
            float falta = fabs(maniobraIdealRot - anguloGyro);
            Serial.print("MANIOBRA: pivote REV "); Serial.print(atorado ? "ATORADO" : "TIMEOUT");
            Serial.print(" ang="); Serial.print(anguloGyro, 1);
            Serial.print(" falta="); Serial.print(falta, 1);
            motorCoast();
            escribirServo(centroServo);
            maniobraFaseMs = millis();
            if (falta <= MANIOBRA_PIVOTE_ACEPTA_DEG) {
              Serial.println(" -> se acepta");
              maniobraFase = 2;
            } else {
              Serial.println(" -> freno -> forward");
              maniobraReversa = false;
              maniobraFase    = 3;
            }
            break;
          }
        }

        if (maniobraReversa) {
          unsigned long tR = millis() - maniobraPivoteMs;
          int vel = rampaPWM(tR, MANIOBRA_RAMP_MS, MANIOBRA_VEL_MIN, MANIOBRA_VEL_REV);
          // LAZO CERRADO: el servo se controla contra el objetivo REAL
          // (maniobraIdealRot, con signo) en vez de ir a tope fijo. errPivote = lo
          // que falta rotar; al acercarse el servo se centra solo y el chasis se
          // detiene EN el ángulo -> ya no depende de la inercia + overshoot fijo.
          float errPivote = maniobraIdealRot - anguloGyro;
          if (fabs(errPivote) < MANIOBRA_PIVOTE_SLOW_DEG)
            vel = min(vel, MANIOBRA_VEL_MIN);   // crawl fino cerca del objetivo
          motorReversa();
          // Anti-scrub: los primeros ms el servo va al centro (la rueda ya rueda
          // antes de cargar el lock) y recién ahí entra el PID. Ver MANIOBRA_SERVO_*.
          if (tR < MANIOBRA_SERVO_RETRASO_MS) escribirServo(centroServo);
          else aplicarReversaHoldClamp(maniobraIdealRot, MANIOBRA_PIVOTE_OUT_MAX);
          setMotor(vel);
        } else {
          if      (delta < 45)            velocidadMotor = 165;
          else if (delta < EXIT_DEG - 20) velocidadMotor = 145;
          else                            velocidadMotor = 100;   // último tramo: crawl
          motorAdelante();
          escribirServo(maniobraGirarDer ? SERVO_MIN_DEG : SERVO_MAX_DEG);    // servo hacia el giro
          setMotor(velocidadMotor);
        }

        bool pivoteListo;
        if (maniobraReversa) {
          // Convergido: dentro de tolerancia del objetivo por varios loops seguidos.
          // El lazo sigue corrigiendo (si se pasa, regresa), así que N loops dentro =
          // asentado EN el ángulo, no sólo de paso. Sin corte anticipado ni overshoot.
          if (fabs(maniobraIdealRot - anguloGyro) <= MANIOBRA_PIVOTE_TOL_DEG)
            maniobraPivoteHold++;
          else
            maniobraPivoteHold = 0;
          pivoteListo = (maniobraPivoteHold >= MANIOBRA_PIVOTE_HOLD_N);
        } else {
          pivoteListo = (delta >= EXIT_DEG);   // FWD: sin cambio (tope + coast)
        }
        if (pivoteListo) {
          maniobraFase   = 2;
          maniobraFaseMs = millis();
          motorCoast();
          escribirServo(centroServo);
        }
        break;
      }

      // ── Fase 2: FRENAR tras el pivote ───────────────────────────────────
      //   REV pegado (sin holgura) -> cierra. Resto (holgura o FWD) -> fase 4.
      //   MANIOBRA 13 -> fase 4 siempre (retrocede hasta la pared del lote).
      if (maniobraFase == 2) {
        motorCoast();
        escribirServo(centroServo);
        if (millis() - maniobraFaseMs >= MANIOBRA_FRENO_MS) {
          if (maniobraRetroceso || !maniobraReversa || esManiobra13()) {
            motorReversa();               // motor parado -> arranca en reversa
            maniobraFaseMs      = millis();
            maniobraFase4AngIni = anguloGyro;   // referencia (setpoint) del heading-hold de reversa
            integralRev   = 0;                  // PID de reversa limpio para esta fase 4
            prevErrorRev  = 0;
            lastRevHoldMs = millis();
            maniobraFase        = 4;
            if (esManiobra13()) {
              Serial.print("MANIOBRA 13: retroceso a la pared del lote distExt=");
              Serial.println(maniobraDistExt);
            }
          } else {
            iniciarSettleManiobra();      // esperar a que deje de rotar -> cierra
          }
        }
        break;
      }

      // ── Fase 4: RETROCESO-POST — toma distancia de la recta nueva ─────────
      //   Retrocede recto con heading-hold de lazo cerrado (aplicarReversaHold):
      //   el servo se corrige para mantener maniobraFase4AngIni en vez de quedar
      //   fijo al centro -> ya NO acumula el giro "hacia adentro". Sale solo por
      //   tiempo (backoffMs); el PID mantiene el rumbo, así que puede reversear
      //   largo y estable sin cortarse por yaw.
      if (maniobraFase == 4) {
        motorReversa();
        bool m13 = esManiobra13();
        unsigned long tF4 = millis() - maniobraFaseMs;
        if (m13 && MANIOBRA_13_CUADRAR_MS > 0 && tF4 >= MANIOBRA_BACKOFF_13_MS) {
          escribirServo(centroServo);              // cuadrar: empuja con la cola plana contra la pared del lote
        } else {
          aplicarReversaHold(maniobraFase4AngIni); // lazo cerrado: reversa RECTA (antes: servo al centro)
        }
        setMotor(m13 ? MANIOBRA_BACKOFF_13_VEL : MANIOBRA_BACKOFF_VEL);
        unsigned long backoffMs;
        // 2026-09-16: el retroceso de la MANIOBRA 13 escala con la pared exterior.
        // Era fijo (1350 ms) y por eso en los casos lejanos no alcanzaba a TOCAR
        // la pared del lote, que es justo lo que el comentario de la constante
        // pedía calibrar. Arriba de MANIOBRA_BACKOFF_13_FAR_CM se le suman
        // MANIOBRA_BACKOFF_13_MS_POR_CM por cada cm extra. Debajo del umbral no
        // cambia nada: ahí ya llegaba y se quedaba empujando, que es lo correcto.
        if (m13) {
          backoffMs = MANIOBRA_BACKOFF_13_MS + MANIOBRA_13_CUADRAR_MS;
          if (maniobraDistExt > MANIOBRA_BACKOFF_13_FAR_CM) {
            backoffMs += (unsigned long)((maniobraDistExt - MANIOBRA_BACKOFF_13_FAR_CM)
                                         * MANIOBRA_BACKOFF_13_MS_POR_CM);
          }
          if (backoffMs > MANIOBRA_BACKOFF_13_MAX_MS) backoffMs = MANIOBRA_BACKOFF_13_MAX_MS;
        }
        else if (!maniobraReversa)                             backoffMs = MANIOBRA_BACKOFF_FWD_MS;
        else if (maniobraDistExt > MANIOBRA_BACKOFF_FAR_CM)    backoffMs = MANIOBRA_BACKOFF_FAR_MS;
        else                                                  backoffMs = MANIOBRA_BACKOFF_MS;
        if (millis() - maniobraFaseMs >= backoffMs) {
          motorCoast();
          maniobraFaseMs = millis();
          maniobraFase   = 5;
        }
        break;
      }

      // ── Fase 5: FRENAR tras el retroceso, luego SETTLE ──────────────────
      if (maniobraFase == 5) {
        motorCoast();
        escribirServo(centroServo);
        if (millis() - maniobraFaseMs >= MANIOBRA_FRENO_MS) iniciarSettleManiobra();
        break;
      }

      // ── Fase 6: SETTLE — espera a que el carro DEJE de rotar antes de cerrar ─
      //   El pivote (sobre todo REV + backoff) entrega con velocidad angular:
      //   finalizarManiobra() zeraba anguloGyro con el carro girando -> la
      //   recuperación arrancaba desde una mentira y sobre-corregía 40-100°
      //   (runs 716/718/719, el carro terminaba encajado contra una pared).
      //   Coast + servo centro; se cierra recién cuando |ΔanguloGyro/Δt| baja de
      //   MANIOBRA_SETTLE_RATE_DPS por MANIOBRA_SETTLE_QUIETO_N samples, o al
      //   vencer MANIOBRA_SETTLE_TIMEOUT_MS.
      if (maniobraFase == 6) {
        motorCoast();
        escribirServo(centroServo);
        unsigned long nowMs = millis();
        if (nowMs - maniobraSettleSampMs >= MANIOBRA_SETTLE_SAMPLE_MS) {
          float dtS  = (nowMs - maniobraSettleSampMs) / 1000.0f;
          float rate = fabs(anguloGyro - maniobraSettleAngPrev) / (dtS > 0.001f ? dtS : 0.001f);
          maniobraSettleAngPrev = anguloGyro;
          maniobraSettleSampMs  = nowMs;
          if (rate < MANIOBRA_SETTLE_RATE_DPS) maniobraSettleQuieto++;
          else                                 maniobraSettleQuieto = 0;
        }
        if (maniobraSettleQuieto >= MANIOBRA_SETTLE_QUIETO_N
            || nowMs - maniobraSettleMs >= MANIOBRA_SETTLE_TIMEOUT_MS) {
          finalizarManiobra();
        }
        break;
      }

      // ── Fase 3: FRENAR (tras pivote REV fallido o tras la fase 7), luego arco de frente
      if (maniobraFase == 3) {
        motorCoast();
        escribirServo(centroServo);
        if (millis() - maniobraFaseMs >= MANIOBRA_FRENO_MS) {
          motorAdelante();
          maniobraPivoteMs = millis();
          maniobraFase     = 1;          // vuelve al pivote, ahora de frente
        }
        break;
      }
      break;
    }

    // ═══════════════════════════════════════════════════════════════════════════
    // TERMINANDO — tras la última vuelta: maneja como SIGUIENDO (sin esquinas)
    // durante TERMINANDO_MS para entrar al área de salida, luego frena.
    // ═══════════════════════════════════════════════════════════════════════════
    case TERMINANDO: {
      terminando(distL, distR);
      break;
    }

    // ═══════════════════════════════════════════════════════════════════════════════
    // ESTACIONANDO — Estacionamiento en paralelo en reversa (Obstacle Challenge)
    // ═══════════════════════════════════════════════════════════════════════════
    case ESTACIONANDO: {
      if (parkFase == 8) {
        motorCoast();
        escribirServo(centroServo);
        break;
      }
      // Sónar lateral del cajón CRUDO, igual que ESTACIONANDO_PUNTA (2026-09-15:
      // se quitó la mediana de 3). Los picos de 55-106 cm por multipath ya no se
      // cuelan: la clasificación de la fase 0 los marca como "lectura alta"
      // (PARK_PUNTA_SALTO_MAX_CM) y no tocan base ni error, y tanto la bajada
      // (PARK_CAIDA_N) como el hueco (PARK_GAP_N) piden 2 lecturas seguidas.
      // La mediana además retrasaba un frame el flanco del poste.
      long  extRaw          = parkParedEsIzquierda ? distL_raw : distR_raw;
      bool  posteSintetico  = false;
#if FOX_US_DE_TOF && FOX_TOF
      // ToF inválido sobre el poste (orillas71/72, 2026-11-17): justo en el poste 1 el ToF exterior dio -1
      // (poste a ~7 cm + pared a ~27 cm en el mismo cono), que leerDistancia() vuelve 200 = "sin eco", y el
      // poste no contaba. Escaneando a ~27 cm de la pared el Short siempre lee la pared: un inválido ahí es el
      // poste, se toma como bajada.
      if (PARK_TOF_INVALIDO_POSTE && parkFase == 0 && parkBaseN >= PARK_BASE_N
          && tofMm[parkParedEsIzquierda ? 0 : 1] <= 0 && parkBase > (float)(PARK_CAIDA_CM + 2)) {
        posteSintetico = true;
        extRaw = max(1L, (long)(parkBase - PARK_CAIDA_CM - 1));
      }
#endif
      float haciaPared      = parkParedEsIzquierda ? 1.0f : -1.0f;  // >0 hacia la pared (izq = +deg)
      int   servoHaciaPared = parkParedEsIzquierda ? SERVO_MAX_DEG : SERVO_MIN_DEG;      // tope hacia la pared exterior
      int   servoDesdePared = parkParedEsIzquierda ? SERVO_MIN_DEG : SERVO_MAX_DEG;      // contravuelta hacia el interior
      parkExtRaw = extRaw;
#if FOX_TOF
      if (PARK_PL_TOF_ANCLA && (parkFase == 0 || parkFase == 1)) parkPlMideMadera();
      if (PARK_PL_REF_PARED) parkPlMidePared(haciaPared);
      if (parkPlFrenteHabilitado()) parkPlMideFrente(haciaPared);
#endif
      if (piPark >= 1) parkRosaVisto = true;

#if FOX_TOF && FOX_ENCODER
      // ── Fase 70: REPLAY de orillas445 (PARK_G_AUTO = 2): los mismos tramos por encoder ───────────────
      // volante (0 centro, +1 hacia la pared, -1 al otro lado), sentido (+1 adelante) y mm de la corrida a mano.
      // El tramo 0 arranca en movimiento desde la bajada de la madera 2. Solo corta antes por ToF <= PARK_R_SEGURO_MM.
      if (parkFase == 70) {
        {   // pose por encoder + BNO (x a lo largo del cajon desde la bajada de la madera 2)
          const float dOd = odomMmF - parkPOd; parkPOd = odomMmF;
          const float a = (anguloGyro - parkRumboRef) * 0.0174533f;
          parkPX += dOd * cosf(a); parkPY += dOd * sinf(a);
        }
        static const int8_t RSRV[] = {0, 1, 0, -1, 1, -1};
        static const int8_t RDIR[] = {1, -1, -1, -1, 1, -1};
        static const float  RMM[]  = {139, 158, 140, 79, 41, 35};
        const int RN = PARK_R_TRAMOS_ENC;   // los primeros tramos por encoder; despues manda el BNO + ToF (fase 52 en adelante)
        if (parkRLeg >= RN) {
          motorCoast();
          parkFase = 52; parkSLeg = 2; parkSMov = false; parkSPausa = PARK_PL_PAUSA_MS; parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.println("R -> acomodo por BNO + ToF (fase 52)");
          break;
        }
        const int srv = RSRV[parkRLeg] == 0 ? centroServo : (RSRV[parkRLeg] > 0 ? servoHaciaPared : servoDesdePared);
        const int dir = RDIR[parkRLeg];
        if (!parkRMov) {
          motorCoast();
          // Rodando contra el tramo nuevo el volante a tope gira el carro al reves y derrapa (922 en XS: 39 mm, -6.6 grados): centro hasta casi parar.
          const int srvP = (fabsf(encVelMmS) >= PARK_R_GIRO_V_MAX && (encVelMmS > 0.0f) != (dir > 0)) ? centroServo : srv;
          if (srvP != ultimoServo) {
            parkSPausa = max((unsigned long)PARK_PL_PAUSA_MS, (unsigned long)(PARK_PL_PAUSA_LAG_MS + PARK_PL_PAUSA_MS_GRADO * abs(srvP - ultimoServo)));
            parkFaseMs = millis();
          }
          escribirServo(srvP);
          static unsigned long t0Quieto = 0;   // tramo 0 con PARK_R_T0_PARADO: quieto de verdad antes de avanzar
          const bool t0Para = parkRLeg == 0 && PARK_R_T0_PARADO;
          if (!t0Para || fabsf(encVelMmS) > PARK_R_T0_V_PARADO) t0Quieto = millis();
          if (millis() - parkFaseMs >= max(parkSPausa - min(parkSPausa, (unsigned long)PARK_PL_PAUSA_SOLAPE_MS), (unsigned long)MANIOBRA_FRENO_MS) && fabsf(encVelMmS) < 40.0f
              && (!t0Para || millis() - t0Quieto >= (unsigned long)PARK_R_T0_QUIETO_MS)) {
            if (t0Para) parkPEv("T0 parado");
            parkRMov = true; parkROd0 = odomMmF; parkFaseMs = millis();
            Serial.print("R tramo "); Serial.print(parkRLeg); Serial.print(dir > 0 ? " ADELANTE " : " REVERSA ");
            Serial.print(srv); Serial.print(" mm="); Serial.println(RMM[parkRLeg], 0);
          }
          break;
        }
        if (dir > 0) motorAdelante(); else motorReversa();
        // Carrera: el tramo 0 (adelante, volante al centro en la prueba) sostiene el rumbo del carril: el escaneo llega a la
        // madera 2 entrando en diagonal a la pared (orillas531: 15 grados) y el replay supone que arranca paralelo.
        if (parkRLeg == 0 && PARK_R_T0_RUMBO && parkGSesion && (!PARK_TEST_GUIADO || PARK_TEST_REVERSA)) servoRumboPark(parkRumboRef);
        else escribirServo(srv);
        const float hecho = fabsf(odomMmF - parkROd0);
        const float v = fabsf(encVelMmS), coast = v * v / (2.0f * PARK_R_XS_COAST_A);
        const bool tbOk = tofMm[2] > 0 && millis() - PARK_S_TOFT(2) <= 80UL;
        // mm que quedan al corte mas cercano; -1 = sin rapido (sin ToF trasero sano)
        float remLibre = -1.0f;
        if (parkRLeg == 2 && tbOk && tofMm[2] >= PARK_R_RECTA_TB_LIBRE)
          remLibre = min(min(PARK_R_RECTA_MAX_MM - hecho, parkRY0 + PARK_R_Y0_TB_EXTRA_MM - fabsf(parkPY)), (float)tofMm[2] - (parkParedEsIzquierda ? PARK_R_X_MIN_TB_PIZQ : PARK_R_X_MIN_TB));   // frena hacia el corte real (X MIN por ToF), no hacia y0 ni x de la pose
        else if (parkRLeg == 1 && tofEstado[2] == 'o' && millis() - PARK_S_TOFT(2) <= 80UL
                 && (tofMm[2] <= 0 || tofMm[2] >= PARK_R_RECTA_TB_LIBRE))   // sin eco = nada en rango (602: 1a lectura >= 412)
          remLibre = min((parkRT1 - fabsf(anguloGyro - parkRumboRef)) / PARK_R_T1_DEG_MM, PARK_R_T1_MAX_MM - hecho);
        {
          static int extra = 0; static float od0 = 0.0f; static unsigned long t0 = 0; static int legPrev = -1;
          if (legPrev != parkRLeg || millis() - parkFaseMs < 30UL) { extra = 0; od0 = odomMmF; t0 = millis(); legPrev = parkRLeg; }
          if (millis() - t0 >= (unsigned long)PARK_PL_ATASCO_MS) {
            extra = (fabsf(odomMmF - od0) < PARK_PL_ATASCO_MM) ? min(extra + PARK_PL_ATASCO_PASO, PARK_PL_ATASCO_MAX) : 0;
            od0 = odomMmF; t0 = millis();
          }
          const float f = (srv == centroServo) ? 0.0f : 1.0f;
          parkPisoMov = (int)lroundf(PARK_PL_PISO_RECTO + f * (PARK_PL_PISO_LOCK - PARK_PL_PISO_RECTO));
          parkArranquePwm = max(PARK_PL_ARRANQUE_PWM, parkPisoMov);
          const int base = (parkRLeg == 0) ? PARK_G_PWM : ((dir > 0) ? PARK_PL_PWM_FWD : PARK_PL_PWM_REV);
          if (parkRLeg == 0 && parkRSepN >= 2) remLibre = parkRXs - parkPX;   // XS ya calculado; antes de eso va a base
          const float remCorteT0 = min(parkRXs - parkPX - coast, 260.0f - hecho);
          const bool rapidoT0 = PARK_R_T0_PWM_LEJOS > PARK_R_T0_PWM && parkRSepN >= 2
                               && remCorteT0 > PARK_R_T0_LENTO_MM;
          const int pwmT0 = rapidoT0 ? PARK_R_T0_PWM_LEJOS : PARK_R_T0_PWM;
          const int mando = (parkRLeg == 0) ? (PARK_R_T0_PARADO ? pwmT0 : (PARK_R_T0_LIBRE && remLibre >= 0.0f) ? max(base, PARK_R_PWM_LIBRE) : base)   /* 904: con la zona de frenado gateaba 50 mm a PARK_G_PWM; el corte XS ya descuenta el coast (2700 mm/s2) */
                                            : parkMandoLibre(base, remLibre, dir, 70 * 16 + parkRLeg);
          setMotor(min(mando + extra, 255));
          parkArranquePwm = 0; parkPisoMov = 0;
        }
        if (parkRLeg == 0) {   // separacion: lecturas de pared (no madera) despues de la madera 2
          const int sd = parkParedEsIzquierda ? 0 : 1;
          const float r = (float)tofMm[sd];
          // 1009: el tramo 0 recruza la madera 2 (parkGPared=-1 deja entrar todo): SEP 209 vs base 333 -> y0 133, quedo 3 cm afuera. Sin lecturas < base-margen: y0 158-170 en 962/991/998/1002/1009, las buenas igual.
          if (PARK_S_TOFT(sd) != parkRSepMs && r > 0.0f && r >= parkGPared - PARK_G_SUBIDA_MM && r < 700.0f
              && !(PARK_R_SEP_BASE_MARGEN > 0.0f && parkRSepBase > 0.0f && r < parkRSepBase - PARK_R_SEP_BASE_MARGEN)) {
            parkRSepMs = PARK_S_TOFT(sd);
            parkRSep = (parkRSepN == 0) ? r : 0.6f * parkRSep + 0.4f * r; parkRSepN++;
            if (parkRSepN >= 2) {
              parkRExtra0 = 0.0f;
              const float sepU = (PARK_R_SEP_BASE_MARGEN > 0.0f && parkRSepBase > 0.0f) ? max(parkRSep, parkRSepBase - PARK_R_SEP_BASE_MARGEN) : parkRSep;
              parkRY0 = constrain(sepU - PARK_R_D_MM, PARK_R_Y0_MIN_MM, PARK_R_Y0_MAX_MM);
              // T1 segun la deriva esperada de la recta; el arco del tramo 1 (radio fijo) escala dx/dy con T1.
              const float t1Ref = PARK_S_T1 - PARK_R_T1_ANT_DEG;   // DX/DY_EXT se midieron a este T1 (61)
              const float t1Base = PARK_R_T1_MAX_DEG;
              const float sB = sinf(t1Ref * DEG_TO_RAD), cB = 1.0f - cosf(t1Ref * DEG_TO_RAD);
              float dy1 = PARK_R_DY_EXT_MM, dx1 = PARK_R_DX_EXT_MM;
              for (int it = 0; it < 2; it++) {
                const float lRecta = max(0.0f, parkRY0 - dy1) / PARK_R_RECTA_DY_MM;
                const float deriva = min(PARK_R_DERIVA_A + PARK_R_DERIVA_K * lRecta, PARK_R_DERIVA_MAX);
                parkRT1 = min(t1Base, PARK_R_TH0_OBJ_DEG - deriva)
                          - max(0.0f, (PARK_R_SEP_CERCA_MM - sepU) * 0.1f * PARK_R_T1_POR_CM);
                parkRT1 = max(parkRT1, PARK_R_T1_MIN_DEG);
                dx1 = PARK_R_DX_EXT_MM * sinf(parkRT1 * DEG_TO_RAD) / sB;
                dy1 = PARK_R_DY_EXT_MM * (1.0f - cosf(parkRT1 * DEG_TO_RAD)) / cB;
              }
              parkRXs = PARK_R_X0_MM + dx1 + PARK_R_K_RECTA * max(0.0f, parkRY0 - dy1);
            }
          }
        }
        const bool tfOk = tofMm[3] > 0 && millis() - PARK_S_TOFT(3) <= 80UL;
        const char *why = nullptr;
        if (parkRLeg == 0 && parkPX + coast >= parkRXs) why = "XS";
        else if (parkRLeg == 0 && hecho >= 260.0f) why = "MM tope";
        else if (parkRLeg == 2 && hecho >= PARK_R_RECTA_MAX_MM) why = "MM";
        else if (parkRLeg == 1 && fabsf(anguloGyro - parkRumboRef) + fabsf(gyroRate) * PARK_R_T1_LEAD_S >= parkRT1 + PARK_R_T1_PASADO_DEG) why = "T1 BNO";   // 455: por encoder llego solo a 52. Rumbo predicho: con PWM_REV 100 llega a 53-81 grados/s y se pasaba 9-13 (908-922) vs 3-6 antes
        else if (parkRLeg == 1 && hecho >= PARK_R_T1_MAX_MM) why = "T1 tope mm";
        else if (parkRLeg == 2 && fabsf(parkPY) >= parkRY0 + (tbOk ? PARK_R_Y0_TB_EXTRA_MM : 0.0f)) why = "Y0";   // fabsf: y sale + o - segun el lado de la pared (577-582: y +234..249, el Y0 nunca cortaba y la recta seguia hasta X MIN)
        else if (parkRLeg == 2 && (tbOk ? tofMm[2] <= (parkParedEsIzquierda ? PARK_R_X_MIN_TB_PIZQ : PARK_R_X_MIN_TB) : parkPX <= PARK_R_X_MIN_MM)) why = "X MIN";   // 623: pose x inflada por patinaje en 70/1 cortaba con ToF 233
        else if (parkRLeg == 2 && tbOk && tofMm[2] <= PARK_R_RECTA_TB_SEG) why = "ToF ATRAS recta";   // 445: recta hasta ToF trasero ~110
        else if (dir < 0 && tbOk && tofMm[2] <= PARK_R_SEGURO_MM) why = "ToF ATRAS";
        else if (dir > 0 && parkRLeg > 0 && tfOk && tofMm[3] <= PARK_R_SEGURO_MM) why = "ToF FRENTE";
        else if (millis() - parkFaseMs >= 5000UL) why = "TIMEOUT";
        if (why) {
          motorCoast();
          parkPEv(why);
          { char mp[40]; snprintf(mp, sizeof(mp), "POSE x %d y %d", (int)lroundf(parkPX), (int)lroundf(parkPY)); parkPEv(mp); }
          if (parkRLeg == 0) {
            char m[64]; snprintf(m, sizeof(m), "SEP %d n%d xs %d y0 %d T1 %.1f b%d", (int)lroundf(parkRSep), parkRSepN, (int)lroundf(parkRXs), (int)lroundf(-parkRY0), parkRT1, (int)lroundf(parkRSepBase));
            parkPEv(m); Serial.println(m);
          }
          Serial.print("R tramo "); Serial.print(parkRLeg); Serial.print(" fin ("); Serial.print(why); Serial.print(") mm=");
          Serial.print(hecho, 0); Serial.print(" yaw="); Serial.print(anguloGyro - parkRumboRef, 1);
          Serial.print(" tB="); Serial.print(tofMm[2]); Serial.print(" tF="); Serial.println(tofMm[3]);
          parkRLeg++; parkRMov = false; parkSPausa = PARK_PL_PAUSA_MS; parkFaseMs = millis();
        }
        break;
      }
#endif

#if FOX_TOF && FOX_ENCODER
      // ── Fases 60-61: PARK_TEST_GUIADO (ver arriba) ──────────────────────────
      if (parkFase == 60) {
        if (!parkGLadoOk && odomMmF - parkGOd0 >= 100.0f) {   // ya sin la mano: pared = lado con lectura 80-700 (la menor si hay dos)
          const int l = tofMm[0], r = tofMm[1];
          const bool lOk = l > 80 && l < 700, rOk = r > 80 && r < 700;
          if (lOk || rOk || odomMmF - parkGOd0 >= 400.0f) {
            if (lOk || rOk) parkParedEsIzquierda = lOk && (!rOk || l < r);
            parkGLadoOk = true; parkGPared = -1.0f; parkGErr = 0.0f;
            parkPEv(parkParedEsIzquierda ? "PARED IZQ" : "PARED DER");
          }
        }
        const int side = parkParedEsIzquierda ? 0 : 1;
        const bool nuevo = PARK_S_TOFT(side) != parkGTofMs; parkGTofMs = PARK_S_TOFT(side);
        const float r = (float)tofMm[side], od = odomMmF - parkGOd0;
        bool parar = false; const char *why = "";
        if (nuevo && r > 0) {
          if (parkGSub == 0 && parkGPared > 0.0f && r <= parkGPared - PARK_G_BAJADA_MM && od > 30.0f) {
            parkGSub = 1; parkGOdB1 = od; parkGRumbo = parkGRef;   // maderas: rumbo recto del arranque (orillas447: la bajada de la madera 1 entro al error y lo abrio +5 grados)
            parkPEv("MADERA1");
            Serial.print("G MADERA 1 od="); Serial.print(od, 0); Serial.print(" r="); Serial.println(r, 0);
          } else if (parkGSub == 1 && r >= parkGPared - PARK_G_SUBIDA_MM) {
            parkGSub = 2;
            parkPEv("HUECO");
            Serial.print("G HUECO od="); Serial.print(od, 0); Serial.print(" r="); Serial.println(r, 0);
          } else if (parkGSub == 2 && r <= parkGPared - PARK_G_BAJADA_MM && od - parkGOdB1 >= 200.0f && PARK_TEST_GUIADO && PARK_TEST_REVERSA) {
            parkGSub = 5; parkGOdBorde = od; parkGRumbo = parkGRef;   // como carrera: pasa la madera 2, se para y la busca en reversa (fase 63)
            parkPEv("MADERA2 ida");
            Serial.print("G MADERA 2 (ida) od="); Serial.print(od, 0); Serial.print(" r="); Serial.print(r, 0); Serial.println(" -> la paso y la busco en reversa");
          } else if (parkGSub == 2 && r <= parkGPared - PARK_G_BAJADA_MM && od - parkGOdB1 >= 200.0f) {
            if (PARK_G_AUTO == 2) {   // REPLAY: el tramo 0 (adelante 139 mm) cuenta desde esta bajada, sin parar
              parkFase = 70; parkRLeg = 0; parkRMov = true; parkROd0 = odomMmF; parkFaseMs = millis(); parkRumboRef = parkGRef;
              parkRSep = -1.0f; parkRSepN = 0; parkRExtra0 = 0.0f; parkRT1 = PARK_S_T1 - PARK_R_T1_ANT_DEG;
              parkPX = 0.0f; parkPY = 0.0f; parkPOd = odomMmF; parkRXs = PARK_R_XS_DEF_MM; parkRY0 = PARK_R_XS_DEF_MM;   // paralelo = rumbo del arranque
              parkPEv("MADERA2");
              Serial.print("G MADERA 2 od="); Serial.print(od, 0); Serial.print(" r="); Serial.println(r, 0);
              Serial.println("R REPLAY 445: tramo 0 ADELANTE centro mm=139");
              break;
            }
            if (PARK_G_AUTO) { parkGSub = 3; parkGOdBorde = od; Serial.print("G MADERA 2 od="); Serial.print(od, 0); Serial.print(" r="); Serial.println(r, 0); }
            else { parar = true; why = "MADERA 2"; }
          } else if (parkGSub == 3 && r >= PARK_G_TABLA_MM + 90.0f) {
            parkGSub = 4; parkGOdBorde = od; parkRumboRef = parkGRumbo;
            Serial.print("G BORDE madera 2 od="); Serial.print(od, 0); Serial.print(" r="); Serial.println(r, 0);
          }
          { const bool limpia = parkGErrPared(r);
            if ((parkGSub == 0 || parkGSub == 2) && limpia && (parkGPared < 0.0f || r > parkGPared - PARK_G_BAJADA_MM))
              parkGPared = parkGPared < 0.0f ? r : 0.8f * parkGPared + 0.2f * r; }
        }
        if (parkGSub == 3 && od - parkGOdBorde >= 150.0f) {   // no vio el borde: lo supone 40 mm despues de la bajada
          parkGSub = 4; parkGOdBorde += 40.0f; parkRumboRef = parkGRumbo; Serial.println("G borde no visto: supuesto bajada+40");
        }
        if (parkGSub == 4) {
          const float v = max(encVelMmS, 0.0f), coast = v * v / (2.0f * PARK_S_COAST_A);
          const float obj = PARK_S_TOF_EJE_MM + PARK_G_E_MM - PARK_S_BORDE_OFS_MM;
          if (od - parkGOdBorde + coast >= obj) {
            motorCoast(); escribirServo(centroServo);
            parkFase = 50; parkSLeg = 0; parkSMov = false; parkSPausa = PARK_PL_PAUSA_MS; parkFaseMs = millis(); parkOdom0 = odomMm;
            Serial.print("G DISPARO: tras borde "); Serial.print(od - parkGOdBorde, 0); Serial.print(" obj="); Serial.print(obj, 0);
            Serial.print(" v="); Serial.print(v, 0); Serial.println(" -> maniobra (fases 50-59)");
            parkGLog();
            break;
          }
        }
        if (parkGSub == 5) {   // PARK_TEST_REVERSA: sigue con el rumbo de la pared hasta pasar la madera 2 y se para
          const float v = max(encVelMmS, 0.0f), coast = v * v / (2.0f * PARK_S_COAST_A);
          if (od - parkGOdBorde + coast >= PARK_TEST_REV_PASA_MM) {
            motorCoast(); escribirServo(centroServo);
            parkFase = 63; parkGSub = 0; parkFaseMs = millis(); parkRevBase = 0.0f; parkRevDrop = 0;
            parkPEv("REV parar");
            Serial.print("G PASO madera 2 +"); Serial.print(od - parkGOdBorde, 0); Serial.println(" mm -> para y la busca en reversa");
            break;
          }
        }
        if (!parar && od >= PARK_G_MAX_MM) { parar = true; why = "SIN MADERA 2 (tope)"; }
        if (parar && parkGSesion && !PARK_TEST_GUIADO) { finalizarPark(why); break; }   // carrera: sin volante a mano, cierra
        if (parar) {
          motorCoast(); parkGSrv = centroServo; escribirServo(centroServo);
          parkFase = 61; parkFaseMs = millis();
          Serial.print("G "); Serial.print(why); Serial.print(" od="); Serial.print(od, 0); Serial.print(" r="); Serial.print(r, 0);
          Serial.print(" v="); Serial.print(encVelMmS, 0); Serial.println(" -> PARADO. Mano: i/d/c volante, m marca, z cero");
          parkGLogMs = 0; parkGLog();
          break;
        }
        motorAdelante();
        parkGVolante();
        setMotor(PARK_G_PWM);
        parkGLog();
        break;
      }
      if (parkFase == 61) {
        motorCoast();
        while (Serial.available() > 0 || parkGPiCmd > 0) {
          const char c = parkGPiCmd > 0 ? "idcmz"[constrain(parkGPiCmd, 1, 5) - 1] : (char)Serial.read();
          if (parkGPiCmd > 0) { parkGPiCmd = 0; Serial.print("G (wifi) "); }
          if (c == 'i' || c == 'I')      { parkGSrv = SERVO_MAX_DEG; Serial.println("G VOLANTE izquierda"); }
          else if (c == 'd' || c == 'D') { parkGSrv = SERVO_MIN_DEG; Serial.println("G VOLANTE derecha"); }
          else if (c == 'c' || c == 'C') { parkGSrv = centroServo;   Serial.println("G VOLANTE centro"); }
          else if (c == 'm' || c == 'M') { Serial.print("G MARCA "); Serial.println(++parkGMarca); }
          else if (c == 'z' || c == 'Z') { parkGOd0 = odomMmF; parkGRef = anguloGyro; Serial.println("G CERO"); }
        }
        escribirServo(parkGSrv);
        parkGLog();
        break;
      }
      // ── Fase 63: PARK_TEST_REVERSA. Parado tras pasar la madera 2 -> la busca en reversa como la fase 42 de carrera ──
      if (parkFase == 63) {
        const int side = parkParedEsIzquierda ? 0 : 1;
        if (parkGSub == 0) {   // carrera: se para (M2 alineado) antes de la reversa
          motorCoast(); escribirServo(centroServo);
          if (fabsf(encVelMmS) < 15.0f && millis() - parkFaseMs >= 300UL) { parkGSub = 1; parkFaseMs = millis(); parkGOdBorde = odomMmF; parkPEv("REV busca"); }
          parkGLog();
          break;
        }
        motorReversa();
        setMotorTope(PARK_GEOM_BUSCA_PWM, PARK_GEOM_TOPE);
        { const float obj = parkGRef + (PARK_TEST_COMO_1045 ? (parkParedEsIzquierda ? 1.0f : -1.0f) * PARK_TEST_1045_RUMBO_DEG : 0.0f);   // 1045: nariz hacia la pared
          float out = -(PARK_KP_ANG * (obj - anguloGyro) - PARK_KD_RATE * gyroRate);   // rumbo de la pared, en reversa el volante va al reves
          out = constrain(out, (float)-PARK_SERVO_MAX, (float)PARK_SERVO_MAX);
          escribirServo(constrain(centroServo + (int)out, SERVO_MIN_DEG, SERVO_MAX_DEG)); }
        if (parkGOdBorde - odomMmF > 900.0f || millis() - parkFaseMs > 6000UL
            || (tofMm[2] > 0 && tofMm[2] <= PARK_R_SEGURO_MM && millis() - PARK_S_TOFT(2) <= 80UL)) {
          motorCoast(); escribirServo(centroServo); parkGSrv = centroServo;
          parkFase = 61; parkFaseMs = millis();
          parkPEv("REV sin madera"); Serial.println("G REVERSA: no vio la madera 2 -> PARADO");
          break;
        }
        const unsigned long muestra = PARK_S_TOFT(side);
        if (encVelMmS < -15.0f && muestra != parkGTofMs && millis() - muestra <= 80UL) {   // mismo criterio que la fase 42
          parkGTofMs = muestra;
          const float r = (float)tofMm[side];
          if (r > 0.0f && r < 700.0f && (parkGPared <= 0.0f || r - parkGPared >= -85.0f) && !(parkRevBase > 0.0f && r <= parkRevBase * 10.0f - PARK_G_BAJADA_MM))
            parkRevBase = parkRevBase > 0.0f ? 0.5f * parkRevBase + 0.05f * r : r * 0.1f;
          const bool madera = r > 0.0f && parkRevBase > 0.0f && r <= parkRevBase * 10.0f - PARK_G_BAJADA_MM;
          parkRevDrop = madera ? parkRevDrop + 1 : 0;
          if (parkRevDrop >= 2) {
            parkPEvf("M2 tof reversa prueba r%d base%d v%d", (int)r, (int)(parkRevBase * 10.0f), (int)encVelMmS);
            Serial.print("G MADERA 2 en reversa r="); Serial.print(r, 0); Serial.print(" v="); Serial.println(encVelMmS, 0);
            const float ref = parkGRef;
            iniciarParkGuiadoEnMadera2(); parkROd0 -= PARK_G_REV_EDGE_MM; parkPX = PARK_G_REV_EDGE_MM;   // igual que la carrera
            parkRSepBase = parkRevBase * 10.0f;
            parkRumboRef = ref; parkGRef = ref; parkGRumbo = ref;   // paralelo = la pared de la prueba (en carrera, el carril)
            break;
          }
        }
        parkGLog();
        break;
      }
#endif

      const int alejarPwm = direccionIzquierda && PARK_UTURN_CCW_ALEJAR_PWM > 0
                             ? (int)PARK_UTURN_CCW_ALEJAR_PWM
                             : PARK_UTURN_ALEJAR_PWM > 0 ? (int)PARK_UTURN_ALEJAR_PWM : PARK_RETORNO_PWM_MIN;
      // ── Fase 26: ALEJARSE antes de la U (PARK_UTURN_ALEJAR_CM) — rumbo
      // abierto lejos de la pared del lado del giro hasta tener espacio ───────
      if (parkFase == 24 || parkFase == 26 || parkFase == 27) {
        const int frente = parkUFrenteMm();
        // La nariz sobresale del sensor. Reserva recorrido para latencia y coast.
        const float paradaMm = 35.0f + max(0.0f, encVelMmS) * PARK_PL_FRENTE_LAG_S;
        if (frente > 0 && frente <= paradaMm) {
          motorCoast();
          escribirServo(centroServo);
          parkFinMotivo = "U abortada: margen frontal";
          raceFinished = true;
          Serial.println("PARK U abortada: margen frontal");
          break;
        }
      }
      if ((parkFase == 26 || parkFase == 27) &&
          parkUContinua(parkParedEsIzquierda ? distR_raw : distL_raw)) break;
      if (parkFase == 26) {
        bool  uturnIzqP   = !parkParedEsIzquierda;
        float haciaAhoraP = uturnIzqP ? 1.0f : -1.0f;
        long  extAhoraP   = uturnIzqP ? distL_raw : distR_raw;
        float dif     = fabs(anguloGyro - parkRumboGiro0);
        float lateral = (piRuta && rutaTfOk && rutaSecSalida >= 0) ? rutaExtTapeteCm()
                      : (extAhoraP > 2 && extAhoraP < 150) ? extAhoraP * cos(dif * 3.14159265f / 180.0f) : 999.0f;
        bool  lejos   = lateral >= (float)PARK_UTURN_ALEJAR_CM;
        bool  tope    = parkRecorridoMm() >= (float)PARK_UTURN_ALEJAR_MAX_MM;
        bool  sinRecta = PARK_UTURN_ALEJAR_REST_MM > 0 && piRuta && rutaTfOk && rutaSecSalida >= 0
                         && (1500.0f - alongSalidaMm()) < (float)PARK_UTURN_ALEJAR_REST_MM;
        if (sinRecta) {
          parkFase = 24; parkServoU = 0; parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.print("PARK fase 24: U ya, poca recta (resto="); Serial.print(1500.0f - alongSalidaMm(), 0);
          Serial.print(" lat="); Serial.print(lateral, 1); Serial.println(")");
          break;
        }
        bool  restCorto = PARK_UTURN_ENDEREZA_REST_MM > 0 && piRuta && rutaTfOk && rutaSecSalida >= 0
                          && (1500.0f - alongSalidaMm()) < (float)PARK_UTURN_ENDEREZA_REST_MM;
        if ((lejos || tope) && (PARK_UTURN_ENDEREZA == 0 || (restCorto && PARK_UTURN_ENDEREZA_REST_TOL == 0)
                                || (PARK_UTURN_ENDEREZA == 2 && parkRecorridoMm() < 30.0f))) {
          parkFase = 24; parkServoU = 0; parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.print("PARK fase 24: U sin enderezar (lat="); Serial.print(lateral, 1);
          Serial.print(" ang="); Serial.print(anguloGyro - parkRumboGiro0, 1); Serial.println(")");
          break;
        }
        if (lejos || tope) {
          parkFase = 27; parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.print("PARK fase 27: ENDEREZA antes de la U (ext="); Serial.print(extAhoraP);
          Serial.print(" lat="); Serial.print(lateral, 1);
          Serial.println(tope ? " TOPE)" : ")");
          break;
        }
        motorAdelante();
        servoRumboPark(parkRumboGiro0 - haciaAhoraP * (float)PARK_UTURN_ALEJAR_ANG);
        setMotorTope(alejarPwm, PARK_UTURN_TOPE > 0 ? (int)PARK_UTURN_TOPE : MOTOR_MAX);
        break;
      }

      // ── Fase 27: ENDEREZA al rumbo del carril y arranca la U (fase 24) ────
      if (parkFase == 27) {
        motorAdelante();
        servoRumboPark(parkRumboGiro0);
        setMotorTope(alejarPwm, PARK_UTURN_TOPE > 0 ? (int)PARK_UTURN_TOPE : MOTOR_MAX);
        bool  restCorto27 = PARK_UTURN_ENDEREZA_REST_MM > 0 && piRuta && rutaTfOk && rutaSecSalida >= 0
                            && (1500.0f - alongSalidaMm()) < (float)PARK_UTURN_ENDEREZA_REST_MM;
        float tolEnd = (restCorto27 && PARK_UTURN_ENDEREZA_REST_TOL > 0) ? (float)PARK_UTURN_ENDEREZA_REST_TOL : 5.0f;
        if (fabs(anguloGyro - parkRumboGiro0) <= tolEnd || millis() - parkFaseMs >= 1500) {
          parkFase = 24; parkServoU = 0; parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.print("PARK fase 24: U tras alejarse (ang="); Serial.print(anguloGyro, 1); Serial.println(")");
        }
        break;
      }

      // ── Fase 24: U DE 180° (PARK_PARALELO_USA_UTURN) — mismo arco que
      // ESTACIONANDO_PUNTA fase 20, pegado a la pared EXTERIOR actual (la
      // opuesta a parkParedEsIzquierda, que es la del regreso) ───────────────
      if (parkFase == 24) {
        unsigned long t = millis() - parkFaseMs;
        int vel = rampaPWM(t, PARK_RETORNO_RAMP_MS, PARK_RETORNO_PWM_MIN,
                           PARK_UTURN_PWM > 0 ? (int)PARK_UTURN_PWM : PARK_RETORNO_PWM);
        bool  uturnIzqP   = !parkParedEsIzquierda;
        float haciaAhoraP = uturnIzqP ? 1.0f : -1.0f;
        long  extAhoraP   = uturnIzqP ? distL_raw : distR_raw;
        if (parkServoU == 0) {
          int gapMm = 700;
          if (extAhoraP > 5 && extAhoraP < 150) {
            gapMm = (int)extAhoraP * 10;
          } else if (piRuta && rutaTfOk && rutaSecSalida >= 0) {
            // Con el ToF lateral fuera de rango, la pose acota la abertura del arco.
            gapMm = (int)constrain(rutaExtTapeteCm() * 10.0f, 550.0f, 700.0f);
          }
          const bool fondoCorto = extAhoraP > 5 && extAhoraP < 150
                               && !direccionIzquierda && piRuta && rutaTfOk && rutaSecSalida >= 0
                               && (1500.0f - alongSalidaMm()) < (float)PARK_UTURN_ENDEREZA_REST_MM
                               && fabsf(anguloGyro - parkRumboGiro0) > 5.0f;
          // Si empezamos la U sin terminar de enderezar, dejar otro cm respecto a la pared.
          int shift = gapMm - PARK_UTURN_EXT_OBJ_CM * 10 - (fondoCorto ? 10 : 0);
          if (shift < 200) shift = 200;
          float radio = shift / 2.0f;
          float delta = atan(RUTA_BATALLA_MM / radio) * 180.0f / 3.14159265f;
          delta = constrain(delta, 19.3f, RUEDA_TOPE_DEG);   // 19.3 = el mínimo de 28 ticks de antes
          parkServoU = rutaServo(uturnIzqP ? -delta : delta);
          Serial.print("PARK U servo="); Serial.print(parkServoU);
          Serial.print(" ext="); Serial.println(extAhoraP);
        }
        escribirServo(parkServoU);
        motorAdelante();
        setMotorTope(vel, PARK_UTURN_TOPE > 0 ? (int)PARK_UTURN_TOPE : MOTOR_MAX);
        float girado = (anguloGyro - parkRumboGiro0) * haciaAhoraP;
        bool  listo  = girado >= (float)PARK_UTURN_DEG;
        bool  tout   = t >= PARK_RETORNO_TIMEOUT_MS;
        if (listo || tout) {
          if (PARK_UTURN_SIN_SETTLE && !(direccionIzquierda && PARK_UTURN_CCW_SETTLE)) {
            // sin coast: el carro ya va en el sentido del escaneo
            escribirServo(centroServo);
            anguloGyro -= haciaAhoraP * 180.0f;
            Serial.print("PARK: U sin settle girado="); Serial.print(girado, 1);
            Serial.print(" ang="); Serial.println(anguloGyro, 1);
            resetParkScan();
            break;
          }
          motorCoast();
          escribirServo(centroServo);
          parkFase         = 25;
          parkFaseMs       = millis();
          parkSettleSampMs = millis();
          parkSettleQuieto = 0;
          Serial.print("PARK fase 25: U girado="); Serial.print(girado, 1);
          Serial.println(tout ? " (TIMEOUT)" : "");
        }
        break;
      }

      // ── Fase 25: SETTLE tras la U — al quedar quieto, entrega directo al
      // escaneo del paralelo (resetParkScan, fase 0), sin reversa recta ──────
      if (parkFase == 25) {
        motorCoast();
        escribirServo(centroServo);
        unsigned long nowMs = millis();
        if (nowMs - parkSettleSampMs >= MANIOBRA_SETTLE_SAMPLE_MS) {
          parkSettleSampMs = nowMs;
          parkSettleQuieto = (fabs(gyroRate) < MANIOBRA_SETTLE_RATE_DPS) ? parkSettleQuieto + 1 : 0;
        }
        unsigned long tS = nowMs - parkFaseMs;
        bool quieto = (parkSettleQuieto >= MANIOBRA_SETTLE_QUIETO_N) && (tS >= MANIOBRA_FRENO_MS);
        if (quieto || tS >= PARK_RETORNO_SETTLE_MAX_MS) {
          bool  uturnIzqP   = !parkParedEsIzquierda;
          float haciaAhoraP = uturnIzqP ? 1.0f : -1.0f;
          anguloGyro -= haciaAhoraP * 180.0f;
          Serial.print("PARK: rumbo de regreso (U de 180) ang="); Serial.println(anguloGyro, 1);
          Serial.println("PARK: busco cajon en el regreso (paralelo, via U)");
          resetParkScan();
        }
        break;
      }

      // ── Fase 20: MEDIA VUELTA — avance recto, luego 90° hacia la pared del regreso
      if (parkFase == 20) {
        unsigned long t = millis() - parkFaseMs;
        unsigned long tArranque = (PARK_RETORNO_AVANCE_MS > 0) ? 0UL : 200UL;
        unsigned long tMov = (t > tArranque) ? (t - tArranque) : 0UL;
        int vel = rampaPWM(tMov, PARK_RETORNO_RAMP_MS, PARK_RETORNO_PWM_MIN, PARK_RETORNO_PWM);
        if (t < PARK_RETORNO_AVANCE_MS) {
          motorAdelante();
          servoRumboPunta(parkRumboGiro0);
          setMotor(vel);
          break;
        }
        escribirServo(servoHaciaPared);
        if (t < tArranque) {
          motorCoast();
          break;
        }
        motorAdelante();
        setMotor(vel);
        float girado = (anguloGyro - parkRumboGiro0) * haciaPared;
        bool  listo  = girado >= (float)(90 - PARK_RETORNO_OVERSHOOT_DEG);
        bool  tout   = tMov >= PARK_RETORNO_AVANCE_MS + PARK_RETORNO_TIMEOUT_MS;
        if (listo || tout) {
          motorCoast();
          escribirServo(centroServo);
          parkFase         = 21;
          parkFaseMs       = millis(); parkOdom0 = odomMm;
          parkSettleSampMs = millis();
          parkSettleQuieto = 0;
          Serial.print("PARK fase 21: media vuelta girado="); Serial.print(girado, 1);
          Serial.println(tout ? " TIMEOUT" : "");
        }
        break;
      }

      if (parkFase == 21) {
        motorCoast();
        escribirServo(centroServo);
        unsigned long nowMs = millis();
        if (nowMs - parkSettleSampMs >= MANIOBRA_SETTLE_SAMPLE_MS) {
          parkSettleSampMs = nowMs;
          parkSettleQuieto = (fabs(gyroRate) < MANIOBRA_SETTLE_RATE_DPS) ? parkSettleQuieto + 1 : 0;
        }
        unsigned long tS = nowMs - parkFaseMs;
        bool quieto = (parkSettleQuieto >= MANIOBRA_SETTLE_QUIETO_N) && (tS >= MANIOBRA_FRENO_MS);
        if (quieto || tS >= PARK_RETORNO_SETTLE_MAX_MS) {
          anguloGyro -= haciaPared * 90.0f;
          Serial.print("PARK: rumbo de regreso ang="); Serial.println(anguloGyro, 1);
          unsigned long revMs = parkParedEsIzquierda ? PARK_RETORNO_REV_CCW_MS : PARK_RETORNO_REV_CW_MS;
          if (revMs > 0) {
            motorReversa();
            integralRev   = 0; prevErrorRev = 0;
            lastRevHoldMs = millis();
            parkFase      = 22;
            parkFaseMs    = millis(); parkOdom0 = odomMm;
          } else {
            Serial.println("PARK: busco cajon en el regreso (paralelo)");
            resetParkScan();
          }
        }
        break;
      }

      if (parkFase == 22) {
        unsigned long revMs = parkParedEsIzquierda ? PARK_RETORNO_REV_CCW_MS : PARK_RETORNO_REV_CW_MS;
        motorReversa();
        // 2026-09-16: esta reversa ya no sostiene solo el rumbo — también corrige
        // la DISTANCIA a la pared. Motivo (run 1030): la media vuelta no cae
        // siempre en el mismo ángulo (medido: 88.9 / 89.5 / 90.4 / 91.1 / 93.7),
        // así que el carro salía de aquí a 23 cm una vez y a 27 otra, apuntando
        // hacia la pared o no. El escaneo se pasaba los 5 s rescatándolo y aun
        // así llegaba chueco. Corrigiendo aquí, el escaneo empieza igual siempre.
        //
        // OJO CON EL SIGNO — en reversa está INVERTIDO respecto al seguidor de
        // adelante: para ACERCARSE a la pared hay que apuntar la trompa AFUERA
        // (el que se mete es el tren trasero). Por eso el factor
        // PARK_RETORNO_REV_SIGNO; si en pista corrige al revés, ponlo en +1.
        float objetivoRev = 0.0f;
        if (PARK_RETORNO_REV_WALL) {
          unsigned long tRev = millis() - parkFaseMs;
          // Los últimos ms van sin corrección: así sale RECTO y no le entrega al
          // escaneo un chasis ladeado, que es justo lo que queríamos evitar.
          bool tramoFinal = (revMs > PARK_RETORNO_REV_RECTO_MS)
                            && (tRev >= revMs - PARK_RETORNO_REV_RECTO_MS);
          bool lecturaOk  = (extRaw > 2 && extRaw <= (long)PARK_PARED_MAX_CM);
          if (lecturaOk && !tramoFinal) {
            float errPared = (float)extRaw - PARK_PARED_CM;   // >0 = lejos
            float corr = constrain(errPared * PARK_RETORNO_REV_KPOS,
                                   -PARK_RETORNO_REV_ANG_MAX, PARK_RETORNO_REV_ANG_MAX);
            objetivoRev = (float)PARK_RETORNO_REV_SIGNO * haciaPared * corr;
          }
        }
        aplicarReversaHold(objetivoRev);
        setMotor(PARK_RETORNO_REV_PWM);
        if (millis() - parkFaseMs >= revMs) {
          motorCoast();
          escribirServo(centroServo);
          parkFase   = 23;
          parkFaseMs = millis(); parkOdom0 = odomMm;
        }
        break;
      }

      if (parkFase == 23) {
        motorCoast();
        escribirServo(centroServo);
        if (millis() - parkFaseMs >= MANIOBRA_FRENO_MS) {
          Serial.println("PARK: busco cajon en el regreso (paralelo)");
          resetParkScan();
        }
        break;
      }

      // ── Fase 46: tras la U se paso el cajon sin ver madera: reversa a antes del cajon y escanea otra vez (lento) ──
      if (parkFase == 46) {
        motorReversa();
        setMotor(PARK_REV_BUSCA_PWM);
        float out = -(PARK_KP_ANG * (parkRumboParalelo() - anguloGyro) - PARK_KD_RATE * gyroRate);   // en reversa el volante va al reves
        out = constrain(out, (float)-PARK_SERVO_MAX, (float)PARK_SERVO_MAX);
        escribirServo(constrain(centroServo + (int)out, SERVO_MIN_DEG, SERVO_MAX_DEG));
        if (alongSalidaMm() >= rutaPka + (float)PARK_U_REINT_MM || millis() - parkFaseMs > 4000UL) {
          Serial.print("PARK U: reintento, escaneo desde along="); Serial.println(alongSalidaMm(), 0);
          resetParkScan();
        }
        break;
      }

      // ── Fase 0: SEGUIR pared exterior + ESCANEAR cajón ─────────────────────
      if (parkFase == 0) {
        unsigned long tEn = millis() - parkEntryMs;
        bool lecturaEnRango = (extRaw > 2 && extRaw <= PARK_PARED_MAX_CM);
        bool baseLista      = (parkBaseN >= PARK_BASE_N);

        // Clasificación de la lectura IGUAL que ESTACIONANDO_PUNTA fase 0 (la de
        // ParkinHalf que agarra el 1er poste). orillas959: el carro iba a ~26 cm de
        // la pared, el 1er poste dio 7 y 5 (< el viejo PARK_CAIDA_MIN_CM=8) -> no
        // contó como bajada y además esas lecturas entraron a la base (26 -> 14);
        // el 2o poste (12, 11) se tomó como POSTE 1 y buscó un poste 2 que ya había
        // pasado hasta el TIMEOUT. extRaw ya es mediana de 3: un pico suelto no llega.
        //
        // Lectura muy por ENCIMA de la base: eco perdido o rebote, no la pared -> no
        // mueve base ni error (PARK_PUNTA_SALTO_MAX_CM, orillas942).
        bool lecturaAlta = baseLista && lecturaEnRango
                           && extRaw > (long)(parkBase + PARK_PUNTA_SALTO_MAX_CM);
        const bool scanDirectoInicial = parkDirecto && parkScanSubFase == 0
                                        && !isnan(rutaPka) && rutaPka < PARK_SINU_PKA_MIN_MM;
        // Una lectura del poste durante el armado puede dejar la base demasiado baja.
        const bool rebaseInicial = scanDirectoInicial && parkBase < 20.0f && extRaw >= 22 && extRaw <= 45;
        // Base que no baja con la madera (la EMA de arriba se la come cuando el cono la va viendo poco a poco, orillas388).
        if (PARK_GEOM_IDA && PARK_GEOM_RESCATE && scanDirectoInicial && !parkGPI && piRuta && rutaTfOk && rutaSecSalida >= 0 && extRaw >= 1 && extRaw < 150) {
          const float rel = alongSalidaMm() - rutaPka;
          if (parkIdaBase <= 0.0f) { if (extRaw >= 15) parkIdaBase = (float)extRaw; }
          else if ((float)extRaw >= parkIdaBase - 3.0f) { parkIdaBase += 0.3f * ((float)extRaw - parkIdaBase); parkIdaDrop = 0; }
          else if ((float)extRaw <= parkIdaBase - PARK_REV_CAIDA_CM && fabsf(rel - PARK_GEOM_IDA_REL_MM) <= PARK_GEOM_IDA_WIN_MM
                   && ++parkIdaDrop >= 2 && !(fabsf(parkThCarril()) > PARK_GEOM_IDA_TH_MAX)) {
            const float t = parkThCarril(), th = isnan(t) ? 0.0f : constrain(t, -25.0f, 25.0f), tr = th * 0.0174533f;
            // Proyecta el eco lateral hasta el eje trasero. Ver la madera
            // de adelante durante el avance no significa que el eje ya la pasó.
#if FOX_US_DE_TOF && FOX_TOF
            const float sensorAdelante = 110.6f;
            const float sensorLateral = 35.2f + US_TOF_OFF_LAT_MM;
#else
            const float sensorAdelante = 64.0f;
            const float sensorLateral = 68.0f;
#endif
            const float hs = (parkIdaBase * 10.0f + sensorLateral) * cosf(tr) - sensorAdelante * sinf(tr);
            const float wIda = 274.0f - sensorAdelante * cosf(tr) - (extRaw * 10.0f + sensorLateral) * sinf(tr);
            Serial.print("PARK IDA: madera de adelante por sonar rel="); Serial.print(rel, 0); Serial.print(" ext="); Serial.print(extRaw);
            Serial.print(" base="); Serial.print(parkIdaBase, 0); Serial.print(" hs="); Serial.println(hs, 0);
            parkSinUDec = 2;
            parkIniciarGeom(rutaErrCarrilDeg(), false);
            parkDetTh = th; parkDetHSon = hs; parkDetHPose = parkHPoseMm(); parkIdaAncla = true;
            // parkPlanPose ya corrige inclinación y cono fuera del marco local.
            const float ajuste = (PARK_PL_TILT ? (hs - 200.0f) * tanf(tr) : 0.0f) + PARK_PL_CONO * (hs - 350.0f);
            parkDetAlong = alongSalidaMm() - (wIda + ajuste - PARK_PL_W_DET);
            if (PARK_GEOM_ANCLA_LOCAL) {
              parkGeomAnclaX = poseXf; parkGeomAnclaY = poseYf; parkGeomAnclaTh = rutaTh * DEG_TO_RAD;
              parkGeomAnclaSec = rutaSecSalida; parkGeomAnclaW = wIda;
            }
            parkRevAnc = true;
            parkFase = 41; parkFaseMs = millis(); parkOdom0 = odomMm;   // avanza hasta w de parada antes del coast
            motorAdelante();
            break;
          }
        }
        if (lecturaAlta) {
          if (++parkAltasCnt >= (rebaseInicial ? 5 : PARK_PUNTA_ALTO_REBASE_N)) {
            // Muchas seguidas y ninguna normal: el carro de verdad se alejó.
            Serial.print("PARK: re-base alto "); Serial.print(parkBase, 1);
            Serial.print(" -> "); Serial.println(extRaw);
            parkBase     = (float)extRaw;
            parkAltasCnt = 0;
            lecturaAlta  = false;
          }
        } else if (lecturaEnRango) {
          parkAltasCnt = 0;
        }
        bool lecturaValida = lecturaEnRango && !lecturaAlta;   // pared: base y error

        // Bajada = muy por debajo de la base, INCLUYENDO 1-7 cm: pasando pegado al
        // poste el HC-SR04 da su mínimo (orillas898: 2,3; orillas959: 7,5).
        bool bajada    = (baseLista && extRaw >= 1
                          && extRaw <= (long)(parkBase - PARK_CAIDA_CM));
        bool sinEco    = (extRaw > PARK_PARED_MAX_CM) || lecturaAlta;   // 200 = sin eco
        bool despejado = (lecturaValida && baseLista && extRaw >= (long)(parkBase - 6));

        // Mientras hay bajada NO se toca la base (el poste no es la pared). Un "sin
        // eco" a media bajada no la reinicia (hasta PARK_PUNTA_CAIDA_HUECOS_N).
        if (bajada) {
          parkCaidaCnt++;
          parkCaidaHuecos = 0;
          if (parkCaidaCnt > PARK_REBASE_N) {
            // Duró demasiado para un poste de 2 cm: el carro se acercó a la pared
            Serial.print("PARK: re-base "); Serial.print(parkBase, 1);
            Serial.print(" -> "); Serial.println(extRaw);
            parkBase     = (float)max(extRaw, 3L);
            parkCaidaCnt = 0;
          }
        } else if (sinEco && parkCaidaCnt > 0 && parkCaidaHuecos < PARK_PUNTA_CAIDA_HUECOS_N) {
          parkCaidaHuecos++;
        } else {
          parkCaidaCnt    = 0;
          parkCaidaHuecos = 0;
          if (lecturaValida) {
            parkBase = (parkBaseN == 0)
                       ? (float)extRaw
                       : parkBase + PARK_BASE_ALPHA * ((float)extRaw - parkBase);
            if (parkBaseN < 1000) parkBaseN++;
          }
        }
        // Poste confirmado: PARK_CAIDA_N lecturas bajas (mismo criterio para los dos postes).
        bool posteConfirmado = (parkCaidaCnt >= PARK_CAIDA_N);
        if (bajada && posteConfirmado && parkScanSubFase < 2) parkOdomLastBajada = odomMm;

        {
          unsigned long nowI = millis();
          float dtI = (nowI - puntaIntMs) / 1000.0f;
          puntaIntMs = nowI;
          if (dtI > 0.2f) dtI = 0.2f;
          // !parkTrimListo: el integral era el PARCHE para el sesgo del gyro (nota
          // de la 1020). Con el trim ya medido sobra, y si se deja corriendo
          // mete hasta 6° de error encima de una referencia que ya es correcta.
          if (lecturaValida && parkCaidaCnt == 0 && PARK_PUNTA_KI_POS > 0.0f
              && !parkTrimListo) {
            float iMax = PARK_PUNTA_I_MAX_DEG / PARK_PUNTA_KI_POS;
            float errI = (float)extRaw - (parkDirecto ? PARK_PARED_CM : PARK_U_PARED_CM);
            // 2026-09-16 (run 1014): anti-windup SIMÉTRICO. El escaneo arranca
            // donde lo dejan las fases 22/23 (25-26 cm), o sea por DENTRO del
            // objetivo, y con error constante el integral se satura en ~3 s
            // pidiendo el tope de 6° de "aléjate". Al cruzar el objetivo ese
            // acumulado ya no describe el error actual y empuja al carro de
            // largo: en la 1014 llegó a 34 cm con el rumbo clavado en 6.00°,
            // que es exactamente el tope del integral. Desenrollarlo tomaría
            // otros ~5 s y el escaneo dura 7.
            // 2026-09-16 (run 1020): el reset por cruce de cero QUITADO. Se puso
            // cuando el objetivo era PARK_PUNTA_PARED_CM=31 y el escaneo
            // arrancaba a 25-26, o sea 5-6 cm por dentro: ahí el integral se
            // saturaba pidiendo "aléjate" y tiraba al carro de largo. Al bajar
            // el objetivo a PARK_PARED_CM=28 el carro arranca JUSTO en el
            // objetivo y el error oscila alrededor de cero -> el reset se
            // disparaba una y otra vez y le borraba el integral justo cuando lo
            // necesita. Y el integral está aquí precisamente para cancelar que
            // el 0 del gyro no quede paralelo a la pared (el sesgo que deja la
            // media vuelta): sin él, en la 1020 el carro se fue de 28 a 38 cm en
            // 4 s, la base subió con él y la PARED MISMA pasó a leerse como un
            // poste (38-10=28) -> poste 1 falso, poste 2 nunca, timeout.
            puntaIntPared = constrain(puntaIntPared + errI * dtI, -iMax, iMax);
            if (extRaw < PARK_PUNTA_CERCA_CM && puntaIntPared > 0.0f) puntaIntPared = 0.0f;
          }
        }
        if (lecturaValida && parkCaidaCnt == 0) {
          // PARK_PARED_CM (28), no PARK_PUNTA_PARED_CM (31): el paralelo tenía
          // colgado el objetivo del modo de PUNTA, que se calibró para una
          // maniobra distinta. PARK_PARED_CM existía pero era código muerto —
          // sólo aparecía en el Serial.print que anunciaba "a 28 cm" mientras
          // el carro perseguía 31. Menos distancia = menos retroceso en la
          // maniobra (Delta*cot(alfa/2)): 31 -> 42 cm, 28 -> 41 cm, y sobre
          // todo 8° menos que deshacer en la contravuelta.
          parkErrPared     = (float)extRaw - (parkDirecto ? PARK_PARED_CM : PARK_U_PARED_CM);
          parkInvalidasCnt = 0;
          // Solo lecturas LIMPIAS de pared alimentan la referencia de rumbo.
          parkTrimMuestra(extRaw, anguloGyro, millis(), haciaPared);
        } else if (!lecturaValida && ++parkInvalidasCnt > 10) {
          parkErrPared = 0.0f;  // sin pared válida: solo sostiene el rumbo
        }

        // La chuecura se mide contra la pared (parkRumboParalelo), no contra el
        // 0 del gyro: en la 1056 el carro iba PARALELO a la pared y este candado
        // lo leía a 17.4° -> tiró el poste 2 bueno y se fue al TIMEOUT.
        float parkAngRel = anguloGyro - parkRumboParalelo();
        // Con trim de pared disperso tras la U, un eco cercano puede confirmar el poste
        // si la pose del tapete también indica que el carro va alineado.
        const bool ecoAlineadoPorPose = !parkDirecto && parkTrimListo && !posteSintetico
                                     && extRaw <= PARK_POSTE2_EXT_MAX_CM
                                     && parkTrimSpread() > 20.0f && fabsf(parkThCarril()) <= 8.0f;
        bool poseOk = baseLista
                      && (fabs(parkAngRel) < PARK_ARMADO_ANG_DEG || ecoAlineadoPorPose)
                      && (parkRosaVisto || !PARK_REQUIERE_PI || PARK_TEST_MANO);
        bool armada = poseOk && (tEn >= PARK_ARMADO_MS);

#if FOX_TOF && FOX_ENCODER
        // Maderas por el ToF lateral (parkGMaderas, criterio de la fase 60). Gana al sonar si llega antes (orillas512/515/516: el ToF vio la
        // madera 2 a 198/77 con pared 390 y el sonar no la confirmo). Tras la U el carril no sirve de rumbo: compuerta = rumbo asentado.
        if (parkGHook) {
          const int sd = parkParedEsIzquierda ? 0 : 1;
          const float r = (float)tofMm[sd];
          if (odomMmF - parkGAncOd >= PARK_GT_PASO_MM) {
            parkGQuieto = fabsf(anguloGyro - parkGAncAng) <= PARK_GT_ANG_DEG; parkGAncOd = odomMmF; parkGAncAng = anguloGyro;
          }
          // Pared como la prueba suelta (fase 60), con rumbo asentado y ya cerca de la linea (el seguidor de abajo acerca con mas angulo).
          // DIRECTO: ya paso la senal de la entrada (parkSinULinea). Tras la U: pasada la entrada las senales solo piden no tocarlas (h >= 600).
          if (!parkGPI && parkGQuieto && parkGSub == 0 && fabsf(r - PARK_G_PARED_MM) <= 100.0f && (!parkDirecto || parkSinULinea)) {
            parkGPI = true; parkGRef = parkGRumbo = parkRumboParalelo(); parkGI = 0.0f; parkGErr = 0.0f;
            parkGBuf[0] = parkGPared = r; parkGBufN = 1;   // pared de nuevo desde la linea (la mediana del acercamiento quedaba ~50 mm lejos y tapaba el error)
            parkPEvf("PARED on h=%d", (int)r);
            Serial.print("PARK ToF: PARED on h="); Serial.print(r, 0); Serial.print(" ref="); Serial.println(parkGRef, 1);
          }
          if (PARK_S_TOFT(sd) != parkGTofMs && r > 0.0f) {
            parkGTofMs = PARK_S_TOFT(sd);
            parkGErrPared(r);
            const bool pose = parkDirecto && piRuta && rutaTfOk && rutaSecSalida >= 0;
            if (parkGMaderas(r, odomMmF - parkGOd0, parkGQuieto || parkGSub >= 1,
                             pose && isfinite(rutaPka) ? alongSalidaMm() - rutaPka : NAN,
                             pose ? rutaExtTapeteCm() * 10.0f + PARK_S_TOF_LAT_OFS_MM : NAN, pose ? rutaErrCarrilDeg() : NAN, sd == 0)) {
              iniciarParkGuiadoEnMadera2();
              break;
            }
          }
        }
#endif
        // Madera 1 vista por ToF: la madera 2 viene a ~272 mm; la ventana de pose de la Pi no aborta antes (orillas515/516 abortaba a +243/+257).
        const bool m1Tof = parkGHook && parkGSub >= 1 && odomMmF - parkGOd0 - parkGOdB1 < (float)(PARK_POSTE2_POSE_MM + PARK_D_P1_ODOM_MM);
        float ventanaPoste2 = parkDirecto ? PARK_D_B2_WIN_MM : PARK_U_B2_WIN_MM;
        bool validaPoste2 = !PARK_TEST_MANO && rutaTfOk && !isnan(rutaPka) && ventanaPoste2 > 0.0f;
        float offsetPoste2 = parkDirecto ? PARK_D_B2_OFF_MM : PARK_U_B2_OFF_MM;
        float errorPoste2 = validaPoste2 ? alongSalidaMm() - (rutaPka - offsetPoste2) : 0.0f;
        // Con el poste 1 ya visto, la separacion medida desde el (odometria) manda sobre la pose absoluta de la Pi (pka puede venir 90 mm corrido).
        bool p1Reciente = PARK_D_P1_ODOM_MM > 0 && parkP1Sonar && parkOdomPoste1 >= 0 && odomMm - parkOdomPoste1 >= PARK_POSTE2_POSE_MM - 100 && odomMm - parkOdomPoste1 < PARK_POSTE2_POSE_MM + PARK_D_P1_ODOM_MM;   // el poste 2 no puede estar a menos de ~240 mm del 1
        // p1Reciente también tras la U (run 181: el poste 2 cayó 108 mm después de pka y abortó 2 mm antes de verlo).
        bool enVentanaPoste2 = !validaPoste2 || p1Reciente || fabsf(errorPoste2) <= ventanaPoste2;
        // El primer poste confirmado da un origen local: espera su
        // ventana odométrica incluso si el mapa absoluto ya quedó atrás.
        const bool esperaDesdePoste1 = parkDirecto && PARK_D_P1_ODOM_MM > 0
                                    && parkScanSubFase >= 1 && parkP1Sonar && parkOdomPoste1 >= 0
                                    && odomMm - parkOdomPoste1 < PARK_POSTE2_POSE_MM - 100;
        if (validaPoste2 && !p1Reciente && !esperaDesdePoste1 && !m1Tof
            && (parkDirecto ? errorPoste2 : -errorPoste2) > ventanaPoste2) {
          if (!parkDirecto && PARK_U_REINTENTO && parkScanSubFase >= 1 && parkScanSubFase <= 2 && parkP1Sonar && parkOdomPoste1 >= 0
              && fabsf(parkAlongPoste1 - (rutaPka - offsetPoste2)) <= ventanaPoste2) {
            // La primera madera de regreso se paso sin verla (orillas412): el "poste 1" era la de adelante.
            parkP1ComoP2 = true; parkScanSubFase = 2; parkHuecoEntryMs = millis() - PARK_HUECO_MIN_MS;
            Serial.print("PARK U: el poste 1 era el 2, ancla along="); Serial.println(parkAlongPoste1, 0);
          } else if (!parkDirecto && PARK_U_REINTENTO && !parkUReintento) {
            parkUReintento = true;
            parkFase = 46; parkFaseMs = millis(); parkOdom0 = odomMm;
            Serial.print("PARK U: me pase sin ver el cajon along="); Serial.print(alongSalidaMm(), 0); Serial.println(" -> reversa y escaneo otra vez");
            break;
          } else {
            parkRecuperarEscaneo("POSTE 2 fuera de ventana");
            break;
          }
        }

        // Si se perdió la primera madera, una bajada confirmada en la ventana puede anclar la segunda.
        // Una bajada confirmada justo donde la Pi dice que esta la madera de adelante ES el poste 2.
        // Con el poste 1 visto por sonar, un poste 2 por pose antes de ~180 mm de odometria es un disparo falso (n2 s34: 49 mm, ancla 109 mm corrida).
        bool sepPoste2Ok = !(parkP1Sonar && parkOdomPoste1 >= 0 && odomMm - parkOdomPoste1 < PARK_POSTE2_SEP_POSE_MM);
        if (parkDirecto && enVentanaPoste2 && sepPoste2Ok && parkScanSubFase < 2 && !isnan(rutaPka) && bajada && armada && posteConfirmado
            && ((scanDirectoInicial && validaPoste2 && !posteSintetico && extRaw <= PARK_POSTE2_EXT_MAX_CM)
                || fabsf(alongSalidaMm() - (rutaPka - (float)PARK_SINU_B2_OFF_MM)) <= (float)PARK_SINU_B2_WIN_MM)) {
          // Una lectura rasante temprana es el borde del haz. Sin poste 1,
          // mantén el escaneo hasta ver la cara o llegar al centro previsto.
          const bool ecoRasante = posteSintetico || extRaw > PARK_POSTE2_EXT_MAX_CM;
          if (!PARK_SCAN_ARRIVAL_COMP || !ecoRasante ||
              alongSalidaMm() >= rutaPka - PARK_SINU_B2_OFF_MM) {
            Serial.print("PARK: madera de adelante por pose (along="); Serial.print(alongSalidaMm(), 0); Serial.println(")");
            parkDetPorPose = true;
            parkScanSubFase  = 2;
            parkHuecoEntryMs = millis();
            parkPoste1Ms     = 0;
          }
        }
        const bool regresoPoseOk = parkScanSubFase >= 1
            || (parkOdomLastBajada >= 0 && odomMm - parkOdomLastBajada >= 200.0f);
        if (!parkDirecto && validaPoste2 && enVentanaPoste2 && sepPoste2Ok && regresoPoseOk && parkScanSubFase < 2
            && bajada && armada && posteConfirmado) {
          Serial.println("PARK: segundo poste de regreso por pose");
          parkScanSubFase  = 2;
          parkHuecoEntryMs = millis();
          parkPoste1Ms     = 0;
          parkOdomPoste1   = -1;
        }
        // ── Subfase 0: Buscando Poste 1 ──
        if (parkScanSubFase == 0) {
          // Un retorno invalido solo sustituye al poste 1 cerca de la
          // posicion esperada del sensor. Fuera de ahi puede ser solo la pared.
          const float p1Previsto = rutaPka - PARK_D_B2_OFF_MM - PARK_POSTE2_SEP_MM;
          const bool ecoPoste1 = !posteSintetico || !parkDirecto || !validaPoste2
                             || fabsf(alongSalidaMm() - p1Previsto) <= 0.5f * ventanaPoste2;
          if (bajada && !armada && parkCaidaCnt == PARK_CAIDA_N) {
            parkIgnAlong = alongSalidaMm(); parkIgnOk = true;
            Serial.print("PARK: bajada IGNORADA (no armada: base=");
            Serial.print(baseLista ? 1 : 0);
            Serial.print(" rosa="); Serial.print(parkRosaVisto ? 1 : 0);
            Serial.print(" ang="); Serial.print(anguloGyro, 1);
            Serial.println(")");
          }
          // El poste mide 2 cm: a la salida de la U (PWM 200) cabe entero antes
          // de PARK_ARMADO_MS. Si se tira, el poste 2 queda como poste 1.
          if (bajada && poseOk && posteConfirmado && ecoPoste1 && tEn < PARK_ARMADO_MS) {
            parkBajadaPre = true;
            parkBajadaPreMs = millis();
          }

          if (bajada && armada && posteConfirmado && ecoPoste1) {
            parkCaidaLectura = extRaw;
            parkPoste1Ms     = millis();   // arranca el velocímetro (ver PARK_VEL_COMP)
            parkOdomPoste1   = odomMm;
            // Tras la U, un ToF inválido puede marcar el hueco, pero no anclar la odometría.
            parkP1Sonar      = parkDirecto || !posteSintetico;
            parkAlongPoste1  = alongSalidaMm();
            parkPEvf("M1 sonar ext%d base%.1f", (int)extRaw, parkBase);
            Serial.print("PARK: POSTE 1 DETECTADO! base="); Serial.print(parkBase, 1);
            Serial.print(" ext="); Serial.print(extRaw);
            Serial.print(" ang="); Serial.print(anguloGyro, 1);
            Serial.print(" rosa="); Serial.println(parkRosaVisto ? 1 : 0);

            // Avanza a subfase 1 (espera hueco tras poste 1)
            parkScanSubFase = 1;
            parkGapCnt      = 0;
            parkCaidaCnt    = 0;  // no arrastrar la caída del poste 1
          } else if (parkBajadaPre && despejado) {
            // La bajada ya volvió a pared y el timer no llegó a verla.
            parkGapCnt++;
            if (parkGapCnt >= PARK_GAP_N) {
              parkScanSubFase  = 2;
              parkCaidaCnt     = 0;
              parkGapCnt       = 0;
              parkHuecoEntryMs = millis();
              parkPoste1Ms     = parkBajadaPreMs;
              parkOdomPoste1   = odomMm;
              parkP1Sonar      = false;
              parkBajadaPre    = false;
              Serial.println("PARK: poste 1 pasó antes del armado — hueco");
            }
          } else {
            parkGapCnt = 0;
          }
        }
        // ── Subfase 1: Sobre Poste 1, esperando hueco ──
        else if (parkScanSubFase == 1) {
          if (PARK_POSTE2_POSE_MM > 0 && parkOdomPoste1 >= 0 && odomMm - parkOdomPoste1 >= PARK_POSTE2_POSE_MM) {
            parkScanSubFase  = 2;   // sin hueco confirmado: el poste 2 se toma abajo por odometría
            parkCaidaCnt     = 0;
            parkHuecoEntryMs = millis();
          } else if (despejado) {
            parkGapCnt++;
            if (parkGapCnt >= PARK_GAP_N) {
              parkScanSubFase  = 2;
              parkCaidaCnt     = 0;
              parkHuecoEntryMs = millis();
              Serial.print("PARK: HUECO DE CAJON (33cm) alcanzado en t=");
              Serial.println(millis() - parkEntryMs);
            }
          } else {
            parkGapCnt = 0;
          }
        }
        // ── Subfase 2: En Hueco de 33 cm, buscando Poste 2 ──
        else if (parkScanSubFase == 2) {
          unsigned long tHueco = millis() - parkHuecoEntryMs;
          // El orden de la máquina de estados ya es el candado: bajada confirmada
          // (poste 1) -> hueco confirmado (PARK_GAP_N lecturas de pared) -> bajada
          // confirmada otra vez (poste 2). El trailing edge del poste 1 no puede
          // colarse porque para llegar aquí ya hubo pared limpia. PARK_HUECO_MIN_MS
          // queda en 0; súbelo solo si un rebote del poste 1 dispara el poste 2.
          bool huecoMaduro   = (tHueco >= PARK_HUECO_MIN_MS);
          // Mismo conteo que el poste 1 (arriba). Antes aquí se volvía a sumar
          // parkCaidaCnt -> cada lectura baja contaba doble y el "sin eco" a media
          // bajada la reiniciaba.
          // Si no se confirmó el primer poste del directo, acotar el eco sintético a la pose.
          const bool ecoConfirmado = !parkDirecto || parkP1Sonar || parkDetPorPose || !posteSintetico
                                  || (validaPoste2 && fabsf(errorPoste2) <= 60.0f);
          bool poste2Cand = bajada && huecoMaduro && posteConfirmado && enVentanaPoste2 && ecoConfirmado;
          bool poste2Detect  = poste2Cand;
          // Una bajada que solo llega a ext >= 12 cm es el haz rozando la orilla de la madera, antes de su cara (ancla -25 mm de media, hasta -89; con ext 3-5 es +10 sd 8): se espera a que baje a la cara.
          if (poste2Cand && PARK_POSTE2_EXT_MAX_CM > 0 && extRaw > PARK_POSTE2_EXT_MAX_CM && ((!parkDetPorPose && parkP1Sonar) || !parkDirecto)) {   // por pose o sin poste 1 por sonar la ventana de pose vence
            if (parkP2DefMs == 0) parkP2DefMs = millis();
            if (millis() - parkP2DefMs < (unsigned long)PARK_POSTE2_ESPERA_MS) poste2Detect = false;
          }
          if (!poste2Cand || poste2Detect) parkP2DefMs = 0;
          if (!poste2Detect && PARK_POSTE2_POSE_MM > 0 && (parkDirecto || parkP1Sonar) && parkOdomPoste1 >= 0
              && odomMm - parkOdomPoste1 >= PARK_POSTE2_POSE_MM) {
            if (enVentanaPoste2) {
              poste2Detect = true;
              parkPoste2Pose = 1;
              Serial.print("PARK: POSTE 2 POR ODOMETRIA (+"); Serial.print(odomMm - parkOdomPoste1); Serial.println(" mm tras el poste 1)");
            } else {
              // El cruce odométrico ya ocurrió fuera del cajón. Esperar un eco válido.
              parkOdomPoste1 = -1;
              Serial.println("PARK: estimación odométrica del poste 2 fuera de ventana");
            }
          }

          if (parkP1ComoP2) poste2Detect = true;
          // SOLO caída de sónar. La Pi manda park=2 al ver magenta lejos
          // (recta final, ~1 s tras entrar a ESTACIONANDO) y el timeout de
          // hueco disparaba reversa en el trailing del POSTE 1.
          if (poste2Detect) {
            parkScanSubFase = 3;   // (solo para el pns= del ACK: la fase 0 termina aquí)
            parkGapCnt      = 0;
            parkCaidaCnt    = 0;
            // Velocímetro: distancia fija entre postes / tiempo transcurrido.
            if (parkPoste1Ms != 0) {
              float dt = (float)(millis() - parkPoste1Ms) / 1000.0f;
              if (dt > 0.2f) {
                float v = PARK_POSTE_SEP_CM / dt;
                parkVelCmS = (v >= PARK_VEL_MIN_CM_S && v <= PARK_VEL_MAX_CM_S) ? v : 0.0f;
                Serial.print("PARK vel medida="); Serial.print(v, 1);
                Serial.println(parkVelCmS > 0.0f ? " cm/s" : " cm/s (FUERA DE BANDA, se ignora)");
              }
            }
            Serial.print("PARK: 2a PARED / POSTE 2 (sonar caida tHueco=");
            Serial.print(tHueco);
            Serial.print("ms ext="); Serial.print(extRaw);
            Serial.print(" base="); Serial.print(parkBase, 1);
            Serial.println(")");

            // TODA la maniobra de reversa se alinea contra esto. Tomar el
            // anguloGyro del instante hornea la chuecura: en la 1057 se
            // capturó +7.5 y el carro cerró "alineado" a +11.7 del carril
            // real. El rumbo paralelo medido es la referencia correcta.
            parkRumboRef = parkTrimListo ? parkTrimMediana() : anguloGyro;
            parkDetAlong = alongSalidaMm(); parkDetHPose = parkHPoseMm();
            if (parkP1ComoP2) { parkDetAlong = parkAlongPoste1; parkOdomPoste1 = -1; }   // sin correccion por separacion: es la misma madera
            // El ancla del poste 2 se corrige con la separacion odometrica desde el poste 1 (sonar): la real es ~272 mm (twin: sd 38). Una bajada prematura (eco lateral: n1 s28 sep 201, ancla 73 mm adelantada) o el relevo por odometria (+340) dejan el ancla corrida y la cola/nariz pegan en una madera.
            if (parkP1Sonar && parkOdomPoste1 >= 0 && odomMm - parkOdomPoste1 >= 100 && extRaw > PARK_POSTE2_EXT_MAX_CM) {   // con la cara a ext <= 10 el poste 2 es fiable; el que llega tarde/pronto es el poste 1 (bajada rasante, ext 11-17: regreso por U, ancla -65..-89)
              float sepE = PARK_POSTE2_SEP_MM - (float)(odomMm - parkOdomPoste1);
              if (fabsf(sepE) > PARK_POSTE2_SEP_TOL_MM) {
                sepE = constrain(sepE, -100.0f, 100.0f);
                parkDetAlong += sepE;   // en la U el along tambien crece al avanzar (con signo -1 n4 s45 pasaba de 86 a 155 mm de error)
                Serial.print("PARK poste 2 separacion anomala: ancla "); Serial.println(sepE, 0);
              }
            }
            // Anclado por pose tras una bajada ignorada (aun no armada) justo antes: esa bajada ya era el poste 2, el armado llego tarde.
            if (parkDetPorPose && parkIgnOk && PARK_PL_ANCLA_IGN > 0 && parkDetAlong - parkIgnAlong >= 0.0f && parkDetAlong - parkIgnAlong <= (float)PARK_PL_ANCLA_IGN) parkDetAlong = 0.5f * (parkDetAlong + parkIgnAlong);   // punto medio: la bajada ignorada adelanta (nariz inclinada), la confirmada atrasa
            parkDetPorPose = false; parkIgnOk = false;
            parkDetTh = isnan(parkThCarril()) ? 0.0f : constrain(parkThCarril(), -25.0f, 25.0f);
            // altura del eje por el sonar (va 68 mm al costado y 64 adelante del eje, el haz sale inclinado theta)
            { float tr = PARK_PL_TILT_H ? parkDetTh * 0.0174533f : 0.0f; parkDetHSon = (parkBase * 10.0f + 68.0f) * cosf(tr) - 64.0f * sinf(tr); }
            Serial.print("PARK anclaje along="); Serial.print(parkDetAlong, 0); Serial.print(" pka="); Serial.print(rutaPka, 0);
            Serial.print(" h="); Serial.println(parkDetHSon, 0);
            Serial.print("PARK ref="); Serial.print(parkRumboRef, 1);
            Serial.print(parkTrimListo ? " (PARED" : " (gyro");
            Serial.print(" ang="); Serial.print(anguloGyro, 1); Serial.println(")");
            if (PARK_TEST_MANO) {
              parkFase = 10;
              Serial.println("PARK MANO: 2a pared -> servo externo, empuja el carro");
            } else if (PARK_MODO == PARK_PARALELO_REV) {
              parkFase   = 30;
              parkFaseMs = millis(); parkOdom0 = odomMm;
              Serial.println("PARK fase 30: ajuste tras el poste 2 (PARK_REV_AJUSTE_MM)");
            } else {
              if (parkGHook) {   // esta 2a pared es la madera 2 -> replay 70 (frente, retorno o media vuelta)
#if FOX_TOF && FOX_ENCODER
                iniciarParkGuiadoEnMadera2();
#endif
                break;
              }
              parkFase   = 1; parkSDisparo = false; parkSFallback = false;   // PARK_SIMPLE: disparo nuevo desde este poste 2
              parkFaseMs = millis(); parkOdom0 = odomMm;
              Serial.println("PARK fase 1: avance extra tras el poste 2 (PARK_POSTE2_*)");
            }
            break;
          } else if (tHueco >= PARK_HUECO_TIMEOUT_MS && (tHueco - PARK_HUECO_TIMEOUT_MS) < 40) {
            Serial.print("PARK: hueco largo sin 2a pared (t=");
            Serial.print(tHueco); Serial.println("ms) — sigo buscando, no reverseo");
          }
        }

        // Control dinámico durante la Fase 0
        if (PARK_TEST_MANO) {
          motorCoast();
          escribirServo(centroServo);
        } else {
          // Red de seguridad: timeout. FRENTE solo si SOLO_EXTERIOR está apagado (con
          // SOLO_EXTERIOR el frontal no se lee en fase 0, igual que ParkinHalf punta).
          if (!PARK_PUNTA_SOLO_EXTERIOR) {
            parkFrenteCnt = (distF_filtrada > 0 && distF_filtrada <= PARK_FRENTE_CM) ? parkFrenteCnt + 1 : 0;
            if (parkFrenteCnt >= 3)      { parkRecuperarEscaneo("FRENTE cerca sin cajon"); break; }
          } else {
            parkFrenteCnt = 0;
          }
          if (tEn >= PARK_TIMEOUT_MS)    { parkRecuperarEscaneo("TIMEOUT sin cajon");      break; }

          // Wall follower ParkinHalf (mismas GANANCIAS que ESTACIONANDO_PUNTA
          // fase 0, pero con el objetivo del paralelo: PARK_PARED_CM).
          float distPared = PARK_PARED_CM + parkErrPared;   // == extRaw
          float rumboRaw;
          if (PARK_PARED_LOOK_MM > 0.0f) {
            // 2026-11-23 (orillas179 oscilaba a 34-39 cm): punto adelante en vez de KPOS lineal. El rumbo
            // objetivo apunta a la línea de PARK_PARED_CM a LOOK_MM adelante: entra con ángulo si va
            // lejos y llega a la línea ya derecho. El ToF lateral mide oblicuo con el carro inclinado
            // (lectura/cos): se corrige con el rumbo contra la pared para no realimentar la oscilación.
            float angRel = fabsf(anguloGyro - parkRumboParalelo());
            if (angRel > 45.0f) angRel = 45.0f;
            float errCm = (parkErrPared != 0.0f) ? distPared * cosf(angRel * 0.0174533f) - PARK_PARED_CM : 0.0f;
            rumboRaw = atan2f(errCm * 10.0f, PARK_PARED_LOOK_MM) * 57.2958f + PARK_PUNTA_KI_POS * puntaIntPared;
          } else {
            rumboRaw  = PARK_PUNTA_KPOS * parkErrPared
                        + PARK_PUNTA_KI_POS * puntaIntPared
                        + PARK_PUNTA_KPOS_CERCA * min(0.0f, distPared - PARK_PUNTA_CERCA_CM);
          }
          float limAlejar = (distPared < PARK_PUNTA_CERCA_CM) ? PARK_PUNTA_ANG_MAX_CERCA_DEG
                                                              : PARK_PUNTA_ANG_MAX_DEG;
          // El cap solo limita la autoridad de POSICIÓN; el rumbo paralelo
          // medido va por fuera. Antes todo el objetivo vivía dentro del cap:
          // con un sesgo de 17° (1056) el máximo permitido (+12°) seguía
          // apuntando 5° HACIA la pared y el carro no podía salir nunca.
          // Lejos de la pared (orillas179: salió de la U a 37-40 cm con objetivo 23 y el tope de 8° hacia la
          // pared a ~0.6 m/s no alcanzó a acercarlo antes de la ventana del cajón): más ángulo hacia la pared
          // y sin el tramo rápido hasta quedar a PARK_LEJOS_CM del objetivo.
          const bool lejosPared = parkErrPared > PARK_LEJOS_CM;
          float rumboObj  = parkRumboParalelo()
                            + haciaPared * constrain(rumboRaw, -limAlejar, lejosPared ? PARK_ANG_MAX_LEJOS_DEG : PARK_PUNTA_ANG_MAX_DEG);
          motorAdelante();
          // Sin U: mientras no este sobre la linea de escaneo sigue la ruta de la Pi (que rodea la senal de la entrada); despues, la pared.
          float ruedaScan;
          if (parkDirecto && !parkSinULinea && piRuta && rutaTfOk
              && !(fabsf(rutaExtTapeteCm() - PARK_PARED_CM) <= PARK_SINU_TOL_CM && fabsf(rutaErrCarrilDeg()) <= PARK_SINU_ANG_DEG))
            parkSinULinea = !rutaSteer(ruedaScan) ? true : false;
          else if (parkDirecto) parkSinULinea = true;
          if (parkDirecto && !parkSinULinea) escribirServo(rutaServo(ruedaScan));
          else if (parkGPI) parkGVolante();
          else servoRumboPunta(rumboObj, PARK_PUNTA_KP_ANG_SEGUIR, PARK_PARED_LOOK_MM > 0.0f ? PARK_PARED_KD : PARK_PUNTA_KD_RATE);
          // En ESTACIONANDO la Pi no manda rt=1: la transformación y pka quedan las últimas.
          // El PWM no cae en seco: tau de tracción ~0.17 s. 2 tau bastan para llegar
          // a la velocidad lenta; el piso PARK_SCAN_RAPIDO_MM sigue de tope.
          const int pwmScanRap = (!parkDirecto && PARK_SCAN_U_PWM > 0) ? (int)PARK_SCAN_U_PWM : (int)PARK_SCAN_RAPIDO_PWM;
          float vRap = ((float)pwmScanRap - 42.1f) * 4.02f;
          float vLen = ((float)PARK_PUNTA_PWM - 42.1f) * 4.02f;
          float dFreno = (float)PARK_SCAN_RAPIDO_MM;
          if (vRap > vLen + 50.0f) {
            float tau = 0.17f, T = 2.0f * tau;
            float d = vLen * T + (vRap - vLen) * tau * (1.0f - expf(-T / tau)) + 50.0f;
            if (d < dFreno) dFreno = d;
          }
          bool rapido = PARK_SCAN_RAPIDO_PWM > 0 && parkScanSubFase == 0 && rutaTfOk && rutaSecSalida >= 0 && !lejosPared
                        && !isnan(rutaPka)
                        && (parkDirecto ? alongSalidaMm() < rutaPka - PARK_CAJON_LARGO_MM - dFreno : alongSalidaMm() > rutaPka + dFreno + (float)PARK_U_LENTO_MM);
          int pwmEsc = PARK_PUNTA_PWM;
          // Sin U: cerca de la madera de adelante, lento, para que el instante en que el sonar la ve fije bien la posicion (error ~ v * 50 ms).
          if (parkDirecto && !isnan(rutaPka) && !rapido && alongSalidaMm() >= rutaPka - PARK_SINU_B2_OFF_MM - (float)PARK_SINU_LENTO_MM)
            pwmEsc = PARK_SINU_PWM_B2;
          if (!parkDirecto && !rapido && PARK_U_PWM_LENTO > 0) pwmEsc = PARK_U_PWM_LENTO;
          setMotorTope(rapido ? pwmScanRap : pwmEsc, (rapido && PARK_SCAN_TOPE > 0) ? (int)PARK_SCAN_TOPE : MOTOR_MAX);
        }

        if (logEsteLoop) {
          Serial.print(" | PARK f=0 sub="); Serial.print(parkScanSubFase);
          Serial.print(" ext="); Serial.print(extRaw);
          Serial.print(" base="); Serial.print(parkBase, 1);
          Serial.print(" caida="); Serial.print(parkCaidaCnt);
          Serial.print(" arm="); Serial.print(armada ? 1 : 0);
        }
        break;
      }

      // ── Fase 1: avance extra tras el poste 2 (PARK_POSTE2_*) a PARK_ALIGN_CM ──
      if (parkFase == 1) {
        if (PARK_TEST_MANO) {
          motorCoast();
          escribirServo(centroServo);
          break;
        }
#if FOX_TOF && FOX_ENCODER
        // PARK_SIMPLE: el disparo sale del borde de salida de la madera 2 (ToF lateral) + encoder.
        if (PARK_SIMPLE && FOX_TOF && FOX_ENCODER && !parkSFallback) {
          if (!parkSDisparo) {   // primera vuelta de la fase 1
            parkSDisparo = true; parkSTabla = false; parkSBorde = false; parkSMin = 1e9f;
            parkSH = -1; parkSHsum = 0; parkSHn = 0; parkSOdP2 = odomMmF; parkSTofMs = 0; parkSObj = 0;
          }
          const int side = parkParedEsIzquierda ? 0 : 1;
          if (PARK_S_TOFT(side) != parkSTofMs) {
            parkSTofMs = PARK_S_TOFT(side);
            const float r = (float)tofMm[side];
            if (!parkSBorde) {
              if (r <= 0 || r <= PARK_S_TABLA_MM) { parkSTabla = true; if (r > 0) parkSMin = min(parkSMin, r); }
              else if (parkSTabla && r >= (parkSMin < 1e8f ? parkSMin : PARK_S_TABLA_MM) + PARK_S_SUBIDA_MM) {
                parkSBorde = true; parkSOdBorde = odomMmF;
                Serial.print("PARK S borde madera 2: r="); Serial.print(r, 0); Serial.print(" min="); Serial.print(parkSMin, 0);
                Serial.print(" tras poste2 +"); Serial.println(odomMmF - parkSOdP2, 0);
              }
            }
            if (parkSBorde && r > PARK_S_TABLA_MM && r < 500 && parkSHn < 4) { parkSHsum += r; parkSHn++; }
          }
          if (!parkSBorde && odomMmF - parkSOdP2 >= PARK_S_BUSCA_MM) {
            if (!parkSTabla) {   // nunca vio la madera: el poste 2 salio de otra cosa (odometria/espera) -> camino de siempre
              parkSFallback = true;
              Serial.println("PARK S: sin madera en el ToF lateral -> plan normal (fase 40)");
            } else {
              parkSBorde = true; parkSOdBorde = parkSOdP2 + PARK_S_SUPONE_MM;
              Serial.println("PARK S: borde no visto, lo supongo en poste2+SUPONE");
            }
          }
          if (!parkSFallback) {
            // sigue la pared igual que la fase 1 normal
            bool lv = (extRaw > 2 && extRaw <= PARK_PARED_MAX_CM);
            if (lv) { parkErrPared = (float)extRaw - PARK_ALIGN_CM; parkInvalidasCnt = 0; }
            else if (++parkInvalidasCnt > 10) parkErrPared = 0.0f;
            motorAdelante();
            servoRumboPark(haciaPared * constrain(PARK_KPOS * parkErrPared, -PARK_ANG_MAX_DEG, PARK_ANG_MAX_DEG));
            setMotor(PARK_PWM);
            if (parkSBorde) {
              float hTof = parkSHn > 0 ? parkSHsum / parkSHn : (parkBase > 5.0f ? parkBase * 10.0f + PARK_S_TOF_LAT_OFS_MM : 287.0f);
              parkSH = hTof - PARK_S_TOF_LAT_OFS_MM;
              parkSObj = PARK_S_TOF_EJE_MM + parkSTablaE(parkSH) - PARK_S_BORDE_OFS_MM;
              const float v = max(encVelMmS, 0.0f), coast = v * v / (2.0f * PARK_S_COAST_A);
              const float hecho = odomMmF - parkSOdBorde;
              if (hecho + coast >= parkSObj || millis() - parkFaseMs > 4000UL) {
                motorCoast(); escribirServo(centroServo);
                parkBaseLlegada = parkSH * 0.1f;
                parkFase = 50; parkSLeg = 0; parkSMov = false; parkSPausa = PARK_PL_PAUSA_MS;
                parkFaseMs = millis(); parkOdom0 = odomMm;
                Serial.print("PARK S disparo: hueco="); Serial.print(parkSH, 0); Serial.print(" obj="); Serial.print(parkSObj, 0);
                Serial.print(" hecho="); Serial.print(hecho, 0); Serial.print(" v="); Serial.println(v, 0);
              }
            }
            break;
          }
        }
#endif
        bool lecturaValida = (extRaw > 2 && extRaw <= PARK_PARED_MAX_CM);
        if (lecturaValida) {
          parkErrPared     = (float)extRaw - PARK_ALIGN_CM;
          parkInvalidasCnt = 0;
        } else if (++parkInvalidasCnt > 10) {
          parkErrPared = 0.0f;
        }
        float rumboObj = haciaPared * constrain(PARK_KPOS * parkErrPared,
                                                -PARK_ANG_MAX_DEG, PARK_ANG_MAX_DEG);
        motorAdelante();
        servoRumboPark(rumboObj);
        setMotor(PARK_PWM);
        // Avance escalado con la distancia de llegada (ver PARK_POSTE2_*).
        // parkBase ya no se mueve aquí: el sonar viene viendo el poste 2, así
        // que conserva el último valor bueno de la pared.
        long espera = (long)PARK_POSTE2_WAIT_MS
                    + (long)((parkBase - PARK_POSTE2_REF_CM) * PARK_POSTE2_MS_POR_CM);
        if (!(parkBase > 5.0f)) espera = (long)PARK_POSTE2_WAIT_MS;   // base no creíble
        // Avance por DISTANCIA y no por tiempo: si el carro viene más lento,
        // necesita más ms para recorrer los mismos cm (ver PARK_VEL_COMP).
        // parkVelCmS = 0 -> no se pudo medir -> se queda el tiempo nominal.
        if (PARK_VEL_COMP && parkVelCmS > 0.0f)
          espera = (long)((float)espera * (PARK_VEL_REF_CM_S / parkVelCmS));
        espera = constrain(espera, (long)PARK_POSTE2_MIN_MS, (long)PARK_POSTE2_MAX_MS);
        float avanceMm = PARK_POSTE2_MM
                       + ((parkBase > 5.0f) ? (parkBase - PARK_POSTE2_REF_CM) * PARK_POSTE2_MM_POR_CM : 0.0f);
        if (parkFinTramo(avanceMm, (unsigned long)espera)) {
          Serial.print("PARK fase 1 fin: avance="); Serial.print(parkRecorridoMm(), 0);
          Serial.print("mm t="); Serial.println(millis() - parkFaseMs);
          motorCoast();
          // 2026-10-04: NO pre-colocar FULL EXTERNO aquí. El carro todavía
          // trae inercia hacia adelante (coast, no frenado); con las ruedas
          // ya a tope la trompa se abre hacia la pared MIENTRAS SIGUE
          // avanzando (medido: Ang 0.0 -> 8.8° entre el fin de la fase 1 y
          // el fin de la fase 2, antes de que arranque la reversa real), lo
          // que come hueco del cajón y deja la cola mal orientada para el
          // swing de la fase 3. Servo RECTO durante el coast; FULL EXTERNO
          // se pone recién al entrar a la fase 3 (reversa de verdad), igual
          // que el patrón COAST+centro de las demás maniobras (ver
          // comentario de MANIOBRA_FRENO_MS).
          escribirServo(centroServo);
          // Altura lateral con la que el carro llegó al cajón: es lo que la
          // fase 14 tiene que compensar. parkBase (EMA de la pared, no el
          // instantáneo) porque el sonar ya está viendo el poste 2.
          parkBaseLlegada = parkBase;
          // Ángulo de entrada para ESTA llegada. delta = corrimiento lateral
          // que hace falta; un arco de ida+vuelta de ángulo a entrega
          // 2R(1-cos a), así que se invierte. Si delta >= R el arco se queda
          // en el tope de 60° y lo que sobra lo pone el recto de la fase 14.
          {
            float delta = parkBaseLlegada - PARK_FINAL_CM;
            float dosR  = 2.0f * PARK_RADIO_CM;
            if (!(parkBaseLlegada > 5.0f) || delta >= PARK_RADIO_CM) {
              parkAngObjetivo = (float)PARK_ANG_IN_DEG;
            } else if (delta <= 0.0f) {
              parkAngObjetivo = (float)PARK_ANG_MIN_IN_DEG;
            } else {
              parkAngObjetivo = degrees(acos(1.0f - delta / dosR));
              parkAngObjetivo = constrain(parkAngObjetivo,
                                          (float)PARK_ANG_MIN_IN_DEG,
                                          (float)PARK_ANG_IN_DEG);
            }
          }
          parkFase   = 2;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.print("PARK fase 2: COAST (ext=");
          Serial.print(extRaw);
          Serial.print(" base="); Serial.print(parkBaseLlegada, 1);
          Serial.print(" ang="); Serial.print(anguloGyro, 1);
          Serial.println(") -> reversa FULL EXTERNO");
        }
        break;
      }

      // ══════════════════════════════════════════════════════════════════
      // PARK_PARALELO_REV (T15b2): fases 30-38, ver el comentario junto a
      // PARK_REV_AJUSTE_MM. Solo se entra aquí si PARK_MODO ==
      // PARK_PARALELO_REV (ver el branching al final de la fase 0).
      // ══════════════════════════════════════════════════════════════════

      // ── Fase 30: ajuste en mm tras el poste 2 (puede ser negativo) ─────
      if (parkFase == 30) {
        bool avanza = (PARK_REV_AJUSTE_MM >= 0.0f);
        if (avanza) motorAdelante(); else motorReversa();
        escribirServo(centroServo);
        setMotor(avanza ? PARK_PWM : PARK_REV_PWM);
        if (!avanza && parkAtrasPegado()) {
          motorCoast(); escribirServo(centroServo);
          Serial.print("PARK fase 30: ATRAS PEGADO (distB="); Serial.print(distB_filtrada, 1);
          Serial.println(") -> fase 31 ya");
          parkFase   = 31;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          break;
        }
        if (parkFinTramo(fabs(PARK_REV_AJUSTE_MM), PARK_REV_AJUSTE_MAX_MS)) {
          motorCoast();
          escribirServo(centroServo);
          parkFase   = 31;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.print("PARK fase 31: COAST tras ajuste ("); Serial.print(PARK_REV_AJUSTE_MM, 0);
          Serial.println("mm)");
        }
        break;
      }

      // ── Fase 31: COAST (MANIOBRA_FRENO_MS), luego arranca el swing A ───
      if (parkFase == 31) {
        motorCoast();
        escribirServo(centroServo);
        if (millis() - parkFaseMs >= MANIOBRA_FRENO_MS) {
          motorReversa();
          escribirServo(servoHaciaPared);
          parkFase   = 32;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.print("PARK fase 32: REV SWING A FULL EXTERNO hasta 90deg (ref=");
          Serial.print(parkRumboRef, 1); Serial.println(")");
        }
        break;
      }

      // ── Fase 32: (A) REV SWING FULL EXTERNO hasta 90° de parkRumboRef ──
      if (parkFase == 32) {
        motorReversa();
        escribirServo(servoHaciaPared);
        setMotor(PARK_REV_PWM);
        if (parkRevAtrasPegado()) {
          motorCoast(); escribirServo(centroServo);
          Serial.print("PARK fase 32: ATRAS PEGADO (distB="); Serial.print(distB_filtrada, 1);
          Serial.println(") -> fase 35");
          parkFase   = 35;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          break;
        }
        float swingMag    = fabs(anguloGyro - parkRumboRef);
        bool  swingListo  = (swingMag >= (90.0f - PARK_REV_SWING_OVERSHOOT_DEG));
        bool  swingTimeout = (millis() - parkFaseMs >= PARK_SWING_TIMEOUT_MS);
        if (swingListo || swingTimeout) {
          parkFase   = 33;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.print("PARK fase 33: REV recta hasta distB<="); Serial.print(PARK_REV_B_CM, 0);
          Serial.print("cm (swing="); Serial.print(swingMag, 1);
          Serial.println(swingTimeout ? " TIMEOUT)" : ")");
        }
        break;
      }

      // ── Fase 33: (B) REV recta (servo centro) hasta distB_filtrada objetivo ──
      // PARK_REV_B_CM = 0 -> normalmente ya se cumple en el primer loop (0 mm
      // de recto, como permite el plan). PARK_REV_B_MAX_MM/_MS son la red de
      // seguridad si no hay ToF trasero (distB_filtrada queda en -1).
      if (parkFase == 33) {
        motorReversa();
        escribirServo(centroServo);
        setMotor(PARK_REV_PWM);
        if (parkRevAtrasPegado()) {
          motorCoast(); escribirServo(centroServo);
          Serial.print("PARK fase 33: ATRAS PEGADO (distB="); Serial.print(distB_filtrada, 1);
          Serial.println(") -> fase 35");
          parkFase   = 35;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          break;
        }
        bool tofListo = (distB_filtrada > 0.0f && distB_filtrada <= PARK_REV_B_CM);
        bool mmTope   = parkUsaEncoder() && (parkRecorridoMm() >= PARK_REV_B_MAX_MM);
        bool timeout  = (millis() - parkFaseMs >= PARK_REV_B_MAX_MS);
        if (tofListo || mmTope || timeout) {
          escribirServo(servoHaciaPared);
          parkFase   = 34;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.print("PARK fase 34: REV SWING C FULL EXTERNO hasta 180deg (distB=");
          Serial.print(distB_filtrada, 1);
          Serial.println(tofListo ? ")" : mmTope ? " TOPE mm)" : " TIMEOUT)");
        }
        break;
      }

      // ── Fase 34: (C) REV SWING FULL EXTERNO hasta 180° de parkRumboRef ──
      // El carro queda paralelo pero mirando al revés del sentido de marcha.
      if (parkFase == 34) {
        motorReversa();
        escribirServo(servoHaciaPared);
        setMotor(PARK_REV_PWM);
        if (parkRevAtrasPegado()) {
          motorCoast(); escribirServo(centroServo);
          Serial.print("PARK fase 34: ATRAS PEGADO (distB="); Serial.print(distB_filtrada, 1);
          Serial.println(") -> fase 35");
          parkFase   = 35;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          break;
        }
        float swingMag     = fabs(anguloGyro - parkRumboRef);
        bool  swingListo   = (swingMag >= (180.0f - PARK_REV_SWING_OVERSHOOT_DEG));
        bool  swingTimeout = (millis() - parkFaseMs >= PARK_SWING_TIMEOUT_MS);
        if (swingListo || swingTimeout) {
          motorCoast();
          escribirServo(centroServo);
          parkCenterCnt = 0;
          parkFase   = 35;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.print("PARK fase 35: COAST -> pasadas (swing="); Serial.print(swingMag, 1);
          Serial.println(swingTimeout ? " TIMEOUT)" : ")");
        }
        break;
      }

      // ── Fase 35: COAST antes de las pasadas adelante/atrás ──────────────
      if (parkFase == 35) {
        motorCoast();
        escribirServo(centroServo);
        if (millis() - parkFaseMs >= MANIOBRA_FRENO_MS) {
          motorAdelante();
          parkCenterCnt = 0;
          parkFase   = 36;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.println("PARK fase 36: ACOMODO ADELANTE (rumbo = parkRumboRef+180)");
        }
        break;
      }

      // ── Fase 36: ACOMODO ADELANTE contra parkRumboRef+180 ───────────────
      if (parkFase == 36) {
        float rumboObjRev = parkRumboRef + 180.0f;
        motorAdelante();
        servoRumboPark(rumboObjRev);
        setMotor(PARK_CENTER_PWM_PAR);
        bool dfCerca = (distF_filtrada > 0 && distF_filtrada <= PARK_REV_CENTER_HI_CM);
        parkCenterCnt = dfCerca ? min(parkCenterCnt + 1, PARK_CENTER_DEB) : 0;
        bool dfTope  = (parkCenterCnt >= PARK_CENTER_DEB);
        bool timeout = (millis() - parkFaseMs >= PARK_REV_FWD_MS);
        if (dfTope || timeout) {
          motorCoast();
          escribirServo(centroServo);
          float dif = fabs(anguloGyro - rumboObjRev);
          if (dif <= PARK_REV_FINAL_TOL_DEG) {
            finalizarPark(dfTope ? "REV ADELANTE dF ya a 0" : "REV ADELANTE tiempo ya a 0");
          } else {
            parkFase   = 37;
            parkFaseMs = millis(); parkOdom0 = odomMm;
            Serial.print("PARK fase 38: COAST -> REV final (dif="); Serial.print(dif, 1); Serial.println(")");
          }
        }
        break;
      }

      // ── Fase 37: COAST antes de la reversa final de enderezado ──────────
      if (parkFase == 37) {
        motorCoast();
        escribirServo(centroServo);
        if (millis() - parkFaseMs >= MANIOBRA_FRENO_MS) {
          integralRev   = 0;
          prevErrorRev  = 0;
          lastRevHoldMs = millis();
          motorReversa();
          parkFase   = 38;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.println("PARK fase 38: REV final (rumbo = parkRumboRef+180)");
        }
        break;
      }

      // ── Fase 38: REV final de enderezado contra parkRumboRef+180 ───────
      // Mismo patrón que la fase 13 del paralelo (servoDesdePared, corte por
      // dF/alineado/pegado/atrasPegado/timeout) pero contra el rumbo +180 y
      // ciclando 35<->38 hasta PARK_REV_CICLOS_MAX.
      if (parkFase == 38) {
        float rumboObjRev = parkRumboRef + 180.0f;
        motorReversa();
        escribirServo(servoDesdePared);
        setMotor(PARK_REV_PWM);
        float dif         = fabs(anguloGyro - rumboObjRev);
        bool  alineado    = (dif <= PARK_REV_FINAL_TOL_DEG);
        bool  frenteOk     = (distF_filtrada > 0 && distF_filtrada >= PARK_PR_FINAL_DF_CM);
        bool  pegado       = (extRaw > 0 && extRaw <= PARK_PEGADO_CM);
        bool  atrasPegadoF = (distB_filtrada > 0.0f && distB_filtrada <= PARK_ATRAS_FINAL_CM);
        bool  timeout      = (millis() - parkFaseMs >= PARK_REV_FINAL_TIMEOUT_MS);
        if (frenteOk || alineado || pegado || atrasPegadoF || timeout) {
          Serial.print("PARK fase 38 fin: dif="); Serial.print(dif, 1);
          Serial.print(" dF="); Serial.print(distF_filtrada);
          Serial.print(" ext="); Serial.print(extRaw);
          Serial.print(" distB="); Serial.println(distB_filtrada, 1);
          if (!alineado && !pegado && parkCiclos < PARK_REV_CICLOS_MAX) {
            parkCiclos++;
            motorCoast(); escribirServo(centroServo);
            Serial.print("PARK ciclo "); Serial.print(parkCiclos);
            Serial.println(": no derecho todavia (REV) -> fase 35 de nuevo");
            parkFase   = 35;
            parkFaseMs = millis(); parkOdom0 = odomMm;
          } else {
            finalizarPark(frenteOk     ? "REV FINAL: dF objetivo"
                        : alineado     ? "REV FINAL: ya alineado"
                        : pegado       ? "REV FINAL: pegado de lado"
                        : atrasPegadoF ? "REV FINAL: pegado atras"
                                       : "REV FINAL: TIMEOUT (ciclos agotados)");
          }
        }
        break;
      }

      // Fase 45: acerca hacia la pared exterior y vuelve al rumbo del carril.
      if (parkFase == 45) {
        if (parkM2ReversaActiva && parkM2FwdTrack()) break;
        const float extF45 = parkM2ReversaActiva ? parkM2ExtCm() : rutaExtTapeteCm();
        const float errorCm = extF45 - (parkM2ReversaActiva ? PARK_M2_PARED_OBJ_CM : PARK_PARED_CM);
        const float rumbo = rutaErrCarrilDeg();
        const bool m2Pared = PARK_M2_PARED_AVANZA && parkM2ReversaActiva;
        const bool m2Lejos = m2Pared && alongSalidaMm() > rutaPka + PARK_M2_PARED_ANG_REL_MM;   // ya pasó el corte viejo: entrega solo derecho
        const bool alineado = fabsf(errorCm) <= (parkM2ReversaActiva ? PARK_M2_PARED_OBJ_TOL_CM : 10.0f) && fabsf(rumbo) <= (m2Lejos ? PARK_M2_PARED_ANG_DEG : PARK_GEOM_ANG_DEG);
        const bool pasado = alongSalidaMm() >= rutaPka + 120.0f;
        if (parkM2ReversaActiva && (((m2Pared || PARK_M2_ACERCA_MS > 0) && millis() - parkFaseMs > (unsigned long)(m2Pared ? PARK_M2_PARED_MS : PARK_M2_ACERCA_MS))
                                    || alongSalidaMm() > (m2Pared ? rutaPka + PARK_M2_PARED_MAX_MM : max(rutaPka + 400.0f, parkM2Along0 + PARK_M2_ACERCA_MM))
            || (distF_filtrada > 0 && distF_filtrada <= PARK_UTURN_DF_FORZAR_CM))) {
          // 12-01 barrido: parar aquí dejaba el carro quieto sin ver la 2a madera (sin hug llega lejos de la pared).
          // Fallback: frena y busca la madera en reversa desde donde esté (la fase 42 se endereza al carril).
          if (parkM2Reint == 0 && distF_filtrada > 0 && distF_filtrada <= PARK_UTURN_DF_FORZAR_CM && alongSalidaMm() - rutaPka < PARK_M2_REINT_REL_MM) parkM2Reint = 1;
          parkPEvf("M2 REV entrega forzada ext%.0f ses%.0f err%.1f%s", extF45, parkM2SesgoCm(), rumbo, parkM2Reint == 1 ? " reintento" : "");
          Serial.println("PARK M2 REV: sin alinear -> frena y busca la madera en reversa");
          parkFase = 44; parkFaseMs = millis(); parkOdom0 = odomMm;
        } else if (alineado && (!parkM2ReversaActiva || pasado)) {
          parkFase = 44; parkFaseMs = millis(); parkOdom0 = odomMm;
          if (parkM2ReversaActiva) parkPEvf("M2 alineado ext%.0f ses%.0f n%d", extF45, parkM2SesgoCm(), parkM2SesgoN);
          Serial.print("PARK GEOM ROJO: alineado, ext="); Serial.print(extF45, 1); Serial.print(" sesgo ToF="); Serial.println(parkM2SesgoCm(), 1);
        } else if (!parkM2ReversaActiva && (millis() - parkFaseMs > 3000UL || alongSalidaMm() > 1100.0f
                   || (distF_filtrada > 0 && distF_filtrada <= PARK_UTURN_DF_FORZAR_CM))) {   // M2 tiene sus topes arriba
          parkGeomModo = false;
          parkRevCaeAU("acercamiento GEOM fuera de margen");
        } else {
          const float haciaPared = constrain(errorCm * 1.5f, -25.0f, 55.0f);
          motorAdelante();
          servoRumboPark(direccionIzquierda ? -haciaPared : haciaPared);
          setMotor(PARK_GEOM_ROJO_PWM);
        }
        break;
      }

      // ── Fase 44 (PARK_GEOM_EXT): frena con reversa sobre la linea de escaneo, luego busca la madera retrocediendo (fase 42) ──
      if (parkFase == 44) {
        if (parkM2ReversaActiva) parkM2FwdTrack();
        motorReversa();
        servoRumboPark(0.0f);                             // todavia va hacia adelante: paralelo al carril
        setMotor(PARK_GEOM_FRENO_PWM);
        if (encVelMmS <= PARK_GEOM_V_REV || millis() - parkFaseMs > 1500) {
          Serial.print("PARK GEOM: frenado v="); Serial.print(encVelMmS, 0); Serial.print(" along="); Serial.print(alongSalidaMm(), 0); Serial.println(" -> busco la madera en reversa");
          parkGeomAnclaSec = -1;
#if FOX_TOF && FOX_ENCODER
          if (parkM2ReversaActiva) parkGTofMs = PARK_S_TOFT(parkParedEsIzquierda ? 0 : 1);
#endif
          parkFase = parkM2Reint == 1 ? 47 : 42; if (parkM2Reint == 1) parkM2Reint = 2;
          parkFaseMs = millis(); parkOdom0 = odomMm; parkRevBase = 0.0f; parkRevDrop = 0; parkRevEnMadera = false; parkM2Cand = false; park42Lento = false;
        }
        break;
      }

      // Fase 47 (M2, 1 vez): orillas965 entro a 22 grados y el frente vio la pared en rel-300, antes de la madera 2;
      // la 42 desde ahi solo podia ver la madera 1 y se estaciono un cajon atras. Retrocede enderezando y vuelve a la 45.
      if (parkFase == 47) {
        motorReversa();
        const float out47 = -(PARK_KP_ANG * (0.0f - anguloGyro) - PARK_KD_RATE * gyroRate);   // como la 42: en reversa el volante va al reves
        escribirServo(constrain(centroServo + (int)constrain(out47, (float)-PARK_SERVO_MAX, (float)PARK_SERVO_MAX), SERVO_MIN_DEG, SERVO_MAX_DEG));
        setMotorTope(PARK_GEOM_BUSCA_PWM, PARK_GEOM_TOPE);
        const float atras47 = (float)(parkOdom0 - odomMm);
        bool cola47 = false;
#if FOX_TOF && FOX_ENCODER
        cola47 = tofMm[2] > 0 && tofMm[2] <= PARK_R_SEGURO_MM && millis() - PARK_S_TOFT(2) <= 80UL;
#endif
        if ((atras47 >= 100.0f && fabsf(anguloGyro) <= 6.0f) || atras47 >= PARK_M2_REINT_MM || millis() - parkFaseMs > 2500UL || cola47) {
          parkPEvf("M2 reintento atras%d err%.1f", (int)atras47, anguloGyro);
          parkFase = 45; parkFaseMs = millis(); parkOdom0 = odomMm;
        }
        break;
      }

      // ── Fase 41: pasa el cajon recto por el carril hasta w = PARK_REV_W_MM y de ahi al plan de reversa ──
      if (parkFase == 41) {
        motorAdelante();
        // La madera de adelante es una bajada del sonar de pared (pka de la Pi trae +-30 mm; el sonar +-5 con la correccion de inclinacion).
        float pw, ph; parkPlanPose(pw, ph);
        if (!parkRevAnc && !PARK_REV_SOLO_ATRAS && extRaw > 2 && extRaw < 150) {
          // bajada del sonar de pared respecto a las lecturas anteriores (no se usa la pared esperada por la pose: trae decenas de mm de error)
          if (parkRevBase <= 0.0f) parkRevBase = (float)extRaw;
          if ((float)extRaw < parkRevBase - PARK_REV_CAIDA_CM) {
            if (++parkRevDrop >= 2) {
              parkDetAlong = alongSalidaMm(); parkDetHPose = parkHPoseMm();
              float t = parkThCarril(); parkDetTh = isnan(t) ? 0.0f : constrain(t, -25.0f, 25.0f);
              // altura del eje por el sonar (el sonar va 68 mm al costado y 64 adelante del eje, el haz sale inclinado theta)
              float tr = parkDetTh * 0.0174533f;
              parkDetHSon = (parkRevBase * 10.0f + 68.0f) * cosf(tr) - 64.0f * sinf(tr);
              parkRevAnc = true;
              Serial.print("PARK REV: madera de adelante por sonar along="); Serial.print(parkDetAlong, 0); Serial.print(" ext="); Serial.print(extRaw); Serial.print(" base="); Serial.println(parkRevBase, 0);
              parkPlanPose(pw, ph);
            }
          } else { parkRevDrop = 0; parkRevBase += 0.5f * ((float)extRaw - parkRevBase); }
        }
        // rumbo hacia la pared proporcional a la altura que falta (th negativo = nariz a la pared); anguloGyro: + = izquierda
        float thCmd = -constrain(PARK_REV_KH * (ph - PARK_REV_H0), 0.0f, 20.0f);
        const bool geomCw = parkGeomCwEntrada();
        // Acerca el eje a la banda de escaneo una vez pasada la madera.
        if (geomCw && pw >= 250.0f) thCmd = -constrain(0.50f * (ph - 305.0f), 0.0f, 30.0f);
        servoRumboPark(direccionIzquierda ? thCmd : -thCmd);
        setMotor(PARK_REV_AVANCE_PWM);
        // para donde la recta a PARK_REV_TH1 (arco EXT + recta + arco INT) llega a (WF, HEND): w = WF + R(2 sin t) + (h-HEND-2R(1-cos t))/tan t
        float t1 = PARK_REV_TH1 * 0.0174533f;
        float wStop = PARK_PL_WF + 2.0f * PARK_PL_RI * sinf(t1) + max(ph - PARK_PL_HEND - 2.0f * PARK_PL_RI * (1.0f - cosf(t1)), 0.0f) / tanf(t1);
        if (parkGeomModo && PARK_GEOM_WSTOP > 0.0f) wStop = PARK_GEOM_WSTOP;
        if (geomCw) {
          const float rumbo = parkThCarril();
          const float t0 = isfinite(rumbo) ? rumbo * DEG_TO_RAD : 0.0f;
          const float lo = 25.0f * DEG_TO_RAD;
          const float t = fminf(PARK_GEOM_CW_ANG_DEG * DEG_TO_RAD, parkGeomCwMaxT1(ph, t0, lo));
          wStop = PARK_GEOM_CW_W_MM + parkGeomCwRetroceso(ph, t0, t) - PARK_GEOM_CW_COAST_MM;
        }
        bool senalAdelante = distF_filtrada > 0 && distF_filtrada <= PARK_REV_DF_CM && fabsf(parkThCarril()) <= 12.0f && millis() - parkFaseMs > 300;   // la senal de la entrada del cuadrante esta delante del cajon
        if (!parkRevAnc && (pw >= wStop + PARK_REV_SIN_ANCLA_MM || senalAdelante || millis() - parkFaseMs > 6000)) { parkRevCaeAU(senalAdelante ? "senal adelante" : "sin ver la madera"); break; }
        const bool limiteAvance = senalAdelante || millis() - parkFaseMs > 6000;
        if (parkIdaAncla && pw < wStop && limiteAvance) {
          parkRevCaeAU(senalAdelante ? "senal antes del punto de reversa" : "avance IDA incompleto");
          break;
        }
        if (parkRevAnc && (pw >= wStop || limiteAvance)) {
          Serial.print("PARK REV fin avance w="); Serial.print(pw, 0); Serial.print(" h="); Serial.println(ph, 0);
          motorCoast(); escribirServo(centroServo);
          parkFase = 2; parkFaseMs = millis(); parkOdom0 = odomMm;
        }
        break;
      }

      // ── Fase 42: retrocede recto buscando la madera de adelante con el sonar (al reves: la cara de atras de la madera es w=284) ──
      if (parkFase == 42) {
        motorReversa();
        escribirServo(centroServo);
        if (!parkGeomModo) setMotor(PARK_REV_BUSCA_PWM);
        else {
          // 945/953: el cambio a BUSCA era al cruzar pka+LENTO, aun a ~400-550 mm/s; la madera 2 (pka-110..-175) daba 1 lectura
          // y tomaba la madera 1. Frena antes, con la distancia de frenado, y ya no vuelve a RAPIDO.
          const float v42 = fabsf(encVelMmS), vb42 = max(vMando((float)PARK_GEOM_BUSCA_PWM, -1), 0.0f);
          const float frena42 = PARK_LIBRE_LAT_S * v42 + max(0.0f, v42 * v42 - vb42 * vb42) / (2.0f * PARK_LIBRE_DECEL);
          const bool fw42 = PARK_M2_FWD_LENTO_MM > 0.0f && !isnan(parkM2FwdAl) && alongSalidaMm() - frena42 <= parkM2FwdAl + PARK_M2_FWD_LENTO_MM;
          if (!park42Lento && (parkM2Cand || fw42 || alongSalidaMm() - frena42 <= rutaPka + PARK_GEOM_LENTO_MM)) {
            park42Lento = true;
            parkPEvf("M2 lento rel%d fw%d v%d%s", (int)(alongSalidaMm() - rutaPka), isnan(parkM2FwdAl) ? -9999 : (int)(parkM2FwdAl - rutaPka), (int)encVelMmS, fw42 ? " ida" : "");
          }
          setMotorTope(park42Lento ? PARK_GEOM_BUSCA_PWM : PARK_GEOM_RAPIDO_PWM, PARK_GEOM_TOPE);
        }
        float pw, ph; parkPlanPose(pw, ph);
        if (parkGeomModo) {
          // reversa hacia la linea del escaneo: nariz a la isla (th > 0) si sobra altura; en reversa el volante va al reves
          float altura = parkHPoseMm();
          if (PARK_SCAN_ARRIVAL_COMP && parkRevBase > 0.0f) {
            const float rumbo = (direccionIzquierda ? anguloGyro : -anguloGyro) * DEG_TO_RAD;
            altura = (parkRevBase * 10.0f + 68.0f) * cosf(rumbo) - 64.0f * sinf(rumbo);
          }
          // M2 ya dejo el carro a su distancia (fase 45): la reversa sostiene la altura que trae (la 1a del ToF de pared),
          // no PARK_GEOM_H_OBJ. Con H_OBJ lo torcia +-5..7 grados y lo abria 2-4 cm antes de la maniobra (fake 12-08
          // 224825-234040: base -> SEP +20, entraba topado). Sin ToF de pared todavia: rumbo 0 (BNO, paralelo al carril).
          static unsigned long m2HFase = 0; static float m2HRef = NAN;
          if (m2HFase != parkFaseMs) { m2HFase = parkFaseMs; m2HRef = NAN; }
          float thObj;
          if (parkM2ReversaActiva) {
            if (isnan(m2HRef) && PARK_SCAN_ARRIVAL_COMP && parkRevBase > 0.0f) m2HRef = altura;
            thObj = isnan(m2HRef) ? 0.0f : constrain(PARK_GEOM_KH * (altura - m2HRef), -PARK_M2_REV_TH_MAX, PARK_M2_REV_TH_MAX);
          } else {
            thObj = constrain(PARK_GEOM_KH * (altura - PARK_GEOM_H_OBJ), -PARK_GEOM_TH_MAX, PARK_GEOM_TH_MAX);
          }
          float ref = direccionIzquierda ? thObj : -thObj;
          float out = -(PARK_KP_ANG * (ref - anguloGyro) - PARK_KD_RATE * gyroRate);
          out = constrain(out, (float)-PARK_SERVO_MAX, (float)PARK_SERVO_MAX);
          escribirServo(constrain(centroServo + (int)out, SERVO_MIN_DEG, SERVO_MAX_DEG));
        }
#if FOX_TOF && FOX_ENCODER
        if (parkM2ReversaActiva) {
          const float rel = alongSalidaMm() - rutaPka;
          const int side = parkParedEsIzquierda ? 0 : 1;
          const unsigned long muestra = PARK_S_TOFT(side);
          if (parkM2Cand && (encVelMmS > -PARK_M2_REV_UNA_ARRANCA_V || parkM2CandOd - odomMmF >= PARK_M2_REV_UNA_MAX_MM)) {
            // 945: la madera 2 se vio 1 vez a ~550 mm/s; ya frenado, replay desde esa lectura (como el del mapa) en vez de ir por la madera 1
            Serial.print("PARK M2 REV madera de 1 lectura, pasado="); Serial.println(parkM2CandOd - odomMmF, 0);
            parkPEvf("M2 tof 1 lectura pasado%d v%d", (int)(parkM2CandOd - odomMmF), (int)encVelMmS);
            parkM2ReversaActiva = false;
            iniciarParkGuiadoEnMadera2();
            parkPOd = parkM2CandOd; parkROd0 = parkM2CandOd - PARK_G_REV_EDGE_MM; parkPX = PARK_G_REV_EDGE_MM;
            parkRSepBase = parkRevBase * 10.0f;
          } else
          if (PARK_M2_REV_MAPA_MM > 0.0f && rel < -PARK_M2_REV_MAPA_MM && fabsf(rutaErrCarrilDeg()) <= 25.0f) {
            // Sin eco: la madera está donde dice el mapa. Arranca el replay como si la hubiera visto en DET_MM,
            // con los mm ya retrocedidos de más (D) para que fase 70 los integre igual que tras una detección.
            const float D = PARK_M2_REV_MAPA_DET_MM - rel;
            Serial.print("PARK M2 REV madera por mapa rel="); Serial.println(rel, 0);
            parkPEvf("M2 mapa reversa rel%d", (int)rel);
            parkM2ReversaActiva = false;
            iniciarParkGuiadoEnMadera2();
            parkPOd = odomMmF + D; parkROd0 = odomMmF + D - PARK_G_REV_EDGE_MM; parkPX = PARK_G_REV_EDGE_MM;
          } else
          if (rel < -PARK_M2_REV_LIMITE_MM || millis() - parkFaseMs > (unsigned long)PARK_GEOM_BUSCA_MS
              || (tofMm[2] > 0 && tofMm[2] <= PARK_R_SEGURO_MM && millis() - PARK_S_TOFT(2) <= 80UL)) {
            parkM2Detener("limite de busqueda");
          } else if (encVelMmS < -15.0f && muestra != parkGTofMs && millis() - muestra <= 80UL) {
            parkGTofMs = muestra;
            const float r = (float)tofMm[side];
            const float err = rutaErrCarrilDeg();
            const float yaw = err * DEG_TO_RAD;
            const float pared = (rutaExtTapeteCm() + parkM2SesgoCm()) * 10.0f + PARK_S_TOF_LAT_OFS_MM;   // con el sesgo ToF de la fase 45
            const float ecoRel = rel + PARK_S_TOF_EJE_MM * cosf(yaw)
                               + (parkParedEsIzquierda ? -1.0f : 1.0f) * (r + 35.2f) * sinf(yaw);
            // Aprende la pared con muestras frescas. El salto corto sólo cuenta
            // retrocediendo y con el punto del eco dentro de la ventana de M2.
            // orillas638: pose ext 24 cm y la pared real a 37 (tL 400): con |r-pared|<=85 nunca aprendió y la madera (tL 190) se ignoró.
            // Solo de un lado: la madera siempre lee MÁS CERCA que la pared; más lejos que la pose es pared.
            if (r > 0.0f && r < 700.0f && r - pared >= -85.0f && !(parkRevBase > 0.0f && r <= parkRevBase * 10.0f - PARK_G_BAJADA_MM)) {
              parkRevBase = parkRevBase > 0.0f ? 0.5f * parkRevBase + 0.05f * r : r * 0.1f;
            }
            const bool madera = r > 0.0f && parkRevBase > 0.0f && r <= parkRevBase * 10.0f - PARK_G_BAJADA_MM
                             && ecoRel >= -PARK_M2_REV_ECO_ANTES_MM && ecoRel <= 220.0f && fabsf(err) <= 25.0f;
            parkRevDrop = madera ? parkRevDrop + 1 : 0;
            if (madera && parkRevDrop == 1 && !parkM2Cand && PARK_M2_REV_UNA_V > 0.0f && encVelMmS <= -PARK_M2_REV_UNA_V && r <= parkRevBase * 10.0f - PARK_M2_REV_UNA_BAJADA_MM) {
              parkM2Cand = true; parkM2CandOd = odomMmF;   // a esta velocidad el ToF la ve 1 vez: frena y estaciona con ella
              parkPEvf("M2 tof 1a lectura rel%d eco%d r%d base%d v%d", (int)rel, (int)ecoRel, (int)r, (int)(parkRevBase * 10.0f), (int)encVelMmS);
            }
            if (parkRevDrop >= 2) {
              Serial.print("PARK M2 REV madera rel="); Serial.print(rel, 0);
              Serial.print(" r="); Serial.println(r, 0);
              parkPEvf("M2 tof reversa rel%d eco%d r%d base%d err%.1f fw%d", (int)rel, (int)ecoRel, (int)r, (int)(parkRevBase * 10.0f), err, isnan(parkM2FwdAl) ? -9999 : (int)(parkM2FwdAl - rutaPka));
              parkM2ReversaActiva = false;
              iniciarParkGuiadoEnMadera2(); parkROd0 -= PARK_G_REV_EDGE_MM; parkPX = PARK_G_REV_EDGE_MM;
              parkRSepBase = parkRevBase * 10.0f;
            }
          }
          break;
        }
#endif
        if (extRaw > 2 && extRaw < 150) {
          // Fuera del tramo del cajón, aprende la pared durante la reversa.
          // Una vez vista, detecta el salto relativo y evita que un sesgo de
          // pose transversal convierta la cara de la madera en pared.
          float esperada = PARK_SCAN_ARRIVAL_COMP && parkGeomModo && parkRevBase > 0.0f
                         ? parkRevBase : (ph - 68.0f) / 10.0f;
          bool pared = (float)extRaw >= esperada - 6.0f, madera = (float)extRaw < esperada - PARK_REV_CAIDA_CM;
          int borde = 0;   // 1: pared -> madera (cara de atras, w_sonar 284), 2: madera -> pared (cara de adelante, w_sonar 264)
          if (pared) {
            if (parkRevEnMadera && ++parkRevDrop >= 2) borde = 2;
            if (!parkRevEnMadera) { parkRevBase = parkRevBase <= 0.0f ? (float)extRaw : parkRevBase + 0.5f * ((float)extRaw - parkRevBase); parkRevDrop = 0; }
          } else if (madera) {
            if (parkRevBase <= 0.0f) {
              // orillas419: la reversa GEOM empezo en pka+382 con el sonar a 21 cm (la pose esperaba ~30): no era madera,
              // era la pared mas cerca; al leer 26 cm anclo un borde falso y se estaciono antes del cajon (madera real en pka-309).
              if (parkGeomModo && isfinite(rutaPka) && alongSalidaMm() > rutaPka + PARK_REV_INICIO_MADERA_MM) parkRevBase = (float)extRaw;
              else { parkRevEnMadera = true; parkRevDrop = 0; }   // empezo sobre la madera: ancla al salir
            }
            else if (!parkRevEnMadera && ++parkRevDrop >= 2) borde = 1;
          }
          if (borde) {
            float t = parkThCarril(); parkDetTh = isnan(t) ? 0.0f : constrain(t, -25.0f, 25.0f);
            float tr = parkDetTh * 0.0174533f;
            float baseCm = parkRevBase > 0.0f ? parkRevBase : esperada;
            parkDetHPose = parkHPoseMm(); parkDetHSon = (baseCm * 10.0f + 68.0f) * cosf(tr) - 64.0f * sinf(tr);
            // en reversa la deteccion adelanta hacia atras: el cono suma en vez de restar (parkPlanPose resta CONO*(h-350) siempre)
            float wNom = (borde == 1 ? 220.0f : 200.0f) + PARK_REV_B0 + PARK_REV_B1 * (parkDetHSon - 350.0f) + PARK_REV_B2 * (parkDetHSon - 200.0f) * tanf(parkDetTh * 0.0174533f)
                          + PARK_PL_CONO * (parkDetHSon - 350.0f);   // el cono de ida no aplica al reves: se cancela lo que resta parkPlanPose; B0 B1 B2 ajustados con 33 corridas (rmse 3.3 mm)
            // PARK_GEOM_EXT: ToF lateral (110.6 mm delante del eje) cruzando la cara de atras (284) / de adelante (264) de la madera, medido en el gemelo;
            // se cancelan la inclinacion y el cono que resta parkPlanPose para que w quede en ese valor.
            if (parkGeomModo) wNom = PARK_GEOM_W_REV + PARK_GEOM_W_REV_KH * (parkDetHSon - 300.0f) - (borde == 1 ? 0.0f : 20.0f)
                                     + (PARK_PL_TILT ? (parkDetHSon - 200.0f) * tanf(parkDetTh * 0.0174533f) : 0.0f) + PARK_PL_CONO * (parkDetHSon - 350.0f);
            if (PARK_GEOM_ANCLA_LOCAL && parkGeomModo && rutaTfOk && rutaSecSalida >= 0) {
              parkGeomAnclaX = poseXf;
              parkGeomAnclaY = poseYf;
              parkGeomAnclaTh = rutaTh * DEG_TO_RAD;
              parkGeomAnclaSec = rutaSecSalida;
              // Ambos flancos fijan el mismo marco de la madera.
              parkGeomAnclaW = 190.0f + PARK_GEOM_W_REV_KH * (parkDetHSon - 300.0f)
                               - (borde == 1 ? 0.0f : 20.0f);
            }
            parkDetAlong = alongSalidaMm() - (wNom - PARK_PL_W_DET); parkIdaAncla = false;
            Serial.print("PARK REV: madera de adelante por sonar (reversa) hs="); Serial.print(parkDetHSon, 0); Serial.print(" hp="); Serial.print(parkDetHPose, 0); Serial.print(" v="); Serial.print(encVelMmS, 0); Serial.print(" th="); Serial.print(parkDetTh, 1); Serial.print(" wnom="); Serial.print(wNom, 0); Serial.print(" borde="); Serial.print(borde); Serial.print(" along="); Serial.println(alongSalidaMm(), 0);
#if FOX_TOF && FOX_ENCODER
            if (parkGHook && parkGeomModo && !(PARK_G_GEOM_CW_PLAN && !direccionIzquierda)) {   // GEOM (cajon al inicio): la madera 2 vista en reversa -> replay de Erick; su borde (cara del cajon) queda PARK_G_REV_EDGE_MM atras
              iniciarParkGuiadoEnMadera2(); parkROd0 -= PARK_G_REV_EDGE_MM; parkPX = PARK_G_REV_EDGE_MM;
              break;
            }
#endif
            parkRevAnc = true;
            parkFase = 41; parkFaseMs = millis(); parkOdom0 = odomMm;   // con el ancla, de nuevo hacia adelante hasta el w de parada
            motorAdelante();
            break;
          }
        }
        bool sinMadera = parkGeomModo ? (alongSalidaMm() < rutaPka - PARK_GEOM_BUSCA_FIN_MM || millis() - parkFaseMs > (unsigned long)PARK_GEOM_BUSCA_MS)
                                      : (pw < PARK_REV_BUSCA_W_MIN || millis() - parkFaseMs > 4000UL);
        if (sinMadera && PARK_GEOM_SIN_U && parkGeomModo && isfinite(rutaPka)) {
          // prior de la Pi (+-30 mm) en vez de la U: con el cajon atras la U cruzaba la pista (orillas355/358/364)
          parkDetAlong = rutaPka + PARK_GEOM_SIN_U_OFS_MM; parkDetHPose = parkHPoseMm(); parkDetHSon = parkDetHPose; parkDetTh = 0.0f;
          parkRevAnc = true;
          Serial.print("PARK GEOM: sin madera, ancla con pka="); Serial.print(rutaPka, 0); Serial.print(" along="); Serial.println(alongSalidaMm(), 0);
          parkFase = 41; parkFaseMs = millis(); parkOdom0 = odomMm;
          motorAdelante();
        } else if (sinMadera) { parkRevCaeAU("no encuentro la madera"); }
        break;
      }

      // ── Fase 43: centrado final recto entre las maderas (ver PARK_PL_CENTRAR) ──
      if (parkFase == 62) {
        escribirServo(centroServo);
        if (parkCentrarDir == 0) {
          motorCoast();
          const unsigned long ahora = millis(), espera = ahora - parkFaseMs;
          const float velocidad = fabsf(encVelMmS);
          if (velocidad >= 15.0f) break;   // guardia de velocidad original
          if (espera < (unsigned long)PARK_PL_PAUSA_MS) {
            const bool tofNuevo =
                (tofMm[2] > 0 && ahora - PARK_S_TOFT(2) < espera && ahora - PARK_S_TOFT(2) <= 80UL) ||
                (tofMm[3] > 0 && ahora - PARK_S_TOFT(3) < espera && ahora - PARK_S_TOFT(3) <= 80UL);
            if (!(velocidad < PARK_PAUSA_ADAPT_VMAX_MM_S && tofNuevo)) break;
            parkPEv("CENTRAR pausa adapt");
          }
          // Angulo ya parado: si se paso (o no llego) mas de TOK, otro tramo del acomodo.
          const float th62 = -(parkParedEsIzquierda ? 1.0f : -1.0f) * (anguloGyro - parkRumboRef);
          if (fabsf(th62) > PARK_S_TOK && parkSLeg < 3 + PARK_S_LEGS && !parkSOmitirTramo(parkSLeg, fabsf(th62))) {
            char mt[32]; snprintf(mt, sizeof(mt), "CENTRAR th %.1f", th62); parkPEv(mt);
            parkFase = 50 + min(parkSLeg, 9); parkSMov = false; parkSPausa = PARK_PL_PAUSA_MS; parkFaseMs = millis(); parkOdom0 = odomMm;
            break;
          }
          if (fabsf(th62) > PARK_G_CENTRAR_TH_MAX) { parkPEv("CENTRAR chueco"); finalizarPark(parkCentrarMotivo); break; }
          const int tf = tofMm[3], tb = tofMm[2];
          const float err = (float)(tf - tb) - PARK_G_CENTRAR_OFF_MM;   // >0: sobra adelante
          if (tf <= 0 || tb <= 0 || tf > 250 || tb > 250 || fabsf(err) <= PARK_G_CENTRAR_TOL_MM
              || (tf >= PARK_G_CENTRAR_HOLGURA_MM && tb >= PARK_G_CENTRAR_HOLGURA_MM)) {
            parkPEv("CENTRAR ya"); finalizarPark(parkCentrarMotivo); break;
          }
          parkCentrarDir = err > 0.0f ? 1 : -1; parkCentrarMm = fabsf(err) * 0.5f;
          char m[40]; snprintf(m, sizeof(m), "CENTRAR %s %d", parkCentrarDir > 0 ? "ADE" : "REV", (int)lroundf(parkCentrarMm));
          parkPEv(m);
          parkFaseMs = millis(); parkOdom0 = odomMm;
          break;
        }
        if (parkCentrarDir > 0) motorAdelante(); else motorReversa();
        parkArranquePwm = PARK_PL_ARRANQUE_PWM; parkPisoMov = PARK_PL_PISO_RECTO;
        setMotor(parkCentrarDir > 0 ? PARK_PL_PWM_FWD : PARK_PL_PWM_REV);
        parkArranquePwm = 0; parkPisoMov = 0;
        const float v = fabsf(encVelMmS);
        const char *why = nullptr;
        if (parkRecorridoMm() >= parkCentrarMm - v * 0.10f) why = "CENTRAR mm";
        else if (parkCentrarDir > 0 && tofMm[3] > 0 && tofMm[3] <= PARK_G_CENTRAR_MIN_MM) why = "CENTRAR tF";
        else if (parkCentrarDir < 0 && tofMm[2] > 0 && tofMm[2] <= PARK_G_CENTRAR_MIN_MM) why = "CENTRAR tB";
        else if (millis() - parkFaseMs >= (unsigned long)PARK_PL_CENTRAR_MS) why = "CENTRAR tiempo";
        if (why) { motorCoast(); parkPEv(why); finalizarPark(parkCentrarMotivo); }
        break;
      }

      if (parkFase == 43) {
        escribirServo(centroServo);
        if (parkCentrarDir == 0) {
          motorCoast();
          if (millis() - parkFaseMs < (unsigned long)PARK_PL_PAUSA_MS) break;   // que pare y el volante llegue al centro
          // ToF de enfrente si lee (el sonar frontal da ~3 cm menos que el ToF: corrida 1281 cerraba con tF 93 / tB 46 mm)
          float dF = (tofMm[3] > 0 && tofMm[3] < 300) ? tofMm[3] / 10.0f : distF_filtrada;
          float dB = distB_filtrada, err = dF - dB - PARK_PL_CENTRAR_OFF_CM;   // >0: sobra adelante
          Serial.print("PARK centrar dF="); Serial.print(dF, 1); Serial.print(" dB="); Serial.print(dB, 1);
#if FOX_TOF
          if (PARK_PL_CENTRAR_HOLGURA && parkDirecto && tofMm[3] > 0 && tofMm[3] < 300
              && fabsf(err) > PARK_PL_CENTRAR_TOL_CM && dF + dB >= 11.0f && dF + dB <= 16.0f) {
            const int lado = parkParedEsIzquierda ? 0 : 1;
            const float th = parkThCarril();
            const int lateral = tofMm[lado], trasero = tofMm[2];
            bool ecosFrescos = true;
#if !defined(FOX_SIL)
            const unsigned long ahora = millis();
            ecosFrescos = ahora - tofUltimoMs[lado] <= 70UL
                && ahora - tofUltimoMs[2] <= 70UL && ahora - tofUltimoMs[3] <= 70UL;
#endif
            if (ecosFrescos && fabsf(th) <= PARK_PL_TOK && lateral > 0 && lateral < 200
                && trasero > 0 && trasero < 160) {
              const float rad = th * DEG_TO_RAD;
              const float c = cosf(rad), s = sinf(rad);
              // Proyecta la medida lateral del ToF al eje trasero y verifica toda la huella.
              const float h = (lateral + 35.2f) * c - 110.6f * s;
              const float hMin = h + min(-34.0f * s, 155.0f * s) - 65.0f * c;
              const float hMax = h + max(-34.0f * s, 155.0f * s) + 65.0f * c;
              const float esquinaCm = 6.5f * fabsf(s);
              const float dBConservador = min(dB, trasero / 10.0f);
              const float margenCm = min(dF * c - 0.7f, dBConservador * c - PARK_TOF_COLA_CM) - esquinaCm;
              if (hMin >= 10.0f && hMax <= 190.0f && margenCm >= 4.0f) {
                Serial.println(" -> holgura ToF");
                finalizarPark(parkCentrarMotivo); break;
              }
            }
          }
#endif
          if (dF <= 0.0f || dF > 20.0f || dB <= 0.0f || dB > 20.0f || fabsf(err) <= PARK_PL_CENTRAR_TOL_CM) {
            Serial.println(" -> ya");
            finalizarPark(parkCentrarMotivo); break;
          }
          parkCentrarDir = err > 0.0f ? 1 : -1; parkCentrarMm = fabsf(err) * 5.0f;   // la mitad, en mm
          parkDespInicio = true; parkDespPico = 0;
          Serial.print(parkCentrarDir > 0 ? " -> ADELANTE " : " -> REVERSA "); Serial.println(parkCentrarMm, 0);
          parkFaseMs = millis(); parkOdom0 = odomMm;
        }
        if (parkCentrarDir > 0) motorAdelante(); else motorReversa();
        parkArranquePwm = PARK_PL_ARRANQUE_PWM; parkPisoMov = PARK_PL_PISO_RECTO;
        setMotor(parkCentrarDir > 0 ? PARK_PL_PWM_FWD : PARK_PL_PWM_REV);
        parkArranquePwm = 0; parkPisoMov = 0;
        float v = fabsf(encVelMmS);
        bool fin = parkRecorridoMm() >= parkCentrarMm - v * 0.10f;   // ~0.1 s de coast
        if (parkCentrarDir > 0 && distF_filtrada > 0 && distF_filtrada <= PARK_PL_FRENTE_CM + PARK_PL_FRENTE_LAG_S * v * 0.1f) fin = true;
        if (parkCentrarDir < 0 && ((distB_filtrada > 0.0f && distB_filtrada <= PARK_PL_ATRAS_CM) || (PARK_PL_ATRAS_ESQ && parkColaEsqMm(0.0f) <= PARK_PL_MTOF_MM))) fin = true;
        if (millis() - parkFaseMs >= (unsigned long)PARK_PL_CENTRAR_MS) fin = true;
        if (fin) {
          Serial.print("PARK centrar fin mm="); Serial.print(parkRecorridoMm(), 0); Serial.print(" dF="); Serial.print(distF_filtrada, 1);
          Serial.print(" dB="); Serial.println(distB_filtrada, 1);
          finalizarPark(parkCentrarMotivo);
        }
        break;
      }

      // ── Fase 2: COAST con servo RECTO (deja que pare), luego REV SWING ───
      if (parkFase == 2) {
        motorCoast();
        escribirServo(centroServo);
        if (PARK_PLAN_ON && millis() - parkFaseMs >= MANIOBRA_FRENO_MS) {
          if (parkGeomModo && PARK_GEOM_PLAN_NORMAL) parkRevModo = false;   // PARK_GEOM_EXT: llega pegado a la pared como el escaneo directo
          // PARK_GEOM no pasa por la fase 1 (no midio la pared junto al poste): parkBase quedaba en 0 y el plan de
          // entrada creia estar pegado a la pared (d=0) y barria hacia la madera magenta (n1/s21). Usa la ext de la ruta.
          if (parkGeomModo && !(parkBaseLlegada > 5.0f)) {
            const float extG = rutaExtTapeteCm();
            parkBaseLlegada = (isfinite(extG) && extG > 5.0f && extG <= (float)PARK_PARED_MAX_CM) ? extG : PARK_PARED_CM;
          }
#if FOX_TOF
          if (PARK_PL_TOF_ANCLA && !parkRevModo) parkPlAnclaMadera();
          if (PARK_PL_REF_PARED) parkPlFusionPared(haciaPared);
          if (parkPlFrenteHabilitado()) parkPlFusionFrente();
          if (PARK_GEOM_IDA_TOF_H && (parkIdaAncla || (PARK_GEOM_IDA_TOF_H >= 2 && parkGeomModo && parkDirecto && parkRevAnc))) {
            // ToF lateral (110.6 mm delante del eje, 35.2 al costado) ya pasada la madera: pared limpia
            const int side = parkParedEsIzquierda ? 0 : 1;
            const float theta = -haciaPared * (anguloGyro - parkRumboRef), rad = theta * DEG_TO_RAD;
            const int range = tofMm[side];
            bool fresco = true;
#if !defined(FOX_SIL)
            fresco = millis() - tofUltimoMs[side] <= 100;
#endif
            if (fresco && range >= 190 && range <= 450 && fabsf(theta) <= 10.0f) {
              float w, h;
              parkPlanPose(w, h);
              const float dh = (range + 35.2f) * cosf(rad) - 110.6f * sinf(rad) - h;
              if (fabsf(dh) <= 120.0f) parkDetHSon += dh;
              Serial.print("PARK IDA altura ToF r="); Serial.print(range); Serial.print(" th="); Serial.print(theta, 1);
              Serial.print(" dh="); Serial.print(dh, 0); Serial.print(" hs="); Serial.println(parkDetHSon, 0);
            }
            parkIdaAncla = false;
          }
#endif
          if (parkGeomModo && parkDirecto && isfinite(rutaPkr) && isfinite(rutaPka)
              && fabsf(rutaPkr - rutaPka) <= 75.0f) {
            float w, h;
            parkPlanPose(w, h);
            const float delta = alongSalidaMm() - rutaPkr + 284.0f - w;
            if (fabsf(delta) >= 8.0f && fabsf(delta) <= 55.0f) {
              parkDetAlong -= 0.25f * delta;
              Serial.print("PARK ref BEV dw="); Serial.println(delta, 1);
            }
          }
          if (parkDirecto && parkGeomModo && isfinite(rutaPkl) && fabsf(rutaPkl) <= 45.0f
              && millis() - rutaPklMs <= 5000UL && isfinite(rutaPka)) {
            float w, h;
            parkPlanPose(w, h);
            const float delta = alongSalidaMm() + rutaPkl - rutaPka + 284.0f - w;
            if (fabsf(delta) >= 8.0f && fabsf(delta) <= 28.0f) {
              parkDetAlong -= 0.20f * delta;
              Serial.print("PARK ref señal dw="); Serial.println(delta, 1);
            }
          }
          parkFase = 40; parkPlanI = 0; parkPlanMov = false; parkPlPausaMs = PARK_PL_PAUSA_MS; parkPlanThMax = 0.0f; parkPlanRectaOn = false; parkPlanExtraMm0 = -1.0f;
          parkPlanT1 = constrain(PARK_PL_T1 + PARK_PL_T1_POR_MM * (parkDetHSon - PARK_PL_H_NOM), PARK_PL_RECTA ? 30.0f : 68.0f, 95.0f);
          parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.print("PARK fase 40: PLAN de entrada (ref="); Serial.print(parkRumboRef, 1);
          Serial.print(" d="); Serial.print(parkBaseLlegada, 1); Serial.println(")");
          break;
        }
        if (millis() - parkFaseMs >= MANIOBRA_FRENO_MS) {
          motorReversa();
          escribirServo(servoHaciaPared);  // FULL EXTERNO recién con la reversa real
          parkFase   = 3;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.print("PARK fase 3: REV SWING FULL EXTERNO hasta 60deg / 1s (ref=");
          Serial.print(parkRumboRef, 1); Serial.println(")");
        }
        break;
      }

#if FOX_TOF && FOX_ENCODER
      // ── Fases 50-59: PARK_SIMPLE (ver PARK_S_*) ─────────────────────────────
      // 50 reversa EXT a T1 · 51 reversa recta a RECTA_TB · 52 reversa INT a T2 · 53.. acomodo adelante/atras.
      if (parkFase >= 50 && parkFase <= 59) {
        float th = -haciaPared * (anguloGyro - parkRumboRef);   // nariz hacia la isla (+)
        if (!parkGSesion && PARK_PL_THLANE && !isnan(parkThCarril())) th = parkThCarril();
        const bool tbOk = tofMm[2] > 0 && millis() - PARK_S_TOFT(2) <= 80UL;
        const bool tfOk = tofMm[3] >= 0 &&   /* 0 = status 0 a 0 mm: tocando (000403/000625 la nariz pego con tF -1 -> 0) */ millis() - PARK_S_TOFT(3) <= 80UL;
        const float tb = tbOk ? (float)tofMm[2] : 1e9f, tf = tfOk ? (float)tofMm[3] : 1e9f;
        if (!parkSMov) {
          if (fabsf(encVelMmS) < 8.0f && parkSOmitirTramo(parkSLeg, fabsf(anguloGyro - parkRumboRef))) {
            parkPEv("S omite tramo corto");
            if (parkGSesion) parkCentrarGuiado("SIMPLE alineado", th);
            else parkCerrarCentrando("SIMPLE alineado", th);
            break;
          }
          // parado: elige sentido y volante del tramo, espera al servo y a que el carro pare
          if (parkSLeg == 0)      { parkSDir = -1; parkSSrv = servoHaciaPared; }
          else if (parkSLeg == 1) { parkSDir = -1; parkSSrv = centroServo; }
          else if (parkSLeg == 2) { parkSDir = -1; parkSSrv = servoDesdePared; }
          else {
            parkSDir = ((parkSLeg - 3) % 2 == 0) ? 1 : -1;      // 3,5,7: adelante; 4,6,8: atras
            const bool bajar = th > 0.0f;                         // adelante EXT baja theta; atras INT baja theta
            parkSSrv = ((parkSDir > 0) ? bajar : !bajar) ? servoHaciaPared : servoDesdePared;
          }
          motorCoast();
          if (parkSSrv != ultimoServo) {
            parkSPausa = max((unsigned long)PARK_PL_PAUSA_MS, (unsigned long)(PARK_PL_PAUSA_LAG_MS + PARK_PL_PAUSA_MS_GRADO * abs(parkSSrv - ultimoServo)));
            parkFaseMs = millis();
          }
          escribirServo(parkSSrv);
          if (millis() - parkFaseMs >= max(parkSPausa - min(parkSPausa, (unsigned long)PARK_PL_PAUSA_SOLAPE_MS), (unsigned long)MANIOBRA_FRENO_MS) && fabsf(encVelMmS) < 40.0f) {
            parkSMov = true; parkFaseMs = millis(); parkSOd0 = odomMmF; parkSThPrev = th; parkSThMs = millis();
            if (parkSDir > 0) motorAdelante(); else motorReversa();
            Serial.print("PARK S tramo "); Serial.print(parkSLeg); Serial.print(parkSDir > 0 ? " ADELANTE " : " REVERSA ");
            Serial.print(parkSSrv == servoHaciaPared ? "EXT" : parkSSrv == servoDesdePared ? "INT" : "RECTO");
            Serial.print(" th="); Serial.print(th, 1); Serial.print(" tB="); Serial.print(tbOk ? tofMm[2] : -1);
            Serial.print(" tF="); Serial.println(tfOk ? tofMm[3] : -1);
          }
          break;
        }
        if (parkSDir > 0) motorAdelante(); else motorReversa();
        escribirServo(parkSSrv);
        {   // piso de arranque y anti-atasco como el plan de la fase 40
          static int extra = 0; static float od0 = 0.0f; static unsigned long t0 = 0; static int legPrev = -1;
          if (legPrev != parkSLeg || millis() - parkFaseMs < 30UL) { extra = 0; od0 = odomMmF; t0 = millis(); legPrev = parkSLeg; }
          if (millis() - t0 >= (unsigned long)PARK_PL_ATASCO_MS) {
            extra = (fabsf(odomMmF - od0) < PARK_PL_ATASCO_MM) ? min(extra + PARK_PL_ATASCO_PASO, PARK_PL_ATASCO_MAX) : 0;
            od0 = odomMmF; t0 = millis();
          }
          const float f = (parkSSrv == centroServo) ? 0.0f : 1.0f;
          parkPisoMov = (int)lroundf(PARK_PL_PISO_RECTO + f * (PARK_PL_PISO_LOCK - PARK_PL_PISO_RECTO));
          parkArranquePwm = max(PARK_PL_ARRANQUE_PWM, parkPisoMov);
          const int baseS = (parkSDir > 0) ? PARK_PL_PWM_FWD : PARK_PL_PWM_REV;
          float remS = -1.0f;
          if (parkSLeg == 2 && parkSDir < 0 && tbOk)   // 52/2: mismos cortes que abajo (MM, ATRAS, T2)
            remS = min(min(PARK_S_REV_MAX_MM - fabsf(odomMmF - parkSOd0),
                           (tb - (PARK_S_ATRAS_MM + PARK_S_ATRAS_K * fabsf(th))) / PARK_S2_TB_POR_MM),
                       (th - ((parkGSesion && PARK_G_AUTO == 2) ? PARK_R_T2 : PARK_S_T2)) / PARK_S2_TH_POR_MM);
          if (remS >= 0.0f && PARK_S2_ZONA_ESQ && PARK_S_ATRAS_ESQ) {   // el corte real del 52 es la esquina (ATRAS por parkColaEsqMm)
            const float esq = parkColaEsqMm(th);
            if (esq < 1e8f) remS = min(remS, max(0.0f, esq - PARK_PL_MTOF_MM) / PARK_S2_TB_POR_MM);
          }
          setMotor(min(parkMandoLibre(baseS, remS, parkSDir, parkFase * 16 + parkSLeg) + extra, 255));
          parkArranquePwm = 0; parkPisoMov = 0;
        }
        const float mm = fabsf(odomMmF - parkSOd0);
        static float rate = 0.0f;
        if (millis() - parkSThMs >= 20UL) { rate = (th - parkSThPrev) * 1000.0f / (float)(millis() - parkSThMs); parkSThPrev = th; parkSThMs = millis(); }
        bool fin = false; const char *why = "";
        if (parkSLeg == 0) {
          if (th + constrain(rate, 0.0f, 60.0f) * PARK_S_T1_ANT_S >= PARK_S_T1) { fin = true; why = "T1"; }
          else if (tb <= PARK_S_RECTA_TB_MM) { fin = true; why = "TB"; }
        } else if (parkSLeg == 1) {
          if (tb <= PARK_S_RECTA_TB_MM) { fin = true; why = "TB"; }
          else if (mm >= PARK_S_RECTA_MAX_MM) { fin = true; why = "MAX"; }
        } else if (parkSLeg == 2) {
          if (th <= ((parkGSesion && PARK_G_AUTO == 2) ? PARK_R_T2 : PARK_S_T2)) { fin = true; why = "T2"; }
          else if (tb <= PARK_S_ATRAS_MM + PARK_S_ATRAS_K * fabsf(th) || (PARK_S_ATRAS_ESQ && parkColaEsqMm(th) <= PARK_PL_MTOF_MM)) { fin = true; why = "ATRAS"; }
          else if (mm >= PARK_S_REV_MAX_MM + (tbOk ? constrain((tb - PARK_S2_TB_FIN) / PARK_S2_TB_POR_MM, 0.0f, PARK_S2_EXTRA_MAX_MM) : 0.0f)) { fin = true; why = "MM"; }   // orillas567/568: esquina trasera pegada, ruedas patinan 230+ mm hasta TIMEOUT (buenas: ~115)
        } else {
          // acomodo: SOLO theta, ToF real y fresco o tope de mm. Un ToF frontal invalido o lejano = aun no llega.
          // 12-09 (003301): al arrancar el tramo el encoder marca 140-270 mm/s por el juego del engrane (luego ~80) y el margen v*lag
          // cortaba FRENTE/ATRAS en el primer ciclo: tramos de 1-4 grados hasta agotarlos. Los primeros PARK_S_ARRANQUE_SIN_LAG_MS sin lag.
          const bool arrS = millis() - parkFaseMs < (unsigned long)PARK_S_ARRANQUE_SIN_LAG_MS;
          // y despues el pico sigue (003659: 258-265 mm/s con pwm 38 y 0.6 grados de giro): el margen usa la v topada a PARK_S_V_LAG_MAX.
          const float vAbsS = fabsf(encVelMmS), vCapS = arrS ? 0.0f : min(vAbsS, PARK_S_V_LAG_MAX);
          const float vLagS = (encVelMmS > 0.0f) ? vCapS : 0.0f;
          const float lead = (th * rate < 0.0f && millis() - parkFaseMs >= 150UL) ? min(fabsf(rate) * PARK_S_TH_LAG_S, PARK_S_TH_LAG_MAX) : 0.0f;
          if (fabsf(th) <= PARK_S_TOK * 0.5f + lead) { fin = true; why = "TH"; }
          else if (parkSDir > 0 && tf <= PARK_S_FRENTE_MM + PARK_S_FRENTE_LAG_S * vLagS) { fin = true; why = "FRENTE"; }
          else if (parkSDir > 0 && !tfOk && tbOk && tb * cosf(th * DEG_TO_RAD) >= PARK_S_FRENTE_TB_MM) { fin = true; why = "FRENTE tB"; }   // sin ToF frontal: carro 18 en cajon 27
          else if (parkSDir < 0 && (tb <= PARK_S_ATRAS_MM + PARK_S_ATRAS_K * fabsf(th) || (PARK_S_ATRAS_ESQ && parkColaEsqMm(th) + (vAbsS - vCapS) * PARK_PL_ATRAS_LAG_S <= PARK_PL_MTOF_MM))) { fin = true; why = "ATRAS"; }
          else if (mm >= (parkSDir > 0 ? PARK_S_AVANCE_MAX_MM : PARK_S_REV_MAX_MM)) { fin = true; why = "MM"; }
        }
        if (!fin && millis() - parkFaseMs >= 4000UL) { fin = true; why = "TIMEOUT"; }
        {   // sin avance (ni encoder ni BNO) por PARK_PL_AVANCE_MS: atorado contra algo
          static float th0 = 0.0f, od0 = 0.0f; static unsigned long t0 = 0, quieto = 0; static int leg0 = -1;
          if (leg0 != parkSLeg || millis() - parkFaseMs < 30UL) { leg0 = parkSLeg; th0 = th; od0 = odomMmF; t0 = millis(); quieto = 0; }
          if (millis() - t0 >= 300UL) {
            quieto = (fabsf(th - th0) < 0.5f && (fabsf(odomMmF - od0) < 4.0f || parkSSrv != centroServo)) ? quieto + (millis() - t0) : 0;   // 455: pegado a la madera, ruedas patinando 134 mm con el BNO fijo
            th0 = th; od0 = odomMmF; t0 = millis();
          }
          if (!fin && quieto >= (unsigned long)PARK_S_QUIETO_MS) { fin = true; why = "SIN AVANCE"; }
        }
        if (fin) {
          motorCoast();
          parkPEv(why);
          Serial.print("PARK S tramo "); Serial.print(parkSLeg); Serial.print(" fin ("); Serial.print(why);
          Serial.print(") th="); Serial.print(th, 1); Serial.print(" mm="); Serial.print(mm, 0);
          Serial.print(" tB="); Serial.print(tbOk ? tofMm[2] : -1); Serial.print(" tF="); Serial.println(tfOk ? tofMm[3] : -1);
          parkSLeg++; parkSMov = false; parkSPausa = PARK_PL_PAUSA_MS; parkFaseMs = millis(); parkOdom0 = odomMm;
          if (parkSLeg == 2 && !PARK_S_INT) parkSLeg = 3;
          parkFase = 50 + min(parkSLeg, 9);
          if (parkSLeg >= 3 && (fabsf(th) <= PARK_S_TOK || (parkGSesion && strcmp(why, "TH") == 0))) { if (parkGSesion) parkCentrarGuiado("SIMPLE alineado", th); else parkCerrarCentrando("SIMPLE alineado", th); break; }
          if (parkSLeg >= 3 + PARK_S_LEGS) { if (parkGSesion) parkCentrarGuiado("SIMPLE tramos agotados", th); else parkCerrarCentrando("SIMPLE tramos agotados", th); break; }
        }
        break;
      }

#endif
      // ── Fase 40: PLAN por segmentos (ver PARK_PL_*) ─────────────────────────
      // 0 reversa EXT hasta T1; 1 reversa INT hasta T2; 2 reversa recta (mm o esquina de la cola cerca de la madera);
      // 3 reversa INT hasta T3; 4 adelante EXT hasta T4; 5 reversa INT hasta T5; despues zigzag corto hasta |theta| <= TOK.
      if (parkFase == 40) {
        float th = -haciaPared * (anguloGyro - parkRumboRef);   // nariz hacia la isla (+)
        // El rumbo de la pared medido con los sonares trae hasta ~10 grados de error; el del carril (pose del tapete) no.
        if (PARK_PL_THLANE && !isnan(parkThCarril())) th = parkThCarril();
        const bool arcoCalibrado = PARK_PL_ARCO_CALIBRADO && PARK_PL_RECTA && parkDirecto && !parkRevModo;
        const bool geomCw = parkGeomCwEntrada();
        const float rInt = geomCw ? PARK_GEOM_CW_RADIO_MM : (arcoCalibrado ? PARK_PL_RI_INT_MM : PARK_PL_RI);
        const float hFinal = geomCw ? PARK_GEOM_CW_H_MM : (arcoCalibrado ? PARK_PL_ARCO_H_MM : PARK_PL_HEND);
        if (!parkPlanMov) {
          // Parado: elige sentido y volante del tramo que viene y deja que las ruedas lleguen.
          int i = parkPlanI; if (PARK_PL_ZZ && i >= 2 && i <= 5) i = 6;
          if (i == 0)      { parkPlanDir = -1; parkPlanSrv = servoHaciaPared; }
          else if (i == 1) { parkPlanDir = -1; parkPlanSrv = servoDesdePared; }
          else if (i == 2) { parkPlanDir = -1; parkPlanSrv = centroServo; }
          else if (i == 3) { parkPlanDir = -1; parkPlanSrv = servoDesdePared; }
          else if (i == 4) { parkPlanDir = 1;  parkPlanSrv = servoHaciaPared; }
          else if (i == 5) { parkPlanDir = -1; parkPlanSrv = servoDesdePared; }
          else {
            parkPlanDir = (((parkPlanI - 2) & 1) == 0) ? 1 : -1;   // 2,4,6..: adelante; 3,5..: atras
            bool bajar = th > 0.0f;                                  // adelante: EXT baja theta; reversa: INT baja theta
            bool ext = (parkPlanDir > 0) ? bajar : !bajar;
            parkPlanSrv = ext ? servoHaciaPared : servoDesdePared;
          }
          motorCoast();
          if (parkPlanSrv != ultimoServo) {   // el volante cambia: espera a que llegue (la pausa cuenta desde aqui)
            parkPlPausaMs = max((unsigned long)PARK_PL_PAUSA_MS, (unsigned long)(PARK_PL_PAUSA_LAG_MS + PARK_PL_PAUSA_MS_GRADO * abs(parkPlanSrv - ultimoServo)));
            parkFaseMs = millis();
          }
          escribirServo(parkPlanSrv);
          if (millis() - parkFaseMs >= parkPlPausaMs) {
            if (parkPlanI == 0 && PARK_PL_RECTA && PARK_PL_WF > 0.0f) {
              float w0, h0; parkPlanPose(w0, h0);
              float wf = parkDirecto ? PARK_PL_WF : PARK_PL_WF_U;
              if (parkDirecto && PARK_PL_WF_DIRECT_NEAR > 0.0f && parkDetHSon <= PARK_PL_WF_DIRECT_NEAR_H_MM)
                wf = PARK_PL_WF_DIRECT_NEAR;
              if (parkDirecto && parkRevModo) wf += PARK_REV_DWF;
              if (parkDirecto && h0 < PARK_PL_H_BAJA_MM) wf += PARK_PL_WF_H_BAJA;   // entrada muy pegada a la pared (n4 s24 h0 268): el plan se queda sin altura para la recta y la cola roza el poste 2
              // Deja la nariz pasar por fuera de la punta de la segunda madera.
              if (arcoCalibrado) wf = PARK_PL_ARCO_W_MM;
              float t;
              if (geomCw) {
                // En la rama con recta positiva, el retroceso disminuye al abrir el arco.
                // Resuelve dentro de esa rama usando la pose ya detenida.
                const float t0 = th * DEG_TO_RAD;
                float lo = 25.0f * DEG_TO_RAD;
                float hi = parkGeomCwMaxT1(h0, t0, lo);
                if (w0 - PARK_GEOM_CW_W_MM < parkGeomCwRetroceso(h0, t0, hi)) {
                  parkRevCaeAU("entrada GEOM CW sin recta factible");
                  break;
                }
                for (int k = 0; k < 12; ++k) {
                  const float mid = 0.5f * (lo + hi);
                  if (parkGeomCwRetroceso(h0, t0, mid) > w0 - PARK_GEOM_CW_W_MM) lo = mid;
                  else hi = mid;
                }
                t = 0.5f * (lo + hi) * RAD_TO_DEG;
                // El corte anticipado deja el arco cerca de T1 al llegar el servo al centro.
                parkPlanT1 = t + 2.0f;
              } else {
                t = parkPlanT1Solve(w0, h0, th, wf, hFinal, PARK_PL_RI, rInt);
                parkPlanT1 = min(max(t - (h0 > PARK_REV_ALTA_H ? PARK_REV_LEAD_ALTA : PARK_PL_LEAD), 20.0f), PARK_PL_T1_MAX);
              }
              if (!parkDirecto && !parkGeomModo && isfinite(rutaPgf) && alongSalidaMm() > rutaPgf - PARK_PL_U_PG_BACK_MM)
                parkPlanT1 = min(parkPlanT1, PARK_PL_U_PG_TH_MAX);
              Serial.print("PARK plan T1 w0="); Serial.print(w0, 0); Serial.print(" h0="); Serial.print(h0, 0);
              Serial.print(" th1="); Serial.println(t, 1);
            }
            parkDespInicio = true; parkDespPico = 0;
            parkPlanMov = true; parkPlanClrPrev = 1e9f; parkFaseMs = millis(); parkOdom0 = odomMm; parkPlanSgn = (th >= 0.0f) ? 1.0f : -1.0f;
#if FOX_TOF
            if (i == 6) parkPlZzReancla(th);
#endif
            if (parkPlanDir > 0) motorAdelante(); else motorReversa();
            Serial.print("PARK plan "); Serial.print(parkPlanI + 1);
            Serial.print(parkPlanDir > 0 ? " ADELANTE " : " REVERSA ");
            Serial.print(parkPlanSrv == servoHaciaPared ? "EXT" : parkPlanSrv == servoDesdePared ? "INT" : "RECTO");
            Serial.print(" th="); Serial.println(th, 1);
          }
          break;
        }
        if (parkPlanDir > 0) motorAdelante(); else motorReversa();
        escribirServo(parkPlanRectaOn ? centroServo : parkPlanSrv);
        int pwm = (parkPlanDir > 0) ? PARK_PL_PWM_FWD : PARK_PL_PWM_REV;
        if (parkPlanI == 0 && th < 0.4f * parkPlanT1) pwm = PARK_PL_ARC1_PWM;
        {   // anti-atasco (ver PARK_PL_ATASCO_*)
          static int extra = 0; static float od0 = 0.0f; static unsigned long t0 = 0; static int legPrev = -1;
          if (legPrev != parkPlanI || millis() - parkFaseMs < 30UL) { extra = 0; od0 = odomMmF; t0 = millis(); legPrev = parkPlanI; }
          if (PARK_PL_ATASCO_MS > 0 && millis() - t0 >= (unsigned long)PARK_PL_ATASCO_MS) {
            if (fabsf(odomMmF - od0) < PARK_PL_ATASCO_MM) {
              extra = min(extra + PARK_PL_ATASCO_PASO, PARK_PL_ATASCO_MAX);
              Serial.print("PARK atasco: +"); Serial.println(extra);
            } else {
              extra = 0;
            }
            od0 = odomMmF; t0 = millis();
          }
          pwm = min(pwm + extra, 255);
        }
        if (PARK_PL_ZZ && parkPlanDir > 0 && parkPlanI >= 2 && parkPlanClrPrev < 1e8f) {   // tope de velocidad: la inercia (v*LAG) cabe en la holgura que queda
          const float vcap = max(PARK_PL_COAST_VMIN, (max(parkPlanClrPrev, parkNarizEsqMm(th)) - PARK_PL_M_MM) / PARK_PL_FRENTE_LAG_S);
          while (pwm > LAZO_PWM0_FWD + 2 && vMando((float)pwm, 1) > vcap) pwm--;
        }
        {
          int s = parkPlanRectaOn ? centroServo : parkPlanSrv;
          float f = constrain(fabsf((float)(s - centroServo)) / max(1.0f, fabsf((float)(servoHaciaPared - centroServo))), 0.0f, 1.0f);
          parkPisoMov = (int)lroundf(PARK_PL_PISO_RECTO + f * (PARK_PL_PISO_LOCK - PARK_PL_PISO_RECTO));
        }
        parkArranquePwm = max(PARK_PL_ARRANQUE_PWM, parkPisoMov);   // volante a tope: con 78 el real no despega (orillas301 se pego y el anti-atasco dio tiron a 206)
        setMotor(pwm);
        parkArranquePwm = 0; parkPisoMov = 0;
        if (th > parkPlanThMax) parkPlanThMax = th;
        float pw, ph;
        parkPlanPose(pw, ph);
        if (PARK_PL_CIERRE_HUELLA && parkPlanI >= 2 - (arcoCalibrado ? 1 : 0)
            && fabsf(th) <= PARK_PL_TOK
            && !(parkPlanDir > 0 && distF_filtrada > PARK_PL_FRENTE_LIBRE_CM && distF_filtrada < 40.0f)
            && parkPlHuellaDentro(pw, ph, th, encVelMmS * 0.18f)) {
          motorCoast();
          parkCerrarCentrando("PLAN huella dentro", th);
          break;
        }
        float clr = parkPlanHolgura(pw, ph, th);
        bool fin = false; const char *why = "";
        float mm = parkRecorridoMm();
        unsigned long tseg = millis() - parkFaseMs;
        int i = parkPlanI; if (PARK_PL_ZZ && i >= 2 && i <= 5) i = 6;
        bool cerca = clr <= PARK_PL_M_MM && parkPlanClrPrev < 1e8f && clr < parkPlanClrPrev - 0.15f;   // solo si se sigue acercando
        bool cercaTof = false;
        parkPlanClrPrev = clr;
        // Cola contra la madera de atras medida por el ToF trasero (mas fiel que la pose, que trae ~10 mm de error del anclaje).
        // orillas428: con th > TOF_TH_MAX (tramo 2 a 62->44 grados) el ToF leia 4 cm y la reversa siguio ~2 s empujando la madera
        // (anti-atasco hasta pwm 168). Corta a cualquier theta; la proyeccion usa el angulo topado como parkColaEsqMm.
        if (parkPlanDir < 0 && distB_filtrada > 0.0f && th >= 0.0f && i >= 1) {
          float yaw = th * 0.0174533f, a = min(th, PARK_PL_TOF_TH_MAX) * 0.0174533f;
          float esqMm = 10.0f * (distB_filtrada * cosf(a) - PARK_TOF_COLA_CM - 6.3f * sinf(a));
          if (esqMm <= PARK_PL_MTOF_MM) {
            // El eco trasero puede apuntar a la punta de la madera en diagonal.
            // Antes de cortar el arco, proyecta la huella al final del coast
            // con el origen local. Conserva siempre el corte a corta distancia.
            bool holguraLocal = false;
            if (PARK_GEOM_ANCLA_LOCAL && parkGeomModo && parkDirecto && parkGeomAnclaSec >= 0
                && i == 1 && distB_filtrada >= 4.0f && clr > PARK_PL_M_MM) {
              const float coast = max(-encVelMmS, 0.0f) * 0.12f;
              const float finYaw = yaw - coast / rInt;
              const float finW = pw - rInt * (sinf(yaw) - sinf(finYaw));
              const float finH = ph - rInt * (cosf(finYaw) - cosf(yaw));
              holguraLocal = parkPlanHolgura(finW, finH, finYaw * RAD_TO_DEG) > PARK_PL_M_MM;
            }
            if (!holguraLocal) { cerca = true; cercaTof = true; }
          }
        }
        if (i == 0 && PARK_PL_RECTA) {
          {   // orillas438: con el volante a recto el carro siguio girando 32 -> 45 (retraso del servo); se anticipa con la velocidad de giro
            static float thAnt = 0.0f; static unsigned long tAnt = 0;
            const unsigned long ahora = millis();
            const float rate = (tAnt && ahora - tAnt < 100UL && ahora > tAnt) ? (th - thAnt) * 1000.0f / (float)(ahora - tAnt) : 0.0f;
            thAnt = th; tAnt = ahora;
            if (!parkPlanRectaOn && th >= 0.6f * parkPlanT1 && th + min(max(rate, 0.0f), 60.0f) * PARK_PL_T1_ANT_S >= parkPlanT1) parkPlanRectaOn = true;
          }
          if (parkPlanRectaOn) {
            float thr = hFinal + rInt * (cosf(PARK_PL_T2 * 0.0174533f) - cosf(th * 0.0174533f));
            fin = ph <= thr; why = "RECTA";
            // Con la nariz pegada al poste 2 (sonar ext <= 2 cm al terminar la recta: holgura real 2-6 mm, la pose dice ~20) el arco INT la metia en la madera (n3 s23, n2 s11; avanzar no abre: la holgura sigue en 5.5 mm). La cola tiene ~59 mm al poste 1: la recta sigue PARK_PL_RECTA_EXTRA_MM mas, alejando la nariz.
            if (fin && PARK_PL_RECTA_EXTRA_MM > 0.0f && th > 30.0f && extRaw >= 1 && extRaw <= PARK_PL_RECTA_EXT_CM) {
              if (parkPlanExtraMm0 < 0.0f) parkPlanExtraMm0 = mm;
              fin = (mm - parkPlanExtraMm0) >= PARK_PL_RECTA_EXTRA_MM;
            }
            if ((ph - thr) / max(sinf(th * 0.0174533f), 0.3f) > PARK_PL_RECTA_FRENA_MM) setMotor(PARK_PL_RECTA_PWM);
          }
          if (!fin && parkAtrasPegado()) { fin = true; why = "ATRAS"; }
          // orillas254: la recta real terminó con la cola a 8.5 cm (gemelo: 13.6 mediana, p5 10.9) y el arco INT
          // ya no tuvo fondo para enderezar. La recta no baja de este fondo medido por el ToF trasero.
          if (!fin && parkPlanRectaOn && PARK_PL_RECTA_TB_MM > 0 && tofMm[2] > 0 && tofMm[2] <= PARK_PL_RECTA_TB_MM) { fin = true; why = "FONDO"; }
        }
        else if (i == 0) { fin = (PARK_PL_HEND > 0.0f) ? (ph <= PARK_PL_HEND + PARK_PL_RI * (cosf(PARK_PL_T2 * 0.0174533f) - cosf(th * 0.0174533f)) || th >= PARK_PL_TA_MAX) : th >= parkPlanT1; why = "T1";
          if (!fin && !parkDirecto && !parkGeomModo && isfinite(rutaPgf) && alongSalidaMm() > rutaPgf - 60.0f && fabsf(th) >= PARK_PL_U_PG_TH_MAX) { fin = true; why = "PGF"; }
          if (!fin && parkAtrasPegado()) { fin = true; why = "ATRAS"; } }
        else if (i == 1) { fin = th <= PARK_PL_T2; why = "T2"; }
        else if (i == 2) { fin = mm >= PARK_PL_C_MM; why = "MM"; }
        else if (i == 3) { fin = th <= PARK_PL_T3; why = "T3"; }
        else if (i == 4) { fin = th <= PARK_PL_T4 || mm >= PARK_PL_DF_MM; why = "T4"; }
        else if (i == 5) { fin = th <= PARK_PL_T5 || mm >= PARK_PL_DR_MM; why = "T5";
                           if (!fin && distB_filtrada > 0.0f && distB_filtrada <= PARK_PL_ATRAS_CM) { fin = true; why = "ATRAS"; } }
        else {
          float dmax = (parkPlanDir > 0) ? PARK_PL_DF_MM : PARK_PL_DR_MM;
          int kz = parkPlanI - 2;
          if (PARK_PL_ZZ && kz >= 0 && kz < 4) dmax = (kz == 0) ? PARK_PL_Z1_MM : (kz == 1) ? PARK_PL_Z2_MM : (kz == 2) ? PARK_PL_Z3_MM : PARK_PL_Z4_MM;
          if (mm >= dmax) { fin = true; why = "DIST"; }
          else if (th * parkPlanSgn <= PARK_PL_TOK * 0.5f && fabsf(th) <= PARK_PL_TOK) { fin = true; why = "TH"; }
          else if (parkPlanDir > 0 && distF_filtrada > 0 && distF_filtrada <= PARK_PL_FRENTE_CM + PARK_PL_FRENTE_LAG_S * max(encVelMmS, 0.0f) * 0.1f) { fin = true; why = "FRENTE"; }
          else if (parkPlanDir < 0 && ((distB_filtrada > 0.0f && distB_filtrada <= PARK_PL_ATRAS_CM) || (PARK_PL_ATRAS_ESQ && parkColaEsqMm(th) <= PARK_PL_MTOF_MM))) { fin = true; why = "ATRAS"; }
        }
        // Zigzag (2026-11-23, orillas174): los tramos de 2-4 cm con pausa no enderezaban (35 -> 20 grados en
        // 8 tramos, 5-8 cm libres sin usar). Ahora cada tramo sigue hasta theta ~0 (BNO) o hasta que el ToF
        // de enfrente/atrás llegue al límite; la huella de la pose no lo corta (orillas177: con el corte por
        // pose cada tramo paraba a 1-2 cm con 15 cm libres atrás y quedó a 68°; sin él, 176 y 178 paralelos).
        // Adelante a ciegas (ToF frontal sin lectura) el tramo se limita a PARK_PL_CIEGO_MM: gemelo s4 a 37°,
        // el ToF frontal no veía la madera (200 hasta 8 mm) y el tramo largo la chocaba.
        bool zz = (i == 6);
        // orillas403: el ToF frontal leia 11 cm libres y la pose (~10 mm de error) cortaba cada tramo a ~100 ms.
        const bool frenteToF = zz && parkPlanDir > 0 && parkNarizEsqMm(th) > PARK_PL_M_MM && clr > 4.0f;
        // Reversa del zigzag: solo el ToF trasero (orillas177: la pose cortaba con 15 cm libres). Adelante sí
        // corta la pose: la esquina de la nariz toca la madera antes de que el ToF frontal la vea (gemelo
        // 34/48 sin este corte vs 44/48).
        if (!fin && i >= 1 && cerca && (!zz || cercaTof || (parkPlanDir > 0 && !frenteToF))) { fin = true; why = "HOLGURA"; }
        if (!fin && zz && parkPlanDir > 0 && encVelMmS > 0.0f && clr > PARK_PL_M_MM && !frenteToF) {
          // Al cortar potencia, la nariz todavía barre un arco hacia la madera. El tramo ya va topado a vcap
          // (ver pwm del plan): solo se corta si ni a esa velocidad cabe la inercia.
          const float yaw = th * DEG_TO_RAD;
          const float radius = parkPlanSgn * PARK_PL_RI;
          const float coast = min(encVelMmS, max(PARK_PL_COAST_VMIN, (clr - PARK_PL_M_MM) / PARK_PL_FRENTE_LAG_S)) * PARK_PL_FRENTE_LAG_S;
          const float finYaw = yaw - coast / radius;
          const float finW = pw + radius * (sinf(yaw) - sinf(finYaw));
          const float finH = ph + radius * (cosf(finYaw) - cosf(yaw));
          if (parkPlanHolgura(finW, finH, finYaw * RAD_TO_DEG) <= PARK_PL_M_MM) {
            fin = true; why = "COAST";
          }
        }
#if FOX_TOF
        if (!fin && PARK_PL_ZZ_REAR_GUARD && zz && parkPlanDir < 0
            && (tofMm[2] <= 0 || tofMm[2] >= 300) && encVelMmS < 0.0f) {
          // El retorno lejano puede ser el muro detrás de la madera. Proyecta
          // la cola durante el coast y usa la pose solo al acercarse a la cara.
          const float speed = -encVelMmS;
          const float coast = speed * 0.10f + speed * speed / 2000.0f;
          const float radius = (parkPlanSrv == servoDesdePared ? 1.0f : -1.0f) * rInt;
          const float yaw = th * DEG_TO_RAD;
          const float finYaw = yaw - coast / radius;
          const float finW = pw - radius * (sinf(yaw) - sinf(finYaw));
          const float finH = ph - radius * (cosf(finYaw) - cosf(yaw));
          const float clrCoast = parkPlanHolgura(finW, finH, finYaw * RAD_TO_DEG);
          if (clrCoast <= PARK_PL_M_MM && clrCoast < clr - 0.15f) {
            fin = true; why = "COAST ATRAS";
          }
        }
#endif
        if (!fin && PARK_PL_ZZ_FRONT_GUARD && PARK_PL_ZZ && parkPlanI >= (geomCw ? 2 : 6)
            && parkPlanDir > 0 && encVelMmS > 0.0f) {
          // Reserva este corte adicional para los tramos tardíos. Un eco
          // longitudinal puede llegar después que la esquina. Evalúa
          // la madera delantera por separado: la trasera puede ser la más
          // cercana en este instante y quedar atrás al empezar el avance.
          const float speed = encVelMmS;
          const float coast = speed * 0.10f + speed * speed / 2000.0f;
          const float radioMm = parkPlanSrv == SERVO_MIN_DEG ? 145.0f : 172.0f;
          const float radius = parkPlanSrv == servoHaciaPared ? radioMm : -radioMm;
          const float yaw = th * DEG_TO_RAD;
          const float antes = parkPlanHolgura(pw, ph, th, true);
          float despues = antes;
          for (int k = 1; k <= 3; ++k) {
            const float finYaw = yaw - (coast * k / 3.0f) / radius;
            const float finW = pw + radius * (sinf(yaw) - sinf(finYaw));
            const float finH = ph + radius * (cosf(finYaw) - cosf(yaw));
            despues = min(despues, parkPlanHolgura(finW, finH, finYaw * RAD_TO_DEG, true));
          }
          if (despues <= PARK_PL_M_MM && despues < antes - 0.15f) {
            fin = true; why = "COAST NARIZ";
          }
        }
        if (!fin && zz && parkPlanDir > 0 && (distF_filtrada <= 0 || distF_filtrada >= 100) && mm >= PARK_PL_CIEGO_MM) { fin = true; why = "CIEGO"; }
        {   // Avance por tramo con BNO + encoder: si en PARK_PL_AVANCE_MS ni el ángulo ni el encoder cambian
            // (el anti-atasco de setMotorTope ya empujó), se corta el tramo y el siguiente va al revés.
            static float th0 = 0.0f, od0 = 0.0f; static unsigned long t0 = 0, sinAvance = 0; static int leg0 = -1;
            if (leg0 != parkPlanI || tseg < 30UL) { leg0 = parkPlanI; th0 = th; od0 = odomMmF; t0 = millis(); sinAvance = 0; }
            if (millis() - t0 >= 300UL) {
              float dth = fabsf(th - th0), dod = fabsf(odomMmF - od0);
              if (dth < 0.5f && dod < 4.0f) sinAvance += millis() - t0; else sinAvance = 0;
              if (dod >= 15.0f && dth < 0.5f && parkPlanSrv != centroServo) Serial.println("PARK plan: encoder avanza pero el BNO no gira (patina?)");
              th0 = th; od0 = odomMmF; t0 = millis();
            }
            if (!fin && sinAvance >= (unsigned long)PARK_PL_AVANCE_MS) { fin = true; why = "SIN AVANCE"; }
        }
        if (!fin && tseg >= (i == 0 && PARK_PL_RECTA ? 6000UL : 2500UL)) { fin = true; why = "TIMEOUT"; }
        if (fin) {
          parkPlanWhy = why;
          Serial.print("PARK plan "); Serial.print(parkPlanI + 1); Serial.print(" fin ("); Serial.print(why);
          Serial.print(") th="); Serial.print(th, 1); Serial.print(" max="); Serial.print(parkPlanThMax, 1);
          Serial.print(" mm="); Serial.print(mm, 0); Serial.print(" w="); Serial.print(pw, 0); Serial.print(" h="); Serial.print(ph, 0); Serial.print(" clr="); Serial.print(clr, 0);
          Serial.print(" ext="); Serial.print(extRaw); Serial.print(" dF="); Serial.print(distF_filtrada);
          Serial.print(" distB="); Serial.println(distB_filtrada, 1);
          parkPlanRectaOn = false; parkPlanI++; parkPlanMov = false; parkPlPausaMs = PARK_PL_PAUSA_MS; parkFaseMs = millis(); parkOdom0 = odomMm;
          motorCoast();
          if ((parkPlanI >= 3 && fabsf(th) <= PARK_PL_TOK) || parkPlanI >= (PARK_PL_ZZ ? 2 : 6) + PARK_PL_LEGS) {
            parkCerrarCentrando(fabsf(th) <= PARK_PL_TOK ? "PLAN completo" : "PLAN legs agotados", th);
          }
        }
        break;
      }

      // ── Fase 3: REV SWING FULL EXTERNO hasta parkAngObjetivo ────────────
      if (parkFase == 3) {
        motorReversa();
        escribirServo(servoHaciaPared);
        // La fase 1 deja ~300 mm/s hacia adelante: el arco entero se va en
        // invertir eso. PWM 130 solo en la primera mitad; el corte de 9°
        // sigue con PARK_REV_PWM y la misma tasa de giro.
        float swingAhora = fabsf(anguloGyro - parkRumboRef);
        int pwm3 = (swingAhora < 0.40f * parkAngObjetivo) ? 130 : PARK_REV_PWM;
        if (PARK_F3_RAMPA_MS < MOTOR_REV_RAMPA_MS) {
          unsigned long t3 = millis() - parkFaseMs;
          if (t3 < PARK_F3_RAMPA_MS)
            pwm3 = (int)map((long)t3, 0, (long)PARK_F3_RAMPA_MS, MOTOR_REV_RAMPA_MIN, (long)pwm3);
          motorDirMs = millis() - MOTOR_REV_RAMPA_MS;   // la rampa de setMotor ya no aplica
        }
        setMotor(pwm3);
        // Red de seguridad trasera (ver PARK_ATRAS_MIN_CM): corta la entrada
        // YA y pasa a corregir hacia ENFRENTE (fase 9), no a terminar.
        if (parkAtrasPegado()) {
          motorCoast(); escribirServo(centroServo);
          Serial.print("PARK fase 3: ATRAS PEGADO (distB="); Serial.print(distB_filtrada, 1);
          Serial.println(") -> fase 9");
          parkFase = 9; parkFaseMs = millis(); parkOdom0 = odomMm;
          break;
        }
        float swingMag    = fabs(anguloGyro - parkRumboRef);
        bool  swingListo  = (swingMag >= (parkAngObjetivo - (float)PARK_OVERSHOOT_DEG));
        bool  swingTimeout = (millis() - parkFaseMs >= PARK_SWING_TIMEOUT_MS);
        if (swingListo || swingTimeout) {
          // Tramo recto que se come el exceso de altura lateral (ver
          // PARK_RECTO_*). Sale 0 si viene igual o más pegado que D0, si la
          // base no es creíble, o si la compensación está apagada.
          float exceso = parkBaseLlegada - PARK_RECTO_D0_CM;
          bool  baseOk = (parkBaseLlegada > 5.0f && parkBaseLlegada <= (float)PARK_PARED_MAX_CM);
          if (PARK_RECTO_ENABLED && baseOk && exceso > 0.0f && PARK_RECTO_VEL_CMS > 1.0f) {
            float ms = (exceso / (0.866f * PARK_RECTO_VEL_CMS)) * 1000.0f;
            parkRectoMs = (unsigned long)min(ms, (float)PARK_RECTO_MAX_MS);
          } else {
            parkRectoMs = 0;
          }
          // Encoder: la misma reversa recta en mm (exceso lateral / sin 60°).
          parkRectoMm = 0.0f;
          if (PARK_RECTO_ENABLED && baseOk && exceso > 0.0f)
            parkRectoMm = min(exceso * 10.0f / 0.866f, PARK_RECTO_MAX_MM);
          if (parkUsaEncoder()) parkRectoMs = (parkRectoMm > 0.0f) ? 1 : 0;
          parkFase   = (parkRectoMs > 0) ? 14 : 4;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.print("PARK fase "); Serial.print(parkFase);
          Serial.print(parkRectoMs > 0 ? ": RECTO a 60deg " : ": REV FULL EXTERNO (recto 0) ");
          Serial.print("(swing="); Serial.print(swingMag, 1);
          Serial.print(swingTimeout ? " TIMEOUT" : "");
          Serial.print(" d="); Serial.print(parkBaseLlegada, 1);
          Serial.print(" d0="); Serial.print(PARK_RECTO_D0_CM, 1);
          Serial.print(" tau="); Serial.print(parkRectoMs);
          Serial.print("ms recto="); Serial.print(parkRectoMm, 0);
          Serial.println("mm)");
        }
        break;
      }

      // ── Fase 14: RECTO a 60° — compensa la altura lateral de llegada ────
      // Servo al CENTRO: el carro ya viene apuntando 60° a la pared, así que
      // retroceder recto es puro corrimiento lateral (0.866 cm por cm). Al
      // terminar, la maniobra de siempre (fase 4 en adelante) arranca como si
      // el carro hubiera llegado a PARK_RECTO_D0_CM.
      if (parkFase == 14) {
        motorReversa();
        escribirServo(centroServo);
        setMotor(PARK_REV_PWM);
        if (parkAtrasPegado()) {
          motorCoast(); escribirServo(centroServo);
          Serial.print("PARK fase 14: ATRAS PEGADO (distB="); Serial.print(distB_filtrada, 1);
          Serial.println(") -> fase 9");
          parkFase = 9; parkFaseMs = millis(); parkOdom0 = odomMm;
          break;
        }
        if (parkFinTramo(parkRectoMm, parkRectoMs)) {
          escribirServo(servoHaciaPared);
          parkFase   = 4;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.println("PARK fase 4: REV FULL EXTERNO (maniobra base)");
        }
        break;
      }

      // ── Fase 4: REV FULL EXTERNO PARK_REV_EXT_HOLD_MS (0 = de paso) ─────
      if (parkFase == 4) {
        motorReversa();
        escribirServo(servoHaciaPared);
        setMotor(PARK_REV_PWM);
        if (parkAtrasPegado()) {
          motorCoast(); escribirServo(centroServo);
          Serial.print("PARK fase 4: ATRAS PEGADO (distB="); Serial.print(distB_filtrada, 1);
          Serial.println(") -> fase 9");
          parkFase = 9; parkFaseMs = millis(); parkOdom0 = odomMm;
          break;
        }
        bool meneoInt = parkUsaEncoder() ? (PARK_WIGGLE_INT_MM > 0.0f) : (PARK_WIGGLE_INT_MS > 0);
        bool meneoExt = parkUsaEncoder() ? (PARK_WIGGLE_EXT_MM > 0.0f) : (PARK_WIGGLE_EXT_MS > 0);
        if (parkFinTramo(PARK_REV_EXT_HOLD_MM, PARK_REV_EXT_HOLD_MS)) {
          // Sin meneo (PARK_WIGGLE_* = 0) se salta directo a la contravuelta.
          parkFase   = meneoInt ? 5 : meneoExt ? 6 : 8;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.print("PARK fase "); Serial.print(parkFase);
          Serial.println(parkFase == 8 ? ": FULL INTERNO hasta heading recta ~ 0 (sin meneo)"
                                       : ": meneo");
        }
        break;
      }

      // ── Fase 5: meneo FULL INTERNO PARK_WIGGLE_INT_MS (0 = se salta) ────
      if (parkFase == 5) {
        motorReversa();
        escribirServo(servoDesdePared);
        setMotor(PARK_REV_PWM);
        if (parkFinTramo(PARK_WIGGLE_INT_MM, PARK_WIGGLE_INT_MS)) {
          bool meneoExt = parkUsaEncoder() ? (PARK_WIGGLE_EXT_MM > 0.0f) : (PARK_WIGGLE_EXT_MS > 0);
          parkFase   = meneoExt ? 6 : 8;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.print("PARK fase "); Serial.println(parkFase);
        }
        break;
      }

      // ── Fase 6: meneo FULL EXTERNO PARK_WIGGLE_EXT_MS (0 = se salta) ────
      if (parkFase == 6) {
        motorReversa();
        escribirServo(servoHaciaPared);
        setMotor(PARK_REV_PWM);
        if (parkFinTramo(PARK_WIGGLE_EXT_MM, PARK_WIGGLE_EXT_MS)) {
          parkFase   = 8;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.println("PARK fase 8: FULL INTERNO hasta heading recta ~ 0");
        }
        break;
      }

      // ── Fase 8: FULL INTERNO; luego SIEMPRE acomodo ENFRENTE ────────────
      if (parkFase == 8) {
        motorReversa();
        // Tope derecho al final del arco clava la esquina: cerrado solo arriba de 50°.
        // PWM 130 arriba de 65°. En el derecho, solo mientras va cerrado.
        float difHeading = fabs(anguloGyro - parkRumboRef);
        int servoSuave = (servoDesdePared == SERVO_MIN_DEG) ? 6 : servoDesdePared;
        bool ladoTope = (servoDesdePared == SERVO_MIN_DEG);
        bool cierra = difHeading > 50.0f && ladoTope;
        int servoContra = cierra ? servoDesdePared : servoSuave;
        escribirServo(servoContra);
        // El otro tope ya es el cerrado en todo el arco: el PWM 130 temprano
        // no lo alarga. En el derecho solo mientras también va cerrado.
        setMotor((difHeading > 65.0f && (cierra || !ladoTope)) ? 130 : PARK_REV_PWM);
        bool  alineado   = (difHeading <= PARK_ENDEREZA_TOL_DEG);
        bool  pegado     = (extRaw > 0 && extRaw <= PARK_PEGADO_CM);
        bool  timeout    = (millis() - parkFaseMs >= PARK_CONTRA_TIMEOUT_MS);
        // Topó contra algo (casi siempre la pared de atrás): el gyro se congela y
        // seguir reverseando solo empuja. Cortar YA en vez de esperar el timeout.
        bool  atorado    = parkAtoroDetecta(parkFaseMs);
        bool  atrasPegado = parkAtrasPegado();
        // ToF en el eje, 2.2 cm delante del paragolpes: a ~20° la esquina (6.3 cm)
        // llega al fondo con distB todavía en 6 cm y el coast cierra el resto.
        // No cortar antes de que pase el mínimo de la esquina delantera (~45°):
        // 36° izq / 30° der. Más temprano, la fase 11 cruza el carro.
        float yawCorte = (servoDesdePared == SERVO_MIN_DEG) ? 30.0f : 36.0f;
        if (!atrasPegado && distB_filtrada > 0.0f && difHeading <= yawCorte) {
          float yaw = difHeading * 0.0174533f;
          float esquinaCm = distB_filtrada * cosf(yaw) - PARK_TOF_COLA_CM - 6.3f * sinf(yaw);
          if (esquinaCm <= 2.5f) atrasPegado = true;
        }
        if (alineado || pegado || timeout || atorado || atrasPegado) {
          parkAtoroDisparo = atorado;
          parkCenterCnt = 0;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          parkColaMm = odomMm;
          // La cola ya está a ~9 mm solo si el lateral también dice cerca
          // (ext<=5). Con ext 8-9 el corte es el yaw, no la pared: frenar
          // ahí deja el carro corto y la fase 13 pega en el poste.
          bool colaPared = atrasPegado && !alineado && !pegado
                           && extRaw > 0 && extRaw <= 5;
          if (colaPared) {
            motorAdelante();
            escribirServo(centroServo);
            parkFase = 11;
            parkFrenoCola = true;
            Serial.print("PARK fase 11: FRENO COLA (dif=");
            Serial.print(difHeading, 1);
            Serial.print(" distB="); Serial.print(distB_filtrada, 1);
            Serial.println(")");
          } else {
            motorCoast();
            escribirServo(centroServo);
            parkFase = 9;
            parkFrenoCola = false;
            Serial.print("PARK fase 9: COAST -> ENFRENTE (dif=");
            Serial.print(difHeading, 1);
            Serial.print(" ext="); Serial.print(extRaw);
            if (alineado) Serial.print(" ALINEADO");
            if (pegado)   Serial.print(" PEGADO");
            if (atorado)  Serial.print(" ATORADO");
            if (atrasPegado) { Serial.print(" ATRAS PEGADO distB="); Serial.print(distB_filtrada, 1); }
            Serial.println(timeout ? " TIMEOUT)" : ")");
          }
        }
        break;
      }

      // ── Fase 9: COAST antes de ir adelante ─────────────────────────────
      if (parkFase == 9) {
        motorCoast();
        escribirServo(centroServo);
        if (millis() - parkFaseMs >= MANIOBRA_FRENO_MS) {
          motorAdelante();
          parkCenterCnt = 0;          // arma limpio el debounce de la fase 11
          parkFase   = 11;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          parkColaMm = odomMm;
          parkFrenoCola = false;
          Serial.println("PARK fase 11: ACOMODO ENFRENTE");
        }
        break;
      }

      // ── Fase 11: ACOMODO ENFRENTE ──────────────────────────────────────
      if (parkFase == 11) {
        motorAdelante();
        // El mínimo del odom es el fondo de la reversa. En cuanto vuelve a
        // subir, la velocidad cambió de signo: ruedas al centro y freno al
        // tope de agarre, si no la cola cierra los ~9 mm que quedan.
        bool frenando = parkFrenoCola && (odomMm <= parkColaMm);
        if (odomMm < parkColaMm) parkColaMm = odomMm;
        if (frenando) {
          escribirServo(centroServo);
          setMotor(PARK_FRENO_COLA_PWM);
        } else {
          servoRumboPark(parkRumboRef);
          setMotor(PARK_CENTER_PWM_PAR);
        }
        bool dfCerca = (distF_filtrada > 0 && distF_filtrada <= PARK_CENTER_HI_CM);
        parkCenterCnt = dfCerca ? min(parkCenterCnt + 1, PARK_CENTER_DEB) : 0;
        bool dfTope  = (parkCenterCnt >= PARK_CENTER_DEB);
        bool timeout = (millis() - parkFaseMs >= PARK_FWD_MS);
        // 12 mm adelante de la cola ya despegan la pared; el freno del final
        // para el desliz que antes dejaba este corte en 5.1 mm.
        bool colaYa = parkFrenoCola && !frenando && (odomMm - parkColaMm) >= 12;
        if (dfTope || timeout || colaYa) {
          motorCoast();
          escribirServo(centroServo);
          float dif = fabs(anguloGyro - parkRumboRef);
          if (!PARK_REV_FINAL || dif <= PARK_FINAL_TOL_DEG) {
            // Sin reversa final (PARK_REV_FINAL=false): aquí se acaba. La reversa
            // de las fases 12/13 metía el carro contra la pared de atrás.
            finalizarPark(dfTope ? "ENFRENTE dF ya a 0" : "ENFRENTE tiempo ya a 0");
          } else {
            parkFase   = 12;
            parkFaseMs = millis(); parkOdom0 = odomMm;
            Serial.print("PARK fase 12: COAST -> REV a 0 (dif=");
            Serial.print(dif, 1); Serial.println(")");
          }
        }
        break;
      }

      // ── Fase 12: COAST antes de reversear a 0 ──────────────────────────
      if (parkFase == 12) {
        if (PARK_F12_FRENO_PWM > 0) {
          // El coast deja ~10 mm de avance hacia el poste: frena con reversa corta.
          motorReversa(); motorDirMs = millis() - MOTOR_REV_RAMPA_MS;
          setMotor(PARK_F12_FRENO_PWM);
        } else {
          motorCoast();
        }
        escribirServo(centroServo);
        if (millis() - parkFaseMs >= MANIOBRA_FRENO_MS) {
          integralRev   = 0;
          prevErrorRev  = 0;
          lastRevHoldMs = millis();
          motorReversa();
          parkFrenoFin = false;
          parkFase   = 13;
          parkFaseMs = millis(); parkOdom0 = odomMm;
          Serial.println("PARK fase 13: REV hasta heading 0");
        }
        break;
      }

      // ── Fase 13: reversa de acomodo FINAL ──────────────────────────────
      // 2026-09-16: ya no reversea recto con heading-hold (eso necesitaba
      // muchísimo recorrido para rotar y por eso empujaba contra la pared de
      // atrás). Ahora es volante A TOPE hacia AFUERA: en reversa eso mete la
      // cola y trae la trompa hacia la pared, que es justo la rotación que
      // falta. Las corridas buenas terminan en 9-21° y esto se los come.
      //
      // Corta con el SONAR FRONTAL, que en este régimen es de fiar: con el
      // carro casi derecho y lento, dF sale en escalones limpios de 1 cm, sin
      // picos ni pérdidas de eco (verificado en 1025/1027). Nada que ver con la
      // basura que lee a media contravuelta.
      //
      // Cuentas: el carro termina la fase 11 en dF ~3-5, y de ahí a
      // PARK_REV_FINAL_DF_CM son ~4-5 cm de reversa = ~11° de enderezado.
      // Si quieres que enderece MÁS, sube PARK_REV_FINAL_DF_CM (cada cm extra
      // vale ~2.3°), pero cada cm sale del aire con la pared TRASERA, que es el
      // único lado sin sensor. Por eso el timeout es corto y no negociable.
      if (parkFase == 13) {
        // Cortó de lado con guiñada de sobra: el coast deja la cola deslizándose
        // contra la pared. Freno adelante hasta que el encoder deja de retroceder.
        if (parkFrenoFin) {
          if (odomMm < parkColaMm) parkColaMm = odomMm;
          motorAdelante();
          escribirServo(centroServo);
          if (odomMm <= parkColaMm) setMotor(PARK_FRENO_COLA_PWM);
          else finalizarPark("REV FINAL: freno desliz");
          break;
        }
        motorReversa();
        escribirServo(servoDesdePared);          // tope hacia AFUERA de la pared
        float dif      = fabs(anguloGyro - parkRumboRef);
        // PWM alto hasta el corte de 5° se pasa del poste; por encima de 20° el arco tiene aire.
        int pwm13 = dif > 20.0f ? 130 : PARK_REV_PWM;
        if (PARK_F13_RAMPA_MS < MOTOR_REV_RAMPA_MS) {
          unsigned long t13 = millis() - parkFaseMs;
          if (t13 < PARK_F13_RAMPA_MS)
            pwm13 = (int)map((long)t13, 0, (long)PARK_F13_RAMPA_MS, MOTOR_REV_RAMPA_MIN, (long)pwm13);
          motorDirMs = millis() - MOTOR_REV_RAMPA_MS;
        }
        setMotor(pwm13);
        bool  alineado = (dif <= PARK_FINAL_TOL_DEG);          // ya derecho: no sigas
        bool  frenteOk = (distF_filtrada > 0
                          && distF_filtrada >= PARK_REV_FINAL_DF_CM);
        bool  pegado   = (extRaw > 0 && extRaw <= PARK_PEGADO_CM);
        bool  atrasPegado = (distB_filtrada > 0.0f && distB_filtrada <= PARK_ATRAS_FINAL_CM);
        bool  timeout  = (millis() - parkFaseMs >= PARK_REV_FINAL_TIMEOUT_MS);
        if (frenteOk || alineado || pegado || atrasPegado || timeout) {
          Serial.print("PARK fase 13 fin: dif="); Serial.print(dif, 1);
          Serial.print(" dF="); Serial.print(distF_filtrada);
          Serial.print(" ext="); Serial.print(extRaw);
          Serial.print(" distB="); Serial.println(distB_filtrada, 1);
          // El tope de lado ya es un punto del cajón; la pasada siguiente solo
          // cierra los últimos grados y vuelve a ver el poste. Atrás y timeout sí.
          if (!alineado && !pegado && parkCiclos < PARK_CICLOS_MAX) {
            parkCiclos++;
            motorCoast(); escribirServo(centroServo);
            Serial.print("PARK ciclo "); Serial.print(parkCiclos);
            Serial.println(": no derecho todavia -> fase 9 (ENFRENTE) de nuevo");
            parkFase   = 9;
            parkFaseMs = millis(); parkOdom0 = odomMm;
          } else if (PARK_FRENO_FIN_TODO || (pegado && dif > 12.0f)) {
            parkFrenoFin = true;
            parkColaMm = odomMm;
          } else {
            finalizarPark(frenteOk    ? "REV FINAL: dF objetivo"
                        : alineado    ? "REV FINAL: ya alineado"
                        : pegado      ? "REV FINAL: pegado de lado"
                        : atrasPegado ? "REV FINAL: pegado atras"
                                      : "REV FINAL: TIMEOUT (ciclos agotados)");
          }
        }
        break;
      }

      // ── Fase 10: PRUEBA A MANO — servo activo hacia pared, motor apagado ───
      if (parkFase == 10) {
        motorCoast();
        escribirServo(servoHaciaPared);
        if (millis() - parkLogMs >= 200) {
          parkLogMs = millis();
          Serial.print("PARK MANO ang=");
          Serial.print(anguloGyro, 1);
          Serial.print(" dF="); Serial.print(distF_filtrada);
          Serial.print(" ext="); Serial.print(extRaw);
          Serial.print(" base="); Serial.println(parkBase, 1);
        }
        break;
      }

      break;
    }

    // ═══════════════════════════════════════════════════════════════════════════
    // ESTACIONANDO_PUNTA — ver el bloque de constantes PARK_PUNTA_*
    // ═══════════════════════════════════════════════════════════════════════════
    case ESTACIONANDO_PUNTA: {
      long  extRaw     = puntaParedIzq ? distL_raw : distR_raw;
      float haciaPared = puntaParedIzq ? 1.0f : -1.0f;   // signo de "rotar hacia la pared" del regreso
      int   servoTope  = puntaParedIzq ? SERVO_MAX_DEG : SERVO_MIN_DEG;       // servo a tope hacia la pared del regreso
      // La U gira al lado contrario: hacia la pared que traes en la recta de salida.
      bool  uturnIzq   = !puntaParedIzq;
      float haciaAhora = uturnIzq ? 1.0f : -1.0f;
      int   servoU     = uturnIzq ? SERVO_MAX_DEG : SERVO_MIN_DEG;
      long  extAhora   = uturnIzq ? distL_raw : distR_raw;
      puntaExtRaw = extRaw;
      if (piPark >= 1) puntaRosaVisto = true;

      // ── Fase 0: SEGUIR pared exterior + vigilar la bajada ──────────────────
      if (puntaFase == 0) {
        unsigned long tEn = millis() - puntaEntryMs;
        bool lecturaEnRango = (extRaw > 2 && extRaw <= PARK_PUNTA_PARED_MAX_CM);
        bool baseLista      = (puntaBaseN >= PARK_PUNTA_BASE_N);
        // Lectura muy por ENCIMA de la base: eco perdido o rebote, no la pared -> se
        // trata como "sin eco" (no mueve base ni error). Ver PARK_PUNTA_SALTO_MAX_CM.
        bool lecturaAlta    = baseLista && lecturaEnRango
                              && extRaw > (long)(puntaBase + PARK_PUNTA_SALTO_MAX_CM);
        if (lecturaAlta) {
          puntaAltasTot++;
          if (++puntaAltasCnt >= PARK_PUNTA_ALTO_REBASE_N) {
            // Muchas seguidas y ninguna normal: el carro de verdad se alejó.
            Serial.print("PUNTA: re-base alto "); Serial.print(puntaBase, 1);
            Serial.print(" -> "); Serial.println(extRaw);
            puntaBase     = (float)extRaw;
            puntaAltasCnt = 0;
            lecturaAlta   = false;
          }
        } else if (lecturaEnRango) {
          puntaAltasCnt = 0;
        }
        bool lecturaValida  = lecturaEnRango && !lecturaAlta;   // pared: base y error
        // Bajada = lectura muy por debajo de la base. Incluye 1-2 cm: pasando pegado
        // al poste el HC-SR04 está en su mínimo y da 2-3 (orillas898: el 1er poste
        // dio 2,3 y el "2" contaba como inválido y reiniciaba la cuenta).
        bool lecturaBaja   = baseLista && extRaw >= 1
                             && extRaw <= (long)(puntaBase - PARK_PUNTA_CAIDA_CM);
        bool sinEco        = (extRaw > PARK_PUNTA_PARED_MAX_CM) || lecturaAlta;   // 200 = sin eco

        // Mientras hay bajada NO actualiza la base ni el error de pared (el poste no
        // es la pared). Un "sin eco" a media bajada no la reinicia (hasta HUECOS_N).
        if (lecturaBaja) {
          puntaCaidaCnt++;
          puntaCaidaHuecos = 0;
          if (puntaCaidaCnt > PARK_PUNTA_REBASE_N) {
            // Duró demasiado para un poste de 2 cm: el carro se acercó de verdad.
            Serial.print("PUNTA: re-base "); Serial.print(puntaBase, 1);
            Serial.print(" -> "); Serial.println(extRaw);
            puntaBase     = (float)max(extRaw, 3L);
            puntaCaidaCnt = 0;
          }
        } else if (sinEco && puntaCaidaCnt > 0 && puntaCaidaHuecos < PARK_PUNTA_CAIDA_HUECOS_N) {
          puntaCaidaHuecos++;
        } else {
          puntaCaidaCnt    = 0;
          puntaCaidaHuecos = 0;
          if (lecturaValida) {
            puntaBase = (puntaBaseN == 0)
                        ? (float)extRaw
                        : puntaBase + PARK_PUNTA_BASE_ALPHA * ((float)extRaw - puntaBase);
            if (puntaBaseN < 1000) puntaBaseN++;
          }
        }

        {
          unsigned long nowI = millis();
          float dtI = (nowI - puntaIntMs) / 1000.0f;
          puntaIntMs = nowI;
          if (dtI > 0.2f) dtI = 0.2f;
          if (lecturaValida && puntaCaidaCnt == 0 && PARK_PUNTA_KI_POS > 0.0f) {
            float iMax = PARK_PUNTA_I_MAX_DEG / PARK_PUNTA_KI_POS;
            puntaIntPared = constrain(puntaIntPared + ((float)extRaw - PARK_PUNTA_PARED_CM) * dtI,
                                      -iMax, iMax);
            // Pegado a la pared no se permite que el integral siga empujando hacia ella.
            if (extRaw < PARK_PUNTA_CERCA_CM && puntaIntPared > 0.0f) puntaIntPared = 0.0f;
          }
        }
        if (lecturaValida && puntaCaidaCnt == 0) {
          puntaErrPared     = (float)extRaw - PARK_PUNTA_PARED_CM;   // >0 = lejos de la pared
          puntaInvalidasCnt = 0;
        } else if (!lecturaValida && ++puntaInvalidasCnt > 10) {
          puntaErrPared = 0.0f;   // sin pared un rato: solo sostiene el rumbo
        }

        bool armada = baseLista
                      && (tEn >= PARK_PUNTA_ARMADO_MS)
                      && (fabs(anguloGyro) < PARK_PUNTA_ARMADO_ANG_DEG)
                      && (puntaRosaVisto || !PARK_PUNTA_REQUIERE_PI || PARK_TEST_MANO);

        if (lecturaBaja && puntaCaidaCnt == PARK_PUNTA_CAIDA_N && !armada) {
          Serial.print("PUNTA: bajada IGNORADA (no armada: base=");
          Serial.print(baseLista ? 1 : 0);
          Serial.print(" rosa="); Serial.print(puntaRosaVisto ? 1 : 0);
          Serial.print(" ang="); Serial.print(anguloGyro, 1);
          Serial.println(")");
        }

        if (puntaEnPoste && !lecturaBaja) {
          puntaEnPoste = false;
          puntaHueco   = true;
          puntaOdom0   = odomMm;
          Serial.println("PUNTA: hueco, avanzo por encoder");
        }
        // El hueco es el cajón. A los N mm se mete; si aparece el poste de
        // adelante antes, se mete ya para no estrellarlo.
        bool enHueco = puntaHueco && armada && (odomMm - puntaOdom0) >= PARK_PUNTA_HUECO_MM;
        bool posteLejano = puntaHueco && armada && !puntaEnPoste
                           && lecturaBaja && puntaCaidaCnt >= PARK_PUNTA_CAIDA_N;
        if (enHueco || posteLejano) {
          puntaRumboRef = anguloGyro;
          Serial.print(posteLejano ? "PUNTA: poste lejano, me meto ext="
                                   : "PUNTA: dentro del hueco mm=");
          Serial.println(posteLejano ? extRaw : (odomMm - puntaOdom0));
          if (PARK_TEST_MANO) {
            puntaRumboArco0 = anguloGyro;
            puntaFase       = 10;
          } else {
            motorCoast();
            escribirServo(centroServo);
            puntaFase = 1;
          }
          puntaFaseMs = millis();
          break;
        }
        if (lecturaBaja && puntaCaidaCnt >= PARK_PUNTA_CAIDA_N && !puntaEnPoste && puntaMuros == 0) {
          puntaMuros    = 1;
          puntaEnPoste  = true;
          puntaCaidaCnt = 0;
          Serial.print("PUNTA: primera pared lectura="); Serial.println(extRaw);
        }

        if (PARK_TEST_MANO) {
          motorCoast();
          escribirServo(centroServo);
        } else {
          // Red de seguridad: algo muy cerca de frente o se acabó el tiempo.
          puntaFrenteCnt = (distF_med > 0 && distF_med <= PARK_PUNTA_FRENTE_CM) ? puntaFrenteCnt + 1 : 0;
          if (puntaFrenteCnt >= 3)            { finalizarPunta("FRENTE cerca sin bajada"); break; }
          if (tEn >= PARK_PUNTA_TIMEOUT_MS)   { finalizarPunta("TIMEOUT sin bajada");      break; }

          // Cascada: error de pared (congelado en la bajada) -> rumbo objetivo -> gyro PD.
          // Pegado a la pared (< CERCA_CM) se aleja con más ganancia y más ángulo:
          // las puntas de los postes están a 20 cm y el 1er poste puede estar a
          // pocos cm de donde deja la media vuelta (orillas898: pasó a 2-3 cm).
          float distPared = PARK_PUNTA_PARED_CM + puntaErrPared;
          float rumboRaw  = PARK_PUNTA_KPOS * puntaErrPared
                            + PARK_PUNTA_KI_POS * puntaIntPared
                            + PARK_PUNTA_KPOS_CERCA * min(0.0f, distPared - PARK_PUNTA_CERCA_CM);
          float limAlejar = (distPared < PARK_PUNTA_CERCA_CM) ? PARK_PUNTA_ANG_MAX_CERCA_DEG
                                                              : PARK_PUNTA_ANG_MAX_DEG;
          float rumboObj  = haciaPared * constrain(rumboRaw, -limAlejar, PARK_PUNTA_ANG_MAX_DEG);
          motorAdelante();
          servoRumboPunta(rumboObj, PARK_PUNTA_KP_ANG_SEGUIR);
          setMotor(PARK_PUNTA_PWM);
        }

        Serial.print(" | PUNTA f=0 ext="); Serial.print(extRaw);
        Serial.print(" base=");  Serial.print(puntaBase, 1);
        Serial.print(" caida="); Serial.print(puntaCaidaCnt);
        Serial.print(" int=");   Serial.print(PARK_PUNTA_KI_POS * puntaIntPared, 1);
        Serial.print(" alta=");  Serial.print(lecturaAlta ? 1 : 0);
        Serial.print(" rosa=");  Serial.print(puntaRosaVisto ? 1 : 0);
        Serial.print(" arm=");   Serial.print(armada ? 1 : 0);
        break;
      }

      // ── Fase 1: FRENO — coast, el carro se detiene ─────────────────────────
      if (puntaFase == 1) {
        motorCoast();
        escribirServo(centroServo);
        if (millis() - puntaFaseMs >= PARK_PUNTA_FRENO_MS) {
          puntaFaseMs = millis();
          if (PARK_PUNTA_AJUSTE_MM > 0) {
            motorAdelante();
            puntaOdom0  = odomMm;
            puntaFase   = 2;
          } else {
            puntaFase = 3;
          }
        }
        break;
      }

      // ── Fase 2: AJUSTE — recto adelante (+) o en reversa (-) ────────────────
      if (puntaFase == 2) {
        motorAdelante();
        servoRumboPunta(puntaRumboRef);
        setMotor(PARK_PUNTA_AJUSTE_PWM);
        if ((odomMm - puntaOdom0) >= PARK_PUNTA_AJUSTE_MM) {
          motorCoast();
          puntaFase   = 3;
          puntaFaseMs = millis();
          Serial.print("PUNTA fase 3: avance "); Serial.print(odomMm - puntaOdom0);
          Serial.println(" mm");
        }
        break;
      }

      // ── Fase 3: PREP — coast + servo a tope hacia la pared ─────────────────
      if (puntaFase == 3) {
        motorCoast();
        escribirServo(servoTope);
        // Tras la reversa también cuenta como coast antes de volver a adelante.
        unsigned long espera = PARK_PUNTA_SERVO_MS;
        if (millis() - puntaFaseMs >= espera) {
          motorAdelante();
          puntaRumboArco0 = (puntaRetorno && PARK_PUNTA_ARCO_ABSOLUTO && MANIOBRA_13_CUADRAR_MS > 0)
                            ? 0.0f : anguloGyro;
          puntaDfCnt      = 0;
          puntaFase       = 4;
          puntaFaseMs     = millis();
          Serial.print("PUNTA fase 4: ARCO desde ang="); Serial.println(anguloGyro, 1);
        }
        break;
      }

      // ── Fase 4: ARCO — servo a tope hasta el ángulo o dF tope ───────────────
      if (puntaFase == 4) {
        unsigned long tA = millis() - puntaFaseMs;
        int vel = rampaPWM(tA, PARK_PUNTA_RAMP_MS, PARK_PUNTA_ARCO_PWM_MIN, PARK_PUNTA_ARCO_PWM);
        motorAdelante();
        escribirServo(servoTope);
        setMotor(vel);

        float girado = (anguloGyro - puntaRumboArco0) * haciaPared;   // >0 = hacia la pared
        puntaDfCnt = (distF_med > 0 && distF_med <= PARK_PUNTA_DF_STOP_CM) ? puntaDfCnt + 1 : 0;

        if (puntaDfCnt >= PARK_PUNTA_DF_N)      { finalizarPunta("ARCO: dF tope");  break; }
        if (tA >= PARK_PUNTA_ARCO_TIMEOUT_MS)   { finalizarPunta("ARCO: timeout");  break; }
        if (girado >= (float)(PARK_PUNTA_ARCO_DEG - PARK_PUNTA_OVERSHOOT_DEG)) {
          if (PARK_PUNTA_ENTRA_MM == 0) { finalizarPunta("ARCO: angulo"); break; }
          puntaFase   = 5;
          puntaFaseMs = millis();
          puntaOdom0  = odomMm;
          Serial.print("PUNTA fase 5: ENTRA girado="); Serial.println(girado, 1);
          break;
        }
        Serial.print(" | PUNTA f=4 girado="); Serial.print(girado, 1);
        Serial.print(" dF="); Serial.print(distF_med);
        break;
      }

      // ── Fase 5: ENTRA — recto hacia la pared hasta dF tope o timeout ───────
      if (puntaFase == 5) {
        motorAdelante();
        servoRumboPunta(puntaRumboArco0 + haciaPared * (float)PARK_PUNTA_ARCO_DEG);
        setMotor(PARK_PUNTA_ENTRA_PWM);
        puntaDfCnt = (distF_med > 0 && distF_med <= PARK_PUNTA_DF_STOP_CM) ? puntaDfCnt + 1 : 0;
        if (puntaDfCnt >= PARK_PUNTA_DF_N)                 { finalizarPunta("ENTRA: dF tope"); break; }
        if (PARK_PUNTA_ENTRA_MM > 0 && (odomMm - puntaOdom0) >= PARK_PUNTA_ENTRA_MM) {
          finalizarPunta("ENTRA: distancia");
          break;
        }
        Serial.print(" | PUNTA f=5 dF="); Serial.print(distF_med);
        break;
      }

      // ── Fase 10: PRUEBA A MANO — servo a tope, motor apagado ────────────────
      if (puntaFase == 10) {
        motorCoast();
        escribirServo(servoTope);
        if (millis() - puntaLogMs >= 200) {
          puntaLogMs = millis();
          Serial.print("PUNTA MANO girado=");
          Serial.print((anguloGyro - puntaRumboArco0) * haciaPared, 1);
          Serial.print(" dF="); Serial.print(distF_med);
          Serial.print(" ext="); Serial.println(extRaw);
        }
        break;
      }

      // ── Fase 20: MEDIA VUELTA — 90° extra hacia adelante, hacia la pared ────
      if (puntaFase == 20) {
        unsigned long t = millis() - puntaFaseMs;
        int vel = rampaPWM(t, PARK_RETORNO_RAMP_MS, PARK_RETORNO_PWM_MIN, PARK_RETORNO_PWM);
        // Un solo arco. El radio sale de la distancia a la exterior: 2R es
        // lo que el eje se corre hacia esa pared. Tope = radio mínimo (~95 mm);
        // más abierto si vas por el centro, para no volver encima de las latas.
        if (puntaServoU == 0) {
          int gapMm = (extAhora > 5 && extAhora < 150) ? (int)extAhora * 10 : 700;
          int shift = gapMm - PARK_UTURN_EXT_OBJ_CM * 10;
          if (shift < 200) shift = 200;
          float radio = shift / 2.0f;
          float delta = atan(RUTA_BATALLA_MM / radio) * 180.0f / 3.14159265f;
          delta = constrain(delta, 19.3f, RUEDA_TOPE_DEG);   // 19.3 = el mínimo de 28 ticks de antes
          puntaServoU = rutaServo(uturnIzq ? -delta : delta);
          Serial.print("PUNTA U servo="); Serial.print(puntaServoU);
          Serial.print(" ext="); Serial.println(extAhora);
        }
        escribirServo(puntaServoU);
        motorAdelante();
        setMotor(vel);

        float girado = (anguloGyro - puntaRumboGiro0) * haciaAhora;   // >0 = hacia la pared actual
        bool  listo  = girado >= (float)PARK_UTURN_DEG;
        bool  tout   = t >= PARK_RETORNO_TIMEOUT_MS;
        if (listo || tout) {
          motorCoast();
          escribirServo(centroServo);
          puntaFase         = 21;
          puntaFaseMs       = millis();
          puntaSettleSampMs = millis();
          puntaSettleQuieto = 0;
          Serial.print("PUNTA fase 21: U girado="); Serial.print(girado, 1);
          Serial.println(tout ? " (TIMEOUT)" : "");
          break;
        }
        Serial.print(" | PUNTA f=20 girado="); Serial.print(girado, 1);
        break;
      }

      // ── Fase 21: SETTLE — coast hasta que deje de rotar ────────────────────
      if (puntaFase == 21) {
        motorCoast();
        escribirServo(centroServo);
        unsigned long nowMs = millis();
        if (nowMs - puntaSettleSampMs >= MANIOBRA_SETTLE_SAMPLE_MS) {
          puntaSettleSampMs = nowMs;
          puntaSettleQuieto = (fabs(gyroRate) < MANIOBRA_SETTLE_RATE_DPS) ? puntaSettleQuieto + 1 : 0;
        }
        unsigned long tS = nowMs - puntaFaseMs;
        bool quieto = (puntaSettleQuieto >= MANIOBRA_SETTLE_QUIETO_N) && (tS >= MANIOBRA_FRENO_MS);
        if (quieto || tS >= PARK_RETORNO_SETTLE_MAX_MS) {
          // 0° = recta de REGRESO. La U sumó 180° hacia la pared que traíamos.
          anguloGyro -= haciaAhora * 180.0f;
          Serial.print("PUNTA: rumbo de regreso ang="); Serial.println(anguloGyro, 1);
          motorAdelante();
          arrancarSeguirPunta();
        }
        break;
      }

      // ── Fase 22: REVERSA — recto hacia atrás por tiempo, solo gyro ──────────
      if (puntaFase == 22) {
        unsigned long revMs = puntaParedIzq ? PARK_RETORNO_REV_CCW_MS : PARK_RETORNO_REV_CW_MS;
        motorReversa();
        aplicarReversaHold(0.0f);   // PID de gyro hacia la recta de regreso (0°)
        setMotor(PARK_RETORNO_REV_PWM);
        if (millis() - puntaFaseMs >= revMs) {
          motorCoast();
          escribirServo(centroServo);
          puntaFase   = 23;
          puntaFaseMs = millis();
        }
        break;
      }

      // ── Fase 23: FRENO — coast antes de volver a adelante ──────────────────
      if (puntaFase == 23) {
        motorCoast();
        escribirServo(centroServo);
        if (millis() - puntaFaseMs >= MANIOBRA_FRENO_MS) {
          motorAdelante();
          arrancarSeguirPunta();
        }
        break;
      }

      break;
    }
  }

  actualizarOdometria();

  // ── Log periódico ─────────────────────────────────────────────────────────
  if (logEsteLoop) {
    Serial.print(" | Estado:");
    if      (estado == GIRANDO)      Serial.print("GIRANDO");
    else if (estado == RECUPERANDO)  Serial.print("RECUPERANDO");
    else if (estado == CRUCERO)      Serial.print("CRUCERO");
    else if (estado == MANIOBRA)     Serial.print("MANIOBRA");
    else if (estado == GIRO_RAPIDO) Serial.print("GIRO_RAPIDO");
    else if (estado == TERMINANDO)   Serial.print("TERMINANDO");
    else if (estado == ESTACIONANDO) Serial.print("ESTACIONANDO");
    else if (estado == ESTACIONANDO_PUNTA) Serial.print("ESTACIONANDO_PUNTA");
    else if (estado == INICIO)       Serial.print("INICIO");
    else                              Serial.print("SIGUIENDO");
    Serial.print(" | PP:");       Serial.print(piPurePursuit ? 1 : 0);
    Serial.print(" | L:");        Serial.print(distL);
    Serial.print(" | R:");        Serial.print(distR);
    Serial.print(" | F:"); Serial.print(distF);
    Serial.print(" | Ang:");      Serial.print(anguloGyro);
    Serial.print(" | Obj:");      Serial.print(anguloObjetivo);
    Serial.print(" | obs:");      Serial.print(obsBiasNorm, 3);
    Serial.print(" | turn:");     Serial.print(turnHint);
    Serial.print(" | prio:");     Serial.print(piPriority ? 1 : 0);
    Serial.print(" | mem:");      Serial.print(piMemoryFrames);
    Serial.print(" | intr:");     Serial.print(piInteriorPass ? 1 : 0);
    Serial.print(" | giros:");    Serial.print(turnsCompleted);
    Serial.print("/");            Serial.println(TURNS_PER_RACE);
  }
}
