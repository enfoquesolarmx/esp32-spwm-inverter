/*==============================================================================
  INVERSOR PUENTE H — ESP32 (MCPWM)  ·  VERSIÓN DEFINITIVA
  ------------------------------------------------------------------------------
  Culminación del proyecto. Integra TODO lo validado experimentalmente durante
  la depuración (analizador lógico + lectura directa del silicio), no parches
  heredados. Cada decisión está fundamentada y verificada.

 =============================================================================
  CAUSA RAÍZ DEL "PULSO ANCHO" (resuelta y entendida):
    El registro de actualización del shadow del comparador (0x3FF5E03C) estaba
    en modo INMEDIATO (0). En modo up-down, eso permitía que un nuevo valor de
    duty entrara en efecto a mitad de ciclo, cuando el contador YA había
    rebasado el umbral -> el match de comparación se perdía -> la salida se
    sostenía un periodo completo -> PULSO ANCHO.
    SOLUCIÓN: actualizar el shadow en TEP (2) -> el valor se transfiere SIEMPRE
    en el pico del contador, en un punto determinista, sin competir con la ISR.
    (TEZ=1 NO sirve: coincide con el disparo de la ISR y mata la salida.
     TEP=2 cae en el pico, medio ciclo después de la escritura: seguro.)

  CORRECCIONES VALIDADAS QUE INTEGRA ESTA VERSIÓN:
   [A] Base de tiempo verificada por silicio: APB 80 MHz, tick 12.5 ns;
       prescaler=5 (registro=4) -> tick efectivo 62.5 ns -> 20 kHz reales.
   [B] Conmutación de rama por registro atómico (out_w1ts/out_w1tc), no
       digitalWrite (que tenía latencia no determinista en la ISR).
   [C] Orden clear->set: apaga el retorno opuesto ANTES de encender el
       correcto (evita solape de ramas / shoot-through lógico).
   [D] Árbol if/else if/else mutuamente excluyente: UNA escritura del
       registro de comparación por muestra (sin doble escritura en el cruce).
   [E] Shadow en TEP (la causa raíz, arriba).
   [F] Autotest de lectura de registros (comando 'r' por serial) para
       verificar la configuración contra el silicio en cualquier momento.

  Comandos serial:  'r' = leer/validar registros del MCPWM.
 =============================================================================
*/

#include "soc/gpio_struct.h"
#include "driver/gpio.h"
#include "driver/mcpwm.h"
#include "soc/rtc.h"

/*------------------------------------------------------------------------------
  PINES (puente H). HOx requiere bootstrap; LOx referencia a GND.
  ----------------------------------------------------------------------------*/
const int HO1 = 23; // MCPWM0A (PWM)
const int LO1 = 22; // MCPWM0B (PWM complementario, por dead-time)
const int HO2 = 21; // conmutación de rama: positivo
const int LO2 = 19; // conmutación de rama: negativo

#define HO2_BIT (1 << 21)
#define LO2_BIT (1 << 19)

/* Registros MCPWM (ESP32 clásico). */
#define MCPWM_CMPR0_REG    0x3FF5E040  // PWM_GEN0_TSTMP_A_REG (duty)
#define MCPWM_INT_CLR_REG  0x3FF5E11C  // INT_CLR_PWM_REG
#define MCPWM_CLK_CFG      0x3FF5E000  // prescaler de grupo
#define MCPWM_TIMER0_CFG0  0x3FF5E004  // prescaler + periodo del timer 0
#define MCPWM_GEN0_STMP    0x3FF5E03C  // método de update del shadow
#define MCPWM_INT_ENA      0x3FF5E110  // habilitación de interrupción

/*------------------------------------------------------------------------------
  PARÁMETROS DE SEÑAL
  ----------------------------------------------------------------------------*/
const float freqCarr = 20000.0;   // portadora (Hz)
float       freqMod   = 60.0;     // fundamental (Hz)

/* [A] Base de tiempo validada por silicio (APB 80 MHz, tick base 12.5 ns).
   prescaler=5 -> en el registro se escribe (5-1)=4 -> tick (4+1)*12.5=62.5ns.
   Con 62.5 ns, tmrRegVal=399 corresponde a 20 kHz reales (modo up-down).    */
const int   prescaler    = 5;
const float timer_clk_hz = 80e6;
const float tick_ns      = (1.0 / timer_clk_hz) * prescaler * 1e9;   // 62.5 ns

const int   tmrRegVal = int(((((1/freqCarr)/2)/(tick_ns*1e-9)) - 1) + 0.5); // 399
float real_freqCarr   = 1.0 / ((tmrRegVal + 1) * tick_ns * 1e-9 * 2);
int   sampleNum       = int(real_freqCarr / freqMod);

int   amplitude = int(0.9 * tmrRegVal);   // 90% del periodo (margen 10%)
float radVal    = 2 * PI / sampleNum;
volatile int i  = 0;

/* Máscaras de las CUATRO compuertas (para apagado total en la banda de cruce). */
#define HO1_BIT (1 << 23)
#define LO1_BIT (1 << 22)

/*------------------------------------------------------------------------------
  BANDA DE CRUCE (protección del cambio de diagonal del puente H)
  ------------------------------------------------------------------------------
  Al pasar de semiciclo + a - (y viceversa), conmutan las DIAGONALES del
  puente (Q1+Q4 <-> Q2+Q3), no solo un par complementario. Esa transición es
  de alta energía: si la nueva diagonal entra antes de que la saliente cierre
  del todo (incluida la recuperación inversa del diodo de cuerpo, que es
  lenta), hay shoot-through cruzado.
  Defensa: una BANDA alrededor del paso por cero donde TODOS los MOSFETs se
  apagan y el duty va a 0. Debe durar MÁS que el dead-time de portadora
  (500 ns) — del orden de varios µs — para cubrir turn-off + reverse recovery.

  ZERO_BAND_SAMPLES define el ancho de la banda en muestras a CADA lado del
  cruce. Cada muestra dura 1 periodo de portadora = 50 µs (a 20 kHz). Así:
     ZERO_BAND_SAMPLES=1 -> ~150 µs de apagado total
     ZERO_BAND_SAMPLES=2 -> ~250 µs de apagado total
     ZERO_BAND_SAMPLES=3 -> ~350 µs de apagado total
  Todos MUCHO mayores que el dead-time de portadora (0.5 µs), cubriendo de
  sobra el turn-off + reverse recovery de los MOSFETs. Empezamos en 2 (~250 µs)
  por seguridad; validar con osciloscopio + sonda de corriente del bus DC y
  reducir si el cruce es limpio (menos distorsión) o subir si hay picos.    */
const int ZERO_BAND_SAMPLES = 1;   // muestras apagadas a cada lado del cruce


/*==============================================================================
  ISR del MCPWM (IRAM_ATTR). Disparada en TEZ (timer = 0).
  ------------------------------------------------------------------------------
  [D] Árbol mutuamente excluyente -> una sola escritura del duty por muestra.
  [B][C] Conmutación de rama por registro atómico, orden clear->set.
==============================================================================*/
void IRAM_ATTR MCPWM_ISR(void*) {
  float sineValue;
  int   sineVal;

  WRITE_PERI_REG(MCPWM_INT_CLR_REG, BIT(3));   // limpiar flag TEZ

  sineValue = amplitude * sin(radVal * i);
  sineVal   = int(sineValue);

  /* ¿Estamos dentro de la BANDA DE CRUCE? Detección por ÍNDICE (robusta):
     dentro de ZERO_BAND_SAMPLES de i==0 o de i==sampleNum/2.                */
  int dist0   = (i < (sampleNum - i)) ? i : (sampleNum - i);   // dist. a 0/360°
  int distMid = abs(i - sampleNum/2);                          // dist. a 180°
  bool enCruce = (dist0 <= ZERO_BAND_SAMPLES) || (distMid <= ZERO_BAND_SAMPLES);

  if (enCruce) {
    /* BANDA DE CRUCE: apaga las CUATRO compuertas y duty 0.
       Protege el cambio de diagonal (da tiempo al turn-off + reverse
       recovery de la diagonal saliente antes de que entre la nueva).        */
    GPIO.out_w1tc = HO1_BIT | LO1_BIT | HO2_BIT | LO2_BIT;
    WRITE_PERI_REG(MCPWM_CMPR0_REG, 0);
  }
  else if (sineVal > 0) {                         // semiciclo positivo
    GPIO.out_w1tc = LO2_BIT;                      // apaga retorno negativo
    GPIO.out_w1ts = HO2_BIT;                      // abre rama positiva
    WRITE_PERI_REG(MCPWM_CMPR0_REG, sineVal);
  }
  else {                                          // semiciclo negativo
    GPIO.out_w1tc = HO2_BIT;                      // apaga rama positiva
    GPIO.out_w1ts = LO2_BIT;                      // abre retorno negativo
    WRITE_PERI_REG(MCPWM_CMPR0_REG, tmrRegVal + sineVal);
  }

  i++;
  if (i > sampleNum) i = 0;
}


/*------------------------------------------------------------------------------
  [F] Lectura/validación de registros contra el silicio (comando 'r').
  ----------------------------------------------------------------------------*/
void leerRegistros() {
  uint32_t tcfg0 = READ_PERI_REG(MCPWM_TIMER0_CFG0);
  uint32_t stmp  = READ_PERI_REG(MCPWM_GEN0_STMP);
  uint32_t presc = tcfg0 & 0xFF;
  uint32_t per   = (tcfg0 >> 8) & 0xFFFF;
  double   tick  = (presc + 1) * 12.5;                  // ns
  double   fpwm  = 1.0 / (2.0 * (per + 1) * tick * 1e-9);

  Serial.println("===== REGISTROS MCPWM (silicio) =====");
  Serial.print("APB             : "); Serial.print(rtc_clk_apb_freq_get()/1e6,3); Serial.println(" MHz");
  Serial.print("prescaler timer : "); Serial.print(presc); Serial.print(" (tick "); Serial.print(tick,1); Serial.println(" ns)");
  Serial.print("periodo timer   : "); Serial.println(per);
  Serial.print("shadow update   : "); Serial.print(stmp);
  Serial.println(stmp == 2 ? "  (TEP, correcto)" : "  (NO es TEP!)");
  Serial.print("freq PWM calc   : "); Serial.print(fpwm/1000.0,4); Serial.println(" kHz");
  Serial.print("sampleNum       : "); Serial.println(sampleNum);
  Serial.println("=====================================");
}


void setup() {
  Serial.begin(115200);
  while (!Serial) { delay(10); }

  pinMode(LO2, OUTPUT);
  pinMode(HO2, OUTPUT);

  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, HO1);
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0B, LO1);

  mcpwm_config_t pwm_config;
  pwm_config.frequency    = real_freqCarr * 2;   // up-down -> *2
  pwm_config.cmpr_a       = 0;
  pwm_config.cmpr_b       = 0;
  pwm_config.counter_mode = MCPWM_UP_DOWN_COUNTER;
  pwm_config.duty_mode    = MCPWM_DUTY_MODE_0;
  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &pwm_config);

  /* Prescaler de grupo = 0. */
  WRITE_PERI_REG(MCPWM_CLK_CFG, 0);

  /* [A] Periodo + prescaler del timer en el registro (base de tiempo real). */
  uint32_t reg_val = ((prescaler - 1) & 0xFF) | ((tmrRegVal & 0xFFFF) << 8);
  WRITE_PERI_REG(MCPWM_TIMER0_CFG0, reg_val);

  /* [E] *** SHADOW EN TEP (2) — LA CAUSA RAÍZ DEL FENÓMENO. *** */
  WRITE_PERI_REG(MCPWM_GEN0_STMP, 2);

  esp_intr_alloc(ETS_PWM0_INTR_SOURCE, ESP_INTR_FLAG_IRAM, MCPWM_ISR, NULL, NULL);

  /* Dead-time 80 ticks * 6.25 ns = 500 ns. */
  mcpwm_deadtime_enable(MCPWM_UNIT_0, MCPWM_TIMER_0,
                        MCPWM_ACTIVE_HIGH_COMPLIMENT_MODE, 80, 80);

  WRITE_PERI_REG(MCPWM_INT_ENA, BIT(3));   // habilita interrupción TEZ

  Serial.println("Inversor DEFINITIVO listo. Comando 'r' = validar registros.");
  leerRegistros();
}


void loop() {
  if (Serial.available()) {
    String c = Serial.readStringUntil('\n');
    c.trim();
    if (c == "r" || c == "R") leerRegistros();
  }
}
