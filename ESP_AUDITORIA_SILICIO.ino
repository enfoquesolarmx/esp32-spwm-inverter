/*==============================================================================
  VALIDACIÓN DE BASE DE TIEMPO MCPWM  ·  PRESCALER EXPLÍCITO + LECTURA DE SILICIO
  ------------------------------------------------------------------------------
  Chip confirmado por diagnóstico: ESP32 clásico, APB = 80 MHz, tick = 12.5 ns.

  CAUSA RAÍZ IDENTIFICADA:
    Todo el proyecto calculaba tmrRegVal con 62.5 ns, PERO el prescaler del
    timer estaba en 0 (división por 1), dejando el tick REAL en 12.5 ns. El
    código asumía una base de tiempo 5x más lenta de la real. La frecuencia
    "salía bien" por un parche empírico heredado (Yopie DIY), pero la escala
    del contador no correspondía -> en el cruce, el match de comparación caía
    fuera de rango -> pulso ancho.

  CORRECCIÓN:
    Configurar el PRESCALER del Timer0 = 4 -> tick efectivo = (4+1)*12.5 =
    62.5 ns. Así tmrRegVal=399 SÍ corresponde a 20 kHz reales, y el rango del
    registro de comparación vuelve a ser coherente con el contador.

  MAPA DE BITS (confirmado en foros ESP32 / mcpwm_reg.h):
    PWM_TIMER0_CFG0_REG (0x3FF5E004):
       bits [7:0]   = prescaler del timer  (timer_prescale)
       bits [23:8]  = periodo del timer    (timer_period)  -> por eso "<< 8"
    PWM_CLK_CFG_REG (0x3FF5E000):
       bits [7:0]   = prescaler general del grupo (lo dejamos en 0)

  ESTE SKETCH:
    - Configura el timer con prescaler explícito.
    - Genera un PWM simple (duty fijo 50%) en HO1/LO1 para medir frecuencia.
    - Comando serial 'r' -> LEE de vuelta los registros y los imprime, para
      CONFIRMAR que el silicio quedó configurado como esperamos.

  VALIDACIÓN ESPERADA:
    - Saleae: PWM a 20 kHz exactos (periodo 50 µs) en HO1/LO1.
    - Serial 'r': prescaler=4, periodo=399, y el tick calculado = 62.5 ns.
==============================================================================*/

#include "soc/gpio_struct.h"
#include "driver/gpio.h"
#include "driver/mcpwm.h"
#include "soc/rtc.h"

const int HO1 = 23;
const int LO1 = 22;

const float freqCarr = 20000.0;

/* Base de tiempo REAL del silicio (medida por diagnóstico). */
const double TICK_BASE_NS = 12.5;          // 80 MHz
const int    PRESCALER    = 4;             // (4+1)*12.5 = 62.5 ns efectivo
const double TICK_EFF_NS  = (PRESCALER + 1) * TICK_BASE_NS;  // 62.5 ns

/* Periodo del timer para 20 kHz con el tick EFECTIVO de 62.5 ns:
   semiperiodo = (1/freqCarr)/2 = 25 µs ; /62.5ns = 400 ; -1 = 399.          */
const int tmrRegVal = int(((((1 / freqCarr) / 2) / (TICK_EFF_NS * 1e-9)) - 1) + 0.5);


/* --- AUTOTEST: confirma que READ_PERI_REG realmente lee el silicio ---
   Escribe un patrón conocido en GEN0_TSTMP_A (registro de comparación, R/W
   y no crítico para esta prueba), lo lee de vuelta y compara. Si coinciden,
   la lectura de registros del MCPWM es fiable. Si no, algo impide el acceso
   (peripheral no habilitado, registro write-only, dirección errónea).       */
bool autotestLectura() {
  Serial.println();
  Serial.println("===== AUTOTEST DE LECTURA DEL SILICIO =====");

  const uint32_t TESTREG = 0x3FF5E040;   // PWM_GEN0_TSTMP_A_REG (R/W)
  uint32_t original = READ_PERI_REG(TESTREG);

  uint32_t patrones[] = {0x000000AA, 0x00000155, 0x000000F0};
  bool ok = true;
  for (int k = 0; k < 3; k++) {
    WRITE_PERI_REG(TESTREG, patrones[k]);
    uint32_t leido = READ_PERI_REG(TESTREG) & 0x1FF;  // 9 bits útiles del campo
    uint32_t esper = patrones[k] & 0x1FF;
    Serial.print("  escrito 0x");
    Serial.print(esper, HEX);
    Serial.print("  leido 0x");
    Serial.print(leido, HEX);
    if (leido == esper) {
      Serial.println("  -> OK");
    } else {
      Serial.println("  -> DISCREPANCIA");
      ok = false;
    }
  }

  WRITE_PERI_REG(TESTREG, original);   // restaurar

  if (ok) {
    Serial.println("RESULTADO: LECTURA CONFIRMADA — los registros del MCPWM");
    Serial.println("           reflejan el silicio. Los datos de abajo son reales.");
  } else {
    Serial.println("RESULTADO: LA LECTURA NO REFLEJA LO ESCRITO.");
    Serial.println("           Posible: peripheral MCPWM no habilitado, o el");
    Serial.println("           orden de mcpwm_init() interfiere. NO confiar en");
    Serial.println("           las lecturas hasta resolver esto.");
  }
  Serial.println("===========================================");
  return ok;
}


/* --- Lectura de registros para validación --- */
void leerRegistros() {
  uint32_t clkcfg  = READ_PERI_REG(0x3FF5E000);  // PWM_CLK_CFG_REG
  uint32_t tcfg0   = READ_PERI_REG(0x3FF5E004);  // PWM_TIMER0_CFG0_REG
  uint32_t stmpcfg = READ_PERI_REG(0x3FF5E03C);  // PWM_GEN0_STMP_CFG_REG

  uint32_t prescTimer = tcfg0 & 0xFF;            // bits [7:0]
  uint32_t periodTimer = (tcfg0 >> 8) & 0xFFFF;  // bits [23:8]
  uint32_t prescClk   = clkcfg & 0xFF;           // bits [7:0]

  double tickEff = (prescTimer + 1) * TICK_BASE_NS;
  double semiPer = (periodTimer + 1) * tickEff;          // ns
  double freqPWM = 1.0 / (2.0 * semiPer * 1e-9);         // Hz (up-down: *2)

  Serial.println();
  Serial.println("===== LECTURA DIRECTA DE REGISTROS (silicio) =====");
  Serial.print("APB real            : ");
  Serial.print(rtc_clk_apb_freq_get() / 1000000.0, 3);
  Serial.println(" MHz");
  Serial.print("PWM_CLK_CFG_REG     : 0x");
  Serial.print(clkcfg, HEX);
  Serial.print("  -> prescaler grupo = ");
  Serial.println(prescClk);
  Serial.print("PWM_TIMER0_CFG0_REG : 0x");
  Serial.println(tcfg0, HEX);
  Serial.print("   -> prescaler timer = ");
  Serial.print(prescTimer);
  Serial.print("  (esperado ");
  Serial.print(PRESCALER);
  Serial.println(")");
  Serial.print("   -> periodo timer   = ");
  Serial.print(periodTimer);
  Serial.print("  (esperado ");
  Serial.print(tmrRegVal);
  Serial.println(")");
  Serial.print("PWM_GEN0_STMP_CFG   : 0x");
  Serial.print(stmpcfg, HEX);
  Serial.println("  (0 = update inmediato)");
  Serial.println("--------------------------------------------------");
  Serial.print("Tick efectivo       : ");
  Serial.print(tickEff, 3);
  Serial.println(" ns");
  Serial.print("Frecuencia PWM calc : ");
  Serial.print(freqPWM / 1000.0, 4);
  Serial.println(" kHz  (objetivo 20 kHz)");
  Serial.println("==================================================");
  Serial.println("Compara con lo que mide el analizador logico.");
  Serial.println();
}


void setup() {
  Serial.begin(115200);
  delay(400);

  /* MCPWM: pines y config base. */
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, HO1);
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0B, LO1);

  mcpwm_config_t pwm_config;
  pwm_config.frequency    = freqCarr * 2;
  pwm_config.cmpr_a       = 50.0;            // duty fijo 50% para medir
  pwm_config.cmpr_b       = 50.0;
  pwm_config.counter_mode = MCPWM_UP_DOWN_COUNTER;
  pwm_config.duty_mode    = MCPWM_DUTY_MODE_0;
  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &pwm_config);

  /* --- CONFIGURACIÓN EXPLÍCITA DE LA BASE DE TIEMPO --- */

  /* PWM_CLK_CFG_REG: prescaler de grupo = 0 (sin división extra). */
  WRITE_PERI_REG(0x3FF5E000, 0);

  /* PWM_TIMER0_CFG0_REG: periodo en bits altos (<<8) + PRESCALER en bits
     bajos. ESTA es la corrección clave: antes los bits bajos quedaban en 0
     (prescaler=1 -> tick 12.5ns), ahora prescaler=4 -> tick 62.5ns.        */
  WRITE_PERI_REG(0x3FF5E004, (int(tmrRegVal) << 8) | (PRESCALER & 0xFF));

  /* PWM_GEN0_STMP_CFG_REG: update inmediato. */
  WRITE_PERI_REG(0x3FF5E03C, 0);

  Serial.println("Base de tiempo configurada con prescaler explicito.");
  Serial.print("PRESCALER="); Serial.print(PRESCALER);
  Serial.print("  tmrRegVal="); Serial.println(tmrRegVal);

  /* PRIMERO validar que la lectura del silicio es fiable... */
  bool fiable = autotestLectura();

  /* ...y SOLO entonces leer los registros de configuración. */
  if (fiable) {
    Serial.println("Escribe 'r' para releer | 't' para repetir el autotest.");
    leerRegistros();
  } else {
    Serial.println(">>> No se imprime el reporte: la lectura no es fiable.");
    Serial.println(">>> Escribe 't' para reintentar el autotest.");
  }
}


void loop() {
  if (Serial.available()) {
    String c = Serial.readStringUntil('\n');
    c.trim();
    if (c == "r" || c == "R") leerRegistros();
    else if (c == "t" || c == "T") autotestLectura();
  }
}
