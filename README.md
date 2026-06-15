# Inversor SPWM de onda senoidal con ESP32 (MCPWM) — Puente H

Generación de corriente alterna (AC) senoidal de 50/60 Hz mediante modulación
SPWM, controlando un puente H de MOSFETs canal N con el periférico **MCPWM** del
ESP32 clásico, programado **a nivel de registro**.

Este repositorio documenta no solo el código funcional, sino **el recorrido de
depuración completo** de un artefacto difícil de eliminar (el "pulso ancho" /
"pulso solitario" en el cruce por cero), incluyendo las hipótesis que fallaron y
por qué. Esa historia es la parte que no existe en otros recursos públicos.

---

## Por qué existe este documento

Al armar un inversor SPWM con ESP32 a nivel de registro (estilo "Yopie DIY" o
derivados del EG8010/EGS002), aparece un artefacto recurrente: un **pulso de
ancho anómalo en el cruce por cero** de la onda. Buscando en foros, blogs y
documentación, la información está **fragmentada**: el reloj real del timer está
en un sitio, el método de actualización del comparador en otro, el prescaler en
otro, y nadie los une. Este README los reúne.

---

## Hardware de referencia

- **MCU:** ESP32 clásico (WROOM/WROVER). APB = **80 MHz** (tick base 12.5 ns).
- **Puente H:** MOSFETs canal N con gate driver (referencia EG8010/IR2110).
- **Instrumento clave:** analizador lógico (Saleae) y, para potencia,
  osciloscopio con sonda de corriente.

| Señal | GPIO | Función |
|-------|------|---------|
| HO1   | 23   | MCPWM0A (PWM) |
| LO1   | 22   | MCPWM0B (PWM complementario, por dead-time) |
| HO2   | 21   | conmutación de rama: lado positivo |
| LO2   | 19   | conmutación de rama: lado negativo |

---

## La causa raíz del "pulso ancho" (resumen ejecutivo)

El artefacto tenía **una causa principal** y **un requisito de robustez**, ambos
en cómo el hardware del MCPWM maneja el registro de comparación:

### 1. Método de actualización del shadow del comparador (LA causa raíz)

El registro `PWM_GEN0_STMP_CFG_REG` (`0x3FF5E03C`) define **cuándo** un nuevo
valor de duty escrito en `0x3FF5E040` se transfiere del registro shadow al
registro activo.

- **Valor 0 (inmediato) — MAL:** el nuevo valor entra en efecto al instante. En
  modo *up-down*, si la escritura ocurre cuando el contador ya rebasó el umbral,
  el evento de comparación (match) **no se genera en ese ciclo** y la salida se
  sostiene un periodo completo → **pulso ancho**.
- **Valor 1 (TEZ) — NO SIRVE aquí:** TEZ (timer=0) coincide con el disparo de la
  ISR; la actualización compite con la escritura → la salida se cae.
- **Valor 2 (TEP) — CORRECTO:** TEP (timer=period) ocurre en el **pico** del
  contador, medio ciclo después de la escritura de la ISR. El valor ya está
  estable cuando el hardware lo carga → sin carrera, sin pulso ancho.

```c
WRITE_PERI_REG(0x3FF5E03C, 2);   // shadow update en TEP — elimina el pulso ancho
```

### 2. Manejo del cruce por ÍNDICE, no por valor (robustez)

Detectar el cruce comparando `sineVal == 0` es **frágil**: el seno discretizado
puede saltar de +1 a −1 sin caer nunca exactamente en 0, dejando el cruce sin su
manejo → reaparece el pulso solitario. La detección **por índice** (`i == 0` y
`i == sampleNum/2`) es determinista y siempre se ejecuta.

---

## La base de tiempo: el bug de reloj que arrastran muchos tutoriales

Muchos códigos derivados calculan el periodo del timer asumiendo un tick de
**62.5 ns** (base 16 MHz, propia de un AVR/Arduino UNO), pero el ESP32 corre el
APB a **80 MHz** (tick 12.5 ns). Si el **prescaler del timer queda en 0**
(división por 1), el tick real es 12.5 ns y la base de tiempo está **5× más
rápida** de lo asumido. La frecuencia "sale bien" por un parche empírico, pero la
escala del registro de comparación queda comprimida y agrava los artefactos del
cruce.

**Solución validada leyendo el silicio** (`rtc_clk_apb_freq_get()` y lectura del
registro `0x3FF5E004`):

```c
const int prescaler = 5;   // divisor conceptual: divido el reloj entre 5
// El HARDWARE calcula tick = (valor_registro + 1) * 12.5ns, por eso se
// escribe (prescaler-1) en el registro:
uint32_t reg_val = ((prescaler - 1) & 0xFF) | ((tmrRegVal & 0xFFFF) << 8);
WRITE_PERI_REG(0x3FF5E004, reg_val);
// (5-1)=4 en el registro -> (4+1)*12.5ns = 62.5ns -> tmrRegVal=399 -> 20kHz
```

> **Cuidado con la nomenclatura:** la variable `prescaler` (=5) es el divisor
> conceptual. Lo que se escribe **y se lee** del registro es `prescaler-1` (=4),
> porque el hardware suma 1 internamente. Para reconstruir el divisor desde una
> lectura: `divisor = valor_leido + 1`.

---

## Protección del cambio de diagonal (estilo EG8010)

Al pasar de semiciclo + a − conmutan las **diagonales** del puente
(Q1+Q4 ↔ Q2+Q3). Si la diagonal entrante enciende antes de que la saliente
cierre del todo (incluida la recuperación inversa del diodo de cuerpo), hay
**shoot-through cruzado**.

El EG8010 usa una **banda muerta variable**: máxima en el cruce, mínima en el
pico. Resulta que **la propia envolvente senoidal ya produce esto**: duty
pequeño en el cruce (banda muerta grande) y duty grande en el pico (banda muerta
mínima). No hace falta lógica extra para el caso normal.

| zona  | duty (sineVal) | banda muerta (tmrRegVal − duty) |
|-------|----------------|----------------------------------|
| cruce | 6, 13, 20…     | 393, 386, 379 (GRANDE)           |
| pico  | ~358           | ~41 (MÍNIMA)                     |

**Prevención vs Protección (importante):**
- *Prevención* (software): diseñar la secuencia para no crear el cortocircuito.
  El dead-time de hardware + la envolvente senoidal + el secuenciamiento.
- *Protección* (hardware): apagar todo en nanosegundos ante un fallo real. Esto
  requiere **sensado de corriente físico** (shunt o sensor Hall) conectado al
  **módulo de FAULT del MCPWM**. El software por sí solo NO protege: un
  cortocircuito se desarrolla más rápido de lo que una ISR puede reaccionar.

---

## El "hueco" del cruce: ¿afecta eficiencia o genera riesgo?

Medido en el analizador, el intervalo entre que un brazo de retorno se apaga
(D2/HO2) y el otro se enciende (D3/LO2) es de unos **200 µs** a 60 Hz. Es la
banda muerta natural del seno: las muestras cercanas al cruce tienen duty tan
pequeño (3, 10, 16… ticks, por debajo del dead-time) que sus pulsos son
imperceptibles. No es un retardo programado; la rama opuesta entra en la
siguiente muestra (~50 µs), pero los pulsos PWM vecinos al cruce son finísimos.

**¿Afecta la eficiencia? No de forma medible.** Aunque el hueco ocupa ~2.4% del
tiempo del ciclo, la energía perdida es de solo **~0.009%**. La razón: la energía
va con el cuadrado de la tensión, y en el cruce por cero la tensión es casi nula.
Un hueco donde la onda vale ~0 no quita energía apreciable. (El mismo hueco en el
pico sería catastrófico; en el cruce es irrelevante — unas 260× menos impacto que
su fracción de tiempo.)

| Métrica | Valor |
|---------|-------|
| Hueco por cruce | ~200 µs |
| Fracción del ciclo (tiempo) | ~2.4% |
| Fracción de **energía** perdida | **~0.009%** |

**¿Genera riesgo? Al contrario: reduce riesgo.** El hueco amplio garantiza que la
diagonal saliente (incluida la recuperación inversa del diodo de cuerpo) cierre
por completo antes de que entre la nueva → previene el shoot-through de diagonal.
Además, la conmutación cerca del cruce ocurre con duty mínimo (corriente baja) →
conmutación suave, menos pérdidas de switching, menos EMI y menos estrés térmico.

**Conclusión:** la banda muerta del cruce es una *característica*, no un defecto.
Reducirla daría una mejora de eficiencia inmensurable a cambio de acercarse al
límite de seguridad del cambio de diagonal: mal intercambio. Se deja como está.
(Validar con osciloscopio + sonda de corriente que durante ese intervalo no haya
corriente de cruce: es validación de *seguridad*, no de eficiencia.)

---

## Mapa de registros usados (ESP32 clásico, MCPWM0)

| Registro | Dirección | Función |
|----------|-----------|---------|
| PWM_CLK_CFG_REG       | `0x3FF5E000` | prescaler de grupo |
| PWM_TIMER0_CFG0_REG   | `0x3FF5E004` | prescaler [7:0] + periodo [23:8] del timer |
| PWM_GEN0_STMP_CFG_REG | `0x3FF5E03C` | **método de update del shadow (0/1/2 = inmediato/TEZ/TEP)** |
| PWM_GEN0_TSTMP_A_REG  | `0x3FF5E040` | valor de comparación (duty) |
| PWM_INT_ENA_REG       | `0x3FF5E110` | habilitación de interrupción TEZ |
| PWM_INT_CLR_REG       | `0x3FF5E11C` | limpieza de flag de interrupción |

---

## Recorrido de depuración (hipótesis que fallaron)

Documentado a propósito: el valor está tanto en lo que funcionó como en lo que
no, para que nadie repita el camino largo.

| # | Hipótesis | Resultado | Lección |
|---|-----------|-----------|---------|
| 1 | Doble escritura del registro en el cruce | No era | El árbol excluyente no lo quitó |
| 2 | El valor fijo `380` del cruce | No era | Cambiarlo a 0 no bastó |
| 3 | Cuantización de `sampleNum` (333.33→333) | No era | Persistió a 50 Hz exacto |
| 4 | Cálculo del ángulo (radVal vs directo) | No era | Sin cambio |
| 5 | `digitalWrite` en la ISR (latencia) | Mejora parcial | Migrar a `out_w1ts/tc` ayudó, no resolvió |
| 6 | Tabla LUT precalculada | No era | El pulso sobrevivió |
| 7 | Acumulador de fase fraccionario (DDS) | No era + crash | `sin()` en ISR IRAM crashea; usar LUT |
| 8 | Migrar a API nueva (`mcpwm_prelude.h`) | Funciona pero pesado | Requiere core 3.x; rompe otras cosas |
| 9 | Cuantización de fase / sync del timer | No era | El sync no cambió nada |
| 10 | **Prescaler / base de tiempo 5× mal** | **Bug real**, pero NO la causa del pulso | Validado leyendo el silicio |
| 11 | **Shadow update en TEP (`0x3FF5E03C=2`)** | **¡RESUELTO!** | La causa raíz, encontrada en un script viejo |

**La lección transversal:** cuando un defecto sobrevive a reescribir por
completo la lógica de software, deja de depurar el software y **mide el
hardware**. Tres cosas rompieron el ciclo: leer el silicio en vez de suponerlo,
un script viejo que tenía la pista escrita, y aislar **una variable a la vez**.

---

## Archivos

- `inversor_definitivo.ino` — versión final, documentada, con comando serial
  `r` para validar la configuración contra el silicio.
- `diagnostico_placa.ino` — lee e imprime modelo de chip, APB, prescaler, etc.
- `validacion_prescaler.ino` — autotest de lectura/escritura de registros.

---

## Estado y trabajo futuro

- [x] PWM senoidal limpio, sin pulso ancho, 20 kHz, 50/60 Hz.
- [x] Base de tiempo validada por silicio.
- [x] Dead-time de hardware (500 ns) y banda muerta variable natural.
- [ ] PLL para sincronización de fase.
- [ ] Variador de frecuencia y control de amplitud (vía índice de modulación).
- [ ] **Protección física** de sobrecorriente (sensado + módulo de FAULT).
- [ ] Realimentación de voltaje (lazo cerrado) para 120/220 V estables.

---

## Licencia y espíritu

Publicado como referencia abierta para la comunidad. El conocimiento de bajo
nivel sobre inversores suele ser propietario o estar fragmentado; este documento
busca **poner el granito de arena** para que otros construyan algo mejor.

Verifica siempre con tu propio instrumental: cada placa, gate driver y MOSFET
tiene tiempos distintos. Lo que aquí se valida con analizador lógico debe
re-validarse con osciloscopio y sonda de corriente antes de conectar potencia.
