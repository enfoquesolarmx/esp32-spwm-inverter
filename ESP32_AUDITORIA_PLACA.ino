/*==============================================================================
  DIAGNÓSTICO DE PLACA ESP32  ·  LECTURA DIRECTA DEL SILICIO VÍA SERIAL
  ------------------------------------------------------------------------------
  Propósito: identificar EXACTAMENTE qué chip y qué relojes tiene la placa,
  leídos del propio silicio (no asumidos), antes de configurar registros del
  MCPWM. Esto resuelve la ambigüedad clave del proyecto:
     - ¿El reloj APB es 80 MHz (12.5 ns/tick) o el código asume 16 MHz
       (62.5 ns)? -> afecta el cálculo del periodo del timer (tmrRegVal).
     - ¿Es ESP32 clásico (direcciones 0x3FF5Exxx válidas) u otra variante?

  NO genera PWM. Solo lee y reporta. Escribe 'r' por el monitor serial para
  re-imprimir el reporte en cualquier momento.

  Monitor serial a 115200 baudios.
==============================================================================*/

#include "esp_system.h"
#include "esp_chip_info.h"
#include "soc/rtc.h"

/* Algunas funciones de reloj difieren entre core 2.x y 3.x. Para máxima
   compatibilidad usamos las del SDK que existen en ambas cuando es posible,
   y la API Arduino (ESP.*) para el resto.                                   */

void printReport() {
  Serial.println();
  Serial.println("==================================================");
  Serial.println("       DIAGNOSTICO DE PLACA ESP32 (silicio)");
  Serial.println("==================================================");

  /* --- Información del chip (esp_chip_info) --- */
  esp_chip_info_t chip;
  esp_chip_info(&chip);

  Serial.print("Modelo de chip       : ");
  switch (chip.model) {
    case CHIP_ESP32:   Serial.println("ESP32 (clasico, WROOM/WROVER)"); break;
    case CHIP_ESP32S2: Serial.println("ESP32-S2"); break;
    case CHIP_ESP32S3: Serial.println("ESP32-S3"); break;
    case CHIP_ESP32C3: Serial.println("ESP32-C3"); break;
    default:           Serial.print("Otro (id="); Serial.print(chip.model); Serial.println(")"); break;
  }

  Serial.print("Nucleos (cores)      : ");
  Serial.println(chip.cores);

  Serial.print("Revision de silicio  : ");
  Serial.println(chip.revision);

  Serial.print("Caracteristicas      : ");
  if (chip.features & CHIP_FEATURE_WIFI_BGN) Serial.print("WiFi ");
  if (chip.features & CHIP_FEATURE_BT)       Serial.print("BT ");
  if (chip.features & CHIP_FEATURE_BLE)      Serial.print("BLE ");
  if (chip.features & CHIP_FEATURE_EMB_FLASH)Serial.print("FlashEmbebida ");
  Serial.println();

  /* --- Frecuencias de reloj (lo más importante para el MCPWM) --- */
  Serial.println("--------------------------------------------------");
  Serial.print("Frecuencia CPU       : ");
  Serial.print(ESP.getCpuFreqMHz());
  Serial.println(" MHz");

  /* Reloj APB: alimenta el temporizador del MCPWM. ESTE es el dato crítico.
     rtc_clk_apb_freq_get() existe en el SDK del ESP32 clasico.              */
  uint32_t apb = rtc_clk_apb_freq_get();
  Serial.print("Frecuencia APB (bus) : ");
  Serial.print(apb);
  Serial.print(" Hz  (");
  Serial.print(apb / 1000000.0, 3);
  Serial.println(" MHz)");

  /* Duración de un tick del timer del MCPWM a esa frecuencia APB. */
  Serial.print("Tick del timer APB   : ");
  Serial.print(1e9 / (double)apb, 4);
  Serial.println(" ns/tick");

  Serial.print("  (el codigo asumia 62.5 ns -> base 16 MHz)");
  Serial.println();
  if (apb == 80000000UL) {
    Serial.println("  >>> APB real = 80 MHz -> tick = 12.5 ns, NO 62.5 ns!");
    Serial.println("  >>> tmrRegVal calculado con 62.5 ns esta MAL escalado.");
  }

  /* --- Flash --- */
  Serial.println("--------------------------------------------------");
  Serial.print("Tamano de flash      : ");
  Serial.print(ESP.getFlashChipSize() / (1024 * 1024));
  Serial.println(" MB");
  Serial.print("Velocidad de flash   : ");
  Serial.print(ESP.getFlashChipSpeed() / 1000000);
  Serial.println(" MHz");

  /* --- SDK / versión --- */
  Serial.print("Version ESP-IDF/SDK  : ");
  Serial.println(esp_get_idf_version());

  /* --- MAC (identificador único de la placa) --- */
  uint64_t chipid = ESP.getEfuseMac();
  Serial.print("MAC / Chip ID        : ");
  for (int i = 5; i >= 0; i--) {
    uint8_t b = (chipid >> (i * 8)) & 0xFF;
    if (b < 16) Serial.print("0");
    Serial.print(b, HEX);
    if (i > 0) Serial.print(":");
  }
  Serial.println();

  /* --- Heap libre (salud del sistema) --- */
  Serial.print("Heap libre           : ");
  Serial.print(ESP.getFreeHeap());
  Serial.println(" bytes");

  Serial.println("==================================================");
  Serial.println("Escribe 'r' + Enter para repetir el reporte.");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(500);
  while (!Serial) { delay(10); }
  printReport();
}

void loop() {
  if (Serial.available()) {
    String c = Serial.readStringUntil('\n');
    c.trim();
    if (c == "r" || c == "R") printReport();
  }
}
