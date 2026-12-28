/*
 * ============================================================
 *  Medidor de potencia de sonido (sonómetro)
 *  ESP32 + Micrófono I2S INMP441
 * ============================================================
 *
 *  Mide el nivel del sonido ~90 veces por segundo y lo envía
 *  en formato para el Serial Plotter (115200 baudios):
 *
 *      Potencia_dB:65.3
 *
 *  El valor es una estimación del nivel en dB SPL (presión
 *  sonora): ~35-40 dB en silencio, ~60-70 dB conversación,
 *  ~85-95 dB música fuerte.
 *
 *  Conexiones INMP441 -> ESP32:
 *  ------------------------------
 *    VDD  -> 3.3V   (¡NUNCA 5V!)
 *    GND  -> GND
 *    SCK  -> GPIO 32
 *    WS   -> GPIO 25
 *    SD   -> GPIO 33
 *    L/R  -> GND
 */

#include <driver/i2s.h>
#include <math.h>

// ---------------- Pines I2S ----------------
const int PIN_I2S_SCK = 32;
const int PIN_I2S_WS  = 25;
const int PIN_I2S_SD  = 33;

// ---------------- LED (brilla al ritmo del sonido) ----------------
const int PIN_LED        = 2;      // LED azul integrado de la placa
const int LED_PWM_CH     = 0;      // canal PWM (LEDC)
const int LED_PWM_FREQ   = 5000;   // Hz
// 12 bits (0-4095) en vez de 8: con corrección gamma los niveles
// bajos se comprimen mucho y con 0-255 el fade tenue se ve a saltos
const int LED_PWM_BITS   = 12;
const int LED_DUTY_MAX   = (1 << LED_PWM_BITS) - 1;

// Corrección gamma: el ojo percibe el brillo de forma no lineal;
// con 2.2 (estándar) el fade se ve visualmente uniforme
const float LED_GAMMA    = 2.2f;

// Rango de sonido que mapea el brillo: por debajo apagado,
// por encima brillo máximo. El piso de ruido en silencio es
// ~42 dB, por eso el mínimo va en 50 (LED apagado en silencio)
// Ajustado a la medición real: la música del usuario se mueve
// entre ~73 y ~95 dB, así el LED usa todo su rango de brillo
const float DB_LED_MIN   = 60.0f;
const float DB_LED_MAX   = 90.0f;
const float LED_DECAY    = 0.20f;  // caída del brillo (menor = más rápida)

// ---------------- Parámetros de audio ----------------
const i2s_port_t I2S_PORT = I2S_NUM_0;
const int SAMPLE_RATE     = 48000;  // Hz
const int BLOCK_SAMPLES   = 512;    // 10.7 ms por bloque -> ~90 lecturas/seg

// ---------------- Calibración ----------------
// El INMP441 produce -26 dBFS a 94 dB SPL. Con 18 bits útiles
// (muestra >> 14), la escala completa es 2^17 = 131072.
const float FULL_SCALE   = 131072.0f;
const float DB_OFFSET    = 120.0f;   // dBFS -> dB SPL aprox. (94 + 26)
const float DB_FLOOR     = 25.0f;    // piso: ruido propio del micrófono

// ---------------- Buffers ----------------
int32_t rawSamples[BLOCK_SAMPLES];

// ============================================================
//  Configuración del periférico I2S
// ============================================================
void setupI2S() {
  i2s_config_t config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    // Con L/R a GND el driver del ESP32 entrega los datos en la
    // ranura del canal derecho (peculiaridad conocida del driver)
    .channel_format = I2S_CHANNEL_FMT_ONLY_RIGHT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 8,
    .dma_buf_len = 256,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };

  i2s_pin_config_t pins = {
    .bck_io_num = PIN_I2S_SCK,
    .ws_io_num = PIN_I2S_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = PIN_I2S_SD
  };

  esp_err_t err = i2s_driver_install(I2S_PORT, &config, 0, NULL);
  if (err != ESP_OK) {
    Serial.printf("Error instalando driver I2S: %d\n", err);
    while (true) delay(1000);
  }

  err = i2s_set_pin(I2S_PORT, &pins);
  if (err != ESP_OK) {
    Serial.printf("Error configurando pines I2S: %d\n", err);
    while (true) delay(1000);
  }
}

// ============================================================
//  Lee un bloque de audio y devuelve su nivel RMS
//  (acumuladores float: la FPU del ESP32 no acelera double)
// ============================================================
float readRms() {
  size_t bytesRead = 0;
  i2s_read(I2S_PORT, rawSamples, sizeof(rawSamples), &bytesRead, portMAX_DELAY);
  int count = bytesRead / sizeof(int32_t);
  if (count == 0) return 0;

  // El INMP441 entrega 24 bits útiles en la parte alta de los 32 bits
  float sum = 0;
  for (int i = 0; i < count; i++) {
    sum += (float)(rawSamples[i] >> 14);
  }
  float mean = sum / count;

  float sumSquares = 0;
  for (int i = 0; i < count; i++) {
    float s = (float)(rawSamples[i] >> 14) - mean;
    sumSquares += s * s;
  }

  return sqrtf(sumSquares / count);
}

// ============================================================
//  Actualiza el brillo del LED según el nivel de sonido.
//  Ataque instantáneo (los golpes encienden de inmediato) y
//  caída suave (efecto de "pulso" al ritmo de la música).
// ============================================================
float ledLevel = 0;  // nivel actual del LED (0 a 1)

void updateLed(float db) {
  // Mapear dB al rango 0-1
  float target = (db - DB_LED_MIN) / (DB_LED_MAX - DB_LED_MIN);
  target = constrain(target, 0.0f, 1.0f);

  if (target > ledLevel) {
    ledLevel = target;              // ataque inmediato
  } else {
    ledLevel *= LED_DECAY;          // caída suave
  }

  // Corrección gamma para que el brillo percibido sea lineal
  int duty = (int)(powf(ledLevel, LED_GAMMA) * LED_DUTY_MAX);
  ledcWrite(LED_PWM_CH, duty);
}

// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  ledcSetup(LED_PWM_CH, LED_PWM_FREQ, LED_PWM_BITS);
  ledcAttachPin(PIN_LED, LED_PWM_CH);

  setupI2S();
}

void loop() {
  float rms = readRms();

  // Convertir RMS a decibelios (estimación de dB SPL)
  float db = DB_FLOOR;
  if (rms > 1.0f) {
    db = 20.0f * log10f(rms / FULL_SCALE) + DB_OFFSET;
    if (db < DB_FLOOR) db = DB_FLOOR;
  }

  updateLed(db);

  // Dos curvas para el plotter: potencia y brillo del LED (0-100)
  Serial.printf("Potencia_dB:%.1f,Brillo_LED:%.1f\n", db, ledLevel * 100.0f);
}
