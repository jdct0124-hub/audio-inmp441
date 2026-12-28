/*
 * ============================================================
 *  LED al ritmo de la DERIVADA del sonido (detector de golpes)
 *  ESP32 + Micrófono I2S INMP441
 * ============================================================
 *
 *  A diferencia del medidor de potencia (que ilumina según el
 *  volumen), aquí el LED reacciona a la DERIVADA del nivel:
 *  qué tan rápido SUBE el sonido. Un golpe de batería dispara
 *  el LED aunque la música de fondo sea constante.
 *
 *  Cómo se calcula (detector de ataques):
 *    - promedio rápido del nivel (sigue la señal, ~50 ms)
 *    - promedio lento (línea base del volumen, ~2 s)
 *    - derivada = rápido - lento  ->  cuánto se disparó el
 *      sonido por encima de su propio fondo
 *
 *  Defensa contra ruido (doble condición para encender):
 *    1. Puerta absoluta: bajo DB_GATE nunca enciende (el piso
 *       de ruido en silencio es ~47-49 dB y fluctúa ±1.5 dB)
 *    2. Umbral de derivada: subidas menores a DELTA_ON dB se
 *       ignoran (las fluctuaciones del ruido no llegan ahí)
 *
 *  Salida para el Serial Plotter (115200 baudios):
 *      Potencia_dB:xx.x,Derivada:x.x,Brillo_LED:xx.x
 *
 *  Conexiones INMP441 -> ESP32:
 *    VDD->3.3V  GND->GND  SCK->GPIO32  WS->GPIO25
 *    SD->GPIO33  L/R->GND      LED integrado: GPIO2
 */

#include <driver/i2s.h>
#include <math.h>

// ---------------- Pines ----------------
const int PIN_I2S_SCK = 32;
const int PIN_I2S_WS  = 25;
const int PIN_I2S_SD  = 33;
const int PIN_LED     = 2;       // LED azul integrado

// ---------------- Audio ----------------
const i2s_port_t I2S_PORT = I2S_NUM_0;
const int SAMPLE_RATE     = 48000;  // Hz
const int BLOCK_SAMPLES   = 512;    // 10.7 ms -> ~90 lecturas/seg

// ---------------- Calibración dB ----------------
const float FULL_SCALE = 131072.0f;  // 18 bits útiles (muestra >> 14)
const float DB_OFFSET  = 120.0f;     // dBFS -> dB SPL aprox.
const float DB_FLOOR   = 25.0f;

// ---------------- Detector de golpes ----------------
const float ALPHA_FAST = 0.50f;  // promedio rápido (~50 ms)
const float ALPHA_SLOW = 0.02f;  // línea base lenta (~2 s)
const float DB_GATE    = 55.0f;  // bajo esto jamás enciende (ruido: ~47-49 dB)
const float DELTA_ON   = 2.5f;   // dB de subida mínima para reaccionar
const float DELTA_MAX  = 10.0f;  // dB de subida para brillo máximo

// ---------------- LED (PWM con corrección gamma) ----------------
const int   LED_PWM_CH   = 0;
const int   LED_PWM_FREQ = 5000;
const int   LED_PWM_BITS = 12;    // 0-4095: fades suaves en niveles bajos
const int   LED_DUTY_MAX = (1 << LED_PWM_BITS) - 1;
const float LED_GAMMA    = 2.2f;
const float LED_DECAY    = 0.80f; // caída del pulso (menor = más percusivo)

// ---------------- Buffers y estado ----------------
int32_t rawSamples[BLOCK_SAMPLES];
float fastDb   = DB_FLOOR;  // promedio rápido del nivel
float slowDb   = DB_FLOOR;  // línea base (volumen de fondo)
float ledLevel = 0;         // brillo actual (0 a 1)

// ============================================================
//  Configuración del periférico I2S
// ============================================================
void setupI2S() {
  i2s_config_t config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    // Con L/R a GND el driver entrega los datos en la ranura derecha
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
//  Lee un bloque de audio y devuelve su nivel en dB
// ============================================================
float readDb() {
  size_t bytesRead = 0;
  i2s_read(I2S_PORT, rawSamples, sizeof(rawSamples), &bytesRead, portMAX_DELAY);
  int count = bytesRead / sizeof(int32_t);
  if (count == 0) return DB_FLOOR;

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
  float rms = sqrtf(sumSquares / count);

  if (rms < 1.0f) return DB_FLOOR;
  float db = 20.0f * log10f(rms / FULL_SCALE) + DB_OFFSET;
  return (db < DB_FLOOR) ? DB_FLOOR : db;
}

// ============================================================
//  Actualiza el LED según la derivada del nivel de sonido
// ============================================================
void updateLed(float db) {
  // Promedios exponenciales: rápido sigue la señal, lento es la base
  fastDb += ALPHA_FAST * (db - fastDb);
  slowDb += ALPHA_SLOW * (db - slowDb);

  // Derivada: cuánto subió el sonido respecto a su propio fondo
  float delta = fastDb - slowDb;

  // Doble condición anti-ruido: nivel suficiente Y subida real
  if (fastDb > DB_GATE && delta > DELTA_ON) {
    float target = (delta - DELTA_ON) / (DELTA_MAX - DELTA_ON);
    target = constrain(target, 0.0f, 1.0f);
    if (target > ledLevel) ledLevel = target;   // ataque inmediato
  }
  ledLevel *= LED_DECAY;                        // caída del pulso

  // Corrección gamma para brillo percibido lineal
  int duty = (int)(powf(ledLevel, LED_GAMMA) * LED_DUTY_MAX);
  ledcWrite(LED_PWM_CH, duty);

  // Tres curvas para el plotter
  Serial.printf("Potencia_dB:%.1f,Derivada:%.1f,Brillo_LED:%.1f\n",
                db, delta, ledLevel * 100.0f);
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
  updateLed(readDb());
}
