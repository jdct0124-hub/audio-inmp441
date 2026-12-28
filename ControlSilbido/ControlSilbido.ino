/*
 * ============================================================
 *  Control por silbido (interruptor de nota sostenida)
 *  ESP32 + Micrófono I2S INMP441
 * ============================================================
 *
 *  Silba una nota aguda sostenida durante WHISTLE_HOLD_MS y
 *  se conmuta la salida (LED integrado GPIO 2 o relé).
 *
 *  Por qué funciona bien: un silbido es un tono casi puro
 *  entre 1000 y 3000 Hz. La voz hablada, la música y los
 *  ruidos domésticos rara vez producen un tono TAN puro y TAN
 *  agudo sostenido, así que no hay activaciones accidentales.
 *
 *  Usa el algoritmo YIN para detectar el tono y su pureza.
 *  Monitor Serie a 115200 para ver la detección.
 *
 *  Conexiones INMP441 -> ESP32:
 *    VDD->3.3V  GND->GND  SCK->GPIO32  WS->GPIO25
 *    SD->GPIO33  L/R->GND
 */

#include <driver/i2s.h>
#include <math.h>

// ---------------- Pines ----------------
const int PIN_I2S_SCK = 32;
const int PIN_I2S_WS  = 25;
const int PIN_I2S_SD  = 33;
const int PIN_SALIDA  = 2;    // LED integrado (o relé)

// ---------------- Audio ----------------
const i2s_port_t I2S_PORT = I2S_NUM_0;
const int SAMPLE_RATE     = 48000;
const int BUFFER_SAMPLES  = 512;   // 10.7 ms por análisis

// ---------------- Detección de silbido ----------------
const float WHISTLE_FREQ_MIN = 1000.0f;  // Hz
const float WHISTLE_FREQ_MAX = 3000.0f;  // Hz
const float YIN_CONFIDENCE   = 0.85f;    // pureza mínima del tono
const float RMS_MIN          = 300.0f;   // volumen mínimo del silbido
const unsigned long WHISTLE_HOLD_MS = 700;   // sostenerlo este tiempo
const unsigned long RETRIGGER_MS    = 1500;  // espera entre activaciones

// La ventana YIN usa lo que queda tras el lag máximo
const int TAU_MIN = (int)(SAMPLE_RATE / WHISTLE_FREQ_MAX);   // 16
const int TAU_MAX = (int)(SAMPLE_RATE / WHISTLE_FREQ_MIN);   // 48
const int YIN_WINDOW = BUFFER_SAMPLES - TAU_MAX;             // 464

// ---------------- Buffers y estado ----------------
int32_t rawSamples[BUFFER_SAMPLES];
float   samples[BUFFER_SAMPLES];
float   yinBuffer[TAU_MAX + 1];

unsigned long whistleStartMs = 0;   // cuándo empezó el silbido actual
unsigned long lastToggleMs = 0;
bool outputOn = false;

// ============================================================
void setupI2S() {
  i2s_config_t config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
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
  if (i2s_driver_install(I2S_PORT, &config, 0, NULL) != ESP_OK ||
      i2s_set_pin(I2S_PORT, &pins) != ESP_OK) {
    Serial.println("Error configurando I2S");
    while (true) delay(1000);
  }
}

// ============================================================
//  Captura un bloque, quita el DC y devuelve el RMS
// ============================================================
float captureAudio() {
  size_t bytesRead = 0;
  i2s_read(I2S_PORT, rawSamples, sizeof(rawSamples), &bytesRead, portMAX_DELAY);
  int count = bytesRead / sizeof(int32_t);
  if (count == 0) return 0;

  float sum = 0;
  for (int i = 0; i < count; i++) {
    samples[i] = (float)(rawSamples[i] >> 14);
    sum += samples[i];
  }
  float mean = sum / count;

  float sumSquares = 0;
  for (int i = 0; i < count; i++) {
    samples[i] -= mean;
    sumSquares += samples[i] * samples[i];
  }
  return sqrtf(sumSquares / count);
}

// ============================================================
//  YIN acotado al rango del silbido. Devuelve la frecuencia
//  y deja la pureza del tono en *confidence*.
// ============================================================
float detectPitch(float* confidence) {
  for (int tau = TAU_MIN; tau <= TAU_MAX; tau++) {
    float diff = 0;
    for (int i = 0; i < YIN_WINDOW; i++) {
      float d = samples[i] - samples[i + tau];
      diff += d * d;
    }
    yinBuffer[tau] = diff;
  }

  float runningSum = 0;
  int bestTau = TAU_MIN;
  float bestValue = 1e30f;
  for (int tau = TAU_MIN; tau <= TAU_MAX; tau++) {
    runningSum += yinBuffer[tau];
    float cmnd = (runningSum > 0)
                   ? yinBuffer[tau] * (tau - TAU_MIN + 1) / runningSum
                   : 1.0f;
    if (cmnd < bestValue) {
      bestValue = cmnd;
      bestTau = tau;
    }
  }

  *confidence = 1.0f - constrain(bestValue, 0.0f, 1.0f);
  return (float)SAMPLE_RATE / bestTau;
}

// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(PIN_SALIDA, OUTPUT);
  digitalWrite(PIN_SALIDA, LOW);
  setupI2S();
  Serial.println("\n=== Control por silbido listo ===");
  Serial.printf("Silba una nota (%.0f-%.0f Hz) durante %.1f segundos\n",
                WHISTLE_FREQ_MIN, WHISTLE_FREQ_MAX, WHISTLE_HOLD_MS / 1000.0f);
}

void loop() {
  float rms = captureAudio();

  bool isWhistle = false;
  if (rms >= RMS_MIN) {
    float confidence;
    float freq = detectPitch(&confidence);
    isWhistle = (confidence >= YIN_CONFIDENCE) &&
                (freq >= WHISTLE_FREQ_MIN) && (freq <= WHISTLE_FREQ_MAX);
  }

  unsigned long now = millis();

  if (!isWhistle) {
    whistleStartMs = 0;   // se cortó el silbido: reiniciar el conteo
    return;
  }

  if (whistleStartMs == 0) {
    whistleStartMs = now;  // empieza un silbido nuevo
    return;
  }

  // Silbido sostenido el tiempo suficiente (y fuera del periodo muerto)
  if (now - whistleStartMs >= WHISTLE_HOLD_MS &&
      now - lastToggleMs >= RETRIGGER_MS) {
    outputOn = !outputOn;
    digitalWrite(PIN_SALIDA, outputOn ? HIGH : LOW);
    Serial.printf("SILBIDO RECONOCIDO! Salida: %s\n",
                  outputOn ? "ENCENDIDA" : "APAGADA");
    lastToggleMs = now;
    whistleStartMs = 0;
  }
}
