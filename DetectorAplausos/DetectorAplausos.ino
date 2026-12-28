/*
 * ============================================================
 *  Detector de aplausos (interruptor por doble aplauso)
 *  ESP32 + Micrófono I2S INMP441
 * ============================================================
 *
 *  Dos aplausos seguidos (entre 0.15 y 0.8 s de separación)
 *  encienden/apagan el LED integrado (GPIO 2). Ese mismo pin
 *  puede controlar un módulo relé para encender luces reales.
 *
 *  Un aplauso se distingue del habla/música porque es un pico
 *  MUY rápido: el nivel sube más de CLAP_DELTA dB por encima
 *  del fondo en un solo bloque de 10 ms y cae enseguida.
 *
 *  Monitor Serie a 115200 para ver la detección en vivo.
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
const int BLOCK_SAMPLES   = 512;   // 10.7 ms por bloque

// ---------------- Calibración dB ----------------
const float FULL_SCALE = 131072.0f;
const float DB_OFFSET  = 120.0f;
const float DB_FLOOR   = 25.0f;

// ---------------- Detector de aplauso ----------------
const float ALPHA_SLOW     = 0.02f;   // línea base del ruido de fondo
const float CLAP_DELTA     = 15.0f;   // dB sobre el fondo para ser aplauso
const float CLAP_MIN_DB    = 60.0f;   // nivel mínimo absoluto del aplauso
const unsigned long CLAP_GAP_MIN = 150;   // ms mínimos entre 2 aplausos
const unsigned long CLAP_GAP_MAX = 800;   // ms máximos entre 2 aplausos
const unsigned long CLAP_DEBOUNCE = 120;  // ms para no contar doble el mismo

// ---------------- Estado ----------------
int32_t rawSamples[BLOCK_SAMPLES];
float slowDb = DB_FLOOR;
unsigned long lastClapMs = 0;
bool outputOn = false;
bool inClap = false;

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
float readDb() {
  size_t bytesRead = 0;
  i2s_read(I2S_PORT, rawSamples, sizeof(rawSamples), &bytesRead, portMAX_DELAY);
  int count = bytesRead / sizeof(int32_t);
  if (count == 0) return DB_FLOOR;

  float sum = 0, sumSquares = 0;
  for (int i = 0; i < count; i++) {
    float s = (float)(rawSamples[i] >> 14);
    sum += s;
    sumSquares += s * s;
  }
  float mean = sum / count;
  float variance = sumSquares / count - mean * mean;
  if (variance < 1.0f) return DB_FLOOR;

  float db = 10.0f * log10f(variance / (FULL_SCALE * FULL_SCALE)) + DB_OFFSET;
  return (db < DB_FLOOR) ? DB_FLOOR : db;
}

// ============================================================
//  Procesa un posible aplauso; devuelve true en el flanco de
//  subida (inicio del pico)
// ============================================================
bool detectClap(float db) {
  bool isSpike = (db > CLAP_MIN_DB) && (db - slowDb > CLAP_DELTA);

  // Solo actualizar el fondo cuando NO hay pico (para que el
  // propio aplauso no infle la línea base)
  if (!isSpike) {
    slowDb += ALPHA_SLOW * (db - slowDb);
  }

  bool newClap = isSpike && !inClap &&
                 (millis() - lastClapMs > CLAP_DEBOUNCE);
  inClap = isSpike;
  return newClap;
}

// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(PIN_SALIDA, OUTPUT);
  digitalWrite(PIN_SALIDA, LOW);
  setupI2S();
  Serial.println("\n=== Detector de doble aplauso listo ===");
  Serial.println("Da 2 aplausos seguidos para conmutar la salida");
}

void loop() {
  float db = readDb();

  if (detectClap(db)) {
    unsigned long now = millis();
    unsigned long gap = now - lastClapMs;

    if (gap >= CLAP_GAP_MIN && gap <= CLAP_GAP_MAX) {
      // Segundo aplauso dentro de la ventana: conmutar
      outputOn = !outputOn;
      digitalWrite(PIN_SALIDA, outputOn ? HIGH : LOW);
      Serial.printf("DOBLE APLAUSO! Salida: %s\n",
                    outputOn ? "ENCENDIDA" : "APAGADA");
      lastClapMs = 0;  // reiniciar la secuencia
    } else {
      Serial.printf("Aplauso detectado (%.1f dB, fondo %.1f dB)\n",
                    db, slowDb);
      lastClapMs = now;
    }
  }
}
