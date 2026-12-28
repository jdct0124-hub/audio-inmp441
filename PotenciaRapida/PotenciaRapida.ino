/*
 * ============================================================
 *  LED al ritmo del sonido - VERSIÓN OPTIMIZADA (sin serial)
 *  ESP32 + Micrófono I2S INMP441
 * ============================================================
 *
 *  Versión de máxima velocidad del medidor de potencia:
 *    - Sin Serial.print (no hay salida por el puerto)
 *    - Bloques de 256 muestras -> ~187 actualizaciones/seg
 *      del LED (el doble que la versión con plotter)
 *    - RMS en una sola pasada sobre el buffer
 *
 *  CALIBRACIÓN AUTOMÁTICA: los primeros 30 segundos tras
 *  encender, pon la canción con la que vas a usar el LED.
 *  Mientras calibra el LED parpadea lento; al terminar da 3
 *  destellos y arranca con el rango mín/máx medido de tu
 *  música. Si no detecta música usa 60-90 dB por defecto.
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
const int PIN_LED     = 2;       // LED azul integrado

// ---------------- Audio ----------------
const i2s_port_t I2S_PORT = I2S_NUM_0;
const int SAMPLE_RATE     = 48000;  // Hz
const int BLOCK_SAMPLES   = 256;    // 5.3 ms -> ~187 actualizaciones/seg

// ---------------- Calibración dB ----------------
const float FULL_SCALE = 131072.0f;  // 18 bits útiles (muestra >> 14)
const float DB_OFFSET  = 120.0f;     // dBFS -> dB SPL aprox.
const float DB_FLOOR   = 25.0f;

// ---------------- LED ----------------
const int   LED_PWM_CH   = 0;
const int   LED_PWM_FREQ = 5000;
const int   LED_PWM_BITS = 12;      // 0-4095: fades suaves en niveles bajos
const int   LED_DUTY_MAX = (1 << LED_PWM_BITS) - 1;
const float LED_GAMMA    = 2.2f;

// ---------------- Calibración automática ----------------
// Los primeros 30 s tras encender: pon la canción y el sistema
// mide el rango real de la música (percentiles 15 y 95 de un
// histograma de niveles). El LED parpadea lento mientras
// calibra y da 3 destellos rápidos al terminar.
const unsigned long CALIB_MS = 30000;
const float HIST_DB_MIN   = 25.0f;   // inicio del histograma
const float HIST_DB_STEP  = 0.5f;    // ancho de cada bin (dB)
const int   HIST_BINS     = 180;     // cubre 25 a 115 dB
const float PCT_LOW       = 0.15f;   // percentil para el mínimo
const float PCT_HIGH      = 0.95f;   // percentil para el máximo
const float RANGE_MIN_DB  = 8.0f;    // rango mínimo válido (si no, hubo silencio)
const float MAX_HEADROOM  = 1.10f;   // el máximo calibrado se amplía 10%
const float MIN_HEADROOM  = 0.85f;   // el mínimo calibrado se reduce 15%

// Valores por defecto si la calibración falla (no se puso música)
const float DB_DEFAULT_MIN = 60.0f;
const float DB_DEFAULT_MAX = 90.0f;

// Rango activo de sonido -> brillo (lo fija la calibración)
float dbLedMin = DB_DEFAULT_MIN;
float dbLedMax = DB_DEFAULT_MAX;

uint16_t histogram[HIST_BINS];
unsigned long calibSamples = 0;
bool isCalibrated = false;

// Caída del pulso. Aquí el loop corre al doble de rápido que la
// versión con plotter, así que 0.45 por ciclo equivale en tiempo
// real al 0.20 de aquella (0.45^2 = 0.20)
const float LED_DECAY    = 0.45f;

// ---------------- Buffers y estado ----------------
int32_t rawSamples[BLOCK_SAMPLES];
float ledLevel = 0;  // brillo actual (0 a 1)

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

  // Sin serial: si el driver falla, parpadeo rápido del LED como aviso
  if (i2s_driver_install(I2S_PORT, &config, 0, NULL) != ESP_OK ||
      i2s_set_pin(I2S_PORT, &pins) != ESP_OK) {
    pinMode(PIN_LED, OUTPUT);
    while (true) {
      digitalWrite(PIN_LED, !digitalRead(PIN_LED));
      delay(100);
    }
  }
}

// ============================================================
//  Lee un bloque y devuelve su nivel en dB.
//  RMS en una sola pasada: var(x) = E[x^2] - E[x]^2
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
//  Devuelve el nivel en dB que corresponde a un percentil del
//  histograma acumulado en la calibración (0.0 a 1.0)
// ============================================================
float histogramPercentile(float percentile) {
  unsigned long threshold = (unsigned long)(calibSamples * percentile);
  unsigned long accumulated = 0;
  for (int i = 0; i < HIST_BINS; i++) {
    accumulated += histogram[i];
    if (accumulated >= threshold) {
      return HIST_DB_MIN + i * HIST_DB_STEP;
    }
  }
  return HIST_DB_MIN + (HIST_BINS - 1) * HIST_DB_STEP;
}

// ============================================================
//  Fase de calibración: acumula el histograma de niveles.
//  El LED parpadea lento (1 Hz) para indicar que calibra.
// ============================================================
void calibrationStep(float db) {
  int bin = (int)((db - HIST_DB_MIN) / HIST_DB_STEP);
  bin = constrain(bin, 0, HIST_BINS - 1);
  histogram[bin]++;
  calibSamples++;

  // Parpadeo de "estoy calibrando"
  bool ledOn = (millis() / 500) % 2 == 0;
  ledcWrite(LED_PWM_CH, ledOn ? LED_DUTY_MAX / 8 : 0);
}

// ============================================================
//  Cierra la calibración: fija el rango con los percentiles y
//  avisa con 3 destellos rápidos. Si el rango medido es muy
//  chico (no hubo música), usa los valores por defecto.
// ============================================================
void finishCalibration() {
  float low  = histogramPercentile(PCT_LOW);
  float high = histogramPercentile(PCT_HIGH);

  if (calibSamples > 0 && (high - low) >= RANGE_MIN_DB) {
    dbLedMin = low * MIN_HEADROOM;   // mínimo medido - 15%
    dbLedMax = high * MAX_HEADROOM;  // máximo medido + 10%
  }
  isCalibrated = true;

  for (int i = 0; i < 3; i++) {
    ledcWrite(LED_PWM_CH, LED_DUTY_MAX);
    delay(120);
    ledcWrite(LED_PWM_CH, 0);
    delay(120);
  }
}

// ============================================================
void setup() {
  ledcSetup(LED_PWM_CH, LED_PWM_FREQ, LED_PWM_BITS);
  ledcAttachPin(PIN_LED, LED_PWM_CH);
  setupI2S();
}

void loop() {
  float db = readDb();

  // Primeros 30 segundos: modo calibración
  if (!isCalibrated) {
    if (millis() < CALIB_MS) {
      calibrationStep(db);
      return;
    }
    finishCalibration();
  }

  float target = (db - dbLedMin) / (dbLedMax - dbLedMin);
  target = constrain(target, 0.0f, 1.0f);

  if (target > ledLevel) {
    ledLevel = target;        // ataque inmediato
  } else {
    ledLevel *= LED_DECAY;    // caída rápida
  }

  int duty = (int)(powf(ledLevel, LED_GAMMA) * LED_DUTY_MAX);
  ledcWrite(LED_PWM_CH, duty);
}
