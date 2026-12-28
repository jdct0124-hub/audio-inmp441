/*
 * ============================================================
 *  Afinador de guitarra / Detector de frecuencia
 *  ESP32 + Micrófono I2S INMP441
 * ============================================================
 *
 *  Detecta la frecuencia fundamental del sonido (125-5000 Hz)
 *  con el algoritmo YIN (autocorrelación mejorada) y la envía
 *  ~90 veces por segundo en formato para el Serial Plotter
 *  (115200 baudios): "Frecuencia_Hz:1234.56"
 *
 *  Conexiones INMP441 -> ESP32:
 *  ------------------------------
 *    VDD  -> 3.3V   (¡NUNCA 5V!)
 *    GND  -> GND
 *    SCK  -> GPIO 32
 *    WS   -> GPIO 25
 *    SD   -> GPIO 33
 *    L/R  -> GND    (canal izquierdo)
 *
 *  Abre el Monitor Serie a 115200 y toca una cuerda.
 */

#include <driver/i2s.h>
#include <math.h>

// ---------------- Pines I2S ----------------
const int PIN_I2S_SCK = 32;  // Reloj de bits (BCLK)
const int PIN_I2S_WS  = 25;  // Selector de palabra (LRCLK)
const int PIN_I2S_SD  = 33;  // Datos del micrófono

// ---------------- Parámetros de audio ----------------
const i2s_port_t I2S_PORT   = I2S_NUM_0;
const int  SAMPLE_RATE      = 48000;  // Hz (alto para medir agudos con precisión)
const int  BUFFER_SAMPLES   = 1024;   // ventana de análisis (21 ms de audio)
const int  HOP_SAMPLES      = 512;    // muestras nuevas por lectura -> ~90 lecturas/seg

// Rango de frecuencias a detectar
const float FREQ_MIN = 125.0;   // Hz (más bajo = análisis más lento)
const float FREQ_MAX = 5000.0;  // Hz

// La ventana YIN usa todo el buffer que queda tras el lag máximo
const int TAU_MAX_SAMPLES = (int)(SAMPLE_RATE / FREQ_MIN);          // 384
const int YIN_WINDOW      = BUFFER_SAMPLES - TAU_MAX_SAMPLES;       // 640

// Umbrales de detección
const float YIN_THRESHOLD   = 0.15;    // Confianza del YIN (menor = más estricto)
const float RMS_MIN         = 100.0;   // Nivel mínimo para considerar que hay sonido
const float A4_REFERENCE    = 440.0;   // Afinación de referencia (La 440)

// ---------------- Buffers ----------------
int32_t rawSamples[HOP_SAMPLES];      // Muestras crudas de 32 bits del I2S
float   ring[BUFFER_SAMPLES];         // Ventana deslizante de audio convertido
float   samples[BUFFER_SAMPLES];      // Copia de trabajo sin componente DC
float   yinBuffer[BUFFER_SAMPLES / 2];

const char* NOTE_NAMES[12] = {
  "DO", "DO#", "RE", "RE#", "MI", "FA",
  "FA#", "SOL", "SOL#", "LA", "LA#", "SI"
};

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
//  Captura audio con ventana deslizante: desplaza la mitad
//  vieja del buffer y lee solo HOP_SAMPLES muestras nuevas.
//  Deja en *samples* la ventana completa sin DC y devuelve
//  su nivel RMS.
// ============================================================
float captureAudio() {
  // Desplazar lo viejo y leer el bloque nuevo al final
  memmove(ring, ring + HOP_SAMPLES,
          (BUFFER_SAMPLES - HOP_SAMPLES) * sizeof(float));

  size_t bytesRead = 0;
  i2s_read(I2S_PORT, rawSamples, sizeof(rawSamples), &bytesRead, portMAX_DELAY);
  int count = bytesRead / sizeof(int32_t);

  // El INMP441 entrega 24 bits útiles en la parte alta de los 32 bits
  for (int i = 0; i < count; i++) {
    ring[BUFFER_SAMPLES - HOP_SAMPLES + i] = (float)(rawSamples[i] >> 14);
  }

  // Quitar el offset DC (promedio) sobre la ventana completa.
  // Acumuladores float: el ESP32 emula los double por software
  // y volvería el análisis ~3 veces más lento.
  float sum = 0;
  for (int i = 0; i < BUFFER_SAMPLES; i++) {
    sum += ring[i];
  }
  float mean = sum / BUFFER_SAMPLES;

  float sumSquares = 0;
  for (int i = 0; i < BUFFER_SAMPLES; i++) {
    samples[i] = ring[i] - mean;
    sumSquares += samples[i] * samples[i];
  }

  return sqrtf(sumSquares / BUFFER_SAMPLES);
}

// ============================================================
//  Algoritmo YIN: devuelve la frecuencia fundamental en Hz
//  (siempre entrega la mejor candidata encontrada).
//  En *confidence* deja qué tan claro es el tono (0 a 1,
//  cerca de 1 = tono muy definido).
// ============================================================
float detectPitch(float* confidence) {
  int tauMin = (int)(SAMPLE_RATE / FREQ_MAX);  // lag mínimo
  int tauMax = (int)(SAMPLE_RATE / FREQ_MIN);  // lag máximo

  // Paso 1: función de diferencia (float: la FPU del ESP32
  // solo acelera precisión simple)
  for (int tau = tauMin; tau <= tauMax; tau++) {
    float diff = 0;
    for (int i = 0; i < YIN_WINDOW; i++) {
      float d = samples[i] - samples[i + tau];
      diff += d * d;
    }
    yinBuffer[tau] = diff;
  }

  // Paso 2: normalización acumulada (CMND)
  float runningSum = 0;
  for (int tau = tauMin; tau <= tauMax; tau++) {
    runningSum += yinBuffer[tau];
    yinBuffer[tau] = (runningSum > 0)
                       ? yinBuffer[tau] * (tau - tauMin + 1) / (float)runningSum
                       : 1.0f;
  }

  // Paso 3: buscar el primer mínimo por debajo del umbral;
  // si ninguno lo cumple, usar el mínimo global como candidato
  int tauEstimate = -1;
  for (int tau = tauMin + 1; tau < tauMax; tau++) {
    if (yinBuffer[tau] < YIN_THRESHOLD) {
      // Avanzar hasta el mínimo local
      while (tau + 1 < tauMax && yinBuffer[tau + 1] < yinBuffer[tau]) {
        tau++;
      }
      tauEstimate = tau;
      break;
    }
  }
  if (tauEstimate < 0) {
    float minValue = 1e9;
    for (int tau = tauMin + 1; tau < tauMax; tau++) {
      if (yinBuffer[tau] < minValue) {
        minValue = yinBuffer[tau];
        tauEstimate = tau;
      }
    }
  }

  // Confianza: 1 = mínimo perfecto (tono puro), 0 = sin periodicidad
  *confidence = 1.0f - constrain(yinBuffer[tauEstimate], 0.0f, 1.0f);

  // Paso 4: interpolación parabólica para afinar el resultado
  float betterTau = tauEstimate;
  if (tauEstimate > tauMin && tauEstimate < tauMax) {
    float s0 = yinBuffer[tauEstimate - 1];
    float s1 = yinBuffer[tauEstimate];
    float s2 = yinBuffer[tauEstimate + 1];
    float denom = 2.0f * (2.0f * s1 - s2 - s0);
    if (fabsf(denom) > 1e-9) {
      betterTau += (s2 - s0) / denom;
    }
  }

  return SAMPLE_RATE / betterTau;
}

// ============================================================
//  Convierte frecuencia a nota musical y desviación en cents
// ============================================================
void frequencyToNote(float freq, const char** noteName, int* octave, float* cents) {
  // Número de semitonos respecto a LA4 (nota MIDI 69)
  float midiFloat = 69.0f + 12.0f * log2f(freq / A4_REFERENCE);
  int midiNote = (int)roundf(midiFloat);

  *cents = (midiFloat - midiNote) * 100.0f;
  *noteName = NOTE_NAMES[((midiNote % 12) + 12) % 12];
  *octave = (midiNote / 12) - 1;
}

// ============================================================
//  Dibuja el indicador visual de afinación en el Monitor Serie
//  Ejemplo:  [----------|-----▲----]  +23 cents
// ============================================================
void printTuningBar(float cents) {
  const int HALF_WIDTH = 10;               // caracteres a cada lado del centro
  const float CENTS_PER_CHAR = 50.0f / HALF_WIDTH;

  int pos = (int)roundf(cents / CENTS_PER_CHAR);
  pos = constrain(pos, -HALF_WIDTH, HALF_WIDTH);

  Serial.print("[");
  for (int i = -HALF_WIDTH; i <= HALF_WIDTH; i++) {
    if (i == pos)      Serial.print("O");   // posición actual
    else if (i == 0)   Serial.print("|");   // centro = afinado
    else               Serial.print("-");
  }
  Serial.print("]");
}

// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.println();
  Serial.println("=============================================");
  Serial.println("  AFINADOR - ESP32 + INMP441");
  Serial.println("  Toca una cuerda cerca del microfono...");
  Serial.println("=============================================");

  setupI2S();
}

void loop() {
  float rms = captureAudio();

  // Salida para el Serial Plotter: un solo valor por línea.
  // Sin sonido o sin tono confiable se envía 0 para que la
  // gráfica no se congele ni salte a valores basura.
  float freq = 0;

  if (rms >= RMS_MIN) {
    float confidence;
    float detected = detectPitch(&confidence);
    if (confidence > 0.60f) {
      freq = detected;
    }
  }

  Serial.printf("Frecuencia_Hz:%.2f\n", freq);
}
