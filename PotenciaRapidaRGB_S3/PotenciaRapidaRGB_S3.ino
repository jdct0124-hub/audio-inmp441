/*
 * ============================================================
 *  LED RGB por FRECUENCIA REAL (FFT) - multi-modo, doble núcleo
 *  ESP32-S3 (RGB WS2812 integrado) + Micrófono I2S INMP441
 * ============================================================
 *
 *  Port de PotenciaRapidaRGB_FFT.ino al ESP32-S3 Dev Module:
 *    - El LED es el WS2812 que trae la placa (GPIO48), se escribe
 *      con neopixelWrite() del core esp32 3.x. No hay PWM ni ánodo
 *      común, y las ecuaciones medidas con LDR eran de OTRO LED,
 *      así que aquí no aplican: se reemplazan por gamma perceptual.
 *    - Botón de modo: el pulsador BOOT de la placa (GPIO0), no hace
 *      falta cablear nada. Se puede usar otro pin cambiando
 *      PIN_BUTTON (a GND, INPUT_PULLUP).
 *    - Micrófono en GPIO4/5/6 (ver conexiones abajo).
 *
 *  DOS NÚCLEOS: el Núcleo 0 corre una tarea que solo captura audio
 *  y calcula el espectro (FFT de 1024 muestras, ~21 ms por bloque).
 *  El Núcleo 1 (loop) lee el botón, anima los modos y escribe el
 *  LED. Se pasan energía y centroide por una sección crítica corta
 *  con un contador de secuencia, para que AGC y suavizado de matiz
 *  se apliquen UNA vez por bloque nuevo.
 *
 *  BOTÓN cicla por interrupción entre 7 modos. Cada toque da tantos
 *  destellos blancos como el número de modo:
 *
 *    1) Lineal: matiz por centroide FFT + brillo por AGC, el brillo
 *       va directo al LED sin corrección (se ve "saturado", casi
 *       siempre encendido).
 *    2) Gamma: igual matiz/brillo, pero con gamma perceptual 2.2
 *       (el ojo distingue mucho más cerca de oscuro que de máximo).
 *    3) Rojo puro: brillo pulsa con la potencia del sonido.
 *    4) Verde puro: ídem.
 *    5) Azul puro: ídem.
 *    6) Barrido bailador: el matiz gira por el arcoíris a velocidad
 *       que depende del volumen, brillo por potencia.
 *    7) Ciclo R->G->B rítmico: cambia de color cada
 *       RGB_CYCLE_PHASE_MS, brillo pulsando dentro de cada color.
 *
 *  Conexiones INMP441 -> ESP32-S3:
 *    VDD->3V3  GND->GND  SD->GPIO4  L/R->GND  SCK->GPIO5  WS->GPIO6
 *
 *  LED RGB: integrado en la placa (GPIO48). Si tu placa lo trae en
 *  GPIO38, cambia PIN_RGB.
 *
 *  Botón: BOOT de la placa (GPIO0).
 *
 *  Librería: arduinoFFT (v2.x). Core esp32 3.x.
 *  Subir: esp32:esp32:esp32s3 (ESP32S3 Dev Module).
 */

#include <driver/i2s.h>
#include <arduinoFFT.h>
#include <math.h>

// ---------------- Pines micrófono ----------------
const int PIN_I2S_SCK = 5;
const int PIN_I2S_WS  = 6;
const int PIN_I2S_SD  = 4;

// ---------------- LED RGB integrado (WS2812) ----------------
const int PIN_RGB = 48;                 // 48 en la mayoría de S3 DevKitC; 38 en algunas
const unsigned long LED_WRITE_INTERVAL_MS = 4;  // ~250 Hz de refresco al WS2812

// ---------------- Botón de modo ----------------
const int PIN_BUTTON = 0;   // BOOT de la placa, a GND, INPUT_PULLUP
const unsigned long BUTTON_DEBOUNCE_MS = 250;

// ---------------- Audio / FFT ----------------
const i2s_port_t I2S_PORT = I2S_NUM_0;
const int   SAMPLE_RATE   = 48000;
const int   FFT_SIZE      = 1024;        // 46.9 Hz por bin, ~21 ms/bloque
const float FREQ_MIN      = 60.0f;
const float FREQ_MAX      = 12000.0f;

// ---------------- Ganancia automática (AGC) ----------------
const float AGC_DECAY      = 0.995f;
const float AGC_MINIMUM    = 1000.0f;
const float BRIGHT_DECAY   = 0.80f;
const float HUE_SMOOTHING  = 0.25f;

// ---------------- Color (modos 1 y 2: matiz por centroide FFT) ----------------
const float HUE_SPAN = 280.0f;  // 0=rojo(grave) .. 280=violeta(agudo)

// Gamma PERCEPTUAL (del ojo). El WS2812 responde casi lineal en luz
// con el valor 0-255, así que esta es la única corrección necesaria.
const float PERCEPTUAL_GAMMA = 2.2f;

// Auto-rango del matiz (ver PotenciaRapidaRGB_FFT.ino)
const float HUE_TRACK_STEP = 0.004f;
const float HUE_MIN_SPAN   = 1.0f;
const float HUE_SPREAD_CURVE = 0.6f;

// ---------------- Modos 3-5: rojo / verde / azul puro ----------------
const float HUE_ROJO_PURO  = 0.0f;
const float HUE_VERDE_PURO = 120.0f;
const float HUE_AZUL_PURO  = 240.0f;

// ---------------- Modo 6: barrido bailador ----------------
const float SWEEP_DEG_PER_SEC_MAX = 180.0f;

// ---------------- Modo 7: ciclo R->G->B rítmico ----------------
const unsigned long RGB_CYCLE_PHASE_MS = 300;

// ---------------- Modos ----------------
enum Mode {
  MODE_LINEAL = 0,
  MODE_GAMMA,
  MODE_ROJO,
  MODE_VERDE,
  MODE_AZUL,
  MODE_BARRIDO,
  MODE_RGB_CICLO,
  MODE_COUNT
};

volatile int  currentMode     = MODE_LINEAL;
volatile bool modeJustChanged = true;   // también destella una vez al boot
volatile unsigned long lastButtonMs = 0;

// ---------------- Buffers (solo Núcleo 0) ----------------
int32_t rawSamples[FFT_SIZE];
float vReal[FFT_SIZE];
float vImag[FFT_SIZE];
ArduinoFFT<float> FFT(vReal, vImag, FFT_SIZE, (float)SAMPLE_RATE);

// ---------------- Traspaso entre núcleos ----------------
portMUX_TYPE audioMux = portMUX_INITIALIZER_UNLOCKED;
volatile float    sharedEnergy     = 0.0f;
volatile float    sharedCentroidHz = -1.0f;
volatile uint32_t audioSeq         = 0;

// ---------------- Estado del brillo/matiz (Núcleo 1) ----------------
float agcReference    = AGC_MINIMUM;
float brightnessLevel = 0.0f;
float hueSmoothed     = 0.0f;
bool  hueRangeInit    = false;
float hueLogLo = 0.0f;
float hueLogHi = 0.0f;
float sweepHueDeg     = 0.0f;

// ============================================================
//  ISR del botón: solo cambia banderas.
// ============================================================
void IRAM_ATTR onButtonPress() {
  unsigned long now = millis();
  if (now - lastButtonMs > BUTTON_DEBOUNCE_MS) {
    currentMode = (currentMode + 1) % MODE_COUNT;
    modeJustChanged = true;
    lastButtonMs = now;
  }
}

// ============================================================
//  Escribe el WS2812 con valores 0-255.
// ============================================================
void writeLed(uint8_t r, uint8_t g, uint8_t b) {
  neopixelWrite(PIN_RGB, r, g, b);
}

// ============================================================
void setupI2S() {
  i2s_config_t config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,   // L/R a GND = canal izquierdo
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 8,
    .dma_buf_len = 256,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };
  i2s_pin_config_t pins = {
    .mck_io_num = I2S_PIN_NO_CHANGE,
    .bck_io_num = PIN_I2S_SCK,
    .ws_io_num = PIN_I2S_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = PIN_I2S_SD
  };
  // Si el driver falla, parpadeo rápido en rojo como aviso
  if (i2s_driver_install(I2S_PORT, &config, 0, NULL) != ESP_OK ||
      i2s_set_pin(I2S_PORT, &pins) != ESP_OK) {
    while (true) {
      writeLed(255, 0, 0); delay(100);
      writeLed(0, 0, 0);   delay(100);
    }
  }
  i2s_zero_dma_buffer(I2S_PORT);
}

// ============================================================
//  Captura un bloque y calcula su espectro.
// ============================================================
void computeSpectrum() {
  size_t bytesRead = 0;
  i2s_read(I2S_PORT, rawSamples, sizeof(rawSamples), &bytesRead, portMAX_DELAY);
  int count = bytesRead / sizeof(int32_t);

  float sum = 0;
  for (int i = 0; i < count; i++) {
    vReal[i] = (float)(rawSamples[i] >> 14);
    sum += vReal[i];
  }
  float mean = sum / count;
  for (int i = 0; i < count; i++) {
    vReal[i] -= mean;
    vImag[i] = 0;
  }

  FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
  FFT.compute(FFTDirection::Forward);
  FFT.complexToMagnitude();
}

// ============================================================
//  Energía total (brillo/AGC) y centroide espectral (matiz).
// ============================================================
void analyzeSpectrum(float &energy, float &centroidHz) {
  int binMin = constrain((int)(FREQ_MIN * FFT_SIZE / SAMPLE_RATE), 1, FFT_SIZE / 2 - 1);
  int binMax = constrain((int)(FREQ_MAX * FFT_SIZE / SAMPLE_RATE), binMin + 1, FFT_SIZE / 2 - 1);

  float sumMag = 0;
  float sumFreqMag = 0;
  for (int i = binMin; i <= binMax; i++) {
    float freq = (float)i * SAMPLE_RATE / FFT_SIZE;
    sumMag += vReal[i];
    sumFreqMag += freq * vReal[i];
  }

  energy = sumMag / (binMax - binMin + 1);
  centroidHz = (sumMag > 1.0f) ? (sumFreqMag / sumMag) : -1.0f;
}

// ============================================================
//  Tarea del Núcleo 0: captura + análisis, publica el resultado.
// ============================================================
void audioTask(void *param) {
  for (;;) {
    computeSpectrum();
    float energy, centroidHz;
    analyzeSpectrum(energy, centroidHz);

    portENTER_CRITICAL(&audioMux);
    sharedEnergy = energy;
    sharedCentroidHz = centroidHz;
    audioSeq++;
    portEXIT_CRITICAL(&audioMux);
  }
}

// ============================================================
//  HSV (h en grados 0-360, s y v en 0-1) -> RGB en 0-1
// ============================================================
void hsvToRgb(float h, float s, float v, float &r, float &g, float &b) {
  float c = v * s;
  float x = c * (1.0f - fabsf(fmodf(h / 60.0f, 2.0f) - 1.0f));
  float m = v - c;
  if      (h < 60)  { r = c; g = x; b = 0; }
  else if (h < 120) { r = x; g = c; b = 0; }
  else if (h < 180) { r = 0; g = c; b = x; }
  else if (h < 240) { r = 0; g = x; b = c; }
  else if (h < 300) { r = x; g = 0; b = c; }
  else              { r = c; g = 0; b = x; }
  r += m; g += m; b += m;
}

// ============================================================
//  r,g,b en 0-1 -> WS2812, con o sin gamma perceptual.
// ============================================================
uint8_t to8bit(float v, bool useGamma) {
  v = constrain(v, 0.0f, 1.0f);
  if (useGamma) v = powf(v, PERCEPTUAL_GAMMA);
  return (uint8_t)lroundf(v * 255.0f);
}

void writeRgb(float r, float g, float b, bool useGamma) {
  writeLed(to8bit(r, useGamma), to8bit(g, useGamma), to8bit(b, useGamma));
}

// ============================================================
//  Destellos blancos = número de modo (1-7).
// ============================================================
void flashModeIndicator(int modeNumber) {
  for (int i = 0; i < modeNumber; i++) {
    writeLed(255, 255, 255);
    delay(90);
    writeLed(0, 0, 0);
    delay(140);
  }
}

// ============================================================
void setup() {
  writeLed(0, 0, 0);

  pinMode(PIN_BUTTON, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_BUTTON), onButtonPress, FALLING);

  setupI2S();

  // Núcleo 0: solo audio/FFT. Núcleo 1 (loop) queda para botón + LED.
  xTaskCreatePinnedToCore(audioTask, "audioTask", 8192, NULL, 1, NULL, 0);
}

void loop() {
  static uint32_t lastSeq = 0;
  static unsigned long lastAnimMs = millis();
  static unsigned long lastLedMs  = 0;

  uint32_t seq;
  float energy, centroidHz;
  portENTER_CRITICAL(&audioMux);
  seq = audioSeq;
  energy = sharedEnergy;
  centroidHz = sharedCentroidHz;
  portEXIT_CRITICAL(&audioMux);

  // AGC + matiz por centroide: solo con bloque de audio nuevo.
  if (seq != lastSeq) {
    lastSeq = seq;

    agcReference *= AGC_DECAY;
    if (energy > agcReference) agcReference = energy;
    if (agcReference < AGC_MINIMUM) agcReference = AGC_MINIMUM;

    float brightTarget = constrain(energy / agcReference, 0.0f, 1.0f);
    if (brightTarget > brightnessLevel) {
      brightnessLevel = brightTarget;       // ataque inmediato
    } else {
      brightnessLevel *= BRIGHT_DECAY;      // caída suave
    }

    if (centroidHz > 0) {
      float logC = log2f(constrain(centroidHz, FREQ_MIN, FREQ_MAX));
      float logMinBound = log2f(FREQ_MIN);
      float logMaxBound = log2f(FREQ_MAX);

      if (!hueRangeInit) {
        hueLogLo = logC;
        hueLogHi = logC;
        hueRangeInit = true;
      }
      if (logC < hueLogLo) hueLogLo = logC; else hueLogLo += HUE_TRACK_STEP;
      if (logC > hueLogHi) hueLogHi = logC; else hueLogHi -= HUE_TRACK_STEP;
      hueLogLo = constrain(hueLogLo, logMinBound, logMaxBound);
      hueLogHi = constrain(hueLogHi, logMinBound, logMaxBound);

      if (hueLogHi - hueLogLo < HUE_MIN_SPAN) {
        float mid = (hueLogHi + hueLogLo) * 0.5f;
        hueLogLo = constrain(mid - HUE_MIN_SPAN * 0.5f, logMinBound, logMaxBound);
        hueLogHi = constrain(mid + HUE_MIN_SPAN * 0.5f, logMinBound, logMaxBound);
      }

      float ratio = constrain((logC - hueLogLo) / (hueLogHi - hueLogLo), 0.0f, 1.0f);
      float d = ratio - 0.5f;
      float spread = powf(fabsf(2.0f * d), HUE_SPREAD_CURVE) * 0.5f;
      float ratioSpread = 0.5f + ((d < 0) ? -spread : spread);

      float hueTarget = ratioSpread * HUE_SPAN;
      hueSmoothed += HUE_SMOOTHING * (hueTarget - hueSmoothed);
    }
  }

  // Animación por tiempo real (no por bloque de audio).
  unsigned long nowMs = millis();
  float dtSec = (nowMs - lastAnimMs) / 1000.0f;
  lastAnimMs = nowMs;

  int mode = currentMode;
  bool useGamma = (mode != MODE_LINEAL);

  float hueDeg;
  switch (mode) {
    case MODE_LINEAL:
    case MODE_GAMMA:
      hueDeg = hueSmoothed;
      break;

    case MODE_ROJO:
      hueDeg = HUE_ROJO_PURO;
      break;

    case MODE_VERDE:
      hueDeg = HUE_VERDE_PURO;
      break;

    case MODE_AZUL:
      hueDeg = HUE_AZUL_PURO;
      break;

    case MODE_BARRIDO:
      sweepHueDeg = fmodf(sweepHueDeg + brightnessLevel * SWEEP_DEG_PER_SEC_MAX * dtSec, 360.0f);
      hueDeg = sweepHueDeg;
      break;

    case MODE_RGB_CICLO: {
      int phase = (int)((nowMs / RGB_CYCLE_PHASE_MS) % 3);
      hueDeg = (phase == 0) ? 0.0f : (phase == 1) ? 120.0f : 240.0f;
      break;
    }

    default:
      hueDeg = 0.0f;
  }

  // El WS2812 se escribe por RMT (~0.3 ms por trama); se limita el
  // refresco para no saturarlo y dejar CPU al resto del loop.
  if (nowMs - lastLedMs >= LED_WRITE_INTERVAL_MS) {
    lastLedMs = nowMs;
    float r, g, b;
    hsvToRgb(hueDeg, 1.0f, brightnessLevel, r, g, b);
    writeRgb(r, g, b, useGamma);
  }

  if (modeJustChanged) {
    modeJustChanged = false;
    flashModeIndicator(mode + 1);
  }
}
