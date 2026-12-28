/*
 * ============================================================
 *  VU meter con espectro en pantalla OLED
 *  ESP32 + Micrófono I2S INMP441 + OLED SSD1306 128x64
 * ============================================================
 *
 *  Muestra en la pantallita:
 *    - 16 barras de espectro (graves a agudos) con caída suave
 *      y marcador de pico por banda
 *    - Nivel en dB y frecuencia dominante en la parte inferior
 *
 *  COMPONENTE EXTRA: pantalla OLED SSD1306 128x64 por I2C
 *
 *  Conexión de la pantalla:
 *    VCC -> 3.3V    GND -> GND
 *    SDA -> GPIO 21    SCL -> GPIO 22
 *  (si no aparece nada, prueba dirección 0x3D en vez de 0x3C)
 *
 *  Conexiones INMP441 -> ESP32:
 *    VDD->3.3V  GND->GND  SCK->GPIO32  WS->GPIO25
 *    SD->GPIO33  L/R->GND
 *
 *  Librerías: Adafruit SSD1306, Adafruit GFX, arduinoFFT (v2.x)
 */

#include <driver/i2s.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <arduinoFFT.h>
#include <math.h>

// ---------------- Pantalla ----------------
const int SCREEN_W  = 128;
const int SCREEN_H  = 64;
const int OLED_ADDR = 0x3C;

// ---------------- Pines I2S ----------------
const int PIN_I2S_SCK = 32;
const int PIN_I2S_WS  = 25;
const int PIN_I2S_SD  = 33;

// ---------------- Audio / FFT ----------------
const i2s_port_t I2S_PORT = I2S_NUM_0;
const int   SAMPLE_RATE   = 48000;
const int   FFT_SIZE      = 1024;
const float FREQ_BAND_MIN = 60.0f;
const float FREQ_BAND_MAX = 12000.0f;

// ---------------- Calibración dB ----------------
const float FULL_SCALE = 131072.0f;
const float DB_OFFSET  = 120.0f;
const float DB_FLOOR   = 25.0f;

// ---------------- Visual ----------------
const int   NUM_BANDS   = 16;
const int   BAR_WIDTH   = 7;      // 16 barras x 8 px = 128
const int   BAR_AREA_H  = 50;     // alto del área de barras
const float LEVEL_DECAY = 0.72f;  // caída de las barras
const float PEAK_DECAY  = 0.96f;  // caída de los marcadores de pico
const float AGC_DECAY   = 0.995f;
const float AGC_MINIMUM = 1000.0f;

// ---------------- Buffers y estado ----------------
int32_t rawSamples[FFT_SIZE];
float vReal[FFT_SIZE];
float vImag[FFT_SIZE];
float bandLevel[NUM_BANDS];
float bandPeak[NUM_BANDS];
float agcReference = AGC_MINIMUM;
float currentDb = DB_FLOOR;

Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, -1);
ArduinoFFT<float> FFT(vReal, vImag, FFT_SIZE, (float)SAMPLE_RATE);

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
int bandEdge(int band) {
  float ratio = (float)band / NUM_BANDS;
  float freq = FREQ_BAND_MIN * powf(FREQ_BAND_MAX / FREQ_BAND_MIN, ratio);
  int bin = (int)(freq * FFT_SIZE / SAMPLE_RATE);
  return constrain(bin, 1, FFT_SIZE / 2 - 1);
}

// ============================================================
//  Captura audio, calcula dB y espectro
// ============================================================
void computeAudio() {
  size_t bytesRead = 0;
  i2s_read(I2S_PORT, rawSamples, sizeof(rawSamples), &bytesRead, portMAX_DELAY);
  int count = bytesRead / sizeof(int32_t);

  float sum = 0;
  for (int i = 0; i < count; i++) {
    vReal[i] = (float)(rawSamples[i] >> 14);
    sum += vReal[i];
  }
  float mean = sum / count;

  float sumSquares = 0;
  for (int i = 0; i < count; i++) {
    vReal[i] -= mean;
    sumSquares += vReal[i] * vReal[i];
    vImag[i] = 0;
  }

  float rms = sqrtf(sumSquares / count);
  currentDb = DB_FLOOR;
  if (rms > 1.0f) {
    currentDb = 20.0f * log10f(rms / FULL_SCALE) + DB_OFFSET;
    if (currentDb < DB_FLOOR) currentDb = DB_FLOOR;
  }

  FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
  FFT.compute(FFTDirection::Forward);
  FFT.complexToMagnitude();
}

// ============================================================
void updateBands() {
  float framePeak = 0;
  for (int b = 0; b < NUM_BANDS; b++) {
    int from = bandEdge(b);
    int to   = bandEdge(b + 1);
    if (to <= from) to = from + 1;

    float energy = 0;
    for (int i = from; i < to; i++) energy += vReal[i];
    energy /= (to - from);
    if (energy > framePeak) framePeak = energy;

    float level = constrain(energy / agcReference, 0.0f, 1.0f);
    if (level > bandLevel[b]) bandLevel[b] = level;
    else                      bandLevel[b] *= LEVEL_DECAY;

    if (bandLevel[b] > bandPeak[b]) bandPeak[b] = bandLevel[b];
    else                            bandPeak[b] *= PEAK_DECAY;
  }

  agcReference *= AGC_DECAY;
  if (framePeak > agcReference) agcReference = framePeak;
  if (agcReference < AGC_MINIMUM) agcReference = AGC_MINIMUM;
}

// ============================================================
void drawScreen() {
  display.clearDisplay();

  // Barras de espectro con marcador de pico
  for (int b = 0; b < NUM_BANDS; b++) {
    int h = (int)(bandLevel[b] * BAR_AREA_H);
    int x = b * (SCREEN_W / NUM_BANDS);
    display.fillRect(x, BAR_AREA_H - h, BAR_WIDTH, h, SSD1306_WHITE);

    int peakY = BAR_AREA_H - (int)(bandPeak[b] * BAR_AREA_H);
    display.drawFastHLine(x, peakY, BAR_WIDTH, SSD1306_WHITE);
  }

  // Línea inferior: dB y frecuencia dominante
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 55);
  display.printf("%5.1f dB", currentDb);

  float domFreq = FFT.majorPeak();
  if (domFreq > FREQ_BAND_MIN && domFreq < FREQ_BAND_MAX && currentDb > 45) {
    display.setCursor(70, 55);
    display.printf("%5.0f Hz", domFreq);
  }

  display.display();
}

// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("No se encontro la pantalla OLED (prueba 0x3D)");
    while (true) delay(1000);
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(10, 28);
  display.print("VU Meter INMP441");
  display.display();
  delay(800);

  setupI2S();
}

void loop() {
  computeAudio();
  updateBands();
  drawScreen();
}
