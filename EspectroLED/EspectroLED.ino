/*
 * ============================================================
 *  Analizador de espectro con tira LED WS2812B
 *  ESP32 + Micrófono I2S INMP441 + tira WS2812B (NeoPixel)
 * ============================================================
 *
 *  Cada LED de la tira representa una banda de frecuencia
 *  (de graves a agudos) y su brillo sigue la energía de esa
 *  banda: la música se ve como colores bailando.
 *
 *  Tiene ganancia automática: se adapta solo al volumen.
 *
 *  COMPONENTE EXTRA: tira WS2812B de 16 LEDs (ajustable)
 *
 *  Conexión de la tira:
 *    DIN  -> GPIO 13 (idealmente con resistencia de 330 ohm)
 *    VCC  -> 5V (VIN de la placa si va por USB)
 *    GND  -> GND (común con el ESP32)
 *  Para tiras largas (>30 LEDs) alimenta con fuente externa
 *  de 5V y une las tierras.
 *
 *  Conexiones INMP441 -> ESP32:
 *    VDD->3.3V  GND->GND  SCK->GPIO32  WS->GPIO25
 *    SD->GPIO33  L/R->GND
 *
 *  Librerías: Adafruit NeoPixel, arduinoFFT (v2.x)
 */

#include <driver/i2s.h>
#include <Adafruit_NeoPixel.h>
#include <arduinoFFT.h>
#include <math.h>

// ---------------- Tira LED ----------------
const int NUM_LEDS   = 16;    // cantidad de LEDs (= bandas)
const int PIN_LEDS   = 13;
const int BRIGHTNESS = 80;    // brillo máximo global (0-255)

// ---------------- Pines I2S ----------------
const int PIN_I2S_SCK = 32;
const int PIN_I2S_WS  = 25;
const int PIN_I2S_SD  = 33;

// ---------------- Audio / FFT ----------------
const i2s_port_t I2S_PORT = I2S_NUM_0;
const int   SAMPLE_RATE  = 48000;
const int   FFT_SIZE     = 1024;          // resolución: 46.9 Hz por bin
const float FREQ_BAND_MIN = 60.0f;        // banda más grave
const float FREQ_BAND_MAX = 12000.0f;     // banda más aguda

// ---------------- Ganancia automática ----------------
const float AGC_DECAY   = 0.995f;  // qué tan rápido baja la referencia
const float AGC_MINIMUM = 1000.0f; // referencia mínima (evita amplificar ruido)
const float LEVEL_DECAY = 0.75f;   // caída visual de cada barra

// ---------------- Buffers ----------------
int32_t rawSamples[FFT_SIZE];
float vReal[FFT_SIZE];
float vImag[FFT_SIZE];
float bandLevel[NUM_LEDS];   // nivel visual de cada banda (0-1)
float agcReference = AGC_MINIMUM;

Adafruit_NeoPixel strip(NUM_LEDS, PIN_LEDS, NEO_GRB + NEO_KHZ800);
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
//  Límites de bin FFT para cada banda, espaciados
//  logarítmicamente (como percibe el oído)
// ============================================================
int bandEdge(int band) {
  float ratio = (float)band / NUM_LEDS;
  float freq = FREQ_BAND_MIN * powf(FREQ_BAND_MAX / FREQ_BAND_MIN, ratio);
  int bin = (int)(freq * FFT_SIZE / SAMPLE_RATE);
  return constrain(bin, 1, FFT_SIZE / 2 - 1);
}

// ============================================================
//  Captura audio y calcula el espectro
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
//  Color arcoíris para cada banda: graves rojos -> agudos azules
// ============================================================
uint32_t bandColor(int band, float level) {
  uint16_t hue = (uint16_t)((uint32_t)band * 45000UL / NUM_LEDS);
  uint8_t value = (uint8_t)(level * 255.0f);
  return strip.gamma32(strip.ColorHSV(hue, 255, value));
}

// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  strip.begin();
  strip.setBrightness(BRIGHTNESS);
  strip.clear();
  strip.show();

  setupI2S();
  Serial.println("\n=== Analizador de espectro listo ===");
}

void loop() {
  computeSpectrum();

  // Energía de cada banda (promedio de sus bins) y pico global
  float framePeak = 0;
  for (int b = 0; b < NUM_LEDS; b++) {
    int from = bandEdge(b);
    int to   = bandEdge(b + 1);
    if (to <= from) to = from + 1;

    float energy = 0;
    for (int i = from; i < to; i++) {
      energy += vReal[i];
    }
    energy /= (to - from);

    if (energy > framePeak) framePeak = energy;

    // Normalizar contra la referencia del AGC y suavizar la caída
    float level = energy / agcReference;
    level = constrain(level, 0.0f, 1.0f);
    if (level > bandLevel[b]) {
      bandLevel[b] = level;
    } else {
      bandLevel[b] *= LEVEL_DECAY;
    }
  }

  // Ganancia automática: la referencia sigue al pico reciente
  agcReference *= AGC_DECAY;
  if (framePeak > agcReference) agcReference = framePeak;
  if (agcReference < AGC_MINIMUM) agcReference = AGC_MINIMUM;

  for (int b = 0; b < NUM_LEDS; b++) {
    strip.setPixelColor(b, bandColor(b, bandLevel[b]));
  }
  strip.show();
}
