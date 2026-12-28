/*
 * ============================================================
 *  Afinador de guitarra con pantalla OLED
 *  ESP32 + Micrófono I2S INMP441 + OLED SSD1306 128x64
 * ============================================================
 *
 *  Muestra en pantalla la nota detectada en grande, la
 *  frecuencia y una aguja de afinación: centrada = afinado.
 *  Usa el algoritmo YIN (detecta 60-1000 Hz, ideal guitarra).
 *
 *  COMPONENTE EXTRA: pantalla OLED SSD1306 128x64 por I2C
 *
 *  Conexión de la pantalla:
 *    VCC -> 3.3V    GND -> GND
 *    SDA -> GPIO 21    SCL -> GPIO 22
 *
 *  Conexiones INMP441 -> ESP32:
 *    VDD->3.3V  GND->GND  SCK->GPIO32  WS->GPIO25
 *    SD->GPIO33  L/R->GND
 *
 *  Cuerdas de guitarra estándar:
 *    MI2 82.4  LA2 110  RE3 146.8  SOL3 196  SI3 246.9  MI4 329.6
 *
 *  Librerías: Adafruit SSD1306, Adafruit GFX
 */

#include <driver/i2s.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

// ---------------- Pantalla ----------------
const int SCREEN_W  = 128;
const int SCREEN_H  = 64;
const int OLED_ADDR = 0x3C;

// ---------------- Pines I2S ----------------
const int PIN_I2S_SCK = 32;
const int PIN_I2S_WS  = 25;
const int PIN_I2S_SD  = 33;

// ---------------- Audio ----------------
const i2s_port_t I2S_PORT  = I2S_NUM_0;
const int  SAMPLE_RATE     = 16000;  // basta para 1000 Hz y permite graves
const int  BUFFER_SAMPLES  = 2048;   // 128 ms: preciso en cuerdas graves
const int  YIN_WINDOW      = 1024;

const float FREQ_MIN = 60.0f;
const float FREQ_MAX = 1000.0f;
const float YIN_THRESHOLD = 0.15f;
const float RMS_MIN       = 300.0f;
const float A4_REFERENCE  = 440.0f;

// ---------------- Buffers ----------------
int32_t rawSamples[BUFFER_SAMPLES];
float   samples[BUFFER_SAMPLES];
float   yinBuffer[BUFFER_SAMPLES / 2];

const char* NOTE_NAMES[12] = {
  "DO", "DO#", "RE", "RE#", "MI", "FA",
  "FA#", "SOL", "SOL#", "LA", "LA#", "SI"
};

Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, -1);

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
//  YIN: frecuencia fundamental o -1 si no hay tono claro
// ============================================================
float detectPitch() {
  int tauMin = (int)(SAMPLE_RATE / FREQ_MAX);
  int tauMax = (int)(SAMPLE_RATE / FREQ_MIN);

  for (int tau = tauMin; tau <= tauMax; tau++) {
    float diff = 0;
    for (int i = 0; i < YIN_WINDOW; i++) {
      float d = samples[i] - samples[i + tau];
      diff += d * d;
    }
    yinBuffer[tau] = diff;
  }

  float runningSum = 0;
  for (int tau = tauMin; tau <= tauMax; tau++) {
    runningSum += yinBuffer[tau];
    yinBuffer[tau] = (runningSum > 0)
                       ? yinBuffer[tau] * (tau - tauMin + 1) / runningSum
                       : 1.0f;
  }

  int tauEstimate = -1;
  for (int tau = tauMin + 1; tau < tauMax; tau++) {
    if (yinBuffer[tau] < YIN_THRESHOLD) {
      while (tau + 1 < tauMax && yinBuffer[tau + 1] < yinBuffer[tau]) tau++;
      tauEstimate = tau;
      break;
    }
  }
  if (tauEstimate < 0) return -1;

  // Interpolación parabólica
  float betterTau = tauEstimate;
  if (tauEstimate > tauMin && tauEstimate < tauMax) {
    float s0 = yinBuffer[tauEstimate - 1];
    float s1 = yinBuffer[tauEstimate];
    float s2 = yinBuffer[tauEstimate + 1];
    float denom = 2.0f * (2.0f * s1 - s2 - s0);
    if (fabsf(denom) > 1e-9) betterTau += (s2 - s0) / denom;
  }
  return SAMPLE_RATE / betterTau;
}

// ============================================================
void frequencyToNote(float freq, const char** noteName, int* octave, float* cents) {
  float midiFloat = 69.0f + 12.0f * log2f(freq / A4_REFERENCE);
  int midiNote = (int)roundf(midiFloat);
  *cents = (midiFloat - midiNote) * 100.0f;
  *noteName = NOTE_NAMES[((midiNote % 12) + 12) % 12];
  *octave = (midiNote / 12) - 1;
}

// ============================================================
//  Pantallas
// ============================================================
void drawWaiting() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(16, 28);
  display.print("Toca una cuerda...");
  display.display();
}

void drawTuner(const char* note, int octave, float freq, float cents) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // Nota en grande, centrada
  display.setTextSize(3);
  int noteWidth = strlen(note) * 18 + 12;
  display.setCursor((SCREEN_W - noteWidth) / 2, 4);
  display.print(note);
  display.setTextSize(1);
  display.print(octave);

  // Frecuencia
  display.setTextSize(1);
  display.setCursor(40, 30);
  display.printf("%.1f Hz", freq);

  // Aguja de afinación: escala -50..+50 cents
  const int barY = 44, barH = 14;
  display.drawRect(4, barY, 120, barH, SSD1306_WHITE);
  display.drawFastVLine(64, barY - 3, barH + 6, SSD1306_WHITE);  // centro

  int x = 64 + (int)(cents * 58.0f / 50.0f);
  x = constrain(x, 6, 121);
  display.fillRect(x - 2, barY + 2, 5, barH - 4, SSD1306_WHITE);

  // Indicador de afinado
  if (fabsf(cents) < 5.0f) {
    display.setCursor(52, 33);
    // flecha simple hacia el centro
    display.setCursor(96, 30);
    display.print("OK!");
  } else {
    display.setCursor(96, 30);
    display.print(cents > 0 ? "alto" : "bajo");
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
  display.setCursor(24, 28);
  display.print("AFINADOR INMP441");
  display.display();
  delay(800);

  setupI2S();
}

void loop() {
  float rms = captureAudio();

  if (rms < RMS_MIN) {
    drawWaiting();
    return;
  }

  float freq = detectPitch();
  if (freq < 0) {
    drawWaiting();
    return;
  }

  const char* noteName;
  int octave;
  float cents;
  frequencyToNote(freq, &noteName, &octave, &cents);
  drawTuner(noteName, octave, freq, cents);
}
