/*
 * ============================================================
 *  Registro de eventos sonoros (bitácora de ruidos)
 *  ESP32 + Micrófono I2S INMP441
 * ============================================================
 *
 *  Vigila el ambiente y registra cada evento sonoro fuerte:
 *  cuándo empezó (tiempo desde el encendido), cuánto duró y
 *  qué tan fuerte fue. Útil para saber qué pasó mientras no
 *  estabas: ladridos, golpes, alarmas, gritos...
 *
 *  Un evento = el nivel supera EVENT_DELTA dB sobre el fondo
 *  durante al menos EVENT_MIN_MS.
 *
 *  Comandos por el Monitor Serie (115200):
 *    L  -> Listar los eventos registrados
 *    B  -> Borrar la bitácora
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

// ---------------- Audio ----------------
const i2s_port_t I2S_PORT = I2S_NUM_0;
const int SAMPLE_RATE     = 48000;
const int BLOCK_SAMPLES   = 512;

// ---------------- Calibración dB ----------------
const float FULL_SCALE = 131072.0f;
const float DB_OFFSET  = 120.0f;
const float DB_FLOOR   = 25.0f;

// ---------------- Detector de eventos ----------------
const float ALPHA_SLOW  = 0.005f;  // fondo (se adapta en ~20 s)
const float EVENT_DELTA = 12.0f;   // dB sobre el fondo para ser evento
const float EVENT_MIN_DB = 55.0f;  // nivel mínimo absoluto
const unsigned long EVENT_MIN_MS = 200;   // duración mínima
const unsigned long EVENT_GAP_MS = 500;   // silencio que cierra el evento

// ---------------- Bitácora ----------------
const int MAX_EVENTS = 100;
struct SoundEvent {
  unsigned long startMs;   // cuándo empezó (millis desde encendido)
  unsigned long durationMs;
  float peakDb;
};
SoundEvent events[MAX_EVENTS];
int eventCount = 0;

// ---------------- Estado ----------------
int32_t rawSamples[BLOCK_SAMPLES];
float slowDb = DB_FLOOR;
bool inEvent = false;
unsigned long eventStartMs = 0;
unsigned long lastLoudMs = 0;
float eventPeakDb = 0;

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
//  Formatea millis como hh:mm:ss
// ============================================================
void printTime(unsigned long ms) {
  unsigned long s = ms / 1000;
  Serial.printf("%02lu:%02lu:%02lu", s / 3600, (s / 60) % 60, s % 60);
}

// ============================================================
void saveEvent(unsigned long start, unsigned long duration, float peak) {
  Serial.print("EVENTO #");
  Serial.print(eventCount + 1);
  Serial.print(" | inicio ");
  printTime(start);
  Serial.printf(" | duracion %.1f s | pico %.1f dB\n",
                duration / 1000.0f, peak);

  if (eventCount < MAX_EVENTS) {
    events[eventCount].startMs = start;
    events[eventCount].durationMs = duration;
    events[eventCount].peakDb = peak;
    eventCount++;
  } else {
    Serial.println("(bitacora llena: usa B para borrar)");
  }
}

// ============================================================
void listEvents() {
  Serial.printf("\n===== BITACORA: %d eventos (encendido hace ", eventCount);
  printTime(millis());
  Serial.println(") =====");
  for (int i = 0; i < eventCount; i++) {
    Serial.printf("#%-3d  inicio ", i + 1);
    printTime(events[i].startMs);
    Serial.printf("  duracion %6.1f s  pico %.1f dB\n",
                  events[i].durationMs / 1000.0f, events[i].peakDb);
  }
  Serial.println("=====================================\n");
}

// ============================================================
void handleSerialCommands() {
  while (Serial.available()) {
    char c = toupper(Serial.read());
    if (c == 'L') listEvents();
    if (c == 'B') {
      eventCount = 0;
      Serial.println("Bitacora borrada");
    }
  }
}

// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  setupI2S();
  Serial.println("\n=== Registro de eventos sonoros ===");
  Serial.println("Comandos: L = listar eventos, B = borrar");
  Serial.println("Vigilando...\n");
}

void loop() {
  float db = readDb();
  unsigned long now = millis();

  bool isLoud = (db > EVENT_MIN_DB) && (db - slowDb > EVENT_DELTA);

  // El fondo solo se adapta con sonido "normal" para que un
  // ruido largo no se convierta en el nuevo fondo de inmediato
  if (!isLoud) {
    slowDb += ALPHA_SLOW * (db - slowDb);
  }

  if (isLoud) {
    lastLoudMs = now;
    if (!inEvent) {
      inEvent = true;
      eventStartMs = now;
      eventPeakDb = db;
    } else if (db > eventPeakDb) {
      eventPeakDb = db;
    }
  } else if (inEvent && now - lastLoudMs > EVENT_GAP_MS) {
    // Se acabó el ruido: cerrar el evento si duró lo suficiente
    inEvent = false;
    unsigned long duration = lastLoudMs - eventStartMs;
    if (duration >= EVENT_MIN_MS) {
      saveEvent(eventStartMs, duration, eventPeakDb);
    }
  }

  handleSerialCommands();
}
