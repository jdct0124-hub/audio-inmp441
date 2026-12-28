/*
 * ============================================================
 *  LED RGB al ritmo del sonido - "COLOR ORGAN" DISCO/CONCIERTO
 *  ESP32 + Micrófono I2S INMP441
 * ============================================================
 *
 *  Basado en PotenciaRapida.ino (LED simple), pero ahora con un
 *  LED RGB de 3 pines (cátodo o ánodo común). En vez de un solo
 *  brillo, se separa el audio en 3 BANDAS de frecuencia -graves,
 *  medios y agudos- exactamente como funcionan los clásicos
 *  "color organ" de equipos de discoteca/concierto:
 *
 *      GRAVES (bombo, bajo)      -> canal ROJO
 *      MEDIOS (voz, guitarra)    -> canal VERDE
 *      AGUDOS (platillos, hi-hat)-> canal AZUL
 *
 *  "Colores percibidos": el ojo humano no percibe el mismo
 *  brillo en rojo/verde/azul a igual potencia eléctrica (la
 *  sensibilidad del ojo es máxima en verde ~555nm y mínima en
 *  azul). Por eso:
 *    1) El COLOR (de qué banda domina) se normaliza aparte del
 *       BRILLO general, para que el matiz se vea limpio y no
 *       "lavado" incluso con la música baja.
 *    2) Cada canal tiene un factor de corrección perceptual
 *       (PERCEP_WEIGHT_*) que compensa que el verde se ve mucho
 *       más brillante que el azul/rojo a igual duty. Ajusta esos
 *       3 valores a ojo con tu LED real (ver instrucciones abajo).
 *    3) Se mantiene la misma curva gamma que la versión anterior
 *       para que los fundidos de brillo se vean suaves.
 *
 *  CALIBRACIÓN AUTOMÁTICA (igual que antes): los primeros 30
 *  segundos tras encender, pon la canción con la que vas a usar
 *  el LED. El LED parpadea en azul tenue mientras calibra; al
 *  terminar da 3 destellos blancos y arranca. Se calibran POR
 *  SEPARADO el brillo general y cada una de las 3 bandas, con
 *  el rango real (percentiles 15/95) de tu música. Si no detecta
 *  música usa valores por defecto razonables.
 *
 *  Conexiones INMP441 -> ESP32 (igual que antes):
 *    VDD->3.3V  GND->GND  SCK->GPIO32  WS->GPIO25
 *    SD->GPIO33  L/R->GND
 *
 *  Conexiones LED RGB -> ESP32 (pines libres, no strapping):
 *    R->GPIO26  G->GPIO27  B->GPIO14   (con resistencia en serie
 *    en cada pin, ~220-330 ohm según el LED)
 *    Cátodo común -> GND   (si es ánodo común, pon COMMON_ANODE
 *    en true más abajo y el ánodo va a 3.3V)
 */

#include <driver/i2s.h>
#include <math.h>

// ---------------- Pines micrófono ----------------
const int PIN_I2S_SCK = 32;
const int PIN_I2S_WS  = 25;
const int PIN_I2S_SD  = 33;

// ---------------- Pines LED RGB ----------------
const int PIN_LED_R = 26;
const int PIN_LED_G = 27;
const int PIN_LED_B = 14;

// Pon en true si tu LED es de ánodo común (invierte el duty)
const bool COMMON_ANODE = true;

// ---------------- Audio ----------------
const i2s_port_t I2S_PORT = I2S_NUM_0;
const int SAMPLE_RATE     = 48000;  // Hz
const int BLOCK_SAMPLES   = 256;    // 5.3 ms -> ~187 actualizaciones/seg

// ---------------- Calibración dB ----------------
const float FULL_SCALE = 131072.0f;  // 18 bits útiles (muestra >> 14)
const float DB_OFFSET  = 120.0f;     // dBFS -> dB SPL aprox.
const float DB_FLOOR   = 25.0f;

// ---------------- Separación de bandas ----------------
// Cruces de frecuencia del "color organ": graves/medios en
// BASS_MID_FC, medios/agudos en MID_TREBLE_FC. Se implementan
// con dos filtros paso-bajo de un polo (muy baratos en CPU) y se
// restan entre sí para obtener las 3 bandas, igual que un cruce
// pasivo de 3 vías de un altavoz.
const float BASS_MID_FC    = 300.0f;   // Hz
const float MID_TREBLE_FC  = 2000.0f;  // Hz
float alphaBass, alphaMid;  // se calculan en setup()

// Estado persistente de los filtros (entre bloques)
float lpBassState = 0.0f;
float lpMidState  = 0.0f;

// ---------------- LED (PWM) ----------------
const int   LED_PWM_FREQ = 5000;
const int   LED_PWM_BITS = 12;      // 0-4095: fades suaves en niveles bajos
const int   LED_DUTY_MAX = (1 << LED_PWM_BITS) - 1;
const float LED_GAMMA    = 2.2f;

const int LED_CH_R = 0;
const int LED_CH_G = 1;
const int LED_CH_B = 2;

// Corrección perceptual por canal: el ojo ve el verde mucho más
// brillante que el azul/rojo a igual potencia. Baja el peso de
// un canal que "se coma" a los demás y sube el que se vea débil.
// Ajusta estos 3 valores con tu LED real: pon los 3 al mismo
// nivel (ej. 50%) y mira cuál domina visualmente; baja ese peso.
const float PERCEP_WEIGHT_R = 1.00f;
const float PERCEP_WEIGHT_G = 0.70f;
const float PERCEP_WEIGHT_B = 0.90f;

// ---------------- Bandas: índices ----------------
const int BAND_TOTAL   = 0;  // brillo general (igual que la v. simple)
const int BAND_BASS    = 1;  // -> rojo
const int BAND_MID     = 2;  // -> verde
const int BAND_TREBLE  = 3;  // -> azul
const int NUM_BANDS    = 4;

// ---------------- Calibración automática ----------------
const unsigned long CALIB_MS = 30000;
const float HIST_DB_MIN   = 25.0f;
const float HIST_DB_STEP  = 0.5f;
const int   HIST_BINS     = 180;     // cubre 25 a 115 dB
const float PCT_LOW       = 0.15f;
const float PCT_HIGH      = 0.95f;
const float RANGE_MIN_DB  = 5.0f;    // rango mínimo válido por banda
const float MAX_HEADROOM  = 1.10f;
const float MIN_HEADROOM  = 0.85f;

// Valores por defecto por banda si la calibración falla (no se
// puso música). El total usa el mismo rango que la v. simple;
// las bandas individuales suelen tener menos energía que la
// suma total, por eso sus rangos por defecto son un poco más
// bajos y estrechos.
const float DB_DEFAULT_MIN[NUM_BANDS] = {60.0f, 55.0f, 55.0f, 50.0f};
const float DB_DEFAULT_MAX[NUM_BANDS] = {90.0f, 85.0f, 85.0f, 80.0f};

float dbLedMin[NUM_BANDS];
float dbLedMax[NUM_BANDS];

uint16_t histogram[NUM_BANDS][HIST_BINS];
unsigned long calibSamples = 0;
bool isCalibrated = false;

// Caída del pulso (mismo valor que la versión simple: el loop
// corre ~187 veces/seg).
const float LED_DECAY = 0.45f;

// Nivel suavizado 0-1 de cada banda (persiste entre bloques)
float level[NUM_BANDS] = {0, 0, 0, 0};

// ---------------- Buffers ----------------
int32_t rawSamples[BLOCK_SAMPLES];

// ============================================================
//  Configuración del periférico I2S (idéntico a la v. simple)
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

  // Sin serial: si el driver falla, parpadeo rápido en rojo como aviso
  if (i2s_driver_install(I2S_PORT, &config, 0, NULL) != ESP_OK ||
      i2s_set_pin(I2S_PORT, &pins) != ESP_OK) {
    pinMode(PIN_LED_R, OUTPUT);
    while (true) {
      digitalWrite(PIN_LED_R, !digitalRead(PIN_LED_R));
      delay(100);
    }
  }
}

// ============================================================
//  Escribe un canal del LED aplicando gamma + peso perceptual.
//  "value" es 0-1 antes de gamma. Invierte el duty si el LED es
//  de ánodo común.
// ============================================================
void writeChannel(int channel, float value, float weight) {
  value = constrain(value, 0.0f, 1.0f);
  float shaped = powf(value, LED_GAMMA) * weight;
  int duty = (int)(constrain(shaped, 0.0f, 1.0f) * LED_DUTY_MAX);
  if (COMMON_ANODE) duty = LED_DUTY_MAX - duty;
  ledcWrite(channel, duty);
}

// ============================================================
//  Lee un bloque de audio y calcula, en una sola pasada, el
//  nivel en dB del TOTAL y de las 3 bandas (graves/medios/
//  agudos). La separación de bandas usa dos filtros paso-bajo
//  de un polo cuyo estado persiste entre llamadas:
//
//    graves = lpBass(x)
//    medios = lpMid(x) - lpBass(x)      (paso-banda)
//    agudos = x - lpMid(x)              (paso-alto)
//
//  Es el mismo truco que un cruce pasivo de altavoces de 3 vías.
// ============================================================
void readBandsDb(float outDb[NUM_BANDS]) {
  size_t bytesRead = 0;
  i2s_read(I2S_PORT, rawSamples, sizeof(rawSamples), &bytesRead, portMAX_DELAY);
  int count = bytesRead / sizeof(int32_t);
  if (count == 0) {
    for (int b = 0; b < NUM_BANDS; b++) outDb[b] = DB_FLOOR;
    return;
  }

  float sum[NUM_BANDS]        = {0, 0, 0, 0};
  float sumSquares[NUM_BANDS] = {0, 0, 0, 0};

  float lpBass = lpBassState;
  float lpMid  = lpMidState;

  for (int i = 0; i < count; i++) {
    float s = (float)(rawSamples[i] >> 14);

    lpBass += alphaBass * (s - lpBass);
    lpMid  += alphaMid  * (s - lpMid);

    float bass   = lpBass;
    float mid    = lpMid - lpBass;
    float treble = s - lpMid;

    sum[BAND_TOTAL]  += s;          sumSquares[BAND_TOTAL]  += s * s;
    sum[BAND_BASS]   += bass;       sumSquares[BAND_BASS]   += bass * bass;
    sum[BAND_MID]    += mid;        sumSquares[BAND_MID]    += mid * mid;
    sum[BAND_TREBLE] += treble;     sumSquares[BAND_TREBLE] += treble * treble;
  }

  lpBassState = lpBass;
  lpMidState  = lpMid;

  for (int b = 0; b < NUM_BANDS; b++) {
    float mean = sum[b] / count;
    float variance = sumSquares[b] / count - mean * mean;
    if (variance < 1.0f) {
      outDb[b] = DB_FLOOR;
      continue;
    }
    float db = 10.0f * log10f(variance / (FULL_SCALE * FULL_SCALE)) + DB_OFFSET;
    outDb[b] = (db < DB_FLOOR) ? DB_FLOOR : db;
  }
}

// ============================================================
//  Percentil del histograma acumulado de una banda dada.
// ============================================================
float histogramPercentile(int band, float percentile) {
  unsigned long threshold = (unsigned long)(calibSamples * percentile);
  unsigned long accumulated = 0;
  for (int i = 0; i < HIST_BINS; i++) {
    accumulated += histogram[band][i];
    if (accumulated >= threshold) {
      return HIST_DB_MIN + i * HIST_DB_STEP;
    }
  }
  return HIST_DB_MIN + (HIST_BINS - 1) * HIST_DB_STEP;
}

// ============================================================
//  Fase de calibración: acumula el histograma de las 4 señales
//  (total + 3 bandas). Parpadeo azul tenue de "estoy calibrando".
// ============================================================
void calibrationStep(float db[NUM_BANDS]) {
  for (int b = 0; b < NUM_BANDS; b++) {
    int bin = (int)((db[b] - HIST_DB_MIN) / HIST_DB_STEP);
    bin = constrain(bin, 0, HIST_BINS - 1);
    histogram[b][bin]++;
  }
  calibSamples++;

  bool ledOn = (millis() / 500) % 2 == 0;
  writeChannel(LED_CH_B, ledOn ? 0.12f : 0.0f, 1.0f);
  writeChannel(LED_CH_R, 0.0f, 1.0f);
  writeChannel(LED_CH_G, 0.0f, 1.0f);
}

// ============================================================
//  Cierra la calibración: fija el rango de cada banda con sus
//  percentiles y avisa con 3 destellos blancos. Si el rango
//  medido es muy chico (no hubo música), usa los valores por
//  defecto de esa banda.
// ============================================================
void finishCalibration() {
  for (int b = 0; b < NUM_BANDS; b++) {
    float low  = histogramPercentile(b, PCT_LOW);
    float high = histogramPercentile(b, PCT_HIGH);

    if (calibSamples > 0 && (high - low) >= RANGE_MIN_DB) {
      dbLedMin[b] = low * MIN_HEADROOM;
      dbLedMax[b] = high * MAX_HEADROOM;
    } else {
      dbLedMin[b] = DB_DEFAULT_MIN[b];
      dbLedMax[b] = DB_DEFAULT_MAX[b];
    }
  }
  isCalibrated = true;

  for (int i = 0; i < 3; i++) {
    writeChannel(LED_CH_R, 1.0f, PERCEP_WEIGHT_R);
    writeChannel(LED_CH_G, 1.0f, PERCEP_WEIGHT_G);
    writeChannel(LED_CH_B, 1.0f, PERCEP_WEIGHT_B);
    delay(120);
    writeChannel(LED_CH_R, 0.0f, 1.0f);
    writeChannel(LED_CH_G, 0.0f, 1.0f);
    writeChannel(LED_CH_B, 0.0f, 1.0f);
    delay(120);
  }
}

// ============================================================
void setup() {
  float dt = 1.0f / SAMPLE_RATE;
  alphaBass = dt / ((1.0f / (2.0f * PI * BASS_MID_FC))   + dt);
  alphaMid  = dt / ((1.0f / (2.0f * PI * MID_TREBLE_FC)) + dt);

  for (int b = 0; b < NUM_BANDS; b++) {
    dbLedMin[b] = DB_DEFAULT_MIN[b];
    dbLedMax[b] = DB_DEFAULT_MAX[b];
  }

  ledcSetup(LED_CH_R, LED_PWM_FREQ, LED_PWM_BITS);
  ledcSetup(LED_CH_G, LED_PWM_FREQ, LED_PWM_BITS);
  ledcSetup(LED_CH_B, LED_PWM_FREQ, LED_PWM_BITS);
  ledcAttachPin(PIN_LED_R, LED_CH_R);
  ledcAttachPin(PIN_LED_G, LED_CH_G);
  ledcAttachPin(PIN_LED_B, LED_CH_B);

  setupI2S();
}

void loop() {
  float db[NUM_BANDS];
  readBandsDb(db);

  // Primeros 30 segundos: modo calibración
  if (!isCalibrated) {
    if (millis() < CALIB_MS) {
      calibrationStep(db);
      return;
    }
    finishCalibration();
  }

  // Suaviza cada banda por separado: ataque inmediato, caída
  // exponencial (mismo comportamiento que la v. simple, ahora
  // aplicado a las 4 señales).
  for (int b = 0; b < NUM_BANDS; b++) {
    float target = (db[b] - dbLedMin[b]) / (dbLedMax[b] - dbLedMin[b]);
    target = constrain(target, 0.0f, 1.0f);
    if (target > level[b]) {
      level[b] = target;
    } else {
      level[b] *= LED_DECAY;
    }
  }

  // "Color": la banda más fuerte marca el matiz (hue), las otras
  // se normalizan en relación a ella. Así el color se ve vivo
  // incluso con la música baja, en vez de lavado hacia blanco.
  float maxBand = fmaxf(level[BAND_BASS], fmaxf(level[BAND_MID], level[BAND_TREBLE]));
  float rNorm = 0, gNorm = 0, bNorm = 0;
  const float SILENCE_FLOOR = 0.02f;
  if (maxBand > SILENCE_FLOOR) {
    rNorm = level[BAND_BASS]   / maxBand;
    gNorm = level[BAND_MID]    / maxBand;
    bNorm = level[BAND_TREBLE] / maxBand;
  }

  // "Brillo": el volumen total (igual filosofía que la v. simple)
  // escala el color para que todo el LED suba y baje con la música.
  float brightness = level[BAND_TOTAL];

  writeChannel(LED_CH_R, rNorm * brightness, PERCEP_WEIGHT_R);
  writeChannel(LED_CH_G, gNorm * brightness, PERCEP_WEIGHT_G);
  writeChannel(LED_CH_B, bNorm * brightness, PERCEP_WEIGHT_B);
}
