/*
 * ============================================================
 *  LED RGB por FRECUENCIA REAL (FFT) - multi-modo, doble núcleo
 *  ESP32 + Micrófono I2S INMP441
 * ============================================================
 *
 *  DOS NÚCLEOS: el ESP32 tiene 2 núcleos. El Núcleo 0 corre una
 *  tarea dedicada que solo captura audio y calcula el espectro
 *  (FFT de 1024 muestras, ~21 ms por bloque -eso es lo pesado-).
 *  El Núcleo 1 (donde vive loop() normalmente) queda libre para
 *  leer el botón, animar los modos y escribir el LED tan rápido
 *  como pueda, sin esperar a que termine cada bloque de FFT. Los
 *  dos núcleos se pasan los resultados (energía, centroide) por
 *  una sección crítica corta (portMUX), con un contador de
 *  secuencia para que el AGC y el suavizado de matiz se actualicen
 *  UNA vez por bloque nuevo real, sin importar qué tan rápido gire
 *  loop() en el otro núcleo.
 *
 *  BOTÓN (GPIO4, a GND, INPUT_PULLUP) cicla por interrupción entre
 *  7 modos. Cada toque da tantos destellos blancos como el número
 *  de modo (1 destello = modo 1, etc.):
 *
 *    1) SIN ecuaciones: matiz por centroide FFT + brillo por AGC,
 *       pero el brillo->duty usa gamma+peso fijo adivinado
 *       (PERCEP_WEIGHT_*), como antes de medir con la LDR.
 *    2) CON ecuaciones: igual matiz/brillo, pero el brillo->duty
 *       usa la curva real medida con la LDR (BarridoRGB_LDR.ino +
 *       ajustar_ecuaciones.py, 729 combinaciones).
 *    3) Rojo puro: solo el canal rojo, el brillo pulsa con la
 *       potencia del sonido (AGC). Con ecuaciones.
 *    4) Verde puro: ídem, solo verde.
 *    5) Azul puro: ídem, solo azul.
 *    6) Barrido bailador: el matiz gira por el arcoíris a una
 *       velocidad que depende del volumen (silencio=casi quieto,
 *       fuerte=gira rápido), brillo por potencia. Con ecuaciones.
 *    7) Ciclo R->G->B rítmico: matiz puro que cambia de rojo a
 *       verde a azul cada RGB_CYCLE_PHASE_MS (0.3 s, ajustable),
 *       brillo pulsando con la potencia dentro de cada color. Con
 *       ecuaciones.
 *
 *  "Colores percibidos": en los modos CON ecuaciones, cada canal
 *  usa su propia curva (brillo deseado 0-1 -> duty PWM) medida de
 *  verdad con una LDR, en vez de un gamma+peso adivinado.
 *
 *  Este LED es de ánodo común: el ánodo va a 3.3V y cada pin
 *  enciende su color al bajar a GND, por eso COMMON_ANODE = true.
 *
 *  Conexiones INMP441 -> ESP32:
 *    VDD->3.3V  GND->GND  SCK->GPIO32  WS->GPIO25
 *    SD->GPIO33  L/R->GND
 *
 *  Conexiones LED RGB -> ESP32:
 *    R->GPIO26  G->GPIO27  B->GPIO14 (con resistencia en serie)
 *    Ánodo común -> 3.3V
 *
 *  Conexión botón -> ESP32:
 *    GPIO4 -> un lado del pulsador, otro lado -> GND
 *
 *  Librería: arduinoFFT (v2.x) - la misma que EspectroLED.ino
 */

#include <driver/i2s.h>
#include <arduinoFFT.h>
#include <math.h>

// ---------------- Pines micrófono ----------------
const int PIN_I2S_SCK = 32;
const int PIN_I2S_WS  = 25;
const int PIN_I2S_SD  = 33;

// ---------------- Pines LED RGB ----------------
const int PIN_LED_R = 26;
const int PIN_LED_G = 27;
const int PIN_LED_B = 14;
const bool COMMON_ANODE = true;   // ánodo a 3.3V, pines a GND encienden

// ---------------- Botón de modo ----------------
const int PIN_BUTTON = 4;   // a GND, INPUT_PULLUP
const unsigned long BUTTON_DEBOUNCE_MS = 250;

// ---------------- Audio / FFT (igual que EspectroLED) ----------------
const i2s_port_t I2S_PORT = I2S_NUM_0;
const int   SAMPLE_RATE   = 48000;
const int   FFT_SIZE      = 1024;        // 46.9 Hz por bin, ~21 ms/bloque
const float FREQ_MIN      = 60.0f;       // graves más bajos que seguimos
const float FREQ_MAX      = 12000.0f;    // agudos más altos que seguimos

// ---------------- Ganancia automática (AGC) ----------------
const float AGC_DECAY      = 0.995f;  // qué tan rápido baja la referencia
const float AGC_MINIMUM    = 1000.0f; // referencia mínima (evita ruido)
const float BRIGHT_DECAY   = 0.80f;   // caída visual del brillo
const float HUE_SMOOTHING  = 0.25f;   // 0-1: qué tan rápido sigue el matiz

// ---------------- Color (modos 1 y 2: matiz por centroide FFT) ----------------
const float HUE_SPAN = 280.0f;  // grados: 0=rojo(grave) .. 280=violeta(agudo)

// Gamma PERCEPTUAL (del ojo, no del LED): el ojo es mucho más
// sensible a cambios cerca de la oscuridad que cerca del brillo
// máximo. Se aplica ANTES de la ecuación/peso: primero se decide
// qué tan apagado debe VERSE, después se calcula cuánto duty hace
// falta para lograr ESE tanto de luz en este LED.
const float PERCEPTUAL_GAMMA = 2.2f;

// Auto-rango del matiz: el centroide espectral de música real rara
// vez recorre todo 60-12000 Hz, suele quedarse en un tramo angosto,
// lo que se traduciría en "siempre el mismo color". En vez de
// adivinar ese tramo a mano, se sigue el mínimo y el máximo REAL
// que va tocando la música (igual filosofía que el AGC del brillo)
// y se estira ese tramo para usar TODO el arcoíris. Los bordes se
// relajan lento hacia afuera si la música no los desafía.
const float HUE_TRACK_STEP = 0.004f;  // octavas/cuadro que se relaja el borde
const float HUE_MIN_SPAN   = 1.0f;    // separación mínima entre bordes (octavas)

// El centroide rara vez toca los bordes de su propio rango, así que
// rojo y violeta puros casi no aparecen. Esta curva reparte mejor
// el color: separa los valores intermedios hacia los extremos.
const float HUE_SPREAD_CURVE = 0.6f;

// Modo "sin ecuaciones": gamma + peso fijo, medido con una LDR pero
// canal por canal a full duty (CalibracionPercepcionRGB.ino), no con
// el barrido completo de 729 combinaciones. Menos preciso que las
// ecuaciones, pero es como se hacía antes de tener el barrido.
const float PERCEP_WEIGHT_R = 0.30f;
const float PERCEP_WEIGHT_G = 0.63f;
const float PERCEP_WEIGHT_B = 1.00f;

// ---------------- Modos 3-5: rojo / verde / azul puro ----------------
// Matiz fijo puro (0°, 120°, 240°): el brillo pulsa con la potencia
// (AGC), pero el color no se mezcla con los otros dos canales.
const float HUE_ROJO_PURO  = 0.0f;
const float HUE_VERDE_PURO = 120.0f;
const float HUE_AZUL_PURO  = 240.0f;

// ---------------- Modo 6: barrido bailador ----------------
const float SWEEP_DEG_PER_SEC_MAX = 180.0f;  // grados/seg a volumen máximo

// ---------------- Modo 7: ciclo R->G->B rítmico ----------------
const unsigned long RGB_CYCLE_PHASE_MS = 300;  // duración de cada color (ajustable)

const int LED_PWM_FREQ = 5000;
const int LED_PWM_BITS = 12;
const int LED_DUTY_MAX = (1 << LED_PWM_BITS) - 1;
const int LED_CH_R = 0;
const int LED_CH_G = 1;
const int LED_CH_B = 2;

// ---------------- Modos ----------------
enum Mode {
  MODE_SIN_ECUACIONES = 0,
  MODE_CON_ECUACIONES,
  MODE_ROJO,
  MODE_VERDE,
  MODE_AZUL,
  MODE_BARRIDO,
  MODE_RGB_CICLO,
  MODE_COUNT
};

volatile int  currentMode     = MODE_SIN_ECUACIONES;  // arranca sin ecuaciones
volatile bool modeJustChanged = true;   // también destella una vez al boot
volatile unsigned long lastButtonMs = 0;

// ---------------- Buffers (usados solo por la tarea del Núcleo 0) ----------------
int32_t rawSamples[FFT_SIZE];
float vReal[FFT_SIZE];
float vImag[FFT_SIZE];
ArduinoFFT<float> FFT(vReal, vImag, FFT_SIZE, (float)SAMPLE_RATE);

// ---------------- Traspaso entre núcleos ----------------
// El Núcleo 0 escribe estos 3 valores tras cada bloque de FFT; el
// Núcleo 1 los lee cuando quiere. audioSeq cambia en cada bloque
// nuevo, así el Núcleo 1 sabe cuándo hay dato fresco de verdad (y
// no reaplica el AGC/suavizado varias veces por el mismo bloque
// solo porque su loop() gira más rápido).
portMUX_TYPE audioMux = portMUX_INITIALIZER_UNLOCKED;
volatile float    sharedEnergy     = 0.0f;
volatile float    sharedCentroidHz = -1.0f;
volatile uint32_t audioSeq         = 0;

// ---------------- Estado del brillo/matiz (Núcleo 1) ----------------
float agcReference  = AGC_MINIMUM;
float brightnessLevel = 0.0f;
float hueSmoothed   = 0.0f;
bool  hueRangeInit  = false;
float hueLogLo = 0.0f;
float hueLogHi = 0.0f;
float sweepHueDeg   = 0.0f;   // matiz acumulado del modo 4

// ============================================================
//  ISR del botón: solo cambia banderas, nada de trabajo pesado
//  (nada de Serial, delay, ni cálculos largos dentro de una ISR).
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
//  Captura un bloque y calcula su espectro (idéntico a
//  EspectroLED.ino: quita DC, ventana Hamming, FFT, magnitud).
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
//  Recorre el espectro entre FREQ_MIN y FREQ_MAX y devuelve:
//    - energy: energía total (para el brillo/AGC)
//    - centroidHz: centroide espectral (para el matiz)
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
  centroidHz = (sumMag > 1.0f) ? (sumFreqMag / sumMag) : -1.0f;  // -1: sin energía suficiente
}

// ============================================================
//  Tarea del Núcleo 0: solo captura y analiza audio, en bucle,
//  y publica el resultado para que el Núcleo 1 lo use cuando
//  quiera. i2s_read() bloquea esperando datos, así que esta tarea
//  cede el CPU sola entre bloques (no hace falta un delay()).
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
//  Ecuaciones medidas (brillo deseado 0-1 -> duty 0-1), una por
//  canal, ajustadas con datos reales de LDR (BarridoRGB_LDR.ino +
//  ajustar_ecuaciones.py, barrido de 729 combinaciones).
// ============================================================
// Por debajo de este umbral se fuerza duty=0. Los polinomios traen
// un pequeño término constante (ruido del ajuste, ej. azul da ~2.5%
// hasta en v=0) que sin esto dejaría un brillo residual que nunca
// apaga del todo.
const float DUTY_OFF_THRESHOLD = 0.01f;

float duty01_R(float v) {
  v = constrain(v, 0.0f, 1.0f);
  if (v < DUTY_OFF_THRESHOLD) return 0.0f;
  float d = 1.664623f * powf(v, 3.0f) - 1.510509f * powf(v, 2.0f) + 0.845395f * v - 0.000104f;
  return constrain(d, 0.0f, 1.0f);
}

float duty01_G(float v) {
  v = constrain(v, 0.0f, 1.0f);
  if (v < DUTY_OFF_THRESHOLD) return 0.0f;
  float d = 1.316827f * powf(v, 3.0f) - 2.218275f * powf(v, 2.0f) + 1.895965f * v + 0.006159f;
  return constrain(d, 0.0f, 1.0f);
}

float duty01_B(float v) {
  v = constrain(v, 0.0f, 1.0f);
  if (v < DUTY_OFF_THRESHOLD) return 0.0f;
  float d = 2.624790f * powf(v, 3.0f) - 4.841510f * powf(v, 2.0f) + 3.191976f * v + 0.025486f;
  return constrain(d, 0.0f, 1.0f);
}

// ============================================================
//  Escribe un canal ya con su duty 0-1 calculado, e invierte el
//  duty si el LED es de ánodo común.
// ============================================================
void writeChannelRaw(int channel, float duty01) {
  int duty = (int)(constrain(duty01, 0.0f, 1.0f) * LED_DUTY_MAX);
  if (COMMON_ANODE) duty = LED_DUTY_MAX - duty;
  ledcWrite(channel, duty);
}

// ============================================================
//  Modo "sin ecuaciones": el gamma+peso adivinado/estimado de
//  antes del barrido completo (ver comentario de PERCEP_WEIGHT_*).
// ============================================================
void writeChannelOld(int channel, float value, float weight) {
  value = constrain(value, 0.0f, 1.0f);
  float shaped = powf(value, PERCEPTUAL_GAMMA) * weight;
  writeChannelRaw(channel, shaped);
}

// ============================================================
//  Escribe los 3 canales combinando matiz+brillo (r,g,b en 0-1,
//  ya salidos de hsvToRgb), según si el modo actual usa las
//  ecuaciones reales o el gamma+peso viejo.
// ============================================================
void writeRgb(float r, float g, float b, bool useEquations) {
  if (useEquations) {
    writeChannelRaw(LED_CH_R, duty01_R(powf(r, PERCEPTUAL_GAMMA)));
    writeChannelRaw(LED_CH_G, duty01_G(powf(g, PERCEPTUAL_GAMMA)));
    writeChannelRaw(LED_CH_B, duty01_B(powf(b, PERCEPTUAL_GAMMA)));
  } else {
    writeChannelOld(LED_CH_R, r, PERCEP_WEIGHT_R);
    writeChannelOld(LED_CH_G, g, PERCEP_WEIGHT_G);
    writeChannelOld(LED_CH_B, b, PERCEP_WEIGHT_B);
  }
}

// ============================================================
//  Destellos blancos = número de modo (1-5), para saber en cuál
//  quedó el LED sin necesitar pantalla ni serial.
// ============================================================
void flashModeIndicator(int modeNumber) {
  for (int i = 0; i < modeNumber; i++) {
    writeChannelRaw(LED_CH_R, 1.0f);
    writeChannelRaw(LED_CH_G, 1.0f);
    writeChannelRaw(LED_CH_B, 1.0f);
    delay(90);
    writeChannelRaw(LED_CH_R, 0.0f);
    writeChannelRaw(LED_CH_G, 0.0f);
    writeChannelRaw(LED_CH_B, 0.0f);
    delay(140);
  }
}

// ============================================================
void setup() {
  ledcSetup(LED_CH_R, LED_PWM_FREQ, LED_PWM_BITS);
  ledcSetup(LED_CH_G, LED_PWM_FREQ, LED_PWM_BITS);
  ledcSetup(LED_CH_B, LED_PWM_FREQ, LED_PWM_BITS);
  ledcAttachPin(PIN_LED_R, LED_CH_R);
  ledcAttachPin(PIN_LED_G, LED_CH_G);
  ledcAttachPin(PIN_LED_B, LED_CH_B);

  pinMode(PIN_BUTTON, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_BUTTON), onButtonPress, FALLING);

  setupI2S();

  // Núcleo 0: solo audio/FFT. Núcleo 1 (loop, por defecto en el
  // framework Arduino-ESP32) queda libre para botón + LED.
  xTaskCreatePinnedToCore(audioTask, "audioTask", 8192, NULL, 1, NULL, 0);
}

void loop() {
  static uint32_t lastSeq = 0;
  static unsigned long lastAnimMs = millis();

  uint32_t seq;
  float energy, centroidHz;
  portENTER_CRITICAL(&audioMux);
  seq = audioSeq;
  energy = sharedEnergy;
  centroidHz = sharedCentroidHz;
  portEXIT_CRITICAL(&audioMux);

  // AGC + matiz por centroide: solo se recalculan cuando hay un
  // bloque de audio REALMENTE nuevo (no en cada vuelta de loop(),
  // que ahora puede girar mucho más rápido que la FFT).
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

  // Animación por tiempo real (no por bloque de audio), así los
  // modos 6 y 7 se ven suaves sin importar cuándo llegó el último
  // dato de audio.
  unsigned long nowMs = millis();
  float dtSec = (nowMs - lastAnimMs) / 1000.0f;
  lastAnimMs = nowMs;

  int mode = currentMode;
  bool useEquations = (mode != MODE_SIN_ECUACIONES);

  float hueDeg;
  switch (mode) {
    case MODE_SIN_ECUACIONES:
    case MODE_CON_ECUACIONES:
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

  float r, g, b;
  hsvToRgb(hueDeg, 1.0f, brightnessLevel, r, g, b);
  writeRgb(r, g, b, useEquations);

  if (modeJustChanged) {
    modeJustChanged = false;
    flashModeIndicator(mode + 1);
  }
}
