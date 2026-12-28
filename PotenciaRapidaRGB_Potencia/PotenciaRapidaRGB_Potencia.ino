/*
 * ============================================================
 *  LED RGB solo por POTENCIA (sin matiz por frecuencia)
 *  ESP32 + Micrófono I2S INMP441
 * ============================================================
 *
 *  Versión simplificada de PotenciaRapidaRGB_FFT.ino: no hay FFT
 *  ni matiz por centroide espectral, solo la potencia (RMS) del
 *  sonido, igual que la v. de un solo LED (PotenciaRapida.ino),
 *  pero aplicada a los 3 canales con las ecuaciones REALES
 *  medidas con la LDR (BarridoRGB_LDR.ino + ajustar_ecuaciones.py)
 *  en vez de un gamma/peso adivinado.
 *
 *  Auto-rango de potencia (AGC), sin calibración de 30 s: la
 *  referencia sigue el volumen reciente todo el rato, igual que
 *  el brillo en la versión FFT.
 *
 *  El matiz (qué color) queda correlacionado DIRECTAMENTE al
 *  volumen actual: silencio/bajo -> rojo, fuerte -> violeta (mismo
 *  orden que la v. FFT). Se probó que el color saliera de "qué
 *  combinación real midió tal iluminancia" pero el ajuste da mucho
 *  error (25-27%, ver ajustar_color_por_potencia.py): muchas
 *  combinaciones muy distintas de color dan la misma iluminancia
 *  total, así que no hay una única respuesta "correcta". Por eso
 *  el matiz se deriva directo del volumen, y las ecuaciones reales
 *  solo calibran cuánto duty hace falta por canal para lograr ESE
 *  color con la intensidad correcta en este LED específico.
 *
 *  Conexiones INMP441 -> ESP32:
 *    VDD->3.3V  GND->GND  SCK->GPIO32  WS->GPIO25
 *    SD->GPIO33  L/R->GND
 *
 *  Conexiones LED RGB -> ESP32:
 *    R->GPIO26  G->GPIO27  B->GPIO14 (ánodo común -> 3.3V)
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
const bool COMMON_ANODE = true;   // ánodo a 3.3V, pines a GND encienden

// ---------------- Audio ----------------
const i2s_port_t I2S_PORT = I2S_NUM_0;
const int SAMPLE_RATE   = 48000;
const int BLOCK_SAMPLES = 256;    // 5.3 ms -> ~187 actualizaciones/seg

// ---------------- Ganancia automática (AGC) ----------------
const float AGC_DECAY    = 0.995f;   // qué tan rápido baja la referencia
const float AGC_MINIMUM  = 60.0f;    // referencia mínima (RMS crudo, no
                                      // la escala de magnitud FFT de la
                                      // v. anterior: son unidades distintas)

// Compuerta de silencio: por debajo de esto se fuerza brillo=0 SIN
// importar el cociente del AGC. Sin esto, si el ruido ambiente anda
// cerca del piso del AGC, el cociente energía/piso nunca baja de
// verdad y el LED parece "no apagar nunca / no adaptarse".
const float SILENCE_RMS  = 25.0f;

const float BRIGHT_DECAY = 0.45f;    // caída visual del brillo (loop 4x
                                      // más rápido que la v. FFT, decae
                                      // más agresivo para verse parecido)

// Gamma perceptual: el ojo es mucho más sensible a cambios cerca de
// la oscuridad que cerca del brillo máximo. Se aplica ANTES de las
// ecuaciones reales (que están calibradas en unidades físicas, no
// perceptuales).
const float PERCEPTUAL_GAMMA = 2.2f;

// ---------------- Matiz (sin frecuencia, solo potencia) ----------------
// No hay FFT en esta versión, así que el color no puede venir del
// centroide espectral. Probamos que el color saliera de "qué
// combinación real midió tal iluminancia" (ajustar_color_por_
// potencia.py), pero el ajuste da mucho error (25-27%): muchas
// combinaciones muy distintas de color dan la MISMA iluminancia
// total, así que no hay una única "combinación correcta" por
// nivel. En vez de eso, el matiz queda DIRECTAMENTE correlacionado
// al volumen actual (silencio/grave->rojo, fuerte->violeta, mismo
// orden que la v. FFT), y ESE color ya calibrado por canal con las
// ecuaciones reales. Determinista: mismo volumen, mismo color.
const float HUE_SPAN = 280.0f;  // grados: 0=rojo(silencio) .. 280=violeta(fuerte)

// Por debajo de esto se fuerza duty=0 (los polinomios traen un
// pequeño término constante que si no, deja un brillo residual).
const float DUTY_OFF_THRESHOLD = 0.01f;

// El matiz NO usa el mismo nivel rápido que el brillo: si usara el
// mismo, como el brillo cae rápido para marcar el golpe, el matiz
// pasaría casi todo el tiempo pegado al extremo grave (rojo) y solo
// destellaría al extremo agudo en los picos -pocos colores-. En vez
// de eso, el matiz sigue una versión MUY suavizada de la potencia
// (la tendencia de los últimos segundos), así recorre el arcoíris
// despacio según qué tan fuerte viene la canción en general,
// mientras el brillo rápido sigue marcando el ritmo por separado.
const float HUE_LEVEL_SMOOTHING = 0.0015f;  // 0-1, más chico = más lento

const int LED_PWM_FREQ = 5000;
const int LED_PWM_BITS = 12;
const int LED_DUTY_MAX = (1 << LED_PWM_BITS) - 1;
const int LED_CH_R = 0;
const int LED_CH_G = 1;
const int LED_CH_B = 2;

// ---------------- Buffers y estado ----------------
int32_t rawSamples[BLOCK_SAMPLES];
float agcReference = AGC_MINIMUM;
float brightnessLevel = 0.0f;
float huePowerLevel = 0.0f;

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
//  Lee un bloque y devuelve su RMS (potencia). Una sola pasada:
//  var(x) = E[x^2] - E[x]^2, RMS = sqrt(var).
// ============================================================
float readRms() {
  size_t bytesRead = 0;
  i2s_read(I2S_PORT, rawSamples, sizeof(rawSamples), &bytesRead, portMAX_DELAY);
  int count = bytesRead / sizeof(int32_t);
  if (count == 0) return 0.0f;

  float sum = 0, sumSquares = 0;
  for (int i = 0; i < count; i++) {
    float s = (float)(rawSamples[i] >> 14);
    sum += s;
    sumSquares += s * s;
  }
  float mean = sum / count;
  float variance = sumSquares / count - mean * mean;
  return (variance > 0.0f) ? sqrtf(variance) : 0.0f;
}

// ============================================================
//  Ecuaciones medidas (brillo deseado 0-1 -> duty 0-1), una por
//  canal, ajustadas con datos reales de LDR (BarridoRGB_LDR.ino +
//  ajustar_ecuaciones.py, barrido de 729 combinaciones).
// ============================================================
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
void writeChannelRaw(int channel, float duty01) {
  int duty = (int)(constrain(duty01, 0.0f, 1.0f) * LED_DUTY_MAX);
  if (COMMON_ANODE) duty = LED_DUTY_MAX - duty;
  ledcWrite(channel, duty);
}

// ============================================================
void setup() {
  ledcSetup(LED_CH_R, LED_PWM_FREQ, LED_PWM_BITS);
  ledcSetup(LED_CH_G, LED_PWM_FREQ, LED_PWM_BITS);
  ledcSetup(LED_CH_B, LED_PWM_FREQ, LED_PWM_BITS);
  ledcAttachPin(PIN_LED_R, LED_CH_R);
  ledcAttachPin(PIN_LED_G, LED_CH_G);
  ledcAttachPin(PIN_LED_B, LED_CH_B);
  setupI2S();
}

void loop() {
  float energy = readRms();

  // AGC: la referencia sigue el volumen reciente, así el rango de
  // potencia se auto-ajusta todo el rato (sin calibración previa).
  agcReference *= AGC_DECAY;
  if (energy > agcReference) agcReference = energy;
  if (agcReference < AGC_MINIMUM) agcReference = AGC_MINIMUM;

  float target = (energy < SILENCE_RMS) ? 0.0f : constrain(energy / agcReference, 0.0f, 1.0f);
  if (target > brightnessLevel) {
    brightnessLevel = target;          // ataque inmediato
  } else {
    brightnessLevel *= BRIGHT_DECAY;   // caída rápida
  }

  // Matiz: tendencia LENTA de la potencia (no el pulso rápido), para
  // que el color recorra el arcoíris a lo largo de la canción en vez
  // de quedar pegado a un extremo.
  huePowerLevel += HUE_LEVEL_SMOOTHING * (target - huePowerLevel);
  float hueDeg = huePowerLevel * HUE_SPAN;

  float r, g, b;
  hsvToRgb(hueDeg, 1.0f, brightnessLevel, r, g, b);

  // Gamma perceptual primero (qué tan apagado debe VERSE), después
  // la ecuación real de cada canal (cuánto duty hace falta en ESTE
  // LED para lograr ese tanto de luz).
  writeChannelRaw(LED_CH_R, duty01_R(powf(r, PERCEPTUAL_GAMMA)));
  writeChannelRaw(LED_CH_G, duty01_G(powf(g, PERCEPTUAL_GAMMA)));
  writeChannelRaw(LED_CH_B, duty01_B(powf(b, PERCEPTUAL_GAMMA)));
}
