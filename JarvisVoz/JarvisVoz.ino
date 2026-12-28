/*
 * ============================================================
 *  JARVIS - Asistente de voz offline
 *  ESP32 + Micrófono I2S INMP441 + modelo de Edge Impulse
 * ============================================================
 *
 *  Di "Jarvis" para despertarlo (el LED parpadea 2 veces) y
 *  luego un comando: "encender" o "apagar" para controlar la
 *  luz (GPIO 26, sirve para un relé; el LED GPIO 2 la imita).
 *
 *  Todo funciona OFFLINE, sin internet: la red neuronal corre
 *  dentro del ESP32.
 *
 *  ----------------------------------------------------------
 *  ANTES DE COMPILAR - pasos en Edge Impulse (edgeimpulse.com):
 *  ----------------------------------------------------------
 *  1. Crea un proyecto nuevo (tipo Audio)
 *
 *  2. Data acquisition: graba muestras de 1 s a 16 kHz con el
 *     celular/navegador en estas 4 clases (50+ muestras c/u):
 *       jarvis    -> tu di "jarvis" (distintas distancias/tonos)
 *       encender  -> di "encender"
 *       apagar    -> di "apagar"
 *       ruido     -> silencio, TV, música, OTRAS palabras
 *     Consejo: pide a otras personas grabar también; mejora mucho.
 *
 *  3. Impulse design:
 *       - Time series: window 1000 ms, stride 250 ms, 16 kHz
 *       - Processing block: MFCC (audio, valores por defecto)
 *       - Learning block: Classification (Keras)
 *     Entrena (Train) y revisa la precisión (>90% ideal)
 *
 *  4. Deployment: elige "Arduino library", habilita el
 *     "Quantized (int8)" y descarga el .ZIP
 *
 *  5. Arduino IDE: Programa -> Incluir libreria ->
 *     Añadir biblioteca .ZIP -> el zip descargado
 *
 *  6. Cambia el #include de abajo por el nombre de TU proyecto
 *     (mira el nombre del zip: <proyecto>_inferencing.h)
 *  ----------------------------------------------------------
 *
 *  Conexiones INMP441 -> ESP32:
 *    VDD->3.3V  GND->GND  SCK->GPIO32  WS->GPIO25
 *    SD->GPIO33  L/R->GND
 *  Luz/relé: GPIO 26
 */

// ============================================================
// CAMBIAR: pon aquí el include de TU librería exportada
// ============================================================
#include <Audios_inferencing.h>   // librería exportada del proyecto "Audios"

#include <driver/i2s.h>

// ---------------- Pines ----------------
const int PIN_I2S_SCK = 32;
const int PIN_I2S_WS  = 25;
const int PIN_I2S_SD  = 33;
const int PIN_LED     = 2;    // LED integrado (imita la luz)
const int PIN_LUZ     = 26;   // salida para relé/luz real

// ---------------- Nombres de las clases ----------------
// Coinciden EXACTO con las etiquetas del modelo entrenado
const char* LABEL_WAKE    = "Jarvis";
const char* LABEL_ON      = "Encender";
const char* LABEL_OFF     = "Apagar";

// ---------------- Umbrales y tiempos ----------------
const float CONF_WAKE     = 0.80f;   // confianza mínima para "jarvis"
const float CONF_COMMAND  = 0.70f;   // confianza mínima para comandos
const unsigned long COMMAND_WINDOW_MS = 4000;  // tiempo para dar el comando

// ---------------- Audio (del modelo EI) ----------------
// EI_CLASSIFIER_FREQUENCY suele ser 16000; el slice es 1/4 de
// la ventana (250 ms) para inferencia continua
const int SLICE_SAMPLES = EI_CLASSIFIER_SLICE_SIZE;

static int16_t sliceBuffer[EI_CLASSIFIER_SLICE_SIZE];
static int32_t rawSamples[EI_CLASSIFIER_SLICE_SIZE];

// ---------------- Estado ----------------
bool luzOn = false;
bool awake = false;
unsigned long awakeSinceMs = 0;

// ============================================================
void setupI2S() {
  i2s_config_t config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = EI_CLASSIFIER_FREQUENCY,   // 16000 Hz
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_RIGHT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 8,
    .dma_buf_len = 1024,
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
  if (i2s_driver_install(I2S_NUM_0, &config, 0, NULL) != ESP_OK ||
      i2s_set_pin(I2S_NUM_0, &pins) != ESP_OK) {
    Serial.println("Error configurando I2S");
    while (true) delay(1000);
  }
}

// ============================================================
//  Lee un slice de audio del micrófono como PCM de 16 bits
// ============================================================
void captureSlice() {
  size_t bytesRead = 0;
  i2s_read(I2S_NUM_0, rawSamples, sizeof(rawSamples), &bytesRead, portMAX_DELAY);
  int count = bytesRead / sizeof(int32_t);
  for (int i = 0; i < count; i++) {
    sliceBuffer[i] = (int16_t)(rawSamples[i] >> 14);  // con ganancia x4
  }
}

// Callback que Edge Impulse usa para leer el audio
static int getAudioData(size_t offset, size_t length, float* out) {
  numpy::int16_to_float(&sliceBuffer[offset], out, length);
  return 0;
}

// ============================================================
//  Feedback con el LED
// ============================================================
void blinkLed(int times, int ms) {
  bool restore = luzOn;
  for (int i = 0; i < times; i++) {
    digitalWrite(PIN_LED, HIGH); delay(ms);
    digitalWrite(PIN_LED, LOW);  delay(ms);
  }
  digitalWrite(PIN_LED, restore ? HIGH : LOW);
}

void setLuz(bool on) {
  luzOn = on;
  digitalWrite(PIN_LUZ, on ? HIGH : LOW);
  digitalWrite(PIN_LED, on ? HIGH : LOW);
  Serial.printf(">>> LUZ %s\n", on ? "ENCENDIDA" : "APAGADA");
}

// ============================================================
//  Devuelve la confianza de una clase por nombre (-1 si no existe)
// ============================================================
float scoreFor(ei_impulse_result_t* result, const char* label) {
  for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
    if (strcmp(result->classification[i].label, label) == 0) {
      return result->classification[i].value;
    }
  }
  return -1;
}

// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_LUZ, OUTPUT);
  setLuz(false);

  setupI2S();
  run_classifier_init();

  Serial.println("\n=== JARVIS listo ===");
  Serial.println("Di 'jarvis' y luego 'encender' o 'apagar'");
}

void loop() {
  captureSlice();

  signal_t signal;
  signal.total_length = EI_CLASSIFIER_SLICE_SIZE;
  signal.get_data = &getAudioData;

  ei_impulse_result_t result = {0};
  EI_IMPULSE_ERROR err = run_classifier_continuous(&signal, &result, false);
  if (err != EI_IMPULSE_OK) {
    Serial.printf("Error de inferencia: %d\n", err);
    return;
  }

  unsigned long now = millis();

  // DEBUG: cada segundo muestra la clase más probable según el
  // modelo (aunque no llegue al umbral). Quitar cuando esté afinado.
  static unsigned long lastDebugMs = 0;
  if (now - lastDebugMs > 1000) {
    lastDebugMs = now;
    Serial.print("debug: ");
    for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
      Serial.printf("%s=%.2f  ", result.classification[i].label,
                    result.classification[i].value);
    }
    Serial.println();
  }

  // Cerrar la ventana de comando si se agotó el tiempo
  if (awake && now - awakeSinceMs > COMMAND_WINDOW_MS) {
    awake = false;
    Serial.println("(ventana de comando cerrada)");
  }

  if (!awake) {
    // Esperando la palabra clave
    float wake = scoreFor(&result, LABEL_WAKE);
    if (wake >= CONF_WAKE) {
      awake = true;
      awakeSinceMs = now;
      Serial.printf("JARVIS! (%.0f%%) - esperando comando...\n", wake * 100);
      blinkLed(2, 80);
    }
  } else {
    // Despierto: esperando el comando
    float on  = scoreFor(&result, LABEL_ON);
    float off = scoreFor(&result, LABEL_OFF);

    if (on >= CONF_COMMAND && on > off) {
      setLuz(true);
      awake = false;
    } else if (off >= CONF_COMMAND && off > on) {
      setLuz(false);
      awake = false;
    }
  }
}
