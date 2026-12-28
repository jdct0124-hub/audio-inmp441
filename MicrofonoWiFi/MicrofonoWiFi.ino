/*
 * ============================================================
 *  Micrófono WiFi (streaming de audio en vivo por UDP)
 *  ESP32 + Micrófono I2S INMP441
 * ============================================================
 *
 *  Transmite el audio del micrófono en vivo por WiFi.
 *  Sirve como monitor de bebé/mascota o intercomunicador.
 *
 *  CÓMO USARLO:
 *    1. Sube el sketch y enciende la placa
 *    2. Conecta tu PC a la red WiFi:
 *         Red:        Microfono-ESP32
 *         Contraseña: 12345678
 *    3. En la PC ejecuta el receptor (Python):
 *
 *    # ---- receptor.py  (pip install pyaudio) ----
 *    import socket, pyaudio
 *    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
 *    s.bind(("0.0.0.0", 12345))
 *    pa = pyaudio.PyAudio()
 *    out = pa.open(format=pyaudio.paInt16, channels=1,
 *                  rate=16000, output=True)
 *    print("Escuchando... Ctrl+C para salir")
 *    while True:
 *        data, _ = s.recvfrom(2048)
 *        out.write(data)
 *    # ---------------------------------------------
 *
 *  Formato: PCM 16 bits, mono, 16 kHz (~32 KB/s, muy holgado
 *  para WiFi). Los paquetes van por broadcast al puerto 12345.
 *
 *  Conexiones INMP441 -> ESP32:
 *    VDD->3.3V  GND->GND  SCK->GPIO32  WS->GPIO25
 *    SD->GPIO33  L/R->GND
 */

#include <driver/i2s.h>
#include <WiFi.h>
#include <WiFiUdp.h>

// ---------------- Red ----------------
const char* AP_SSID   = "Microfono-ESP32";
const char* AP_PASS   = "12345678";
const int   UDP_PORT  = 12345;

// ---------------- Pines ----------------
const int PIN_I2S_SCK = 32;
const int PIN_I2S_WS  = 25;
const int PIN_I2S_SD  = 33;

// ---------------- Audio ----------------
const i2s_port_t I2S_PORT = I2S_NUM_0;
const int SAMPLE_RATE     = 16000;  // suficiente para voz, ahorra ancho de banda
const int BLOCK_SAMPLES   = 256;    // 16 ms por paquete UDP

// Ganancia digital del streaming (subir si se oye muy bajo)
const int GAIN_SHIFT = 3;   // amplifica x8 (2^3)

int32_t rawSamples[BLOCK_SAMPLES];
int16_t pcmSamples[BLOCK_SAMPLES];

WiFiUDP udp;
IPAddress broadcastIP(192, 168, 4, 255);  // toda la red del AP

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
void setup() {
  Serial.begin(115200);
  delay(500);

  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("\nRed WiFi creada: %s (clave: %s)\n", AP_SSID, AP_PASS);
  Serial.printf("Transmitiendo audio UDP al puerto %d\n", UDP_PORT);
  Serial.println("Ejecuta receptor.py en la PC para escuchar");

  setupI2S();
}

void loop() {
  size_t bytesRead = 0;
  i2s_read(I2S_PORT, rawSamples, sizeof(rawSamples), &bytesRead, portMAX_DELAY);
  int count = bytesRead / sizeof(int32_t);
  if (count == 0) return;

  // 24 bits útiles en la parte alta -> PCM de 16 bits con ganancia.
  // (>> 16 daría 16 bits exactos; restamos GAIN_SHIFT para amplificar)
  for (int i = 0; i < count; i++) {
    int32_t s = rawSamples[i] >> (16 - GAIN_SHIFT);
    // Saturar para evitar que la ganancia desborde el int16
    if (s >  32767) s =  32767;
    if (s < -32768) s = -32768;
    pcmSamples[i] = (int16_t)s;
  }

  udp.beginPacket(broadcastIP, UDP_PORT);
  udp.write((uint8_t*)pcmSamples, count * sizeof(int16_t));
  udp.endPacket();
}
