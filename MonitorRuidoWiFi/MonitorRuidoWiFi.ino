/*
 * ============================================================
 *  Monitor de ruido WiFi con dashboard web
 *  ESP32 + Micrófono I2S INMP441
 * ============================================================
 *
 *  El ESP32 crea su propia red WiFi y sirve una página web
 *  con la gráfica del nivel de sonido en tiempo real.
 *
 *  CÓMO USARLO:
 *    1. Sube el sketch y enciende la placa
 *    2. En tu celular/PC conéctate a la red WiFi:
 *         Red:        Microfono-ESP32
 *         Contraseña: 12345678
 *    3. Abre el navegador en:  http://192.168.4.1
 *
 *  Verás el nivel actual en dB y una gráfica de los últimos
 *  60 segundos que se actualiza sola.
 *
 *  Conexiones INMP441 -> ESP32:
 *    VDD->3.3V  GND->GND  SCK->GPIO32  WS->GPIO25
 *    SD->GPIO33  L/R->GND
 */

#include <driver/i2s.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

// ---------------- Red WiFi propia ----------------
const char* AP_SSID = "Microfono-ESP32";
const char* AP_PASS = "12345678";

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

// ---------------- Historial (60 s, 4 valores/seg) ----------------
const int HISTORY_LEN = 240;
float history[HISTORY_LEN];
int historyIndex = 0;
float currentDb = DB_FLOOR;
float maxDb = DB_FLOOR;

int32_t rawSamples[BLOCK_SAMPLES];
WebServer server(80);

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
//  Página principal (HTML + JS incrustados)
// ============================================================
const char PAGINA[] PROGMEM = R"HTML(
<!DOCTYPE html><html><head><meta charset='utf-8'>
<meta name='viewport' content='width=device-width,initial-scale=1'>
<title>Monitor de Ruido</title>
<style>
 body{font-family:sans-serif;background:#111;color:#eee;text-align:center;margin:0;padding:1em}
 #db{font-size:4em;font-weight:bold;color:#4fc3f7}
 #max{color:#f77;font-size:1.2em}
 canvas{width:100%;max-width:700px;background:#1a1a2e;border-radius:8px}
</style></head><body>
<h2>Monitor de Ruido - INMP441</h2>
<div id='db'>-- dB</div>
<div id='max'>max: -- dB</div><br>
<canvas id='c' width='700' height='260'></canvas>
<script>
const cv=document.getElementById('c'),ctx=cv.getContext('2d');
async function tick(){
 try{
  const r=await fetch('/datos');const d=await r.json();
  document.getElementById('db').textContent=d.db.toFixed(1)+' dB';
  document.getElementById('max').textContent='max: '+d.max.toFixed(1)+' dB';
  ctx.clearRect(0,0,700,260);
  ctx.strokeStyle='#333';ctx.fillStyle='#888';ctx.font='11px sans-serif';
  for(let y=30;y<=110;y+=20){const py=250-(y-25)*2.6;
   ctx.beginPath();ctx.moveTo(30,py);ctx.lineTo(700,py);ctx.stroke();
   ctx.fillText(y,4,py+4);}
  ctx.strokeStyle='#4fc3f7';ctx.lineWidth=2;ctx.beginPath();
  d.hist.forEach((v,i)=>{const x=30+i*(670/d.hist.length);
   const y=250-(v-25)*2.6;i?ctx.lineTo(x,y):ctx.moveTo(x,y);});
  ctx.stroke();
 }catch(e){}
 setTimeout(tick,250);
}
tick();
</script></body></html>
)HTML";

void handleRoot() {
  server.send(200, "text/html", PAGINA);
}

// Datos en JSON: nivel actual, máximo e historial
void handleDatos() {
  String json = "{\"db\":" + String(currentDb, 1) +
                ",\"max\":" + String(maxDb, 1) + ",\"hist\":[";
  for (int i = 0; i < HISTORY_LEN; i++) {
    int idx = (historyIndex + i) % HISTORY_LEN;
    json += String(history[idx], 1);
    if (i < HISTORY_LEN - 1) json += ",";
  }
  json += "]}";
  server.send(200, "application/json", json);
}

// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  for (int i = 0; i < HISTORY_LEN; i++) history[i] = DB_FLOOR;

  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("\nRed WiFi creada: %s (clave: %s)\n", AP_SSID, AP_PASS);
  Serial.printf("Abre el navegador en: http://%s\n",
                WiFi.softAPIP().toString().c_str());

  server.on("/", handleRoot);
  server.on("/datos", handleDatos);
  server.begin();

  setupI2S();
}

void loop() {
  static unsigned long lastStore = 0;
  static float peakSinceStore = DB_FLOOR;

  float db = readDb();
  currentDb = db;
  if (db > maxDb) maxDb = db;
  if (db > peakSinceStore) peakSinceStore = db;

  // Guardar el pico de cada intervalo de 250 ms en el historial
  if (millis() - lastStore >= 250) {
    history[historyIndex] = peakSinceStore;
    historyIndex = (historyIndex + 1) % HISTORY_LEN;
    peakSinceStore = DB_FLOOR;
    lastStore = millis();
  }

  server.handleClient();
}
