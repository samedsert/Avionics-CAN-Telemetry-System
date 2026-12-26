#include <WiFi.h>
#include <HTTPClient.h>

const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
const char* THINGSPEAK_API_KEY = "YOUR_THINGSPEAK_WRITE_API_KEY";

// ESP32 UART2 Pinleri (2. Kart J7 Pin 3 -> RX2, J7 Pin 4 -> TX2)
#define RXD2 16
#define TXD2 17

int can_status = 0;
int servo_deg  = 90;
int servo_us   = 1500;
int temp_c     = -1;
int hum_pct    = -1;
unsigned long pkt_cnt = 0;
bool has_valid_data   = false;

unsigned long last_ts_post = 0;
const unsigned long TS_INTERVAL_MS = 16000; // ThingSpeak ücretsiz plan sınırı (>= 15 sn)

String rx_line = "";

void parseTelemetryLine(String line) {
  line.trim();
  if (!line.startsWith("$TLM,")) return;

  // Format: $TLM,can_online,angle,pulse,temp,hum,pkt
  int idx1 = line.indexOf(',');
  int idx2 = line.indexOf(',', idx1 + 1);
  int idx3 = line.indexOf(',', idx2 + 1);
  int idx4 = line.indexOf(',', idx3 + 1);
  int idx5 = line.indexOf(',', idx4 + 1);
  int idx6 = line.indexOf(',', idx5 + 1);

  if (idx6 == -1) return;

  can_status = line.substring(idx1 + 1, idx2).toInt();
  servo_deg  = line.substring(idx2 + 1, idx3).toInt();
  servo_us   = line.substring(idx3 + 1, idx4).toInt();
  temp_c     = line.substring(idx4 + 1, idx5).toInt();
  hum_pct    = line.substring(idx5 + 1, idx6).toInt();
  pkt_cnt    = line.substring(idx6 + 1).toInt();
  has_valid_data = true;

  Serial.printf("[STM32] CAN:%d | ACI:%d deg (%d us) | SIC:%dC | NEM:%%%d | PKT:%lu\n",
                can_status, servo_deg, servo_us, temp_c, hum_pct, pkt_cnt);
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, RXD2, TXD2);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Wi-Fi baglaniliyor");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWi-Fi Baglandi! IP: " + WiFi.localIP().toString());
}

void loop() {
  // STM32 USART3 hattından gelen verileri tamponla
  while (Serial2.available()) {
    char c = (char)Serial2.read();
    if (c == '\n') {
      parseTelemetryLine(rx_line);
      rx_line = "";
    } else if (c != '\r') {
      rx_line += c;
      if (rx_line.length() > 100) rx_line = "";
    }
  }

  // Her 16 saniyede bir ThingSpeak bulutuna gönder
  if (has_valid_data && (millis() - last_ts_post >= TS_INTERVAL_MS)) {
    last_ts_post = millis();

    if (WiFi.status() == WL_CONNECTED) {
      HTTPClient http;
      String url = "http://api.thingspeak.com/update?api_key=" + String(THINGSPEAK_API_KEY) +
                   "&field1=" + String(servo_deg) +
                   "&field2=" + String(servo_us) +
                   "&field5=" + String(can_status);

      if (temp_c >= 0 && hum_pct >= 0) {
        url += "&field3=" + String(temp_c) + "&field4=" + String(hum_pct);
      }

      http.begin(url);
      int httpCode = http.GET();
      if (httpCode > 0) {
        String payload = http.getString();
        Serial.println("ThingSpeak Gonderildi! Kayit No: " + payload);
      } else {
        Serial.printf("ThingSpeak HTTP Hatasi: %d\n", httpCode);
      }
      http.end();
    } else {
      WiFi.reconnect();
    }
  }
}