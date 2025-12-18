#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <WiFiClientSecure.h>
#include <time.h>

#define TRIG_CUP 14
#define ECHO_CUP 15
#define TRIG_TANK 5
#define ECHO_TANK 21
#define RELAY_PIN 25
#define LED_PIN 2
#define LED_DISABLED_PIN 27

const int CUP_THRESHOLD_CM = 8;
const int TANK_MIN_LEVEL_CM = 13;
const unsigned long SENSOR_TIMEOUT_MS = 2000;
const int MAX_MISS_COUNT = 10; 
const int MAX_TANK_MISS = 10;
const int TANK_HISTORY_SIZE = 5;

const int ledFreq = 5000;
const int ledResolution = 8;

volatile bool isDispenserActive = true;
volatile bool pumpOn = false;
volatile long lastValidTank = -1;
volatile long lastValidCup = -1;

long tankHistory[TANK_HISTORY_SIZE] = {0};
int tankIndex = 0;
int missCount = 0;
int tankMissCount = 0;
unsigned long lastCupTime = 0;
unsigned long lastTankTime = 0;
long tankLevelBeforePump = -1;
unsigned long pumpStartTime = 0;

const char* ssid = "kawsar"; 
const char* password = "kautsarkeren"; 
const char* mqttServer = "ba1ffdea39484ef399e4707afad42c09.s1.eu.hivemq.cloud"; 
const int mqttPort = 8883; 
const char* mqtt_user = "kautsar"; 
const char* mqtt_pass = "Kautsar12"; 

WiFiClientSecure secureClient;
PubSubClient client(secureClient);

TaskHandle_t TaskSensorHandle;
TaskHandle_t TaskIoTHandle;

long readDistanceCM(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW); delayMicroseconds(2);
  digitalWrite(trigPin, HIGH); delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long duration = pulseIn(echoPin, HIGH, 25000); 
  if (duration == 0) return -1;
  return duration * 0.0343 / 2;
}

long getMedianTank() {
  long sorted[TANK_HISTORY_SIZE];
  memcpy(sorted, tankHistory, sizeof(sorted));
  for (int i = 0; i < TANK_HISTORY_SIZE - 1; i++) {
    for (int j = i + 1; j < TANK_HISTORY_SIZE; j++) {
      if (sorted[j] < sorted[i]) {
        long temp = sorted[i];
        sorted[i] = sorted[j];
        sorted[j] = temp;
      }
    }
  }
  return sorted[TANK_HISTORY_SIZE / 2];
}

void updateStatusLed() {
  digitalWrite(LED_DISABLED_PIN, isDispenserActive ? LOW : HIGH);
}

void publishTankLevelMQTT() {
  StaticJsonDocument<128> doc;
  doc["tank_level_cm"] = (long)lastValidTank;
  char timeStr[25]; struct tm timeinfo;
  if (getLocalTime(&timeinfo)) strftime(timeStr, sizeof(timeStr), "%Y-%m-%d %H:%M:%S", &timeinfo);
  doc["timestamp"] = (timeinfo.tm_year > 70) ? timeStr : "unknown";
  char buffer[128]; serializeJson(doc, buffer);
  client.publish("dispenser/level", buffer);
}

void publishWaterUsageMQTT(unsigned long duration) {
  StaticJsonDocument<128> doc;
  doc["duration_ms"] = duration;
  char timeStr[25]; struct tm timeinfo;
  if (getLocalTime(&timeinfo)) strftime(timeStr, sizeof(timeStr), "%Y-%m-%d %H:%M:%S", &timeinfo);
  doc["timestamp"] = (timeinfo.tm_year > 70) ? timeStr : "unknown";
  char buffer[128]; serializeJson(doc, buffer);
  client.publish("dispenser/penggunaan", buffer);
}

void printWaterUsedAndTime() {
  if (tankLevelBeforePump > 0 && lastValidTank > 0) {
    long used = lastValidTank - tankLevelBeforePump;
    if (used < 0) used = 0;
    unsigned long duration = millis() - pumpStartTime;
    Serial.printf("💧 Pakai: %ld cm | ⏱️ %ld ms\n", used, duration);
    publishWaterUsageMQTT(duration);
  }
  tankLevelBeforePump = -1; pumpStartTime = 0;
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  StaticJsonDocument<200> doc;
  deserializeJson(doc, payload, length);
  if (doc.containsKey("active")) {
    isDispenserActive = doc["active"];
    updateStatusLed();
    if (!isDispenserActive && pumpOn) {
       digitalWrite(RELAY_PIN, LOW);
       pumpOn = false;
       ledcWrite(LED_PIN, 0);
       printWaterUsedAndTime();
    }
  }
}

void TaskSensorLogic(void * pvParameters) {
  ledcAttach(LED_PIN, ledFreq, ledResolution);
  int brightness = 0;
  int fade = 5;

  for (;;) {
    unsigned long now = millis();
    
    long cupRaw = readDistanceCM(TRIG_CUP, ECHO_CUP);
    long tankRaw = readDistanceCM(TRIG_TANK, ECHO_TANK);

    if (cupRaw > 0) { lastValidCup = cupRaw; lastCupTime = now; }
    else if (now - lastCupTime > SENSOR_TIMEOUT_MS) { lastValidCup = -1; }

    if (tankRaw > 0) {
      tankHistory[tankIndex] = tankRaw;
      tankIndex = (tankIndex + 1) % TANK_HISTORY_SIZE;
      lastValidTank = getMedianTank();
      lastTankTime = now;
      tankMissCount = 0;
    } else {
      tankMissCount++;
      if (tankMissCount >= MAX_TANK_MISS && now - lastTankTime > SENSOR_TIMEOUT_MS) lastValidTank = -1;
    }

    bool isCupDetected = (lastValidCup > 0 && lastValidCup <= CUP_THRESHOLD_CM);
    bool isWaterSufficient = (lastValidTank > 0 && lastValidTank <= TANK_MIN_LEVEL_CM);

    if (!isWaterSufficient) {
      if (pumpOn) {
        digitalWrite(RELAY_PIN, LOW); pumpOn = false;
        printWaterUsedAndTime();
      }
    } else if (isCupDetected && isDispenserActive) {
      missCount = 0; 
      if (!pumpOn) {
        digitalWrite(RELAY_PIN, HIGH);
        pumpOn = true;
        tankLevelBeforePump = lastValidTank;
        pumpStartTime = millis();
      }
    } else if (pumpOn) {
      if (!isCupDetected) missCount++; else missCount = 0; 
      if (missCount >= MAX_MISS_COUNT || !isDispenserActive) {
        digitalWrite(RELAY_PIN, LOW); pumpOn = false;
        printWaterUsedAndTime();
        missCount = 0;
      }
    }

    if (pumpOn) {
      brightness += fade;
      if (brightness <= 0 || brightness >= 255) fade = -fade;
      ledcWrite(LED_PIN, brightness);
    } else {
      brightness = 0;
      ledcWrite(LED_PIN, 0);
    }

    vTaskDelay(30 / portTICK_PERIOD_MS);
  }
}

void TaskIoTLogic(void * pvParameters) {
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) vTaskDelay(500 / portTICK_PERIOD_MS);
  
  configTime(7 * 3600, 0, "pool.ntp.org");
  secureClient.setInsecure();
  client.setServer(mqttServer, mqttPort);
  client.setCallback(mqttCallback);

  unsigned long lastPub = 0;

  for (;;) {
    if (!client.connected()) {
      if (client.connect("ESP32_Dispenser", mqtt_user, mqtt_pass)) {
        client.subscribe("dispenser/control");
      }
    }
    client.loop();

    if (millis() - lastPub >= 10000) {
      publishTankLevelMQTT();
      lastPub = millis();
    }
    vTaskDelay(100 / portTICK_PERIOD_MS);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_CUP, OUTPUT); pinMode(ECHO_CUP, INPUT);
  pinMode(TRIG_TANK, OUTPUT); pinMode(ECHO_TANK, INPUT);
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(LED_DISABLED_PIN, OUTPUT);
  
  digitalWrite(RELAY_PIN, LOW);
  updateStatusLed();

  xTaskCreatePinnedToCore(TaskSensorLogic, "SensorTask", 10000, NULL, 2, &TaskSensorHandle, 1);
  xTaskCreatePinnedToCore(TaskIoTLogic, "IoTTask", 10000, NULL, 1, &TaskIoTHandle, 0);
}

void loop() {
  vTaskDelete(NULL); 
}