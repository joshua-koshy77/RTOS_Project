#define BLYNK_TEMPLATE_ID "TMPL3K9g_Hvvf"
#define BLYNK_TEMPLATE_NAME "alert"
#define BLYNK_AUTH_TOKEN "smdZ2uJnO9A2m_rwGPdKapkqolVCB_2M"

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Wire.h>
#include "MAX30105.h"
#include "DHT.h"   // ✅ SAME AS YOUR WORKING CODE

/* WIFI */
#define WIFI_SSID "S23"
#define WIFI_PASS "adi12345"

/* BUZZER */
#define BUZZER_PIN 4

/* DHT SENSOR */
#define DHTPIN 5
#define DHTTYPE DHT11
DHT dht(DHTPIN, DHTTYPE);

/* I2C */
#define MPU_SDA 18
#define MPU_SCL 19
TwoWire I2C_1 = TwoWire(1);
#define MAX_SDA 21
#define MAX_SCL 22

#define MPU6050_ADDR 0x68
#define MIN_IR_VALUE 25000

/* SENSOR */
MAX30105 sensor;
long lastBeat = 0;
float beatsPerMinute = 0;
float spO2 = 0;

int16_t AccX, AccY, AccZ;

/* EVENTS */
typedef enum {
  EVENT_FALL,
  EVENT_HIGH_BPM,
  EVENT_LOW_SPO2,
  EVENT_HIGH_TEMP   // ✅ ADDED
} EventType;

typedef struct {
  EventType type;
  float value;
} EventData;

/* QUEUES */
QueueHandle_t alertQueue;
QueueHandle_t commQueue;

/* ================= FUNCTION DEFINITIONS ================= */
boolean mycheckForBeat(long irValue) {
  static long prevIrValue = 0;
  static boolean prevState = false;

  boolean beatDetected =
    (irValue > prevIrValue + 20) &&
    prevState &&
    (millis() - lastBeat > 300);

  prevIrValue = irValue;
  prevState = (irValue > MIN_IR_VALUE);

  return beatDetected;
}

float calculateSpO2Simple(long redValue, long irValue) {
  float ratio = (float)redValue / (float)irValue;
  float spO2 = 110.0 - (25.0 * ratio);
  return constrain(spO2, 0.0, 100.0);
}

/* ================= FALL TASK ================= */
void fallTask(void *pvParameters) {
  while (1) {

    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x3B);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU6050_ADDR, 6, true);

    AccX = Wire.read() << 8 | Wire.read();
    AccY = Wire.read() << 8 | Wire.read();
    AccZ = Wire.read() << 8 | Wire.read();

    float ax = AccX / 16384.0;
    float ay = AccY / 16384.0;
    float az = AccZ / 16384.0;

    float magnitude = sqrt(ax*ax + ay*ay + az*az);

    if (magnitude > 2.5) {
      Serial.println("🚨 FALL DETECTED!");

      EventData evt = {EVENT_FALL, magnitude};
      xQueueSend(alertQueue, &evt, 0);
      xQueueSend(commQueue, &evt, 0);
    }

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

/* ================= HEART TASK ================= */
void heartTask(void *pvParameters) {
  while (1) {

    sensor.check();

    if (sensor.available()) {

      long irValue = sensor.getIR();
      long redValue = sensor.getRed();
      sensor.nextSample();

      if (irValue < MIN_IR_VALUE) {
        vTaskDelay(pdMS_TO_TICKS(200));
        continue;
      }

      if (mycheckForBeat(irValue)) {
        long delta = millis() - lastBeat;

        if (delta > 300) {
          lastBeat = millis();
          float bpm = 60 / (delta / 1000.0);

          if (bpm > 40 && bpm < 180) {
            beatsPerMinute = bpm;
          }
        }
      }

      spO2 = calculateSpO2Simple(redValue, irValue);

      Serial.printf("BPM: %.2f | SpO2: %.2f\n", beatsPerMinute, spO2);

      if (beatsPerMinute > 120) {
        EventData evt = {EVENT_HIGH_BPM, beatsPerMinute};
        xQueueSend(alertQueue, &evt, 0);
        xQueueSend(commQueue, &evt, 0);
      }

      if (spO2 < 92) {
        EventData evt = {EVENT_LOW_SPO2, spO2};
        xQueueSend(alertQueue, &evt, 0);
        xQueueSend(commQueue, &evt, 0);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

/* ================= TEMPERATURE TASK ================= */
void tempTask(void *pvParameters) {

  while (1) {

    float temp = dht.readTemperature();

    if (isnan(temp)) {
      Serial.println("❌ DHT Failed");
      vTaskDelay(pdMS_TO_TICKS(2000));
      continue;
    }

    Serial.printf("TEMP: %.2f °C\n", temp);

    if (temp > 34.0) {
      EventData evt = {EVENT_HIGH_TEMP, temp};
      xQueueSend(alertQueue, &evt, 0);
      xQueueSend(commQueue, &evt, 0);
    }

    vTaskDelay(pdMS_TO_TICKS(2000));   // IMPORTANT for DHT
  }
}

/* ================= ALERT TASK ================= */
void alertTask(void *pvParameters) {
  EventData evt;

  while (1) {
    if (xQueueReceive(alertQueue, &evt, portMAX_DELAY)) {

      switch (evt.type) {

        case EVENT_FALL:
          for (int i = 0; i < 5; i++) {
            digitalWrite(BUZZER_PIN, HIGH);
            vTaskDelay(pdMS_TO_TICKS(200));
            digitalWrite(BUZZER_PIN, LOW);
            vTaskDelay(pdMS_TO_TICKS(200));
          }
          break;

        case EVENT_HIGH_BPM:
          digitalWrite(BUZZER_PIN, HIGH);
          vTaskDelay(pdMS_TO_TICKS(200));
          digitalWrite(BUZZER_PIN, LOW);
          break;

        case EVENT_LOW_SPO2:
          for (int i = 0; i < 3; i++) {
            digitalWrite(BUZZER_PIN, HIGH);
            vTaskDelay(pdMS_TO_TICKS(300));
            digitalWrite(BUZZER_PIN, LOW);
            vTaskDelay(pdMS_TO_TICKS(200));
          }
          break;

        case EVENT_HIGH_TEMP:
          for (int i = 0; i < 2; i++) {
            digitalWrite(BUZZER_PIN, HIGH);
            vTaskDelay(pdMS_TO_TICKS(500));
            digitalWrite(BUZZER_PIN, LOW);
            vTaskDelay(pdMS_TO_TICKS(300));
          }
          break;
      }
    }
  }
}

/* ================= COMM TASK ================= */
void commTask(void *pvParameters) {

  EventData evt;
  unsigned long lastSend = 0;

  while (1) {

    Blynk.run();

    if (xQueueReceive(commQueue, &evt, 0)) {

      if (millis() - lastSend > 5000) {

        switch (evt.type) {

          case EVENT_FALL:
            Blynk.logEvent("fall_alert", String("🚨 Fall! Acc: ") + evt.value);
            break;

          case EVENT_HIGH_BPM:
            Blynk.logEvent("high_bpm", String("BPM: ") + evt.value);
            break;

          case EVENT_LOW_SPO2:
            Blynk.logEvent("low_spo2", String("SpO2: ") + evt.value);
            break;

          case EVENT_HIGH_TEMP:
            Blynk.logEvent("temp_alert", String("Temp: ") + evt.value);
            break;
        }

        lastSend = millis();
      }
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

/* ================= SETUP ================= */
void setup() {

  Serial.begin(115200);
  pinMode(BUZZER_PIN, OUTPUT);

  Wire.begin(MPU_SDA, MPU_SCL);
  I2C_1.begin(MAX_SDA, MAX_SCL);

  dht.begin();   // ✅ IMPORTANT

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission();

  sensor.begin(I2C_1, I2C_SPEED_FAST);
  sensor.setup(50, 4, 2, 100, 411, 8192);
  sensor.setPulseAmplitudeRed(0x3F);
  sensor.setPulseAmplitudeIR(0x3F);

  Blynk.begin(BLYNK_AUTH_TOKEN, WIFI_SSID, WIFI_PASS);

  alertQueue = xQueueCreate(10, sizeof(EventData));
  commQueue  = xQueueCreate(10, sizeof(EventData));

  xTaskCreatePinnedToCore(fallTask, "Fall", 4096, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(heartTask, "Heart", 4096, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(tempTask, "Temp", 4096, NULL, 1, NULL, 1); // ✅ ADDED
  xTaskCreatePinnedToCore(alertTask, "Alert", 2048, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(commTask, "Comm", 8192, NULL, 2, NULL, 1);
}

void loop() {}