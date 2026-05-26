#define BLYNK_TEMPLATE_ID "TMPL3K9g_Hvvf"
#define BLYNK_TEMPLATE_NAME "alert"
#define BLYNK_AUTH_TOKEN "smdZ2uJnO9A2m_rwGPdKapkqolVCB_2M"

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Wire.h>
#include "MAX30105.h"
#include "DHT.h"

/* WIFI */
#define WIFI_SSID "S23"
#define WIFI_PASS "adi12345"

/* BUZZER */
#define BUZZER_PIN 4

/* DHT */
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
  EVENT_HIGH_TEMP
} EventType;

typedef struct {
  EventType type;
  float value;
} EventData;

/* QUEUES */
QueueHandle_t alertQueue;
QueueHandle_t commQueue;

/* ================= RTOS METRICS ================= */
unsigned long lastFallTime = 0;
unsigned long fallInterval = 0;
unsigned long jitter = 0;

unsigned long execStart = 0;
unsigned long execEnd = 0;
unsigned long executionTime = 0;

unsigned long eventTime = 0;
unsigned long alertTime = 0;
unsigned long responseTime = 0;

int totalExec = 0;
int deadlineMiss = 0;

/* ===== TASK HANDLES ===== */
TaskHandle_t fallTaskHandle;
TaskHandle_t commTaskHandle;

/* ================= HELPERS ================= */

boolean mycheckForBeat(long irValue) {
  static long prevIr = 0;
  static bool prevState = false;

  bool beat = (irValue > prevIr + 20) &&
              prevState &&
              (millis() - lastBeat > 300);

  prevIr = irValue;
  prevState = (irValue > MIN_IR_VALUE);

  return beat;
}

float calculateSpO2Simple(long red, long ir) {
  float ratio = (float)red / (float)ir;
  float spo2 = 110.0 - (25.0 * ratio);
  return constrain(spo2, 0.0, 100.0);
}

/* ================= FALL TASK ================= */

void fallTask(void *pvParameters) {
  while (1) {

    unsigned long now = millis();

    // Scheduling interval
    if (lastFallTime != 0) {
      fallInterval = now - lastFallTime;
      jitter = (fallInterval > 100) ?
               (fallInterval - 100) :
               (100 - fallInterval);
    }
    lastFallTime = now;

    totalExec++;

    execStart = millis();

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

      eventTime = millis();

      EventData evt = {EVENT_FALL, magnitude};
      xQueueSend(alertQueue, &evt, 0);
      xQueueSend(commQueue, &evt, 0);
    }

    execEnd = millis();
    executionTime = execEnd - execStart;

    if (executionTime > 100) {
      deadlineMiss++;
      Serial.print("❌ DEADLINE MISSED by ");
      Serial.print(executionTime - 100);
      Serial.println(" ms");
    }

    // ===== PRINT =====
    Serial.println("\n---- RTOS FALL METRICS ----");
    Serial.print("Interval: "); Serial.println(fallInterval);
    Serial.print("Jitter: "); Serial.println(jitter);
    Serial.print("Execution Time: "); Serial.println(executionTime);

    float missRatio = ((float)deadlineMiss / totalExec) * 100.0;
    Serial.print("Miss Ratio (%): "); Serial.println(missRatio);

    // Stack usage (correct RTOS method)
    Serial.print("Stack (Fall Task): ");
    Serial.println(uxTaskGetStackHighWaterMark(fallTaskHandle));

    Serial.print("Stack (Comm Task): ");
    Serial.println(uxTaskGetStackHighWaterMark(commTaskHandle));

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

/* ================= COMM TASK ================= */

void commTask(void *pvParameters) {

  EventData evt;
  unsigned long lastSend = 0;

  while (1) {

    Blynk.run();

    if (xQueueReceive(commQueue, &evt, 0)) {

      alertTime = millis();
      responseTime = alertTime - eventTime;

      Serial.println("\n==== RTOS ALERT SENT ====");
      Serial.print("Response Time: ");
      Serial.println(responseTime);

      Serial.print("Stack (Comm Task): ");
      Serial.println(uxTaskGetStackHighWaterMark(commTaskHandle));

      if (millis() - lastSend > 5000) {

        if (evt.type == EVENT_FALL) {
          Blynk.logEvent("fall_alert", String("🚨 Fall! Acc: ") + evt.value);
        }

        lastSend = millis();
      }
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

/* ================= OTHER TASKS (UNCHANGED) ================= */

void heartTask(void *pvParameters) {
  while (1) {
    sensor.check();
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

void tempTask(void *pvParameters) {
  while (1) {
    dht.readTemperature();
    vTaskDelay(pdMS_TO_TICKS(2000));
  }
}

void alertTask(void *pvParameters) {
  EventData evt;
  while (1) {
    if (xQueueReceive(alertQueue, &evt, portMAX_DELAY)) {
      digitalWrite(BUZZER_PIN, HIGH);
      vTaskDelay(pdMS_TO_TICKS(200));
      digitalWrite(BUZZER_PIN, LOW);
    }
  }
}

/* ================= SETUP ================= */

void setup() {

  Serial.begin(115200);
  pinMode(BUZZER_PIN, OUTPUT);

  Wire.begin(MPU_SDA, MPU_SCL);
  I2C_1.begin(MAX_SDA, MAX_SCL);
  dht.begin();

  sensor.begin(I2C_1, I2C_SPEED_FAST);
  sensor.setup();

  Blynk.begin(BLYNK_AUTH_TOKEN, WIFI_SSID, WIFI_PASS);

  alertQueue = xQueueCreate(10, sizeof(EventData));
  commQueue  = xQueueCreate(10, sizeof(EventData));

  xTaskCreatePinnedToCore(fallTask, "Fall", 4096, NULL, 1, &fallTaskHandle, 0);
  xTaskCreatePinnedToCore(commTask, "Comm", 8192, NULL, 2, &commTaskHandle, 1);

  xTaskCreatePinnedToCore(alertTask, "Alert", 2048, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(heartTask, "Heart", 4096, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(tempTask, "Temp", 4096, NULL, 1, NULL, 1);
}

void loop() {}