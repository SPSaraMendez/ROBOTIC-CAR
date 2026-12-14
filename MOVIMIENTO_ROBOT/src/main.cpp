/*
 * =====================================================
 * CARRITO ROBÓTICO CON BRAZO - ESP32 30 PINES + FreeRTOS
 * CONFIGURACIÓN COMPLETA CORREGIDA CON ENTRADAS DIRECTAS
 * MPU6050 (26/21) + POT + ODOMETRÍA + SERVOS DETECTADOS
 * =====================================================
 */

#include <Arduino.h>
#include <HardwareSerial.h>

#if !defined(Serial) && defined(HAVE_HWSERIAL0)
  extern HardwareSerial Serial;
#endif

#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <ESP32Servo.h>

// =====================================================
// WIFI
// =====================================================
#define WIFI_SSID     "Galaxy A26 5G 2945"
#define WIFI_PASSWORD "123456789"

#define AP_SSID       "CarritoRobot"
#define AP_PASSWORD   "robot1234"

// =====================================================
// MOTORES
// =====================================================
#define MOT_GLOBAL_PWM   18

// MOTOR 1
#define M1_IN1 32
#define M1_IN2 25

// MOTOR 2
#define M2_IN1 14
#define M2_IN2 27

// MOTOR 3
#define M3_IN1 22 
#define M3_IN2 23

// MOTOR 4
#define M4_IN1 19
#define M4_IN2 4

// =====================================================
// SERVOS
// =====================================================
#define SERVO_BASE_PIN   33
#define SERVO_ART1_PIN   13
#define SERVO_ART23_PIN  12
#define SERVO_PINZA_PIN  15

// =====================================================
// POTENCIOMETRO
// =====================================================
#define POT_PIN 34

// =====================================================
// MPU6050 - PINES OBLIGATORIOS (SDA=26, SCL=21)
// =====================================================
#define SDA_PIN 26
#define SCL_PIN 21

// =====================================================
// CONSTANTES FÍSICAS (ODOMETRÍA DIFFERENTIAL)
// =====================================================
const float RADIO_RUEDA = 3.2f;       // cm
const float DISTANCIA_RUEDAS = 15.5f; // cm
const float MAX_RAD_SEG = 21.0f;      // rad/s máxima

// =====================================================
// PWM ASIGNACIONES
// =====================================================
#define PWM_FREQ       1000
#define PWM_RESOLUTION 8
#define CH_GLOBAL      0

// =====================================================
// OBJETOS GLOBALES
// =====================================================
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

Adafruit_MPU6050 mpu;
TwoWire I2C_MPU = TwoWire(0);

Servo servoBase;
Servo servoArt1;
Servo servoArt23;
Servo servoPinza;

SemaphoreHandle_t xMutex;

// =====================================================
// ESTADO DEL ROBOT
// =====================================================
struct EstadoRobot {
  int velIzq = 0;
  int velDer = 0;

  int servoBaseGrados = 90;
  int servoArt1Grados = 90;
  int servoArt23Grados = 90;
  int servoPinzaGrados = 90;

  float accelX = 0; float accelY = 0; float accelZ = 0;
  float gyroX = 0;  float gyroY = 0;  float gyroZ = 0;

  int potValor = 0;
  float potAngulo = 0;

  float velocidadLineal = 0; 
  float velocidadGiro = 0;   

  bool mpuDisponible = false;
} robot;

TaskHandle_t hMotores;
TaskHandle_t hBrazo;
TaskHandle_t hSensores;
TaskHandle_t hWifi;

// =====================================================
// TAREA MOTORES (Core 1)
// =====================================================
void tareaMotores(void *pvParameters) {
  int vi = 0, vd = 0;
  uint8_t contadorCiclos = 0;

  while (true) {
    if (xSemaphoreTake(xMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      vi = robot.velIzq; 
      vd = robot.velDer;
      xSemaphoreGive(xMutex);
    }

    vi = constrain(vi, -100, 100);
    vd = constrain(vd, -100, 100);

    int maxVel = max(abs(vi), abs(vd));
    ledcWrite(CH_GLOBAL, map(maxVel, 0, 100, 0, 255));

    uint8_t dutyIzq = (maxVel > 0) ? (abs(vi) * 5 / maxVel) : 0;
    uint8_t dutyDer = (maxVel > 0) ? (abs(vd) * 5 / maxVel) : 0;

    if (vi > 0 && contadorCiclos < dutyIzq) {
      digitalWrite(M1_IN1, HIGH); digitalWrite(M1_IN2, LOW);
      digitalWrite(M2_IN1, HIGH); digitalWrite(M2_IN2, LOW);
    }
    else if (vi < 0 && contadorCiclos < dutyIzq) {
      digitalWrite(M1_IN1, LOW); digitalWrite(M1_IN2, HIGH);
      digitalWrite(M2_IN1, LOW); digitalWrite(M2_IN2, HIGH);
    }
    else {
      digitalWrite(M1_IN1, LOW); digitalWrite(M1_IN2, LOW);
      digitalWrite(M2_IN1, LOW); digitalWrite(M2_IN2, LOW);
    }

    if (vd > 0 && contadorCiclos < dutyDer) {
      digitalWrite(M3_IN1, HIGH); digitalWrite(M3_IN2, LOW);
      digitalWrite(M4_IN1, HIGH); digitalWrite(M4_IN2, LOW);
    }
    else if (vd < 0 && contadorCiclos < dutyDer) {
      digitalWrite(M3_IN1, LOW); digitalWrite(M3_IN2, HIGH);
      digitalWrite(M4_IN1, LOW); digitalWrite(M4_IN2, HIGH);
    }
    else {
      digitalWrite(M3_IN1, LOW); digitalWrite(M3_IN2, LOW);
      digitalWrite(M4_IN1, LOW); digitalWrite(M4_IN2, LOW);
    }

    contadorCiclos = (contadorCiclos + 1) % 5;
    vTaskDelay(pdMS_TO_TICKS(4));
  }
}

// =====================================================
// TAREA BRAZO (Core 1) - CON TIMERS INTEGRADOS
// =====================================================
void tareaBrazo(void *pvParameters) {
  int lastBase = -1, lastArt1 = -1, lastArt23 = -1, lastPinza = -1;

  while (true) {
    int b = 90, a1 = 90, a23 = 90, p = 90;

    if (xSemaphoreTake(xMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      b = robot.servoBaseGrados; a1 = robot.servoArt1Grados;
      a23 = robot.servoArt23Grados; p = robot.servoPinzaGrados;
      xSemaphoreGive(xMutex);
    }

    if (b != lastBase) { servoBase.write(b); lastBase = b; }
    if (a1 != lastArt1) { servoArt1.write(a1); lastArt1 = a1; }
    if (a23 != lastArt23) { servoArt23.write(a23); lastArt23 = a23; }
    if (p != lastPinza) { servoPinza.write(p); lastPinza = p; }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// =====================================================
// TAREA SENSORES (Core 0)
// =====================================================
void tareaSensores(void *pvParameters) {
  sensors_event_t a, g, temp;

  while (true) {
    float ax = 0, ay = 0, az = 0;
    float gx = 0, gy = 0, gz = 0;
    int potRaw = 0;
    float potAng = 0;
    int v_izq_actual = 0, v_der_actual = 0;

    if (robot.mpuDisponible) {
      if (xSemaphoreTake(xMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        mpu.getEvent(&a, &g, &temp);
        ax = a.acceleration.x; ay = a.acceleration.y; az = a.acceleration.z;
        gx = g.gyro.x; gy = g.gyro.y; gz = g.gyro.z;
        xSemaphoreGive(xMutex);
      }
    }

    potRaw = analogRead(POT_PIN);
    float anguloReal = (potRaw / 4095.0f) * 180.0f;
    potAng = (anguloReal / 159.0f) * 180.0f; 
    if (potAng > 180.0f) potAng = 180.0f;
    if (potAng < 0.0f) potAng = 0.0f;

    if (xSemaphoreTake(xMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      v_izq_actual = robot.velIzq;
      v_der_actual = robot.velDer;
      xSemaphoreGive(xMutex);
    }

    float omega_rueda_izq = (v_izq_actual / 100.0f) * MAX_RAD_SEG;
    float omega_rueda_der = (v_der_actual / 100.0f) * MAX_RAD_SEG;
    float v_lineal_izq = omega_rueda_izq * RADIO_RUEDA;
    float v_lineal_der = omega_rueda_der * RADIO_RUEDA;
    float v_lineal_robot = (v_lineal_der + v_lineal_izq) / 2.0f;                  
    float v_angular_rad = (v_lineal_der - v_lineal_izq) / DISTANCIA_RUEDAS;       
    float v_angular_grados = v_angular_rad * (180.0f / PI);                      

    if (xSemaphoreTake(xMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      robot.accelX = ax; robot.accelY = ay; robot.accelZ = az;
      robot.gyroX = gx; robot.gyroY = gy; robot.gyroZ = gz;
      robot.potValor = potRaw; robot.potAngulo = potAng;
      robot.velocidadLineal = v_lineal_robot;
      robot.velocidadGiro = v_angular_grados;
      xSemaphoreGive(xMutex);
    }

    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

// =====================================================
// TAREA WIFI (WebSocket OUT - Core 0)
// =====================================================
void tareaWifi(void *pvParameters) {
  while (true) {
    if (ws.count() > 0) {
      StaticJsonDocument<384> doc;

      if (xSemaphoreTake(xMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        doc["ax"] = robot.accelX; doc["ay"] = robot.accelY; doc["az"] = robot.accelZ;
        doc["gx"] = robot.gyroX; doc["gy"] = robot.gyroY; doc["gz"] = robot.gyroZ;
        doc["pot"] = robot.potAngulo;
        doc["v_lin"] = robot.velocidadLineal;
        doc["v_gir"] = robot.velocidadGiro;
        doc["vi"] = robot.velIzq;  // Devuelve estado real a los bloques del HTML
        doc["vd"] = robot.velDer;
        xSemaphoreGive(xMutex);
      }

      String msg;
      serializeJson(doc, msg);
      ws.textAll(msg);
    }
    vTaskDelay(pdMS_TO_TICKS(150));
  }
}

// =====================================================
// WEBSOCKET IN (Soporta directamente vi y vd procesados)
// =====================================================
void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_DATA) {
    AwsFrameInfo *info = (AwsFrameInfo *)arg;
    if (info->opcode == WS_TEXT) {
      data[len] = 0;
      StaticJsonDocument<512> doc;
      if (deserializeJson(doc, (char *)data)) return;

      if (xSemaphoreTake(xMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        if (doc.containsKey("vi"))  robot.velIzq = constrain((int)doc["vi"], -100, 100);
        if (doc.containsKey("vd"))  robot.velDer = constrain((int)doc["vd"], -100, 100);
        if (doc.containsKey("sb"))  robot.servoBaseGrados = constrain((int)doc["sb"], 0, 180);
        if (doc.containsKey("sa1")) robot.servoArt1Grados = constrain((int)doc["sa1"], 0, 180);
        if (doc.containsKey("sa2")) robot.servoArt23Grados = constrain((int)doc["sa2"], 0, 180);
        if (doc.containsKey("sp"))  robot.servoPinzaGrados = constrain((int)doc["sp"], 0, 180);
        xSemaphoreGive(xMutex);
      }
    }
  }
}

// =====================================================
// SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  xMutex = xSemaphoreCreateMutex();

  pinMode(M1_IN1, OUTPUT); pinMode(M1_IN2, OUTPUT);
  pinMode(M2_IN1, OUTPUT); pinMode(M2_IN2, OUTPUT);
  pinMode(M3_IN1, OUTPUT); pinMode(M3_IN2, OUTPUT);
  pinMode(M4_IN1, OUTPUT); pinMode(M4_IN2, OUTPUT);

  // Inicializar Motores en canal 0
  ledcSetup(CH_GLOBAL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(MOT_GLOBAL_PWM, CH_GLOBAL);
  ledcWrite(CH_GLOBAL, 0);

  // Reservar Timers específicos para servos y evitar congelamiento por colisión
  ESP32PWM::allocateTimer(0); 
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2); 
  ESP32PWM::allocateTimer(3);

  servoBase.setPeriodHertz(50); 
  servoArt1.setPeriodHertz(50);
  servoArt23.setPeriodHertz(50); 
  servoPinza.setPeriodHertz(50);

  // Forzar a la base a usar un Timer totalmente aislado si los canales lógicos chocan
  servoBase.attach(SERVO_BASE_PIN, 500, 2400);
  servoArt1.attach(SERVO_ART1_PIN, 500, 2400);
  servoArt23.attach(SERVO_ART23_PIN, 500, 2400);
  servoPinza.attach(SERVO_PINZA_PIN, 500, 2400);

  servoBase.write(90); servoArt1.write(90); servoArt23.write(90); servoPinza.write(90);

  I2C_MPU.begin(SDA_PIN, SCL_PIN, 400000); 
  delay(250); 

  if (mpu.begin(0x68, &I2C_MPU)) {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    robot.mpuDisponible = true;
  } else {
    robot.mpuDisponible = false;
  }

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  int intentos = 0;
  while (WiFi.status() != WL_CONNECTED && intentos < 15) {
    delay(500); intentos++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[STA] IP: "); Serial.println(WiFi.localIP());
  } else {
    WiFi.softAP(AP_SSID, AP_PASSWORD);
    Serial.print("[AP] IP: "); Serial.println(WiFi.softAPIP());
  }

  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *req) {
    req->send(200, "text/html", "<h2>ESP32 OK</h2>");
  });
  server.begin();

  // Despliegue asíncrono balanceado por núcleos
  xTaskCreatePinnedToCore(tareaMotores, "Motores", 4096, NULL, 3, &hMotores, 1);
  xTaskCreatePinnedToCore(tareaBrazo, "Brazo", 4096, NULL, 2, &hBrazo, 1);
  xTaskCreatePinnedToCore(tareaSensores, "Sensores", 4096, NULL, 2, &hSensores, 0);
  xTaskCreatePinnedToCore(tareaWifi, "Wifi", 4096, NULL, 1, &hWifi, 0);
}

void loop() {
  ws.cleanupClients();
  vTaskDelay(pdMS_TO_TICKS(500));
}