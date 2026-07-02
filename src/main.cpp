#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <Wire.h>

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

#define BOARD_ID 1

// =========================
// HARDWARE
// =========================
const int buttonPin = 32;
Adafruit_MPU6050 mpu;

// =========================
// ESP-NOW
// =========================
uint8_t broadcastAddress[] = {0xEC, 0xE3, 0x34, 0x49, 0x03, 0xD0};

typedef struct {
    float x;
    float y;
    float z;
    int c;
} myData;

myData Data;

esp_now_peer_info_t peerInfo;

// =========================
// FILTRO / ESTADO
// =========================
float angleX = 0;
float angleY = 0;
float angleZ = 0;

float offsetX = 0;
float offsetY = 0;
float offsetZ = 0;

// Bias sensores
float gyroBiasX = 0;
float gyroBiasY = 0;
float gyroBiasZ = 0;

float accBiasX = 0;
float accBiasY = 0;
float accBiasZ = 0;

// leituras
float ax, ay, az;
float gx, gy, gz;

// tempo
uint64_t lastMicros = 0;
const uint32_t SAMPLE_PERIOD = 10000; // 100 Hz

// filtro complementar
const float alpha = 0.98;

// média amostras
const int NUM_SAMPLES = 10;

// =========================
// ESP-NOW CALLBACK
// =========================
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status)
{
    Serial.print("ESP-NOW: ");
    Serial.println(status == ESP_NOW_SEND_SUCCESS ? "OK" : "ERRO");
}

// =========================
// LEITURA SENSOR
// =========================
void readMPU()
{
    float sumAX = 0, sumAY = 0, sumAZ = 0;
    float sumGX = 0, sumGY = 0, sumGZ = 0;

    sensors_event_t a, g, temp;

    for(int i = 0; i < NUM_SAMPLES; i++)
    {
        mpu.getEvent(&a, &g, &temp);

        sumAX += a.acceleration.x;
        sumAY += a.acceleration.y;
        sumAZ += a.acceleration.z;

        sumGX += g.gyro.x;
        sumGY += g.gyro.y;
        sumGZ += g.gyro.z;
    }

    ax = sumAX / NUM_SAMPLES;
    ay = sumAY / NUM_SAMPLES;
    az = sumAZ / NUM_SAMPLES;

    gx = sumGX / NUM_SAMPLES;
    gy = sumGY / NUM_SAMPLES;
    gz = sumGZ / NUM_SAMPLES;

    // remove bias
    ax -= accBiasX;
    ay -= accBiasY;
    az -= accBiasZ;

    gx -= gyroBiasX;
    gy -= gyroBiasY;
    gz -= gyroBiasZ;
}

// =========================
// CALIBRAÇÃO GIROSCÓPIO
// =========================
void calibrateGyro()
{
    Serial.println("Calibrando giroscópio...");

    float sumGX = 0, sumGY = 0, sumGZ = 0;
    sensors_event_t a, g, temp;

    for(int i = 0; i < 1000; i++)
    {
        mpu.getEvent(&a, &g, &temp);

        sumGX += g.gyro.x;
        sumGY += g.gyro.y;
        sumGZ += g.gyro.z;

        delay(2);
    }

    gyroBiasX = sumGX / 1000.0;
    gyroBiasY = sumGY / 1000.0;
    gyroBiasZ = sumGZ / 1000.0;

    Serial.println("Giroscópio OK");
}

// =========================
// CALIBRAÇÃO ACELERÔMETRO
// =========================
void calibrateAccel()
{
    Serial.println("Calibrando acelerômetro...");

    float sumAX = 0, sumAY = 0, sumAZ = 0;
    sensors_event_t a, g, temp;

    for(int i = 0; i < 1000; i++)
    {
        mpu.getEvent(&a, &g, &temp);

        sumAX += a.acceleration.x;
        sumAY += a.acceleration.y;
        sumAZ += a.acceleration.z;

        delay(2);
    }

    accBiasX = sumAX / 1000.0;
    accBiasY = sumAY / 1000.0;

    accBiasZ = (sumAZ / 1000.0) - 9.81;

    Serial.println("Acelerômetro OK");
}

// =========================
// TARA
// =========================
void setTara()
{
    offsetX = angleX;
    offsetY = angleY;
    offsetZ = angleZ;

    Serial.println("Tara aplicada");
}

// =========================
// FILTRO + ÂNGULOS
// =========================
void computeAngles(float dt)
{
    float gx_dps = gx * RAD_TO_DEG;
    float gy_dps = gy * RAD_TO_DEG;
    float gz_dps = gz * RAD_TO_DEG;

    // integração gyro
    angleX += gx_dps * dt;
    angleY += gy_dps * dt;
    angleZ += gz_dps * dt;

    // acelerômetro
    float accX = atan2(ay, az) * RAD_TO_DEG;
    float accY = atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG;

    // filtro complementar
    angleX = alpha * angleX + (1 - alpha) * accX;
    angleY = alpha * angleY + (1 - alpha) * accY;
}

// =========================
// BOTÃO NÃO BLOQUEANTE
// =========================
void checkButton()
{
    static uint32_t lastPress = 0;

    if(digitalRead(buttonPin) == LOW)
    {
        if(millis() - lastPress > 300)
        {
            setTara();
            lastPress = millis();
        }
    }
}

// =========================
// ESP-NOW SEND
// =========================
void sendData()
{
    Data.x = angleX - offsetX;
    Data.y = angleY - offsetY;
    Data.z = angleZ - offsetZ;
    Data.c = BOARD_ID;

    esp_now_send(broadcastAddress, (uint8_t*)&Data, sizeof(Data));
}

// =========================
// UPDATE SYSTEM
// =========================
void updateSystem(float dt)
{
    readMPU();
    computeAngles(dt);
}

// =========================
// SETUP
// =========================
void setup()
{
    Serial.begin(115200);
    delay(1000);

    pinMode(buttonPin, INPUT_PULLUP);

    Serial.println("\n=== SISTEMA IMU INICIANDO ===");

    if(!mpu.begin())
    {
        Serial.println("Erro MPU6050");
        while(1);
    }

    mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
    mpu.setGyroRange(MPU6050_RANGE_250_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

    WiFi.mode(WIFI_STA);
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);

    if(esp_now_init() != ESP_OK)
    {
        Serial.println("Erro ESP-NOW");
        return;
    }

    esp_now_register_send_cb(OnDataSent);

    memset(&peerInfo, 0, sizeof(peerInfo));
    memcpy(peerInfo.peer_addr, broadcastAddress, 6);
    peerInfo.channel = 1;
    peerInfo.encrypt = false;

    esp_now_add_peer(&peerInfo);

    calibrateGyro();
    calibrateAccel();

    readMPU();

    angleX = atan2(ay, az) * RAD_TO_DEG;
    angleY = atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG;

    offsetX = angleX;
    offsetY = angleY;

    lastMicros = micros();

    Serial.println("Sistema pronto");
}

// =========================
// LOOP PRINCIPAL 100Hz
// =========================
void loop()
{
    uint64_t now = micros();

    if(now - lastMicros >= SAMPLE_PERIOD)
    {
        float dt = (now - lastMicros) / 1000000.0;
        lastMicros = now;

        updateSystem(dt);
        checkButton();
        sendData();
    }
}