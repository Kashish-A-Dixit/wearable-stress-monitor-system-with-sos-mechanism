#include <Wire.h>
#include <Adafruit_MLX90614.h>

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ----------------------
// Sensor Pins
// ----------------------
#define GSR_PIN 1
#define HRV_PIN 2

// MLX90614 I2C Pins
#define SDA_PIN 8
#define SCL_PIN 9

// ----------------------
// Thresholds
// ----------------------
int gsrThreshold = 1800;
int hrvThreshold = 1500;

// ----------------------
// MLX90614
// ----------------------
Adafruit_MLX90614 mlx = Adafruit_MLX90614();

// ----------------------
// BLE
// ----------------------
BLEServer *pServer = NULL;
BLECharacteristic *pCharacteristic = NULL;
bool deviceConnected = false;

// UUIDs
#define SERVICE_UUID "12345678-1234-1234-1234-123456789abc"
#define CHARACTERISTIC_UUID "abcd1234-5678-1234-5678-abcdef123456"

// ----------------------
// BLE Connection Callback
// ----------------------
class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *pServer) {
    deviceConnected = true;
    Serial.println("BLE Device Connected");
  }

  void onDisconnect(BLEServer *pServer) {
    deviceConnected = false;
    Serial.println("BLE Device Disconnected");
    BLEDevice::startAdvertising();
  }
};

// ----------------------
// BPM Schmidt Trigger Variables
// ----------------------
unsigned long lastSampleTime = 0;
const unsigned long SAMPLE_INTERVAL = 10;  // 10 ms (100 Hz sampling rate)

int Signal = 0;
int Threshold = 1800;
bool Pulse = false;
int rate[10];
unsigned long lastBeatTime = 0;
int ibi = 600;
int BPM = 0;

void calculateBPM() {

  Signal = analogRead(HRV_PIN);

  unsigned long currentTime = millis();
  unsigned long N = currentTime - lastBeatTime;

  // Slowly adapt threshold
  Threshold = (Threshold * 99 + Signal) / 100;

  // Detect heartbeat
  if ((Signal > Threshold + 120) &&
      (Pulse == false) &&
      (N > 450)) {

    Pulse = true;

    ibi = currentTime - lastBeatTime;
    lastBeatTime = currentTime;

    // Reject impossible heart rates
    if (ibi >= 450 && ibi <= 1500) {

      long runningTotal = 0;

      for (int i = 0; i < 9; i++) {
        rate[i] = rate[i + 1];
        runningTotal += rate[i];
      }

      rate[9] = ibi;
      runningTotal += ibi;

      runningTotal /= 10;

      BPM = constrain(60000 / runningTotal, 40, 130);
    }
  }

  // Release trigger
  if ((Signal < Threshold - 80) &&
      (Pulse == true)) {
    Pulse = false;
  }

  // If no beat detected for 3 seconds,
  // keep last BPM instead of resetting to zero
  if (N > 3000) {
    Pulse = false;
  }
}

// Transmission timer
unsigned long lastSendTime = 0;
const unsigned long SEND_INTERVAL = 1000;  // 1 second

// ----------------------
// Setup
// ----------------------
void setup() {
  Serial.begin(115200);

  pinMode(GSR_PIN, INPUT);
  pinMode(HRV_PIN, INPUT);
  delay(1000);

long baseline = 0;

for (int i = 0; i < 100; i++) {
  baseline += analogRead(HRV_PIN);
  delay(5);
}

Threshold = baseline / 100;

Serial.print("Pulse Threshold = ");
Serial.println(Threshold);

  // MLX90614 Setup
  Wire.begin(SDA_PIN, SCL_PIN);
  if (!mlx.begin()) {
    Serial.println("MLX90614 NOT DETECTED!");
    while (1)
      ;
  }
  Serial.println("MLX90614 Ready");

  // BLE Setup
  BLEDevice::init("ESP32Health");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);
  pCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID,
    BLECharacteristic::PROPERTY_NOTIFY);
  pCharacteristic->addDescriptor(new BLE2902());
  pService->start();

  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->start();
  Serial.println("BLE Started");
}

// ----------------------
// Loop
// ----------------------
void loop() {
  unsigned long currentTime = millis();

  // 1. Sample pulse sensor at 50 Hz (non-blocking)
  if (currentTime - lastSampleTime >= SAMPLE_INTERVAL) {
    lastSampleTime = currentTime;
    calculateBPM();
  }

  // 2. Read sensors and transmit BLE data every 1 second (non-blocking)
  if (currentTime - lastSendTime >= SEND_INTERVAL) {
    lastSendTime = currentTime;

    int gsrValue = analogRead(GSR_PIN);
    int hrvValue = analogRead(HRV_PIN);
    float ambientTemp = mlx.readAmbientTempC();
    float bodyTemp = mlx.readObjectTempC();

    // GSR Stress Score
    int gsrStress = map(gsrValue, 0, 4095, 0, 100);
    if (gsrValue < gsrThreshold) gsrStress /= 2;

    // HRV Stress Score
    int hrvStress = map(hrvValue, 0, 4095, 0, 100);
    if (hrvValue > hrvThreshold) hrvStress /= 2;

    // Combined Stress Score
    int stressLevel = (gsrStress + hrvStress) / 2;
    stressLevel = constrain(stressLevel, 0, 100);

    String status = (stressLevel >= 60) ? "STRESS HIGH" : "NORMAL";

    // Create BLE message with BPM included
    String output =
      "Status:" + status + " | Stress:" + String(stressLevel) + " | GSR:" + String(gsrValue) + " | HRV:" + String(hrvValue) + " | BPM:" + String(BPM) + " | Temp:" + String(bodyTemp, 1) + "C";

    Serial.println("====================================");
    Serial.print("GSR Value        : ");
    Serial.println(gsrValue);
    Serial.print("HRV Value        : ");
    Serial.println(hrvValue);
    Serial.print("BPM (Pulse)      : ");
    Serial.println(BPM);
    Serial.print("Ambient Temp     : ");
    Serial.print(ambientTemp, 1);
    Serial.println(" C");
    Serial.print("Body Temp        : ");
    Serial.print(bodyTemp, 1);
    Serial.println(" C");
    Serial.print("Stress Level     : ");
    Serial.println(stressLevel);
    Serial.print("Status           : ");
    Serial.println(status);
    Serial.println("====================================");

    if (deviceConnected) {
      pCharacteristic->setValue(output.c_str());
      pCharacteristic->notify();
    }
  }
}
