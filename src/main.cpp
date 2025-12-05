#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Adafruit_ST7789.h>
#include <string.h>
#include <Adafruit_ADS7830.h>

Adafruit_ADS7830 ad7830;

#define BUTTON_PIN 1

// UUIDs pour le service et caractéristiques
#define SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_COMMAND_UUID "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  // pour recevoir "CALIBRATE"
#define CHAR_POSITION_UUID "6E400003-B5A3-F393-E0A9-E50E24DCCA9E" // pour envoyer la position

BLEServer *pServer = NULL;
BLECharacteristic *pCommandCharacteristic = NULL;
BLECharacteristic *pPositionCharacteristic = NULL;

Adafruit_ST7789 display = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);

// For SPI mode, we need a CS pin
#define BNO08X_CS 10
#define BNO08X_INT 9

// For SPI mode, we also need a RESET
// #define BNO08X_RESET 5
// but not for I2C or UART
#define BNO08X_RESET -1

Adafruit_BNO08x bno08x(BNO08X_RESET);
sh2_SensorValue_t sensorValue;
int memory[2] = {};
#define BNO08X_RESET -1

struct euler_t
{
  float yaw;
  float pitch;
  float roll;
} ypr;

//#define FAST_MODE

#ifdef FAST_MODE
  // Top frequency is reported to be 1000Hz (but freq is somewhat variable)
  sh2_SensorId_t reportType = SH2_GYRO_INTEGRATED_RV;
  long reportIntervalUs = 2000;
#else
  // Top frequency is about 250Hz but this report is more accurate
  sh2_SensorId_t reportType = SH2_ARVR_STABILIZED_RV;
  long reportIntervalUs = 5000;
#endif
// Top frequency is about 250Hz but this report is more accurate
//sh2_SensorId_t reportType = SH2_ARVR_STABILIZED_RV;
//long reportIntervalUs = 5000;

float valeurRefHaut = 0.0;
float valeurRefBas = 0.0;
float seuil = 0.2;

bool calibrationDone = false;
bool doCalibration = false;

// Callback pour recevoir la commande
class MyCallbacks : public BLECharacteristicCallbacks
{
  void onWrite(BLECharacteristic *pCharacteristic)
  {
    std::string rxValue = pCharacteristic->getValue();
    if (rxValue == "CALIBRATE")
    {
      Serial.println("Commande CALIBRATE reçue");
      doCalibration = true;
    }
  }
};

void setReports(sh2_SensorId_t reportType, long report_interval)
{
  Serial.println("Setting desired reports");
  if (!bno08x.enableReport(reportType, report_interval))
  {
    Serial.println("Could not enable stabilized remote vector");
  }
}

void setup()
{
  Serial.begin(115200);
  while (!Serial)
    delay(10); 
    // will pause Zero, Leonardo, etc until serial console opens
  if (!ad7830.begin()) {
      Serial.println("Failed to initialize ADS7830!");
      while (1);
  }
  display.init(135, 240); // Init ST7789 240x135
  display.setRotation(3);
  pinMode(BUTTON_PIN, INPUT_PULLDOWN);
  // Init BLE
  BLEDevice::init("Baah Box Epaule");
  pServer = BLEDevice::createServer();

  BLEService *pService = pServer->createService(SERVICE_UUID);

  // Caractéristique pour recevoir la commande (écriture)
  pCommandCharacteristic = pService->createCharacteristic(
      CHAR_COMMAND_UUID,
      BLECharacteristic::PROPERTY_WRITE);
  pCommandCharacteristic->setCallbacks(new MyCallbacks());

  // Caractéristique pour envoyer la position (notification)
  pPositionCharacteristic = pService->createCharacteristic(
      CHAR_POSITION_UUID,
      BLECharacteristic::PROPERTY_NOTIFY);
  pPositionCharacteristic->addDescriptor(new BLE2902());

  pService->start();

  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->start();

  Serial.println("ESP32 en mode périphérique BLE");

  // INIT BNO08x
  Serial.println("Adafruit BNO08x test!");

  // Try to initialize!
  if (!bno08x.begin_I2C())
  {
    Serial.println("Failed to find BNO08x chip");
    while (1)
    {
      delay(10);
    }
  }
  Serial.println("BNO08x Found!");

  setReports(reportType, reportIntervalUs);
  Serial.println("Reading events");
  doCalibration = true;
  delay(100);
}

void quaternionToEuler(float qr, float qi, float qj, float qk, euler_t *ypr, bool degrees = false)
{

  float sqr = sq(qr);
  float sqi = sq(qi);
  float sqj = sq(qj);
  float sqk = sq(qk);

  ypr->yaw = atan2(2.0 * (qi * qj + qk * qr), (sqi - sqj - sqk + sqr));
  ypr->pitch = asin(-2.0 * (qi * qk - qj * qr) / (sqi + sqj + sqk + sqr));
  ypr->roll = atan2(2.0 * (qj * qk + qi * qr), (-sqi - sqj + sqk + sqr));

  if (degrees)
  {
    ypr->yaw *= RAD_TO_DEG;
    ypr->pitch *= RAD_TO_DEG;
    ypr->roll *= RAD_TO_DEG;
  }
}

void quaternionToEulerRV(sh2_RotationVectorWAcc_t *rotational_vector, euler_t *ypr, bool degrees = false)
{
  quaternionToEuler(rotational_vector->real, rotational_vector->i, rotational_vector->j, rotational_vector->k, ypr, degrees);
}

void quaternionToEulerGI(sh2_GyroIntegratedRV_t *rotational_vector, euler_t *ypr, bool degrees = false)
{
  quaternionToEuler(rotational_vector->real, rotational_vector->i, rotational_vector->j, rotational_vector->k, ypr, degrees);
}

void loop1()
{
  delay(10);

  if (bno08x.wasReset())
  {
    Serial.print("sensor was reset ");
    setReports(reportType, reportIntervalUs);
  }

  if (bno08x.getSensorEvent(&sensorValue))
  {
    // in this demo only one report type will be received depending on FAST_MODE define (above)
    switch (sensorValue.sensorId)
    {
    case SH2_ARVR_STABILIZED_RV:
      quaternionToEulerRV(&sensorValue.un.arvrStabilizedRV, &ypr, true);
    case SH2_GYRO_INTEGRATED_RV:
      // faster (more noise?)
      quaternionToEulerGI(&sensorValue.un.gyroIntegratedRV, &ypr, true);
      break;
    }
    static long last = 0;
    long now = micros();
    Serial.print(now - last);
    Serial.print("\t");
    last = now;
    Serial.print(sensorValue.status);
    Serial.print("\t"); // This is accuracy in the range of 0 to 3
    Serial.print(ypr.yaw);
    Serial.print("\t");
    Serial.print(ypr.pitch);
    Serial.print("\t");
    Serial.println(ypr.roll);
  }
}

float readAveragePitch()
{
  const int nbMesures = 50;
  float sum = 0;
  for (int i = 0; i < nbMesures; i++)
  {
    if (bno08x.getSensorEvent(&sensorValue))
    {
      switch (sensorValue.sensorId) {
      case SH2_ARVR_STABILIZED_RV:
        quaternionToEulerRV(&sensorValue.un.arvrStabilizedRV, &ypr, true);
      case SH2_GYRO_INTEGRATED_RV:
        // faster (more noise?)
        quaternionToEulerGI(&sensorValue.un.gyroIntegratedRV, &ypr, true);
        break;
    }
    // quaternionToEulerRV(&sensorValue.un.arvrStabilizedRV, &ypr, true);
      sum += ypr.pitch;
    }
    delay(20);
  }
  //Serial.print("mesure : ");
  //Serial.println(sum/nbMesures);
  return sum / nbMesures;
}

void waitForButtonPress()
{
  while (!digitalRead(BUTTON_PIN))
  {
    delay(50);
  }
  // Attendre que le bouton soit relâché
  while (digitalRead(BUTTON_PIN))
  {
    delay(50);
  }
  delay(200); // Anti-rebond
}

void startCalibration()
{
  Serial.println("Calibration en cours...");
  calibrationDone = false;

  // Position neutre
  Serial.println("Placez la main en position neutre (horizontale), puis appuyez sur le bouton...");
  waitForButtonPress();
  valeurRefHaut = readAveragePitch();

  // Position en haut
  Serial.println("Placez la main en haut, puis appuyez sur le bouton...");
  waitForButtonPress();
  float haut = readAveragePitch();

  // Position en bas
  Serial.println("Placez la main en bas, puis appuyez sur le bouton...");
  waitForButtonPress();
  float bas = readAveragePitch();

  // Enregistrer les références
  valeurRefHaut = haut; //(valeurRefHaut + haut) / 2;
  valeurRefBas = bas; //(valeurRefHaut + bas);/ 2;

  Serial.print("Ref haut : ");
  Serial.println(valeurRefHaut);
  Serial.print("Ref bas : ");
  Serial.println(valeurRefBas);

  calibrationDone = true;
  Serial.println("Calibration terminée !");
}

#define MUSCLE_FILTER_SENSOR 0.5 

int lowpass(int value, int index)
{
    float factor = MUSCLE_FILTER_SENSOR;
    // the equivalent number of value used to calc the out is proportionnal to 1/factor
    // if factor -> 0 ; out -> value
    // if factor -> 1 ; out -> memory[index]
    int out = (int)((float)memory[index] * factor + (1.0f - factor) * (float)value);
    memory[index] = out;
    return out;
}

   
void sendPosition(int val) {
    std::string str;

    for (int i = 0; i < 2; i++)
    {
        int mapValue = lowpass(val, i);
        int a = mapValue / 32;
        int b = mapValue - (a * 32);
       str += a;
        str += b;
      //  str.push_back(a);
       // str.push_back(b);
     
    }
    int c = 0; //joystick read
      
     //str.push_back(c);
     //str.push_back(90);
  str += c;
    str += 90;
 // Envoyer la position via notification
      pPositionCharacteristic->setValue(str);
      pPositionCharacteristic->notify();
}
void loop()
{
  // Vérifier si la commande "CALIBRATE" a été reçue
  if (doCalibration)
  {
    startCalibration();
    doCalibration = false;
  }

  // Si calibration terminée, détecter la position
  if (calibrationDone)
  {
    for (uint8_t ch = 0; ch <= 7; ch++) {
      uint8_t value = ad7830.readADCsingle(ch);
      Serial.print(value);
      if (ch < 7) {
        Serial.print(",\t");
      }
    }
    Serial.println();
    if (bno08x.getSensorEvent(&sensorValue))
    {
      quaternionToEulerRV(&sensorValue.un.arvrStabilizedRV, &ypr, true);

      float pitch = ypr.pitch; // orientation.orientation.x;
    
      int val = map(pitch, valeurRefBas,valeurRefHaut, 0, 1000);
      int val2 = max(val-50, 0);
      
      sendPosition(val2);
    }
  }

  delay(200);
}
