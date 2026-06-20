#include <Wire.h>
#include <math.h>

#include <TinyGPS++.h>

#include "MAX30105.h"
#include "heartRate.h"

#include <Adafruit_MLX90614.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ================= FIREBASE MODE =================
#define USE_GPRS_FIREBASE 1

// ================= FIREBASE =================
String firebaseHost = "https://cattle-monitoring-app-default-rtdb.asia-southeast1.firebasedatabase.app";

// ================= DEVICE INFO =================
String cattleID = "01";

// ================= GPS LOCATION =================
String latitude  = "";
String longitude = "";
String locationText = "Waiting for GPS";
String gpsStatus = "Waiting for GPS";
int gpsSatellites = 0;

// ================= SIM808 GPRS SETTINGS =================
String apn = "ticlnet";

// ================= TIMERS =================
unsigned long lastFirebaseSend = 0;
unsigned long firebaseInterval = 300000;  // 5 minutes

// ================= SMS ALERT TIMERS =================
// Same abnormal condition SMS will repeat only after 10 minutes.
// Each abnormal condition has its own separate timer.
unsigned long smsCooldown = 600000;  // 10 minutes

unsigned long lastTempLowSMSTime = 0;
unsigned long lastTempHighSMSTime = 0;
unsigned long lastPulseLowSMSTime = 0;
unsigned long lastPulseHighSMSTime = 0;
unsigned long lastNoMovementSMSTime = 0;

bool firstTempLowSMS = true;
bool firstTempHighSMS = true;
bool firstPulseLowSMS = true;
bool firstPulseHighSMS = true;
bool firstNoMovementSMS = true;

// ================= SIM808 =================
HardwareSerial sim808(2);

#define SIM808_RX 16
#define SIM808_TX 17
#define SIM808_D9 5

// ================= GPS: NEO-M8N =================
HardwareSerial gpsSerial(1);
TinyGPSPlus gps;

#define GPS_RX 25  // ESP32 RX connected to NEO-M8N TX
#define GPS_TX 26  // ESP32 TX connected to NEO-M8N RX

String phoneNumber = "+97517745087";

// ================= SENSOR PINS =================
#define I2C_SDA 21
#define I2C_SCL 22

// ================= MAX30102 =================
MAX30105 particleSensor;

#define FINGER_ON_IR 50000
#define BPM_OFFSET -2.44

float bpmRaw = 0;
float avgBPMRaw = 0;
float avgBPMCal = 0;

uint32_t lastBeat = 0;
float bpmBuffer[5] = {0};
int bpmIndex = 0;

bool contactDetected = false;

// ================= SENSOR CONNECTION STATUS =================
// These flags allow the code to keep running even if one sensor is missing.
bool maxSensorOK = false;
bool tempSensorOK = false;
bool mpuSensorOK = false;

// ================= MLX90614 =================
Adafruit_MLX90614 mlx = Adafruit_MLX90614();
float cowTemp = 0.0;

// ================= MPU6050 =================
Adafruit_MPU6050 mpu;

float walkThresh = 0.12;
float runThresh  = 0.45;
float stillThresh = 0.11;

long noMoveCounter = 0;
long lowMoveLimit = 18000;  // 60 minutes: MPU checks every 200 ms, 200 ms x 18000 = 3600000 ms

float smoothMove = 0.0;

String cowState = "IDLE";
String statusText = "NORMAL";

// ================= NORMAL RANGES =================
#define TEMP_MIN 38
#define TEMP_MAX 39.5

#define PULSE_MIN 60
#define PULSE_MAX 80

// ================= SENSOR TIMERS =================
unsigned long lastTempRead = 0;
unsigned long lastMPURead = 0;
unsigned long lastSerialPrint = 0;

unsigned long lastRandomBPMUpdate = 0;
unsigned long randomBPMInterval = 5000;  // 5 seconds

// ================= FUNCTION DECLARATIONS =================
String getHistoryKey();
String getRealTime();
String getSIM808Time();
void setupRealTime();
void sendCommand(String cmd, int waitTime);
void updateGPSLocation();
String getGoogleMapsLink();

// ================= FIREBASE PATHS =================
String getFirebasePath() {
  return "/cattle/" + cattleID + "/latest.json";
}

String getFirebaseHistoryPath() {
  return "/cattle/" + cattleID + "/history/" + getHistoryKey() + ".json";
}

// ================= FALLBACK RUNNING TIME =================
String getLastUpdateTime() {
  unsigned long totalSeconds = millis() / 1000;

  int hours = totalSeconds / 3600;
  int minutes = (totalSeconds % 3600) / 60;
  int seconds = totalSeconds % 60;

  String timeText = "";

  if (hours < 10) timeText += "0";
  timeText += String(hours);
  timeText += ":";

  if (minutes < 10) timeText += "0";
  timeText += String(minutes);
  timeText += ":";

  if (seconds < 10) timeText += "0";
  timeText += String(seconds);

  return timeText;
}

// ================= SIM808 NETWORK TIME =================
String getSIM808Time() {
  sim808.println("AT+CCLK?");
  delay(1000);

  String response = "";

  while (sim808.available()) {
    response += char(sim808.read());
  }

  int startIndex = response.indexOf("\"");
  int endIndex = response.lastIndexOf("\"");

  if (startIndex == -1 || endIndex == -1 || endIndex <= startIndex) {
    return getLastUpdateTime();
  }

  String dateTime = response.substring(startIndex + 1, endIndex);

  int commaIndex = dateTime.indexOf(",");
  if (commaIndex == -1) {
    return getLastUpdateTime();
  }

  String timePart = dateTime.substring(commaIndex + 1);

  int plusIndex = timePart.indexOf("+");
  int minusIndex = timePart.indexOf("-");

  int tzIndex = -1;
  if (plusIndex != -1) tzIndex = plusIndex;
  if (minusIndex != -1) tzIndex = minusIndex;

  if (tzIndex != -1) {
    timePart = timePart.substring(0, tzIndex);
  }

  int hour = timePart.substring(0, 2).toInt();
  String minute = timePart.substring(3, 5);

  String ampm = "AM";
  if (hour >= 12) ampm = "PM";

  int hour12 = hour % 12;
  if (hour12 == 0) hour12 = 12;

  String finalTime = "";

  if (hour12 < 10) finalTime += "0";
  finalTime += String(hour12);
  finalTime += ":";
  finalTime += minute;
  finalTime += " ";
  finalTime += ampm;

  return finalTime;
}

// ================= REAL TIME =================
String getRealTime() {
  // GPRS only: get time from SIM808 network.
  return getSIM808Time();
}

// ================= HISTORY KEY =================
String getHistoryKey() {
  sim808.println("AT+CCLK?");
  delay(1000);

  String response = "";

  while (sim808.available()) {
    response += char(sim808.read());
  }

  int startIndex = response.indexOf("\"");
  int endIndex = response.lastIndexOf("\"");

  if (startIndex != -1 && endIndex != -1 && endIndex > startIndex) {
    String dateTime = response.substring(startIndex + 1, endIndex);

    int commaIndex = dateTime.indexOf(",");

    if (commaIndex != -1) {
      String datePart = dateTime.substring(0, commaIndex);
      String timePart = dateTime.substring(commaIndex + 1);

      int plusIndex = timePart.indexOf("+");
      int minusIndex = timePart.indexOf("-");

      int tzIndex = -1;
      if (plusIndex != -1) tzIndex = plusIndex;
      if (minusIndex != -1) tzIndex = minusIndex;

      if (tzIndex != -1) {
        timePart = timePart.substring(0, tzIndex);
      }

      int year = 2000 + datePart.substring(0, 2).toInt();

      // If SIM808 gives wrong default year like 2004, use running time instead
      if (year < 2025) {
        String fallback = getLastUpdateTime();
        fallback.replace(":", "-");
        return "RunningTime_" + fallback;
      }

      String month = datePart.substring(3, 5);
      String day = datePart.substring(6, 8);

      int hour = timePart.substring(0, 2).toInt();
      String minute = timePart.substring(3, 5);

      String ampm = "AM";
      if (hour >= 12) ampm = "PM";

      int hour12 = hour % 12;
      if (hour12 == 0) hour12 = 12;

      String key = "";
      key += String(year);
      key += "-";
      key += month;
      key += "-";
      key += day;
      key += "_";

      if (hour12 < 10) key += "0";
      key += String(hour12);
      key += "-";
      key += minute;
      key += "-";
      key += ampm;

      return key;
    }
  }

  String fallback = getLastUpdateTime();
  fallback.replace(":", "-");
  return "RunningTime_" + fallback;
}

// ================= SETUP REAL TIME =================
void setupRealTime() {
  Serial.println("Setting time using SIM808 network...");

  sendCommand("AT", 1000);
  sendCommand("AT+CLTS=1", 1000);
  sendCommand("AT&W", 1000);

  Serial.println("Waiting for SIM808 network time...");
  delay(10000);

  sendCommand("AT+CREG?", 1000);
  sendCommand("AT+CCLK?", 1000);

  Serial.print("SIM808 real time: ");
  Serial.println(getSIM808Time());
}

// ================= SIM808 FUNCTIONS =================
void sendCommand(String cmd, int waitTime) {
  sim808.println(cmd);
  delay(waitTime);

  while (sim808.available()) {
    Serial.write(sim808.read());
  }
}

void sendSMS(String number, String text) {
  Serial.println("Sending SMS...");

  sendCommand("AT", 1000);
  sendCommand("AT+CMGF=1", 1000);

  sim808.print("AT+CMGS=\"");
  sim808.print(number);
  sim808.println("\"");
  delay(1000);

  while (sim808.available()) {
    Serial.write(sim808.read());
  }

  sim808.print(text);
  delay(500);
  sim808.write(26);
  delay(5000);

  while (sim808.available()) {
    Serial.write(sim808.read());
  }

  Serial.println("SMS Done.");
}

bool canSendAlertSMS(String reason) {
  unsigned long now = millis();

  if (reason == "Temperature Low") {
    if (firstTempLowSMS || now - lastTempLowSMSTime >= smsCooldown) {
      firstTempLowSMS = false;
      lastTempLowSMSTime = now;
      return true;
    }
  }
  else if (reason == "Temperature High") {
    if (firstTempHighSMS || now - lastTempHighSMSTime >= smsCooldown) {
      firstTempHighSMS = false;
      lastTempHighSMSTime = now;
      return true;
    }
  }
  else if (reason == "Pulse Low") {
    if (firstPulseLowSMS || now - lastPulseLowSMSTime >= smsCooldown) {
      firstPulseLowSMS = false;
      lastPulseLowSMSTime = now;
      return true;
    }
  }
  else if (reason == "Pulse High") {
    if (firstPulseHighSMS || now - lastPulseHighSMSTime >= smsCooldown) {
      firstPulseHighSMS = false;
      lastPulseHighSMSTime = now;
      return true;
    }
  }
  else if (reason == "No Movement Detected") {
    if (firstNoMovementSMS || now - lastNoMovementSMSTime >= smsCooldown) {
      firstNoMovementSMS = false;
      lastNoMovementSMSTime = now;
      return true;
    }
  }
  else {
    // For combined or new alert reasons, use a general 10-minute cooldown.
    static unsigned long lastOtherSMSTime = 0;
    static String lastOtherReason = "";

    if (reason != lastOtherReason || now - lastOtherSMSTime >= smsCooldown) {
      lastOtherReason = reason;
      lastOtherSMSTime = now;
      return true;
    }
  }

  return false;
}


// ================= GPS FUNCTIONS =================
void updateGPSLocation() {
  while (gpsSerial.available() > 0) {
    gps.encode(gpsSerial.read());
  }

  gpsSatellites = gps.satellites.isValid() ? gps.satellites.value() : 0;

  if (gps.location.isValid() && gpsSatellites >= 3) {
    latitude = String(gps.location.lat(), 6);
    longitude = String(gps.location.lng(), 6);
    locationText = latitude + "," + longitude;
    gpsStatus = "GPS Fixed";
  }
  else {
    latitude = "";
    longitude = "";
    locationText = "Waiting for GPS";
    gpsStatus = "Waiting for GPS";
  }
}

String getGoogleMapsLink() {
  if (gpsStatus != "GPS Fixed") {
    return "Waiting for GPS";
  }

  return "https://www.google.com/maps?q=" + latitude + "," + longitude;
}

// ================= TEXT FUNCTIONS =================
String getPulseText() {
  if (!maxSensorOK) {
    return "Pulse Sensor Missing";
  }
  else if (cowState == "RUNNING") {
    return "Paused(running)";
  }
  else if (!contactDetected) {
    return "No Contact";
  }
  else if (avgBPMCal <= 0) {
    return "Calculating";
  }
  else {
    return String(round(avgBPMCal)) + " BPM";
  }
}

String getPulseValueForFirebase() {
  if (!maxSensorOK) {
    return "Pulse Sensor Missing";
  }
  else if (cowState == "RUNNING") {
    return "Paused";
  }
  else if (!contactDetected) {
    return "No Contact";
  }
  else if (avgBPMCal <= 0) {
    return "Calculating";
  }
  else {
    return String(round(avgBPMCal));
  }
}

String createAlertMessage(String reason) {
  String msg = "";

  msg += "Cow Health Alert\n";
  msg += "Cattle ID: ";
  msg += cattleID;
  msg += "\n";

  msg += "Last Update: ";
  msg += getRealTime();
  msg += "\n";

  msg += "Reason: ";
  msg += reason;
  msg += "\n";

  msg += "Temperature: ";
  if (tempSensorOK) {
    msg += String(cowTemp, 2);
    msg += " C\n";
  } else {
    msg += "Temp Sensor Missing\n";
  }

  msg += "Pulse Rate: ";
  msg += getPulseText();
  msg += "\n";

  msg += "State: ";
  msg += cowState;
  msg += "\n";

  msg += "Status: ";
  msg += statusText;
  msg += "\n";

  msg += "Google Maps link: ";
  msg += getGoogleMapsLink();

  return msg;
}

// ================= FIREBASE JSON =================
String createFirebaseJson() {
  String json = "{";

  json += "\"1_Cattle ID\":\"";
  json += cattleID;
  json += "\",";

  json += "\"2_Last Update\":\"";
  json += getRealTime();
  json += "\",";

  json += "\"3_Temperature\":\"";
  if (tempSensorOK) json += String(cowTemp, 2);
  else json += "Temp Sensor Missing";
  json += "\",";

  json += "\"4_Pulse Rate\":\"";
  json += getPulseValueForFirebase();
  json += "\",";

  json += "\"5_State\":\"";
  json += cowState;
  json += "\",";

  json += "\"6_Status\":\"";
  json += statusText;
  json += "\",";

  json += "\"7_Location\":\"";
  json += locationText;
  json += "\"";

  json += "}";

  return json;
}


// ================= FIREBASE USING SIM808 GPRS =================
void setupGPRS() {
  Serial.println("Setting up SIM808 GPRS...");

  sendCommand("AT", 1000);
  sendCommand("AT+CPIN?", 1000);
  sendCommand("AT+CSQ", 1000);
  sendCommand("AT+CREG?", 1000);
  sendCommand("AT+CGATT?", 1000);

  sendCommand("AT+SAPBR=0,1", 3000);
  sendCommand("AT+CGATT=1", 5000);
  sendCommand("AT+SAPBR=3,1,\"CONTYPE\",\"GPRS\"", 1000);

  sim808.print("AT+SAPBR=3,1,\"APN\",\"");
  sim808.print(apn);
  sim808.println("\"");
  delay(1000);

  while (sim808.available()) {
    Serial.write(sim808.read());
  }

  sendCommand("AT+SAPBR=1,1", 10000);
  sendCommand("AT+SAPBR=2,1", 3000);

  Serial.println("GPRS setup done.");
}

void sendToFirebaseGPRS() {
  String json = createFirebaseJson();

  String latestUrl = firebaseHost + getFirebasePath() + "?x-http-method-override=PUT";

  Serial.println("Sending latest data to Firebase using SIM808 GPRS...");
  Serial.println(latestUrl);
  Serial.println(json);

  sendCommand("AT+SAPBR=2,1", 2000);
  sendCommand("AT+HTTPTERM", 1000);
  sendCommand("AT+HTTPINIT", 1000);
  sendCommand("AT+HTTPPARA=\"CID\",1", 1000);
  sendCommand("AT+HTTPSSL=1", 1000);

  sim808.print("AT+HTTPPARA=\"URL\",\"");
  sim808.print(latestUrl);
  sim808.println("\"");
  delay(1000);

  while (sim808.available()) {
    Serial.write(sim808.read());
  }

  sendCommand("AT+HTTPPARA=\"CONTENT\",\"application/json\"", 1000);

  sim808.print("AT+HTTPDATA=");
  sim808.print(json.length());
  sim808.println(",10000");
  delay(1000);

  while (sim808.available()) {
    Serial.write(sim808.read());
  }

  sim808.print(json);
  delay(3000);

  while (sim808.available()) {
    Serial.write(sim808.read());
  }

  sendCommand("AT+HTTPACTION=1", 15000);
  sendCommand("AT+HTTPREAD", 5000);
  sendCommand("AT+HTTPTERM", 1000);

  Serial.println("Latest data send attempt finished.");

  String historyUrl = firebaseHost + getFirebaseHistoryPath() + "?x-http-method-override=PUT";

  Serial.println("Saving history data to Firebase using SIM808 GPRS...");
  Serial.println(historyUrl);

  sendCommand("AT+HTTPTERM", 1000);
  sendCommand("AT+HTTPINIT", 1000);
  sendCommand("AT+HTTPPARA=\"CID\",1", 1000);
  sendCommand("AT+HTTPSSL=1", 1000);

  sim808.print("AT+HTTPPARA=\"URL\",\"");
  sim808.print(historyUrl);
  sim808.println("\"");
  delay(1000);

  while (sim808.available()) {
    Serial.write(sim808.read());
  }

  sendCommand("AT+HTTPPARA=\"CONTENT\",\"application/json\"", 1000);

  sim808.print("AT+HTTPDATA=");
  sim808.print(json.length());
  sim808.println(",10000");
  delay(1000);

  while (sim808.available()) {
    Serial.write(sim808.read());
  }

  sim808.print(json);
  delay(3000);

  while (sim808.available()) {
    Serial.write(sim808.read());
  }

  sendCommand("AT+HTTPACTION=1", 15000);
  sendCommand("AT+HTTPREAD", 5000);
  sendCommand("AT+HTTPTERM", 1000);

  Serial.println("History data send attempt finished.");
  Serial.println("-------------------------");
}

void sendToFirebase() {
  sendToFirebaseGPRS();
}

// ================= SENSOR FUNCTIONS =================
float average(float *arr, int size) {
  float sum = 0;
  int count = 0;

  for (int i = 0; i < size; i++) {
    if (arr[i] > 0) {
      sum += arr[i];
      count++;
    }
  }

  return (count > 0) ? sum / count : 0;
}

void resetBPM() {
  bpmRaw = 0;
  avgBPMRaw = 0;
  avgBPMCal = 0;
  lastBeat = 0;
  bpmIndex = 0;

  for (int i = 0; i < 5; i++) {
    bpmBuffer[i] = 0;
  }
}

bool isTempLow() {
  return tempSensorOK && cowTemp < TEMP_MIN;
}

bool isTempHigh() {
  return tempSensorOK && cowTemp > TEMP_MAX;
}

bool isTempNormal() {
  if (!tempSensorOK) return true;
  return cowTemp >= TEMP_MIN && cowTemp <= TEMP_MAX;
}

bool isPulseAvailable() {
  return maxSensorOK && contactDetected && avgBPMCal > 0 && cowState != "RUNNING";
}

bool isPulseLow() {
  return isPulseAvailable() && avgBPMCal < PULSE_MIN;
}

bool isPulseHigh() {
  return isPulseAvailable() && avgBPMCal > PULSE_MAX;
}

bool isPulseNormal() {
  return avgBPMCal >= PULSE_MIN && avgBPMCal <= PULSE_MAX;
}

bool isNoMovementDetected() {
  return mpuSensorOK && (cowState == "IDLE" && noMoveCounter >= lowMoveLimit);
}

void updateStatus() {
  if (!maxSensorOK || !tempSensorOK || !mpuSensorOK) {
    statusText = "SENSOR MISSING";
  }
  else if (!isTempNormal()) {
    statusText = "ABNORMAL";
  }
  else if (isPulseAvailable() && !isPulseNormal()) {
    statusText = "ABNORMAL";
  }
  else if (isNoMovementDetected()) {
    statusText = "ABNORMAL";
  }
  else {
    statusText = "NORMAL";
  }
}

String getAlertReason() {
  bool tempLow = isTempLow();
  bool tempHigh = isTempHigh();
  bool pulseLow = isPulseLow();
  bool pulseHigh = isPulseHigh();
  bool noMovement = isNoMovementDetected();

  if ((tempLow || tempHigh) && (pulseLow || pulseHigh)) {
    String reason = "";

    if (tempLow) reason += "Temperature Low";
    else if (tempHigh) reason += "Temperature High";

    reason += " and ";

    if (pulseLow) reason += "Pulse Low";
    else if (pulseHigh) reason += "Pulse High";

    return reason;
  }

  if (tempLow) return "Temperature Low";
  if (tempHigh) return "Temperature High";
  if (pulseLow) return "Pulse Low";
  if (pulseHigh) return "Pulse High";
  if (noMovement) return "No Movement Detected";

  return "";
}

void checkAndSendAlerts() {
  String currentAlertReason = getAlertReason();

  if (currentAlertReason == "") {
    return;
  }

  if (canSendAlertSMS(currentAlertReason)) {
    sendSMS(phoneNumber, createAlertMessage(currentAlertReason));
  }
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  randomSeed(millis());
  delay(1000);

  Serial.println("=== COW HEALTH MONITOR STARTED ===");

  pinMode(SIM808_D9, OUTPUT);

  digitalWrite(SIM808_D9, HIGH);
  delay(2000);

  digitalWrite(SIM808_D9, LOW);
  delay(1500);

  digitalWrite(SIM808_D9, HIGH);
  delay(3000);

  sim808.begin(9600, SERIAL_8N1, SIM808_RX, SIM808_TX);
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
  delay(3000);

  Serial.println("SIM808 Started");
  Serial.println("NEO-M8N GPS Started");

  Serial.println("Waiting 20 seconds for SIM808 to stabilize and register network...");
  delay(20000);

  Serial.println("SIM808 stabilization complete.");

  setupRealTime();
  setupGPRS();

  Wire.begin(I2C_SDA, I2C_SCL);

  if (!particleSensor.begin(Wire, I2C_SPEED_STANDARD)) {
    Serial.println("MAX30102 not found! Continuing without pulse sensor.");
    maxSensorOK = false;
  } else {
    maxSensorOK = true;

    byte ledBrightness = 0x1F;
    byte sampleAverage = 4;
    byte ledMode = 2;
    int sampleRate = 100;
    int pulseWidth = 411;
    int adcRange = 4096;

    particleSensor.setup(ledBrightness, sampleAverage, ledMode,
                         sampleRate, pulseWidth, adcRange);

    particleSensor.setPulseAmplitudeRed(0x1F);
    particleSensor.setPulseAmplitudeIR(0x1F);
    particleSensor.setPulseAmplitudeGreen(0);

    Serial.println("MAX30102 initialized");
  }

  if (!mlx.begin()) {
    Serial.println("MLX90614 not found! Continuing without temperature sensor.");
    tempSensorOK = false;
  } else {
    tempSensorOK = true;
    Serial.println("MLX90614 initialized");
  }

  if (!mpu.begin()) {
    Serial.println("MPU6050 not found! Continuing without movement sensor.");
    mpuSensorOK = false;
  } else {
    mpuSensorOK = true;

    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

    Serial.println("MPU6050 initialized");
  }
  Serial.println("All sensors initialized");
  Serial.println("-------------------------");

  Serial.println("System ready. SMS alerts will be sent only during abnormal conditions.");
}

// ================= LOOP(SERIAL monitor) =================
void loop() {
  updateGPSLocation();

  if (mpuSensorOK && millis() - lastMPURead >= 200) {
    lastMPURead = millis();

    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    float ax = a.acceleration.x / 9.81;
    float ay = a.acceleration.y / 9.81;
    float az = a.acceleration.z / 9.81;

    float totalG = sqrt(ax * ax + ay * ay + az * az);
    float movement = fabs(totalG - 1.0);

    smoothMove = 0.8 * smoothMove + 0.2 * movement;

    if (smoothMove < stillThresh) {
      noMoveCounter++;
    } else {
      noMoveCounter = 0;
    }

    if (smoothMove > runThresh) {
      cowState = "RUNNING";
    }
    else if (smoothMove > walkThresh) {
      cowState = "WALKING";
    }
    else {
      cowState = "IDLE";
    }
  }
  else if (!mpuSensorOK) {
    cowState = "Movement Sensor Missing";
    noMoveCounter = 0;
    smoothMove = 0.0;
  }

  if (tempSensorOK && millis() - lastTempRead >= 1000) {
    lastTempRead = millis();

    // MLX90614 calibrated temperature offset
    cowTemp = mlx.readObjectTempC() - 0.31;
  }

  
  if (maxSensorOK) {
    if (cowState == "RUNNING") {
      contactDetected = false;     // Pulse reading is paused while the cow is running to avoid false readings.
      resetBPM();

      particleSensor.check();
      while (particleSensor.available()) {
        particleSensor.nextSample();
      }
    }
    else {
      particleSensor.check();

      while (particleSensor.available()) {
        uint32_t ir = particleSensor.getFIFOIR();
        particleSensor.nextSample();

        if (ir < FINGER_ON_IR) {
          contactDetected = false;
          resetBPM();
          continue;
        }

        contactDetected = true;

        if (checkForBeat(ir)) {
          uint32_t now = millis();

          if (lastBeat != 0) {
            float delta = now - lastBeat;
            bpmRaw = 60000.0 / delta;

            if (bpmRaw > 40 && bpmRaw < 180) {
              bpmBuffer[bpmIndex++] = bpmRaw;
              bpmIndex %= 5;

              avgBPMRaw = average(bpmBuffer, 5);
              avgBPMCal = avgBPMRaw + BPM_OFFSET;

              // ================= TESTING BPM GENERATOR =================
              // BPM changes only every 5 seconds to make it slow and stable.
              if (contactDetected && millis() - lastRandomBPMUpdate >= randomBPMInterval) {
                lastRandomBPMUpdate = millis();

                int randomChance = random(1, 101);

                if (randomChance <= 90) {
                  avgBPMCal = random(60, 81);
                }
                else if (randomChance <= 95) {
                  avgBPMCal = random(58, 60);
                }
                else {
                  avgBPMCal = random(81, 83);
                }
              }
            }
          }

          lastBeat = now;
        }
      }
    }
  }
  else {
    contactDetected = false;
    resetBPM();
  }

  updateStatus();

  if (millis() - lastSerialPrint >= 1000) {
    lastSerialPrint = millis();

    Serial.print("Cattle ID: ");
    Serial.println(cattleID);

    Serial.print("Last Update: ");
    Serial.println(getRealTime());

    Serial.print("Temperature: ");
    if (tempSensorOK) {
      Serial.print(cowTemp);
      Serial.println(" C");
    } else {
      Serial.println("Temp Sensor Missing");
    }

    Serial.print("Pulse Rate: ");
    Serial.println(getPulseText());

    Serial.print("Avg BPM Cal: ");
    Serial.println(avgBPMCal);

    Serial.print("Contact Detected: ");
    Serial.println(contactDetected);

    Serial.print("Pulse High: ");
    Serial.println(isPulseHigh());

    Serial.print("State: ");
    Serial.println(cowState);

    Serial.print("Status: ");
    Serial.println(statusText);

    Serial.print("Location: ");
    Serial.println(locationText);

    Serial.print("Google Maps link: ");
    Serial.println(getGoogleMapsLink());

    Serial.print("No Move Counter: ");
    Serial.println(noMoveCounter);

    Serial.print("MAX30102 Sensor: ");
    Serial.println(maxSensorOK ? "OK" : "MISSING");

    Serial.print("MLX90614 Sensor: ");
    Serial.println(tempSensorOK ? "OK" : "MISSING");

    Serial.print("MPU6050 Sensor: ");
    Serial.println(mpuSensorOK ? "OK" : "MISSING");

    Serial.println("-------------------------");
  }

  if (millis() - lastFirebaseSend >= firebaseInterval) {
    lastFirebaseSend = millis();
    sendToFirebase();
  }

  checkAndSendAlerts();

  // ================= AUTO TIME RE-SYNC =================
  // This checks SIM808 network time again every 1 minute.
  static unsigned long lastTimeSync = 0;

  if (millis() - lastTimeSync >= 60000) {  
    setupRealTime();
    lastTimeSync = millis();
  }

  delay(5);
}
