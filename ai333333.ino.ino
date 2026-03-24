/****************************************************
 * HealthMonitor.ino - FINAL COMPLETE VERSION (Kannada Only)
 * ESP32 IoT Health Monitor - Includes all sensors and API alerts.
 ****************************************************/

// -------------------- BLYNK CONFIGURATION (MUST BE FIRST) --------------------
#define BLYNK_TEMPLATE_ID "TEMPLATE_ID"
#define BLYNK_TEMPLATE_NAME "TEMPLATE_NAME"
#define BLYNK_AUTH_TOKEN "AUTH_TOKEN" 
// -----------------------------------------------------------------------------

#include <Arduino.h>
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Wire.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include "MAX30105.h" 
#include "spo2_algorithm.h" 
#include "DFRobotDFPlayerMini.h"
#include <HTTPClient.h>
#include <esp_sleep.h>
#include <Preferences.h>
#include <vector>
#include <algorithm>
#include <cmath>
#include <Base64.h> 
#include <WiFiClientSecure.h>
#include "time.h" 
#include <Adafruit_Sensor.h>
#include <DHT.h>

// -------------------- WIFI CREDENTIALS (UPDATED) --------------------
char ssid[] = "SSID"; // Your updated Wi-Fi Name
char pass[] = "PASSWORD"; // Your updated Wi-Fi Password

// -------------------- EXTERNAL API CREDENTIALS (UPDATED) --------------------
String botToken = "BOTTOKEN"; // Telegram Bot Token
String accountSID = "ACCOUNT SID"; // Twilio Account SID
String authToken = "AUTH TOKEN"; // Twilio Auth Token
String fromNumber = "FROM NUMBER"; // Twilio Registered "From" Number

// Initial contacts to load if preferences are empty
const String INITIAL_TWILIO_NUMBER = "TWILION_NUMBER"; 
const String INITIAL_TELEGRAM_ID = "TELEGRAM_ID"; 
// -----------------------------------------------------------------------------

// -------------------- PINS / VPINs --------------------
#define ONE_WIRE_BUS 4 // DS18B20 Data
#define RXD2 17        // DFPlayer RX
#define TXD2 16        // DFPlayer TX
#define LED_RED 25 
#define LED_GREEN 26 
#define DHTPIN 15      // DHT Data pin (GPIO 15)
#define DHTTYPE DHT11  // DHT11 sensor type

// Blynk Virtual Pins
#define VPIN_HEART_RATE V0
#define VPIN_SPO2 V1
#define VPIN_BODY_TEMP V2
#define VPIN_ALERT V3
#define VPIN_HR_LOW_THRESH V4
#define VPIN_HR_HIGH_THRESH V5
#define VPIN_SPO2_LOW_THRESH V6
#define VPIN_TEMP_HIGH_THRESH V7
#define VPIN_IR_THRESH V8
#define VPIN_AIR_TEMP V9
#define VPIN_HUMIDITY V10
#define VPIN_IDLE_TIMEOUT V11
#define VPIN_ENABLE_TELEGRAM V12 // Switch for Telegram Alerts
#define VPIN_ENABLE_TWILIO V13   // Switch for Twilio Calls
#define VPIN_ADD_TELEGRAM V14 // Input/Output for Telegram ID management
#define VPIN_ADD_TWILIO V15   // Input/Output for Twilio Number management
// #define VPIN_LANGUAGE V16 // REMOVED: Language switch is hardcoded to Kannada
#define VPIN_TEMP_LOW_THRESH V17 
#define VPIN_SPO2_HIGH_THRESH V18 
#define VPIN_DHT_FAULT V19

// -------------------- OBJECTS & STATE --------------------
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature bodyTempSensor(&oneWire);
MAX30105 particleSensor;
HardwareSerial dfSerial(1);
DFRobotDFPlayerMini myDFPlayer;
Preferences preferences;
DHT dht(DHTPIN, DHTTYPE);

std::vector<String> telegramUsers;
std::vector<String> twilioNumbers;

// Alert structure: Removed 'enTrack' since we only use Kannada tracks now.
struct Alert { String message; int knTrack; bool critical; String englishMsg; }; 
std::vector<Alert> unsentAlerts;

unsigned long lastRetryTime = 0;
const unsigned long retryInterval = 2 * 60 * 1000UL;

bool isWifiConnected = false; 
bool max30102Ready = false;
bool dfPlayerReady = false;
// Removed: bool speakKannada = false; // System is now Kannada-only
bool systemFaultSent = false;
String lastAlertType = "";
int ds18b20_retry_count = 0;
int dht_retry_count = 0;
#define MAX_SENSOR_RETRIES 3
bool max30102_sensor_fault = false;
int max30102_retry_count = 0;
#define MAX_30102_RETRIES 5
bool dhtReady = false;

float hrThresholdLow = 60, hrThresholdHigh = 100;
float spo2ThresholdLow = 95, spo2ThresholdHigh = 99;
float tempThresholdLow = 35, tempThresholdHigh = 37.5;
float irThreshold = 20000; 

unsigned long alertCooldown = 15000;
unsigned long idleTimeout = 3600000;
bool enableTelegram = true;
bool enableTwilio = true;

unsigned long lastAlertTime = 0;
unsigned long lastMax30102Retry = 0;
unsigned long lastTempRequest = 0;
bool tempRequestSent = false;
#define DS18B20_CONVERSION_TIME 800

#define BUFFER_SIZE 150
uint32_t irBuffer[BUFFER_SIZE];
uint32_t redBuffer[BUFFER_SIZE];
int bufferIndex = 0;

float avgHeartRate = 0, avgSpO2 = 0, avgBodyTemp = 0;
float avgAirTemp = 0.0;
float avgHumidity = 0.0;
unsigned long lastActiveTime = 0; 

enum AlertType { 
  AT_HEART_LOW, AT_HEART_HIGH, AT_SPO2_LOW, AT_SPO2_HIGH, 
  AT_TEMP_HIGH, AT_TEMP_LOW, AT_NORMAL, AT_FAULT 
};

// DFPlayer Track IDs (Kannada Only)
#define T_WELCOME 11         // New: Kannada Welcome Message
#define T_HEART_LOW 2        // Was T_KN_HEART_LOW
#define T_HEART_HIGH 3       // Was T_KN_HEART_HIGH
#define T_SPO2_LOW 4         // Was T_KN_SPO2_LOW
#define T_SPO2_HIGH 5        // Was T_KN_SPO2_HIGH 
#define T_TEMP_HIGH 6        // Was T_KN_TEMP_HIGH
#define T_TEMP_LOW 7         // Was T_KN_TEMP_LOW
#define T_NORMAL 8           // Was T_KN_NORMAL
#define T_FAULT 9            // Was T_KN_FAULT


// -------------------- FUNCTION PROTOTYPES --------------------
// Updated sendAlert signature
void sendAlert(int trackID, const String &kannadaMsg, bool critical, const String &twilioMsg);
void sendTelegram(const String &message);
void makeTwilioCall(const String &message);
void checkSystemFaults();
void calculateVitals();
void checkAlerts(); 
void handleDFPlayerMessages();
void printVitalsToSerial();
void checkWifiStatus(); 
bool isValidHeartRate(float hr) { return hr > 30 && hr < 200; }
bool isValidSpO2(float sp) { return sp > 70 && sp <= 100; }
bool isValidTemp(float t) { return t > 30 && t < 45; }
bool isFingerPlaced();
String urlEncode(const String &str);
void saveDynamicList(const String &key, std::vector<String> &list);
void loadDynamicList(const String &key, std::vector<String> &list);
void setupMax30102();
void checkDS18B20Connection();
void collectMAX30102Samples();
void handleDS18B20();
void performRegularReadings();
void setupDHT();
void readDHTSensor();
// New Kannada/English specific functions
String getKannadaMessage(AlertType t, float value = NAN);
String getEnglishMessage(AlertType t, float value = NAN); 
void handleMax30102Retries();
void retryUnsentAlerts();


// -------------------- CORE CALCULATION IMPLEMENTATIONS --------------------

void readDHTSensor() {
  static unsigned long lastReadTime = 0;
  if (millis() - lastReadTime < 2000) return;

  lastReadTime = millis();

  float h = dht.readHumidity();
  float t = dht.readTemperature(); 

  if (isnan(h) || isnan(t)) {
    Serial.println("❌ Failed to read from DHT sensor! Check wiring.");
    dht_retry_count++;
    if (dht_retry_count > MAX_SENSOR_RETRIES) {
      Blynk.virtualWrite(VPIN_DHT_FAULT, 1); 
      dhtReady = false;
    }
    return;
  }

  dht_retry_count = 0;
  Blynk.virtualWrite(VPIN_DHT_FAULT, 0); 
  dhtReady = true;

  avgAirTemp = t;
  avgHumidity = h;

  Blynk.virtualWrite(VPIN_AIR_TEMP, avgAirTemp);
  Blynk.virtualWrite(VPIN_HUMIDITY, avgHumidity);
}

void handleDS18B20() {
  unsigned long now = millis();
  
  if (tempRequestSent && (now - lastTempRequest >= DS18B20_CONVERSION_TIME)) {
    float bodyTemp = bodyTempSensor.getTempCByIndex(0);
    tempRequestSent = false;
    
    if (bodyTemp == -127.0) {
      Serial.println("❌ DS18B20 Error: No device or communication fault (-127.0).");
      ds18b20_retry_count++;
      checkDS18B20Connection(); 
    } else if (isValidTemp(bodyTemp)) {
      avgBodyTemp = bodyTemp;
      Blynk.virtualWrite(VPIN_BODY_TEMP, avgBodyTemp);
      ds18b20_retry_count = 0;
      checkAlerts(); 
    } else {
      Serial.printf("⚠️ DS18B20 Reading out of range: %.1f C\n", bodyTemp);
      ds18b20_retry_count++;
    }
    
    checkSystemFaults();
  }
}

void calculateVitals() {
  Serial.println("🔄 Calculating vitals from buffer...");

  uint32_t avgIR = 0;
  for (int i = 0; i < bufferIndex; i++) avgIR += irBuffer[i];
  if (bufferIndex > 0) avgIR /= bufferIndex; else return;
  
  if (avgIR < irThreshold) {
    Serial.println("❌ Insufficient IR signal for calculation (Finger may have moved)");
    bufferIndex = 0; 
    memset(irBuffer, 0, sizeof(irBuffer));
    memset(redBuffer, 0, sizeof(redBuffer));
    return;
  }

  int32_t heartRate = 0, spo2 = 0;
  int8_t validHR = 0, validSpO2 = 0;
  int calcBufferSize = bufferIndex;
  
  // Core algorithm call
  maxim_heart_rate_and_oxygen_saturation(irBuffer, calcBufferSize, redBuffer, &spo2, &validSpO2, &heartRate, &validHR);

  // Validate and Update Heart Rate
  if (validHR && isValidHeartRate((float)heartRate)) {
    avgHeartRate = (float)heartRate;
    Blynk.virtualWrite(VPIN_HEART_RATE, avgHeartRate);
  } else {
    Serial.printf("⚠️ HR Calculation failed. Valid flag: %d, Value: %d\n", validHR, heartRate);
  }

  // Validate and Update SpO2
  if (validSpO2 && isValidSpO2((float)spo2)) {
    avgSpO2 = (float)spo2;
    Blynk.virtualWrite(VPIN_SPO2, avgSpO2);
  } else {
    Serial.printf("⚠️ SpO2 Calculation failed. Valid flag: %d, Value: %d\n", validSpO2, spo2);
  }

  // Reset buffers
  bufferIndex = 0;
  memset(irBuffer, 0, sizeof(irBuffer));
  memset(redBuffer, 0, sizeof(redBuffer));
  
  checkAlerts();
  lastActiveTime = millis();
}


// -------------------- TELEGRAM & TWILIO IMPLEMENTATIONS --------------------

String urlEncode(const String &str) {
  String encoded = "";
  char buf[4];
  for (size_t i = 0; i < str.length(); ++i) {
    char c = str[i];
    if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') encoded += c;
    else { sprintf(buf, "%%%02X", (unsigned char)c); encoded += buf; }
  }
  return encoded;
}

void sendTelegram(const String &message) {
  if (!enableTelegram || telegramUsers.empty() || WiFi.status() != WL_CONNECTED) return;
  
  String safeMessage = message; 
  safeMessage.trim(); 
  
  // Escape ALL highly reserved MarkdownV2 characters (CRITICAL FIX)
  safeMessage.replace("_", "\\_"); 
  safeMessage.replace("*", "\\*"); 
  safeMessage.replace("[", "\\["); 
  safeMessage.replace("]", "\\]"); 
  safeMessage.replace("(", "\\("); 
  safeMessage.replace(")", "\\)"); 
  safeMessage.replace("~", "\\~"); 
  safeMessage.replace("`", "\\`"); 
  safeMessage.replace(">", "\\>"); 
  safeMessage.replace("#", "\\#"); 
  safeMessage.replace("+", "\\+"); 
  safeMessage.replace("-", "\\-"); 
  safeMessage.replace("=", "\\="); 
  safeMessage.replace("|", "\\|"); 
  safeMessage.replace("{", "\\{"); 
  safeMessage.replace("}", "\\}"); 
  safeMessage.replace(".", "\\."); 
  safeMessage.replace("!", "\\!"); 
  safeMessage.replace("\\", "\\\\"); 
  
  WiFiClientSecure client;
  client.setInsecure(); 
  HTTPClient http;
  
  String apiURL = "https://api.telegram.org/bot" + botToken + "/sendMessage";

  for (size_t i = 0; i < telegramUsers.size(); ++i) {
    String chatId = telegramUsers[i];
    
    // CONSTRUCT JSON PAYLOAD - Sending KANNADA text
    String jsonPayload = "{\"chat_id\": \"" + chatId + "\", \"text\": \"" + safeMessage + "\", \"parse_mode\": \"MarkdownV2\"}";
    
    Serial.printf("📨 Sending Telegram alert to %s via POST...\n", chatId.c_str());

    if (http.begin(client, apiURL)) {
      http.addHeader("Content-Type", "application/json");
      http.addHeader("Content-Length", String(jsonPayload.length()));

      int httpCode = http.POST(jsonPayload);
      Serial.printf("Telegram HTTP code: %d\n", httpCode); 

      if (httpCode <= 0) {
        Serial.printf("Telegram request failed, error: %s\n", http.errorToString(httpCode).c_str());
      } else if (httpCode == 400) { 
        Serial.println("❌ Telegram Error 400: Bot/Chat ID invalid or JSON syntax error.");
        if (http.connected()) {
          String response = http.getString();
          Serial.printf("400 Response Body: %s\n", response.c_str());
        }
      } else if (httpCode >= 200 && httpCode < 300) {
        Serial.println("✅ Telegram alert sent successfully!");
      }
      
      http.end();
    } else { 
      Serial.println("Telegram http.begin() failed."); 
    }
    delay(100); 
  }
}

void makeTwilioCall(const String &message) {
  // message parameter is now guaranteed to be ENGLISH (twilioMsg)
  if (!enableTwilio || twilioNumbers.empty() || WiFi.status() != WL_CONNECTED) return;

  WiFiClientSecure client;
  client.setInsecure(); 

  for (size_t i = 0; i < twilioNumbers.size(); ++i) {
    HTTPClient http;
    String url = "https://api.twilio.com/2010-04-01/Accounts/" + accountSID + "/Calls.json";
    
    String twimlLang = "en-US";
    // Twilio needs the message in a language its voice engine supports (English 'alice')
    String twiml = "<Response><Say language=\"" + twimlLang + "\" voice=\"alice\">" + message + "</Say></Response>";
    
    String postData = "To=" + twilioNumbers[i] + 
                      "&From=" + fromNumber + 
                      "&Twiml=" + urlEncode(twiml);

    Serial.printf("📞 Initiating Twilio call to %s\n", twilioNumbers[i].c_str());

    if (http.begin(client, url)) {
      http.setAuthorization(accountSID.c_str(), authToken.c_str());
      http.addHeader("Content-Type", "application/x-www-form-urlencoded");
      
      int httpCode = http.POST(postData);
      Serial.printf("Twilio HTTP code: %d\n", httpCode); 
      
      if (httpCode <= 0) {
        Serial.printf("Twilio POST failed, error: %s\n", http.errorToString(httpCode).c_str());
      } else if (httpCode == 400) {
        String payload = http.getString();
        Serial.println("400 Error Details (Check Console):");
        Serial.println(payload);
      }
      http.end();
    } else { 
      Serial.println("Twilio http.begin() failed."); 
    }
    delay(200); 
  }
}

// -------------------- KANNADA/ENGLISH MESSAGE GENERATORS --------------------

// Returns Kannada Text (Used for Display, Serial, Telegram, and DFPlayer context)
String getKannadaMessage(AlertType t, float value) { 
  switch (t) {
    case AT_HEART_LOW:  return String("ಹೃದಯ ಬಡಿತ ಕಡಿಮೆಯಾಗಿದೆ! ಮೌಲ್ಯ: ") + String(value, 1) + " BPM.";
    case AT_HEART_HIGH: return String("ಹೃದಯ ಬಡಿತ ಹೆಚ್ಚಾಗಿದೆ! ಮೌಲ್ಯ: ") + String(value, 1) + " BPM.";
    case AT_SPO2_LOW:   return String("SpO2 ಕಡಿಮೆಯಾಗಿದೆ! ಮೌಲ್ಯ: ") + String(value, 1) + "%." ;
    case AT_TEMP_HIGH:  return String("ತಾಪಮಾನ ಹೆಚ್ಚಾಗಿದೆ! ಮೌಲ್ಯ: ") + String(value, 1) + " C.";
    case AT_TEMP_LOW:   return String("ತಾಪಮಾನ ಕಡಿಮೆಯಾಗಿದೆ! ಮೌಲ್ಯ: ") + String(value, 1) + " C.";
    case AT_NORMAL:     return "ಎಲ್ಲಾ ವೈಟಲ್ಸ್ ಸಾಮಾನ್ಯವಾಗಿವೆ";
    case AT_FAULT:      return "ಸೆನ್ಸರ್ ದೋಷ!";
    default:            return "ಎಚ್ಚರಿಕೆ";
  }
}

// Returns English Text (Used ONLY for the Twilio Voice Call TTS)
String getEnglishMessage(AlertType t, float value) {
   switch (t) {
    case AT_HEART_LOW:  return String("Heart rate is low! Value: ") + String(value, 1);
    case AT_HEART_HIGH: return String("Heart rate is high! Value: ") + String(value, 1);
    case AT_SPO2_LOW:   return String("Oxygen level is low! Value: ") + String(value, 1);
    case AT_TEMP_HIGH:  return String("Body temperature is high! Value: ") + String(value, 1);
    case AT_TEMP_LOW:   return String("Body temperature is low! Value: ") + String(value, 1);
    case AT_NORMAL:     return "All vitals are normal";
    case AT_FAULT:      return "Sensor Fault detected";
    default:            return "Alert";
  }
}

// -------------------- ALERT AND FAULT LOGIC --------------------

void sendAlert(int trackID, const String &kannadaMsg, bool critical, const String &twilioMsg) {
  unsigned long now = millis();
  
  // Logic to prevent spamming the same alert
  String currentAlertType = kannadaMsg;
  int colonIdx = kannadaMsg.indexOf(':');
  if (colonIdx > 0) currentAlertType = kannadaMsg.substring(0, colonIdx);

  if ((now - lastAlertTime < alertCooldown) && currentAlertType == lastAlertType) {
    Serial.printf("🚨 Alert skipped due to cooldown (%s).\n", currentAlertType.c_str());
    return;
  }

  lastAlertType = currentAlertType;
  lastAlertTime = now;

  // 1. Play Audio (Always plays the Kannada Track ID provided)
  if (dfPlayerReady && trackID > 0) {
    myDFPlayer.play(trackID);
  }

  // 2. Update Blynk Terminal
  if (Blynk.connected()) {
      Blynk.virtualWrite(VPIN_ALERT, kannadaMsg);
  }

  // 3. Create Alert Object for Queuing (knTrack is the trackID)
  Alert newAlert = {kannadaMsg, trackID, critical, twilioMsg};

  // 4. Send External Alerts
  if (WiFi.status() == WL_CONNECTED) {
    
    // Telegram gets the KANNADA message
    if (enableTelegram && !telegramUsers.empty()) {
      sendTelegram(kannadaMsg); 
    } 
    
    // Twilio MUST get the ENGLISH message (twilioMsg)
    if (critical && enableTwilio && !twilioNumbers.empty()) {
      makeTwilioCall(twilioMsg); 
    } 

  } else {
    unsentAlerts.push_back(newAlert);
    Serial.println("⚠️ System Offline. Alert queued.");
  }
}

void checkAlerts() {
  if (!isFingerPlaced()) return;

  unsigned long now = millis();
  if (now - lastAlertTime < alertCooldown) return;

  String kannadaMsg;
  String hiddenEnglishMsg; 
  bool anyAlert = false;

  // Heart Rate Check
  if (isValidHeartRate(avgHeartRate)) {
      if (avgHeartRate < hrThresholdLow) {
          kannadaMsg = getKannadaMessage(AT_HEART_LOW, avgHeartRate);
          hiddenEnglishMsg = getEnglishMessage(AT_HEART_LOW, avgHeartRate);
          sendAlert(T_HEART_LOW, kannadaMsg, true, hiddenEnglishMsg); 
          anyAlert = true;
      } else if (avgHeartRate > hrThresholdHigh) {
          kannadaMsg = getKannadaMessage(AT_HEART_HIGH, avgHeartRate);
          hiddenEnglishMsg = getEnglishMessage(AT_HEART_HIGH, avgHeartRate);
          sendAlert(T_HEART_HIGH, kannadaMsg, true, hiddenEnglishMsg);
          anyAlert = true;
      }
  }

  // SpO2 Check
  if (isValidSpO2(avgSpO2) && !anyAlert) {
      if (avgSpO2 < spo2ThresholdLow) {
          kannadaMsg = getKannadaMessage(AT_SPO2_LOW, avgSpO2);
          hiddenEnglishMsg = getEnglishMessage(AT_SPO2_LOW, avgSpO2);
          sendAlert(T_SPO2_LOW, kannadaMsg, true, hiddenEnglishMsg);
          anyAlert = true;
      }
  }

  // Temperature Check
  if (isValidTemp(avgBodyTemp) && !anyAlert) {
      if (avgBodyTemp > tempThresholdHigh) {
          kannadaMsg = getKannadaMessage(AT_TEMP_HIGH, avgBodyTemp);
          hiddenEnglishMsg = getEnglishMessage(AT_TEMP_HIGH, avgBodyTemp);
          sendAlert(T_TEMP_HIGH, kannadaMsg, true, hiddenEnglishMsg);
          anyAlert = true;
      } else if (avgBodyTemp < tempThresholdLow) {
          kannadaMsg = getKannadaMessage(AT_TEMP_LOW, avgBodyTemp);
          hiddenEnglishMsg = getEnglishMessage(AT_TEMP_LOW, avgBodyTemp);
          sendAlert(T_TEMP_LOW, kannadaMsg, true, hiddenEnglishMsg);
          anyAlert = true;
      }
  }

  // Normal Vitals Check
  if (!anyAlert && avgHeartRate > 0 && avgSpO2 > 0) {
    kannadaMsg = getKannadaMessage(AT_NORMAL);
    hiddenEnglishMsg = getEnglishMessage(AT_NORMAL);
    if (lastAlertType.indexOf("normal") == -1 && lastAlertType.indexOf("ಸಾಮಾನ್ಯವಾಗಿವೆ") == -1) {
      sendAlert(T_NORMAL, kannadaMsg, false, hiddenEnglishMsg);
    }
  }
}

void checkSystemFaults() {
  bool max30102_fault_active = (max30102_sensor_fault && max30102_retry_count >= MAX_30102_RETRIES);
  bool ds18b20_fault_active = (ds18b20_retry_count > MAX_SENSOR_RETRIES);
  bool dht_fault_active = (dht_retry_count > MAX_SENSOR_RETRIES);

  if (max30102_fault_active || ds18b20_fault_active || dht_fault_active) {
    if (!systemFaultSent) {
      String faultKannada = getKannadaMessage(AT_FAULT);
      String faultEnglish = getEnglishMessage(AT_FAULT);

      if (max30102_fault_active) {
        faultKannada += " MAX30102 ವಿಫಲವಾಗಿದೆ! ";
        faultEnglish += " MAX30102 failed! ";
      }
      if (ds18b20_fault_active) {
        faultKannada += " DS18B20 ವಿಫಲವಾಗಿದೆ! ";
        faultEnglish += " DS18B20 failed! ";
      }
      if (dht_fault_active) {
        faultKannada += " DHT11 ವಿಫಲವಾಗಿದೆ! ";
        faultEnglish += " DHT11 failed! ";
      }

      sendAlert(T_FAULT, faultKannada, true, faultEnglish);
      systemFaultSent = true;
    }
  }
  else {
    systemFaultSent = false;
  }
}


// -------------------- OTHER SUPPORT IMPLEMENTATIONS --------------------

bool isFingerPlaced() {
  if (!max30102Ready) return false;
  uint32_t irValue = particleSensor.getIR();
  bool detected = (irValue >= irThreshold);
  
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 3000) {
    Serial.printf("👆 Finger Check - IR: %lu, Threshold: %.0f, Detected: %s\n",
                  irValue, irThreshold, detected ? "PLACED" : "NOT PLACED");
    lastPrint = millis();
  }
  return detected;
}

void saveDynamicList(const String &key, std::vector<String> &list) {
  preferences.begin("dynamic", false);
  preferences.putUInt((key + "_count").c_str(), list.size());
  for (size_t i = 0; i < list.size(); ++i) preferences.putString((key + "_" + String(i)).c_str(), list[i]);
  preferences.end();
}

void loadDynamicList(const String &key, std::vector<String> &list) {
  preferences.begin("dynamic", false);
  int cnt = preferences.getUInt((key + "_count").c_str(), 0);
  for (int i = 0; i < cnt; ++i) list.push_back(preferences.getString((key + "_" + String(i)).c_str(), ""));
  preferences.end();
}

void printDetail(uint8_t type, int value) {
  Serial.print(F("🔊 DFPlayer Message: "));
  switch (type) {
    case TimeOut: Serial.println(F("Time Out!")); break;
    case WrongStack: Serial.println(F("Stack Wrong!")); break;
    case DFPlayerCardInserted: Serial.println(F("Card Inserted!")); break;
    case DFPlayerCardRemoved: Serial.println(F("Card Removed!")); break;
    case DFPlayerCardOnline: Serial.println(F("Card Online!")); break;
    case DFPlayerPlayFinished:
      Serial.print(F("Track #"));
      Serial.print(value);
      Serial.println(F(" Finished Playing."));
      break;
    case DFPlayerError:
      Serial.print(F("Error Code: "));
      Serial.println(value);
      break;
    default: Serial.println(F("Unknown Status.")); break;
  }
}

void handleDFPlayerMessages() {
  if (dfPlayerReady && myDFPlayer.available()) {
    printDetail(myDFPlayer.readType(), myDFPlayer.read());
  }
}

void checkWifiStatus() {
  bool currentStatus = (WiFi.status() == WL_CONNECTED);

  if (currentStatus != isWifiConnected) {
    isWifiConnected = currentStatus;

    if (isWifiConnected) {
      Serial.println("🌐 WiFi Status Change: CONNECTED! Green LED ON.");
      digitalWrite(LED_RED, LOW);   
      digitalWrite(LED_GREEN, HIGH);  
    } else {
      Serial.println("❌ WiFi Status Change: DISCONNECTED! Red LED ON.");
      digitalWrite(LED_RED, HIGH);  
      digitalWrite(LED_GREEN, LOW);  
    }
  }
}

void printVitalsToSerial() {
  static unsigned long lastSerialPrint = 0;
  const unsigned long printInterval = 2000; 

  if (millis() - lastSerialPrint >= printInterval) {
    
    Serial.printf("DFPlayer Status: %s\n", dfPlayerReady ? "CONNECTED" : "NOT CONNECTED");
    Serial.println("------------------------------------------");
    Serial.printf("❤️ HR: %.1f BPM | SpO₂: %.1f %%\n", avgHeartRate, avgSpO2);
    Serial.printf("🌡️ Body Temp: %.1f C | Finger: %s (IR Thresh: %.0f)\n", 
                  avgBodyTemp, isFingerPlaced() ? "PLACED" : "NOT PLACED", irThreshold);
    Serial.printf("🏡 Air Temp: %.1f C | Humidity: %.1f %% | DHT Ready: %s\n",
                  avgAirTemp, avgHumidity, dhtReady ? "YES" : "NO");
    Serial.printf("📶 WiFi Status: %s | Alerts Queued: %d\n", 
                  isWifiConnected ? "CONNECTED" : "DISCONNECTED", unsentAlerts.size());
    Serial.println("------------------------------------------");

    lastSerialPrint = millis();
  }
}

void setupMax30102() {
  Serial.println("🔄 Initializing MAX30102...");
  if (!particleSensor.begin(Wire)) {
    max30102Ready = false;
    max30102_sensor_fault = true;
    max30102_retry_count++;
    Serial.println("❌ MAX30102 begin() failed. Check I2C wiring (SDA=21, SCL=22).");
    lastMax30102Retry = millis();
    return;
  }

  particleSensor.setup(60, 4, 2, 411, 0x1F, 0x1F);
  particleSensor.setPulseAmplitudeRed(0x1F);
  particleSensor.setPulseAmplitudeIR(0x1F);
  particleSensor.setPulseAmplitudeGreen(0);
  particleSensor.enableAFULL();
  particleSensor.enableDATARDY();
  particleSensor.clearFIFO();

  max30102Ready = true;
  max30102_sensor_fault = false;
  max30102_retry_count = 0;
  lastMax30102Retry = millis();

  Serial.println("✅ MAX30102 initialized successfully");
}

void setupDHT() {
  Serial.println("🔄 Initializing DHT sensor...");
  dht.begin();
  dhtReady = true; 
  delay(100);
}

void checkDS18B20Connection() {
  int deviceCount = bodyTempSensor.getDeviceCount();
  Serial.printf("🔍 DS18B20 Devices Found: %d\n", deviceCount);

  if (deviceCount == 0) {
    Serial.println("❌ No DS18B20 devices found! Ensure 4.7K pull-up resistor on GPIO 4.");
  }
}

void collectMAX30102Samples() {
  if (!max30102Ready) return;

  int samplesRead = 0;
  while (particleSensor.available() && bufferIndex < BUFFER_SIZE) {
    redBuffer[bufferIndex] = particleSensor.getRed();
    irBuffer[bufferIndex] = particleSensor.getIR();
    particleSensor.nextSample();
    
    bufferIndex++;
    samplesRead++;

    if (bufferIndex >= BUFFER_SIZE) {
      if (isFingerPlaced()) {
        calculateVitals();
      }
      bufferIndex = 0;
      break;
    }
  }

  if (samplesRead > 0 && bufferIndex >= 100 && isFingerPlaced()) {
    calculateVitals();
    bufferIndex = 0;
  }
}

void performRegularReadings() {
  if (!tempRequestSent) {
    bodyTempSensor.requestTemperatures();
    lastTempRequest = millis();
    tempRequestSent = true;
  }
}

void handleMax30102Retries() {
  unsigned long now = millis();
  if (max30102_sensor_fault && max30102_retry_count < MAX_30102_RETRIES) {
    if (now - lastMax30102Retry >= 5000) setupMax30102();
  }
}

void retryUnsentAlerts() {
  if (WiFi.status() != WL_CONNECTED || unsentAlerts.empty()) return;

  if (millis() - lastRetryTime < retryInterval) return;

  Serial.printf("🔄 Retrying %d queued alerts...\n", unsentAlerts.size());

  for (size_t i = 0; i < unsentAlerts.size(); ++i) {
    Alert alert = unsentAlerts[i];
    // Telegram gets the Kannada message
    if (enableTelegram && !telegramUsers.empty()) sendTelegram(alert.message); 
    // Twilio gets the hidden English message
    if (alert.critical && enableTwilio && !twilioNumbers.empty()) makeTwilioCall(alert.englishMsg); 
  }

  unsentAlerts.clear();
  lastRetryTime = millis();
  Serial.println("✅ Queued alerts processed/cleared.");
}


// -------------------- BLYNK HANDLERS --------------------
BLYNK_WRITE(VPIN_HR_LOW_THRESH) { hrThresholdLow = param.asFloat(); preferences.begin("health_config", false); preferences.putFloat("hrLow", hrThresholdLow); preferences.end(); }
BLYNK_WRITE(VPIN_HR_HIGH_THRESH) { hrThresholdHigh = param.asFloat(); preferences.begin("health_config", false); preferences.putFloat("hrHigh", hrThresholdHigh); preferences.end(); }
BLYNK_WRITE(VPIN_SPO2_LOW_THRESH) { spo2ThresholdLow = param.asFloat(); preferences.begin("health_config", false); preferences.putFloat("spo2Low", spo2ThresholdLow); preferences.end(); }
BLYNK_WRITE(VPIN_SPO2_HIGH_THRESH) { spo2ThresholdHigh = param.asFloat(); preferences.begin("health_config", false); preferences.putFloat("spo2High", spo2ThresholdHigh); preferences.end(); }
BLYNK_WRITE(VPIN_TEMP_LOW_THRESH) { tempThresholdLow = param.asFloat(); preferences.begin("health_config", false); preferences.putFloat("tempLow", tempThresholdLow); preferences.end(); }
BLYNK_WRITE(VPIN_TEMP_HIGH_THRESH) { tempThresholdHigh = param.asFloat(); preferences.begin("health_config", false); preferences.putFloat("tempHigh", tempThresholdHigh); preferences.end(); }
BLYNK_WRITE(VPIN_IR_THRESH) { irThreshold = param.asFloat(); preferences.begin("health_config", false); preferences.putFloat("irThresh", irThreshold); preferences.end(); }
BLYNK_WRITE(VPIN_IDLE_TIMEOUT) { idleTimeout = (unsigned long)param.asInt() * 60000UL; preferences.begin("health_config", false); preferences.putULong("idleTimeout", idleTimeout); preferences.end(); }
BLYNK_WRITE(VPIN_ENABLE_TELEGRAM) { enableTelegram = param.asInt(); }
BLYNK_WRITE(VPIN_ENABLE_TWILIO) { enableTwilio = param.asInt(); }

BLYNK_WRITE(VPIN_ADD_TELEGRAM) {
  String newUser = param.asStr();
  
  if (newUser.length() > 0) {
    bool exists = false;
    for (const String& user : telegramUsers) {
      if (user == newUser) {
        exists = true;
        break;
      }
    }
    
    if (!exists) {
      telegramUsers.push_back(newUser);
      saveDynamicList("telegramUsers", telegramUsers);
      Serial.printf("✅ Added new Telegram User: %s\n", newUser.c_str());
      
      // Update Blynk App: Clear input field and display current list
      Blynk.virtualWrite(VPIN_ADD_TELEGRAM, ""); 
      String listMessage = "Telegram Contacts: ";
      for(const String& user : telegramUsers) listMessage += user + ", ";
      Blynk.virtualWrite(VPIN_ADD_TELEGRAM, listMessage);
      
    } else {
      Serial.printf("⚠️ Telegram User %s already exists.\n", newUser.c_str());
      Blynk.virtualWrite(VPIN_ADD_TELEGRAM, "User already exists!"); 
    }
  }
}

BLYNK_WRITE(VPIN_ADD_TWILIO) {
  String newNum = param.asStr();
  
  if (newNum.length() > 5) {
    bool exists = false;
    for (const String& number : twilioNumbers) {
      if (number == newNum) {
        exists = true;
        break;
      }
    }
    
    if (!exists) {
      twilioNumbers.push_back(newNum);
      saveDynamicList("twilioNumbers", twilioNumbers);
      Serial.printf("✅ Added new Twilio Number: %s\n", newNum.c_str());

      // Update Blynk App: Clear input field and display current list
      Blynk.virtualWrite(VPIN_ADD_TWILIO, "");
      String listMessage = "Twilio Contacts: ";
      for(const String& number : twilioNumbers) listMessage += number + ", ";
      Blynk.virtualWrite(VPIN_ADD_TWILIO, listMessage);
      
    } else {
      Serial.printf("⚠️ Twilio Number %s already exists.\n", newNum.c_str());
      Blynk.virtualWrite(VPIN_ADD_TWILIO, "Number already exists!");
    }
  }
}

BLYNK_CONNECTED() {
  // Syncing all stored thresholds back to the app UI
  Blynk.virtualWrite(VPIN_HR_LOW_THRESH, hrThresholdLow);
  Blynk.virtualWrite(VPIN_HR_HIGH_THRESH, hrThresholdHigh);
  Blynk.virtualWrite(VPIN_SPO2_LOW_THRESH, spo2ThresholdLow);
  Blynk.virtualWrite(VPIN_SPO2_HIGH_THRESH, spo2ThresholdHigh);
  Blynk.virtualWrite(VPIN_TEMP_LOW_THRESH, tempThresholdLow);
  Blynk.virtualWrite(VPIN_TEMP_HIGH_THRESH, tempThresholdHigh);
  Blynk.virtualWrite(VPIN_IR_THRESH, irThreshold);
  Blynk.virtualWrite(VPIN_IDLE_TIMEOUT, idleTimeout / 60000UL);
  Blynk.virtualWrite(VPIN_ENABLE_TELEGRAM, enableTelegram);
  Blynk.virtualWrite(VPIN_ENABLE_TWILIO, enableTwilio);
  
  // Initial list display upon connection
  String telegramList = "Current Telegram IDs: ";
  for(const String& user : telegramUsers) telegramList += user + ", ";
  Blynk.virtualWrite(VPIN_ADD_TELEGRAM, telegramList);

  String twilioList = "Current Twilio Numbers: ";
  for(const String& number : twilioNumbers) twilioList += number + ", ";
  Blynk.virtualWrite(VPIN_ADD_TWILIO, twilioList);
  
  retryUnsentAlerts();
}

// -------------------- SETUP & LOOP --------------------
void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22); 
  // 

  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  digitalWrite(LED_RED, HIGH);   
  digitalWrite(LED_GREEN, LOW);  
  
  bodyTempSensor.begin();
  checkDS18B20Connection();
  setupMax30102();
  setupDHT(); 

  // DFPlayer setup
  dfSerial.begin(9600, SERIAL_8N1, RXD2, TXD2); 
  Serial.println("--- DFPlayer Mini Initialization ---");
  if (myDFPlayer.begin(dfSerial)) {
    Serial.println("✅ DFPlayer Mini: CONNECTED.");
    dfPlayerReady = true;
    myDFPlayer.volume(28);
    
    // --- NEW: Play Welcome Message (Track 1) ---
    myDFPlayer.play(T_WELCOME); 
    Serial.println("🔊 Playing Kannada welcome message.");
    // -------------------------------------------
    
  } else {
    Serial.println("❌ DFPlayer Mini: FAILED to Connect.");
    dfPlayerReady = false;
  }

  // Load configuration from EEPROM (Preferences)
  preferences.begin("health_config", false);
  hrThresholdLow = preferences.getFloat("hrLow", hrThresholdLow);
  hrThresholdHigh = preferences.getFloat("hrHigh", hrThresholdHigh);
  spo2ThresholdLow = preferences.getFloat("spo2Low", spo2ThresholdLow);
  spo2ThresholdHigh = preferences.getFloat("spo2High", spo2ThresholdHigh);
  tempThresholdLow = preferences.getFloat("tempLow", tempThresholdLow);
  tempThresholdHigh = preferences.getFloat("tempHigh", tempThresholdHigh);
  irThreshold = preferences.getFloat("irThresh", irThreshold);
  idleTimeout = preferences.getULong("idleTimeout", idleTimeout);
  // Removed: speakKannada = preferences.getBool("speakKannada", speakKannada); 
  preferences.end();

  loadDynamicList("telegramUsers", telegramUsers);
  loadDynamicList("twilioNumbers", twilioNumbers);
  
  // --- PRE-LOAD INITIAL CONTACTS (Only if lists are empty on first run) ---
  if (telegramUsers.empty() && INITIAL_TELEGRAM_ID.length() > 0) {
      telegramUsers.push_back(INITIAL_TELEGRAM_ID);
      saveDynamicList("telegramUsers", telegramUsers);
      Serial.println("Loaded initial Telegram ID.");
  }
  if (twilioNumbers.empty() && INITIAL_TWILIO_NUMBER.length() > 0) {
      twilioNumbers.push_back(INITIAL_TWILIO_NUMBER);
      saveDynamicList("twilioNumbers", twilioNumbers);
      Serial.println("Loaded initial Twilio Number.");
  }
  // ------------------------------------------------------------------------

  // Start Blynk and WiFi
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);

  // --- CRITICAL NTP TIME SYNC FOR HTTPS ---
  Serial.println("🌐 Setting up NTP time for HTTPS...");
  configTime(0, 0, "pool.ntp.org", "time.nist.gov");
  int attempts = 0;
  while (time(nullptr) < 100000 && attempts++ < 30) { 
    Serial.print(".");
    delay(200);
  }
  if (time(nullptr) > 100000) {
      Serial.println("\n✅ Time set successfully!");
  } else {
      Serial.println("\n❌ Time failed to set! HTTPS/Alerts may fail.");
  }
  // ----------------------------------------
}

void loop() {
  // 1. Core Functions
  if (WiFi.status() == WL_CONNECTED) {
    Blynk.run();
    checkWifiStatus();
  } else {
    checkWifiStatus();
  }
  
  // 2. Sensor Handling & Calculation
  handleMax30102Retries();
  collectMAX30102Samples();    
  performRegularReadings();    
  handleDS18B20();          
  readDHTSensor();           
  
  // 3. Output/Feedback
  handleDFPlayerMessages();
  printVitalsToSerial();
  
  // 4. Alert & Maintenance
  checkSystemFaults();
  retryUnsentAlerts();

  // 5. Idle Timeout
  if (isFingerPlaced()) {
    lastActiveTime = millis();
  }
  // Deep sleep is active: ESP32 sleeps if inactive for 'idleTimeout'
   if (millis() - lastActiveTime > idleTimeout) {
    Serial.println("System idle for too long. Entering deep sleep.");
    esp_deep_sleep_start(); 
   }
}