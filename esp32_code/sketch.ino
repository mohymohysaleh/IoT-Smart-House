#include <WiFi.h>
#include <PubSubClient.h>
#include <DHT.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>

const char* WIFI_SSID     = "Wokwi-GUEST";       
const char* WIFI_PASSWORD = "";                 
const char* MQTT_BROKER   = "broker.hivemq.com"; 
const int   MQTT_PORT     = 1883;               
const char* MQTT_CLIENT_ID = "esp32-team01-001"; 

// Topic Definitions
#define TOPIC_TEMP     "team01/sensors/temperature"  
#define TOPIC_HUMID    "team01/sensors/humidity"     
#define TOPIC_LIGHT    "team01/sensors/light"       
#define TOPIC_MOTION   "team01/sensors/motion"       
#define TOPIC_DISTANCE "team01/sensors/distance"    
#define TOPIC_STATUS   "team01/system/status"       
#define TOPIC_LED      "team01/actuators/led"        
#define TOPIC_BUZZER   "team01/actuators/buzzer"     
#define TOPIC_SERVO    "team01/actuators/servo"      
#define TOPIC_RELAY    "team01/actuators/relay"     
#define TOPIC_CONFIG   "team01/config/thresholds"   

// Pins
#define PIN_DHT        5   // DHT22 data pin
#define PIN_LDR        34  // LDR analog pin (input only on ESP32)
#define PIN_PIR        13  // PIR digital output pin
#define PIN_TRIG       18  // Ultrasonic trigger pin
#define PIN_ECHO       19  // Ultrasonic echo pin
#define PIN_LED_RED    27  // Red LED pin
#define PIN_LED_YELLOW 26  // Yellow LED pin
#define PIN_LED_GREEN  25  // Green LED pin
#define PIN_BUZZER     33  // Buzzer pin
#define PIN_SERVO      32  // Servo signal pin
#define PIN_RELAY      12  // Relay input pin

// bjects for DHT , Servo, WiFi client, and MQTT client
DHT dht(PIN_DHT, DHT22);
Servo myServo;
WiFiClient espClient;
PubSubClient mqttClient(espClient);

unsigned long lastSensorPublish = 0, lastHeartbeat = 0, lastBuzzerOn = 0, startTime = 0;
bool buzzerActive = false;

// Interval constants in milliseconds
const long SENSOR_INTERVAL = 2000, HEARTBEAT_INTERVAL = 10000, BUZZER_DURATION = 2000;

// Threshold values for automatic control
float threshold_temp = 30.0, threshold_dist = 20.0;
int threshold_light = 1500;

// LED state variables and manual override tracking
bool ledRedState = false,
ledYellowState = false,
ledGreenState = false;

bool manualRedOverride = false,
manualYellowOverride = false,
manualGreenOverride = false;

unsigned long manualRedTime = 0,
manualYellowTime = 0,
manualGreenTime = 0;

const long MANUAL_TIMEOUT = 10000;  // 10 seconds timeout for manual overrides

// Function to set LED state and update the corresponding variable
void setLED(int pin, bool& stateVar, bool value) {
  stateVar = value;
  digitalWrite(pin, value ? HIGH : LOW);
}

// connect to WiFi
void connectWiFi() {
  Serial.print("Connecting to WiFi");
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.println("\nWiFi connected! IP: " + WiFi.localIP().toString());
}

// MQTT callback function to handle incoming messages
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  // Convert payload to string
  String message = "";
  for (unsigned int i = 0; i < length; i++) message += (char)payload[i];

  // Parse JSON payload
  StaticJsonDocument<256> doc;
  if (deserializeJson(doc, message)) return;

  String t = String(topic);

  // Handle LED control messages
  if (t == TOPIC_LED) {
    bool on = (String(doc["state"] | "off") == "on");
    String color = doc["color"] | "all";
    if (color == "red")    { setLED(PIN_LED_RED,    ledRedState,    on); manualRedOverride    = true; manualRedTime    = millis(); }
    else if (color == "yellow") { setLED(PIN_LED_YELLOW, ledYellowState, on); manualYellowOverride = true; manualYellowTime = millis(); }
    else if (color == "green")  { setLED(PIN_LED_GREEN,  ledGreenState,  on); manualGreenOverride  = true; manualGreenTime  = millis(); }
    else if (color == "all" && !on) {
      setLED(PIN_LED_RED, ledRedState, false); setLED(PIN_LED_YELLOW, ledYellowState, false); setLED(PIN_LED_GREEN, ledGreenState, false);
      manualRedOverride = manualYellowOverride = manualGreenOverride = true;
      manualRedTime = manualYellowTime = manualGreenTime = millis();
    }
  }
  // Handle buzzer control messages
  else if (t == TOPIC_BUZZER) {
    if (String(doc["state"] | "off") == "on") { digitalWrite(PIN_BUZZER, HIGH); buzzerActive = true; lastBuzzerOn = millis(); }
    else { digitalWrite(PIN_BUZZER, LOW); buzzerActive = false; }
  }
  // Handle servo control messages
  else if (t == TOPIC_SERVO) {
    myServo.write(constrain((int)(doc["angle"] | 0), 0, 180));
  }
  // Handle relay control messages
  else if (t == TOPIC_RELAY) {
    digitalWrite(PIN_RELAY, String(doc["state"] | "off") == "on" ? HIGH : LOW);
  }
  // Handle configuration messages for thresholds
  else if (t == TOPIC_CONFIG) {
    if (doc.containsKey("temp_max"))  threshold_temp  = doc["temp_max"];
    if (doc.containsKey("light_min")) threshold_light = doc["light_min"];
    if (doc.containsKey("dist_min"))  threshold_dist  = doc["dist_min"];
  }
}

// Function to connect to MQTT broker and subscribe to topics
void connectMQTT() {
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
  while (!mqttClient.connected()) {
    Serial.print("Connecting to MQTT...");
    if (mqttClient.connect(MQTT_CLIENT_ID)) {
      Serial.println("connected!");
      mqttClient.subscribe(TOPIC_LED);   mqttClient.subscribe(TOPIC_BUZZER);
      mqttClient.subscribe(TOPIC_SERVO); mqttClient.subscribe(TOPIC_RELAY);
      mqttClient.subscribe(TOPIC_CONFIG);
    } else { Serial.println("failed rc=" + String(mqttClient.state()) + " retry in 3s"); delay(3000); }
  }
}

// Function to publish JSON data to an MQTT topic
void publishJSON(const char* topic, JsonDocument& doc) {
  char buffer[256];
  serializeJson(doc, buffer);
  mqttClient.publish(topic, buffer);
}

// Function to read distance from ultrasonic sensor
float readDistance() {
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  long d = pulseIn(PIN_ECHO, HIGH, 30000);
  return (d == 0) ? 999.0 : d * 0.034 / 2.0;  // Convert to cm
}

// Function to run automatic control logic based on sensor readings
void runAutoControl(float temp, int light, bool motion, float dist) {
  unsigned long now = millis();

  // Reset manual overrides after timeout
  if (manualRedOverride    && now - manualRedTime    > MANUAL_TIMEOUT) manualRedOverride    = false;
  if (manualYellowOverride && now - manualYellowTime > MANUAL_TIMEOUT) manualYellowOverride = false;
  if (manualGreenOverride  && now - manualGreenTime  > MANUAL_TIMEOUT) manualGreenOverride  = false;

  // Automatic LED control based on conditions
  if (!manualRedOverride)    setLED(PIN_LED_RED,    ledRedState,    temp > threshold_temp);
  if (!manualYellowOverride) setLED(PIN_LED_YELLOW, ledYellowState, light < threshold_light); //how
  if (!manualGreenOverride)  setLED(PIN_LED_GREEN,  ledGreenState,  temp <= threshold_temp && light >= threshold_light && !motion);

  // Automatic buzzer control for motion detection
  if (motion && !buzzerActive) { digitalWrite(PIN_BUZZER, HIGH); buzzerActive = true; lastBuzzerOn = now; }

  // Automatic relay control based on temperature
  digitalWrite(PIN_RELAY, temp > threshold_temp ? HIGH : LOW);

  // Automatic servo control based on distance
  myServo.write((dist > 0 && dist < threshold_dist) ? 90 : 0);
}

// Setup function - runs once at startup
void setup() {
  Serial.begin(115200);

  // Initialize output pins and set to LOW
  int outPins[] = { PIN_TRIG, PIN_LED_RED, PIN_LED_YELLOW, PIN_LED_GREEN, PIN_BUZZER, PIN_RELAY };
  for (int p : outPins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }

  // Initialize input pins
  pinMode(PIN_PIR, INPUT); pinMode(PIN_ECHO, INPUT);

  // Initialize servo and set to 0 degrees
  myServo.attach(PIN_SERVO); myServo.write(0);

  // Initialize DHT sensor
  dht.begin();

  // Connect to WiFi and MQTT broker
  connectWiFi(); connectMQTT();

  // Record start time
  startTime = millis();
  Serial.println("System ready!");
}

// Main loop - runs repeatedly
void loop() {
  // Reconnect to MQTT if disconnected
  if (!mqttClient.connected()) connectMQTT();
  mqttClient.loop();

  // Reconnect to WiFi if disconnected
  if (WiFi.status() != WL_CONNECTED) connectWiFi();

  unsigned long now = millis();

  // Turn off buzzer after duration
  if (buzzerActive && now - lastBuzzerOn >= BUZZER_DURATION) {
    digitalWrite(PIN_BUZZER, LOW); buzzerActive = false;
  }

  // Publish sensor data every SENSOR_INTERVAL
  if (now - lastSensorPublish >= SENSOR_INTERVAL) {
    lastSensorPublish = now;

    // Read and publish temperature and humidity
    float temp = dht.readTemperature(), humid = dht.readHumidity();
    if (!isnan(temp) && !isnan(humid)) {
      StaticJsonDocument<128> d;
      d["value"] = temp;  d["unit"] = "C"; publishJSON(TOPIC_TEMP, d);
      d["value"] = humid; d["unit"] = "%"; publishJSON(TOPIC_HUMID, d);
    }

    // Read and publish light level
    int lightVal = analogRead(PIN_LDR);
    StaticJsonDocument<128> lDoc; lDoc["value"] = lightVal; lDoc["level"] = lightVal > 2000 ? "bright" : "dark";
    publishJSON(TOPIC_LIGHT, lDoc);

    // Read and publish motion status
    bool motion = digitalRead(PIN_PIR);
    StaticJsonDocument<64> mDoc; mDoc["detected"] = motion;
    publishJSON(TOPIC_MOTION, mDoc);

    // Read and publish distance
    float dist = readDistance();
    StaticJsonDocument<128> dDoc; dDoc["value"] = dist; dDoc["unit"] = "cm";
    publishJSON(TOPIC_DISTANCE, dDoc);

    // Run automatic control logic if temperature is valid
    if (!isnan(temp)) runAutoControl(temp, lightVal, motion, dist);
  }

  // Send heartbeat every HEARTBEAT_INTERVAL
  if (now - lastHeartbeat >= HEARTBEAT_INTERVAL) {
    lastHeartbeat = now;
    StaticJsonDocument<128> s;
    s["uptime"] = (now - startTime) / 1000; s["rssi"] = WiFi.RSSI(); s["free_heap"] = ESP.getFreeHeap();
    publishJSON(TOPIC_STATUS, s);
  }
}
