#define USE_US_TIMER
#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <Servo.h>

// Wi-Fi settings
const char* WIFI_SSID = "EdNet";
const char* WIFI_PASSWORD = "Huawei@123";

// MQTT settings - topic MUST match recognize_mqtt.py (--mqtt-topic)
const char* MQTT_SERVER = "157.173.101.159";
const uint16_t MQTT_PORT = 1883;
const char* MQTT_TOPIC = "vision/aurore-mukundwa/movement";
const char* MQTT_CLIENT_ID = "aurore-mukundwa-face-servo";

// Servo configuration — your wiring:
//   signal (yellow/orange) -> D5 (GPIO14)
//   power  (red)           -> VIN
//   ground (brown/black)   -> GND
const uint8_t SERVO_PIN = 14; // D5 / GPIO14
const int SERVO_MIN_ANGLE = 0;
const int SERVO_MAX_ANGLE = 180;
const int SERVO_CENTER_ANGLE = 90;
const int TRACK_STEP = 2;
const int SEARCH_STEP = 2;
const int MAX_TRACK_STEP = 5;
const unsigned long TRACK_INTERVAL_MS = 90;
const unsigned long SEARCH_INTERVAL_MS = 140;
const unsigned long SEARCH_END_PAUSE_MS = 500;
const unsigned long COMMAND_TIMEOUT_MS = 5000;
const unsigned long DEBUG_HEARTBEAT_MS = 5000;
const bool SERVO_BOOT_TEST = true;

const bool REVERSE_SERVO = true;

enum MovementCommand {
  CMD_IDLE,
  CMD_LEFT,
  CMD_RIGHT,
  CMD_CENTER,
  CMD_SEARCH
};

const char* commandName(MovementCommand cmd) {
  switch (cmd) {
    case CMD_LEFT: return "LEFT";
    case CMD_RIGHT: return "RIGHT";
    case CMD_CENTER: return "CENTER";
    case CMD_SEARCH: return "SEARCH";
    default: return "IDLE";
  }
}

WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);
Servo panServo;

MovementCommand currentCommand = CMD_IDLE;
int servoAngle = SERVO_CENTER_ANGLE;
int sweepDirection = 1;
int dynamicTrackStep = TRACK_STEP;
unsigned long lastMoveAt = 0;
unsigned long lastReconnectAttempt = 0;
unsigned long lastCommandAt = 0;
unsigned long searchPauseUntil = 0;
unsigned long lastHeartbeatAt = 0;

// --- Core Logic ---

void setServoAngle(int angle) {
  angle = constrain(angle, SERVO_MIN_ANGLE, SERVO_MAX_ANGLE);
  if (angle == servoAngle) {
    return;
  }
  servoAngle = angle;
  panServo.write(servoAngle);
}

void applyTrackingStep(int logicalDirection) {
  int direction = REVERSE_SERVO ? -logicalDirection : logicalDirection;
  setServoAngle(servoAngle + (direction * dynamicTrackStep));
}

bool parseCommand(const String& rawMessage, MovementCommand& outCommand) {
  String message = rawMessage;
  message.trim();
  message.toUpperCase();
  if (message.length() == 0) {
    return false;
  }

  int colon = message.indexOf(':');
  if (colon > 0) {
    dynamicTrackStep = constrain(message.substring(colon + 1).toInt(), 1, MAX_TRACK_STEP);
    message = message.substring(0, colon);
  } else {
    dynamicTrackStep = TRACK_STEP;
  }

  if (message.startsWith("CMD_")) {
    message = message.substring(4);
  }

  if (message == "LEFT" || message == "MOVED_LEFT") {
    outCommand = CMD_LEFT;
    return true;
  }
  if (message == "RIGHT" || message == "MOVED_RIGHT") {
    outCommand = CMD_RIGHT;
    return true;
  }
  if (message == "CENTER" || message == "CENTERED") {
    outCommand = CMD_CENTER;
    return true;
  }
  if (message == "SEARCH" || message == "SEARCHING" || message == "OUT_OF_FRAME") {
    outCommand = CMD_SEARCH;
    return true;
  }
  if (message == "IDLE" || message == "STOP" || message == "STOPPED") {
    outCommand = CMD_IDLE;
    return true;
  }

  return false;
}

void applyMovementCommand(MovementCommand nextCommand, const char* source) {
  if (currentCommand == CMD_SEARCH && nextCommand != CMD_SEARCH) {
    Serial.printf("[STATE] Target found - leaving SEARCH (via %s)\n", source);
  } else if (currentCommand != CMD_SEARCH && nextCommand == CMD_SEARCH) {
    Serial.printf("[STATE] Target lost - entering SEARCH (via %s)\n", source);
    sweepDirection = (servoAngle >= SERVO_CENTER_ANGLE) ? -1 : 1;
    searchPauseUntil = 0;
  }

  if (nextCommand != currentCommand) {
    Serial.printf("[%s] %s -> %s (step=%d, angle=%d)\n",
                  source,
                  commandName(currentCommand),
                  commandName(nextCommand),
                  dynamicTrackStep,
                  servoAngle);
  }

  currentCommand = nextCommand;
  lastCommandAt = millis();

  // Move immediately on new command (do not wait for next interval tick).
  if (nextCommand == CMD_LEFT || nextCommand == CMD_RIGHT || nextCommand == CMD_SEARCH) {
    lastMoveAt = 0;
  } else if (nextCommand == CMD_CENTER) {
    setServoAngle(SERVO_CENTER_ANGLE);
    lastMoveAt = millis();
  }
}

// --- Inputs (MQTT & Serial) ---

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String message = "";
  message.reserve(length + 1);
  for (unsigned int i = 0; i < length; i++) {
    message += (char)payload[i];
  }

  MovementCommand nextCommand = CMD_IDLE;
  if (!parseCommand(message, nextCommand)) {
    Serial.printf("[MQTT] Ignored unknown payload: \"%s\"\n", message.c_str());
    return;
  }

  applyMovementCommand(nextCommand, "MQTT");
}

void handleSerial() {
  if (Serial.available() == 0) {
    return;
  }

  String input = Serial.readStringUntil('\n');
  MovementCommand newCmd = CMD_IDLE;
  if (!parseCommand(input, newCmd)) {
    Serial.printf("[SERIAL] Unknown command: \"%s\"\n", input.c_str());
    return;
  }

  applyMovementCommand(newCmd, "SERIAL");
}

// --- Networking ---

void connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  Serial.printf("[WiFi] Connecting to \"%s\"", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[WiFi] Connected  IP=%s  RSSI=%d dBm\n",
                  WiFi.localIP().toString().c_str(),
                  WiFi.RSSI());
  } else {
    Serial.println("\n[WiFi] Failed (check SSID/password or signal)");
  }
}

bool connectMqtt() {
  if (mqttClient.connected()) {
    return true;
  }

  if (millis() - lastReconnectAttempt < 5000) {
    return false;
  }
  lastReconnectAttempt = millis();

  Serial.printf("[MQTT] Connecting to %s:%u ... ", MQTT_SERVER, MQTT_PORT);
  if (!mqttClient.connect(MQTT_CLIENT_ID)) {
    Serial.printf("failed rc=%d\n", mqttClient.state());
    return false;
  }

  Serial.println("connected");
  if (mqttClient.subscribe(MQTT_TOPIC)) {
    Serial.printf("[MQTT] Subscribed: %s\n", MQTT_TOPIC);
  } else {
    Serial.printf("[MQTT] Subscribe FAILED: %s\n", MQTT_TOPIC);
  }
  return true;
}

void printHeartbeat() {
  unsigned long now = millis();
  if (now - lastHeartbeatAt < DEBUG_HEARTBEAT_MS) {
    return;
  }
  lastHeartbeatAt = now;

  Serial.printf("[HB] cmd=%s angle=%d wifi=%s mqtt=%s idle=%lums\n",
                commandName(currentCommand),
                servoAngle,
                WiFi.status() == WL_CONNECTED ? "ok" : "down",
                mqttClient.connected() ? "ok" : "down",
                now - lastCommandAt);
}

// --- Servo Handling ---

void handleServo() {
  unsigned long now = millis();

  // SEARCH sweeps until the PC sends track/IDLE commands again (no timeout).
  if (currentCommand != CMD_SEARCH && (now - lastCommandAt) > COMMAND_TIMEOUT_MS) {
    if (currentCommand != CMD_IDLE) {
      Serial.printf("[SERVO] Track timeout (%lums) -> IDLE\n", COMMAND_TIMEOUT_MS);
      currentCommand = CMD_IDLE;
    }
  }

  if (currentCommand == CMD_CENTER) {
    currentCommand = CMD_IDLE;
    return;
  }

  if (currentCommand == CMD_SEARCH) {
    if (now < searchPauseUntil) {
      return;
    }
    if (now - lastMoveAt < SEARCH_INTERVAL_MS) {
      return;
    }

    int nextAngle = servoAngle + (sweepDirection * SEARCH_STEP);

    if (nextAngle >= SERVO_MAX_ANGLE) {
      setServoAngle(SERVO_MAX_ANGLE);
      sweepDirection = -1;
      searchPauseUntil = now + SEARCH_END_PAUSE_MS;
      lastMoveAt = now;
      Serial.println("[SERVO] SEARCH at RIGHT (180) - pausing");
      return;
    }
    if (nextAngle <= SERVO_MIN_ANGLE) {
      setServoAngle(SERVO_MIN_ANGLE);
      sweepDirection = 1;
      searchPauseUntil = now + SEARCH_END_PAUSE_MS;
      lastMoveAt = now;
      Serial.println("[SERVO] SEARCH at LEFT (0) - pausing");
      return;
    }

    setServoAngle(nextAngle);
    lastMoveAt = now;
    return;
  }

  if (now - lastMoveAt < TRACK_INTERVAL_MS) {
    return;
  }
  lastMoveAt = now;

  if (currentCommand == CMD_LEFT) {
    applyTrackingStep(-1);
  } else if (currentCommand == CMD_RIGHT) {
    applyTrackingStep(1);
  }
}

void runServoBootTest() {
  if (!SERVO_BOOT_TEST) {
    return;
  }

  Serial.println("[SERVO] Boot test: center -> left -> right -> center");
  setServoAngle(SERVO_CENTER_ANGLE);
  delay(400);
  setServoAngle(SERVO_CENTER_ANGLE - 12);
  delay(500);
  setServoAngle(SERVO_CENTER_ANGLE + 12);
  delay(400);
  setServoAngle(SERVO_CENTER_ANGLE);
  Serial.println("[SERVO] Boot test done (if horn did not move, check wiring/power/pin)");
}

void initServo() {
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);
  delay(20);

  panServo.attach(SERVO_PIN, 500, 2400);
  setServoAngle(SERVO_CENTER_ANGLE);
  Serial.printf("[SERVO] Attached on GPIO%d, centered at %d deg\n", SERVO_PIN, servoAngle);
  runServoBootTest();
}

// --- Main ---

void setup() {
  Serial.begin(115200);
  delay(50);
  Serial.println();
  Serial.println("[SYS] Aurore Face-Servo starting...");
  Serial.printf("[SYS] Servo pin GPIO%d, topic \"%s\"\n", SERVO_PIN, MQTT_TOPIC);

  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setBufferSize(256);

  connectWiFi();
  connectMqtt();

  // Attach servo AFTER WiFi init to avoid ESP8266 timer conflicts with PWM.
  initServo();

  lastCommandAt = millis();
  lastHeartbeatAt = millis();

  Serial.println("[SYS] Ready. Serial test: LEFT | RIGHT | SEARCH | IDLE");
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    connectWiFi();
  }
  if (!mqttClient.connected()) {
    connectMqtt();
  }

  mqttClient.loop();
  handleSerial();
  handleServo();
  printHeartbeat();

  yield();
}
