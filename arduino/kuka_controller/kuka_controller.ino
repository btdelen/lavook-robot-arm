/*
 * ============================================================================
 *              KUKA ROBOT ARM + ESP-01 WIFI CONTROL (AT COMMANDS)
 * ============================================================================
 *
 * DESCRIPTION:
 * This code runs on Arduino Mega and performs two main tasks:
 * 1. Controls ESP-01 module via AT commands (WiFi connection)
 * 2. Controls servo motors (robot arm movement)
 *
 * ADVANTAGE: No need to program ESP-01! Uses factory AT firmware.
 *
 * WIRING DIAGRAM:
 * ---------------
 *
 *   ESP-01 Adapter          Arduino Mega
 *   ─────────────          ─────────────
 *      VCC  ───────────────► 5V (or 3.3V)
 *      GND  ───────────────► GND
 *      TX   ───────────────► Pin 19 (RX1)
 *      RX   ───────────────► Pin 18 (TX1)
 *
 *   Servo Motors            Arduino Mega
 *   ─────────────          ─────────────
 *      Base      ──────────► Pin 3
 *      Shoulder  ──────────► Pin 5
 *      Elbow     ──────────► Pin 6
 *      Wrist     ──────────► Pin 9
 *      Gripper   ──────────► Pin 10
 *
 * COMMAND FORMAT:
 * ---------------
 * "Base,Shoulder,Elbow,Wrist,Gripper"
 * Example: "90,150,120,60,0"
 *
 * 3D MODEL CREDIT:
 * ----------------
 * 4DOF Robotic Arm (Cobot KUKA based) by andrem4c
 * https://cults3d.com/en/3d-model/gadget/4dof-robotic-arm-cobot-kuka-based
 *
 * ============================================================================
 */

#include <Servo.h>

// ============================================================================
//                              WIFI SETTINGS
// ============================================================================
// IMPORTANT: Enter your own WiFi credentials!

#define WIFI_SSID "YOUR_WIFI_NAME"     // WiFi network name
#define WIFI_PASS "YOUR_WIFI_PASSWORD" // WiFi password
#define SERVER_PORT "8080"             // TCP server port

// ============================================================================
//                              PIN DEFINITIONS
// ============================================================================

#define PIN_BASE 3
#define PIN_SHOULDER 5
#define PIN_ELBOW 6
#define PIN_WRIST 9
#define PIN_GRIPPER 10

// ============================================================================
//                              SERVO OBJECTS
// ============================================================================

Servo servoBase;
Servo servoShoulder;
Servo servoElbow;
Servo servoWrist;
Servo servoGripper;

// ============================================================================
//                           POSITION VARIABLES
// ============================================================================

int posBase = 90;
int posShoulder = 150;
int posElbow = 120;
int posWrist = 60;
int posGripper = 0;

int smoothDelay = 15; // Smooth movement delay (ms)

// ============================================================================
//                           GLOBAL VARIABLES
// ============================================================================

String inputBuffer = "";    // Input data buffer
bool wifiConnected = false; // WiFi connection status
bool serverStarted = false; // TCP server status

// ============================================================================
//                              SETUP FUNCTION
// ============================================================================

void setup() {
  // USB Serial for debugging
  Serial.begin(115200);
  Serial.println("\n[KUKA] Robot Arm Starting...");

  // Serial1 for ESP-01 communication
  // Mega: Pin 18 (TX1), Pin 19 (RX1)
  Serial1.begin(115200);

  // Attach servos
  servoBase.attach(PIN_BASE);
  servoShoulder.attach(PIN_SHOULDER);
  servoElbow.attach(PIN_ELBOW);
  servoWrist.attach(PIN_WRIST);
  servoGripper.attach(PIN_GRIPPER);

  // Set initial position
  servoBase.write(posBase);
  servoShoulder.write(posShoulder);
  servoElbow.write(posElbow);
  servoWrist.write(posWrist);
  servoGripper.write(posGripper);

  Serial.println("[KUKA] Servos ready.");

  delay(1000);

  // Initialize WiFi
  setupWiFi();
}

// ============================================================================
//                          WIFI SETUP FUNCTION
// ============================================================================

void setupWiFi() {
  Serial.println("[WIFI] Starting ESP-01...");

  // Reset ESP-01
  sendATCommand("AT+RST", 2000);
  delay(1000);

  // Connection test
  if (!sendATCommand("AT", 1000)) {
    Serial.println("[WIFI] ESP-01 not responding!");
    Serial.println("[WIFI] Check connections.");
    return;
  }
  Serial.println("[WIFI] ESP-01 ready.");

  // Set WiFi mode to Station
  sendATCommand("AT+CWMODE=1", 1000);

  // Connect to WiFi
  Serial.print("[WIFI] Connecting to: ");
  Serial.println(WIFI_SSID);

  String cmd = "AT+CWJAP=\"";
  cmd += WIFI_SSID;
  cmd += "\",\"";
  cmd += WIFI_PASS;
  cmd += "\"";

  if (sendATCommand(cmd, 10000)) {
    wifiConnected = true;
    Serial.println("[WIFI] Connection successful!");

    // Show IP address
    sendATCommand("AT+CIFSR", 2000);

    // Enable multiple connections
    sendATCommand("AT+CIPMUX=1", 1000);

    // Start TCP Server
    String serverCmd = "AT+CIPSERVER=1,";
    serverCmd += SERVER_PORT;

    if (sendATCommand(serverCmd, 1000)) {
      serverStarted = true;
      Serial.print("[WIFI] TCP Server started on port: ");
      Serial.println(SERVER_PORT);
    }
  } else {
    Serial.println("[WIFI] Connection failed!");
    Serial.println("[WIFI] Check SSID and password.");
  }
}

// ============================================================================
//                          AT COMMAND FUNCTION
// ============================================================================

bool sendATCommand(String cmd, int timeout) {
  // Send command to ESP-01
  Serial1.println(cmd);
  Serial.print("[AT] >> ");
  Serial.println(cmd);

  // Wait for response
  long startTime = millis();
  String response = "";

  while (millis() - startTime < timeout) {
    while (Serial1.available()) {
      char c = Serial1.read();
      response += c;
    }

    // Check for success
    if (response.indexOf("OK") != -1) {
      Serial.println("[AT] << OK");
      return true;
    }

    // Check for error
    if (response.indexOf("ERROR") != -1 || response.indexOf("FAIL") != -1) {
      Serial.println("[AT] << ERROR");
      return false;
    }
  }

  // Timeout
  Serial.println("[AT] << Timeout");
  return false;
}

// ============================================================================
//                              LOOP FUNCTION
// ============================================================================

void loop() {
  // ===== READ FROM USB SERIAL (Debug/Wired) =====
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      processCommand(inputBuffer);
      inputBuffer = "";
    } else {
      inputBuffer += c;
    }
  }

  // ===== READ FROM ESP-01 (WiFi) =====
  while (Serial1.available()) {
    String line = Serial1.readStringUntil('\n');

    // +IPD = incoming TCP data
    // Format: +IPD,<connection_id>,<length>:<data>
    if (line.indexOf("+IPD") != -1) {
      // Extract data
      int colonIndex = line.indexOf(':');
      if (colonIndex != -1) {
        String data = line.substring(colonIndex + 1);
        data.trim();

        if (data.length() > 0) {
          Serial.print("[WIFI] Received: ");
          Serial.println(data);

          processCommand(data);

          // Send response
          sendToClient(0, "OK:" + data);
        }
      }
    }
  }
}

// ============================================================================
//                          SEND TO CLIENT
// ============================================================================

void sendToClient(int connId, String msg) {
  String cmd = "AT+CIPSEND=";
  cmd += connId;
  cmd += ",";
  cmd += (msg.length() + 2); // +2 for \r\n

  Serial1.println(cmd);
  delay(100);
  Serial1.println(msg);
}

// ============================================================================
//                          PROCESS COMMAND
// ============================================================================

void processCommand(String data) {
  data.trim();
  if (data.length() == 0)
    return;

  // Parse comma-separated values
  int values[5];
  int index = 0;
  int startPos = 0;

  for (int i = 0; i <= data.length(); i++) {
    if (data.charAt(i) == ',' || i == data.length()) {
      String part = data.substring(startPos, i);
      if (index < 5) {
        values[index] = part.toInt();
        index++;
      }
      startPos = i + 1;
    }
  }

  // If 5 values received, start movement
  if (index == 5) {
    int targetBase = constrain(values[0], 0, 180);
    int targetShoulder = constrain(values[1], 0, 180);
    int targetElbow = constrain(values[2], 0, 180);
    int targetWrist = constrain(values[3], 0, 180);
    int targetGripper = constrain(values[4], 0, 180);

    Serial.print("[KUKA] Moving: ");
    Serial.print(targetBase);
    Serial.print(",");
    Serial.print(targetShoulder);
    Serial.print(",");
    Serial.print(targetElbow);
    Serial.print(",");
    Serial.print(targetWrist);
    Serial.print(",");
    Serial.println(targetGripper);

    smoothMove(targetBase, targetShoulder, targetElbow, targetWrist,
               targetGripper);

    Serial.println("[KUKA] OK");
  }
}

// ============================================================================
//                          SMOOTH MOVEMENT
// ============================================================================

void smoothMove(int tBase, int tShoulder, int tElbow, int tWrist,
                int tGripper) {

  while (posBase != tBase || posShoulder != tShoulder || posElbow != tElbow ||
         posWrist != tWrist || posGripper != tGripper) {

    if (posBase < tBase)
      posBase++;
    else if (posBase > tBase)
      posBase--;

    if (posShoulder < tShoulder)
      posShoulder++;
    else if (posShoulder > tShoulder)
      posShoulder--;

    if (posElbow < tElbow)
      posElbow++;
    else if (posElbow > tElbow)
      posElbow--;

    if (posWrist < tWrist)
      posWrist++;
    else if (posWrist > tWrist)
      posWrist--;

    if (posGripper < tGripper)
      posGripper++;
    else if (posGripper > tGripper)
      posGripper--;

    servoBase.write(posBase);
    servoShoulder.write(posShoulder);
    servoElbow.write(posElbow);
    servoWrist.write(posWrist);
    servoGripper.write(posGripper);

    delay(smoothDelay);
  }
}

// ============================================================================
//                              END OF FILE
// ============================================================================
/*
 * USAGE:
 * ------
 * 1. Change WiFi name and password above
 * 2. Upload to Arduino Mega
 * 3. Open Serial Monitor at 115200 baud
 * 4. Note the IP address
 * 5. In Python GUI, select WiFi mode, enter IP, connect
 *
 * TROUBLESHOOTING:
 * ----------------
 * - "ESP-01 not responding": Check connections, TX-RX crossed?
 * - "Connection failed": Is SSID/password correct?
 * - Slow response: Reduce smoothDelay value
 */
