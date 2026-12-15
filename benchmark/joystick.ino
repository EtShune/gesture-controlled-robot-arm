#include <WiFi.h>
#include <esp_now.h>

typedef struct struct_message {
  float x_tilt;     // roll
  float y_tilt;     // pitch
  int flex_value;   // we fake this for gripper
  int mode_state;   // 0 drive, 1 arm
} struct_message;

struct_message out;
uint8_t broadcastAddress[] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

#define JOY_X 34
#define JOY_Y 35
#define JOY_SW 27

bool isDriveMode = true;
int lastSW = 1;

// center values (we’ll auto-calibrate at startup)
int cx = 2048, cy = 2048;

int dead = 250; // joystick deadzone (0-4095 scale)

float mapAxis(int v, int c) {
  int d = v - c;
  if (abs(d) < dead) return 0.0f;
  // scale to approx -45..+45 “degrees” so robot code can reuse same mapping
  float norm = (float)d / 2048.0f;     // about -1..+1
  norm = constrain(norm, -1.0f, 1.0f);
  return norm * 45.0f;
}

void setup() {
  Serial.begin(115200);
  pinMode(JOY_SW, INPUT_PULLUP);

  // read center once at boot
  delay(200);
  cx = analogRead(JOY_X);
  cy = analogRead(JOY_Y);

  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    while(true){}
  }

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  esp_now_add_peer(&peerInfo);

  Serial.println("Joystick transmitter ready (broadcast).");
}

unsigned long pressStart = 0;
bool gripperClosed = false;

void loop() {
  int x = analogRead(JOY_X);
  int y = analogRead(JOY_Y);
  int sw = digitalRead(JOY_SW); // 0 pressed

  // short press = toggle mode
  if (lastSW == 1 && sw == 0) {
    pressStart = millis();
  }
  if (lastSW == 0 && sw == 1) {
    unsigned long held = millis() - pressStart;
    if (held < 500) {
      isDriveMode = !isDriveMode;
    } else {
      gripperClosed = !gripperClosed; // long press toggles gripper
    }
  }
  lastSW = sw;

  out.x_tilt = mapAxis(x, cx); // roll
  out.y_tilt = mapAxis(y, cy); // pitch
  out.mode_state = isDriveMode ? 0 : 1;

  // fake flex values so robot uses its same gripper threshold logic
  out.flex_value = gripperClosed ? 500 : 3000;

  esp_now_send(broadcastAddress, (uint8_t*)&out, sizeof(out));
  delay(20); // ~50 Hz
}