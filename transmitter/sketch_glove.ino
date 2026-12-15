#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

// ------------------- Pins on the glove -------------------
#define FLEX_PIN    34      // analog input from your flex voltage divider
#define BUTTON_PIN  15      // mode toggle button (to GND, uses internal pullup)
#define LED_PIN     2       // status LED (blinks until calibrated)

// ------------------- Packet we send to the robot -------------------
// IMPORTANT: this struct must match the receiver struct exactly
typedef struct struct_message {
  float x_tilt;      // roll  (left/right tilt)
  float y_tilt;      // pitch (forward/back tilt)
  int flex_value;    // raw ADC reading 0-4095
  int mode_state;    // 0 = drive mode, 1 = arm mode
} struct_message;

struct_message out;

// broadcast address = no pairing needed
uint8_t broadcastAddress[] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

// ------------------- Mode toggle stuff -------------------
bool isDriveMode = true;       // start in drive mode
int lastButtonState = HIGH;    // pullup means HIGH when not pressed

// ------------------- IMU -------------------
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x29);

void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(FLEX_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);

  // start the IMU
  if (!bno.begin()) {
    Serial.println("BNO055 not detected... check wiring/address.");
    while (true) {}
  }
  bno.setExtCrystalUse(true);

  // ESP-NOW setup (sender)
  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    while (true) {}
  }

  // add broadcast peer
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  // (If it already exists, add_peer can fail; that's fine, but usually it works)
  esp_now_add_peer(&peerInfo);

  Serial.println("Glove transmitter ready (broadcasting).");
}

void loop() {
  // ------------------- 1) Mode toggle button -------------------
  int currentButtonState = digitalRead(BUTTON_PIN);

  // detect a press (HIGH -> LOW)
  if (lastButtonState == HIGH && currentButtonState == LOW) {
    isDriveMode = !isDriveMode;   // flip modes
    delay(50);                    // simple debounce so it doesn't double toggle
  }
  lastButtonState = currentButtonState;

  // ------------------- 2) Read IMU -------------------
  sensors_event_t event;
  bno.getEvent(&event);

  // calibration status (helps make sure tilt data is trustworthy)
  uint8_t sys=0, gyro=0, accel=0, mag=0;
  bno.getCalibration(&sys, &gyro, &accel, &mag);

  // blink LED while calibrating, solid when "good enough"
  if (gyro == 3 && mag >= 2) {
    digitalWrite(LED_PIN, HIGH);
  } else {
    digitalWrite(LED_PIN, ((millis() / 200) % 2) ? HIGH : LOW);
  }

  // Using the same mapping used earlier:
  // event.orientation.y = Pitch
  // event.orientation.z = Roll
  float pitch = event.orientation.y;
  float roll  = event.orientation.z;

  // ------------------- 3) Read flex sensor -------------------
  int flexValue = analogRead(FLEX_PIN);

  // ------------------- 4) Fill packet -------------------
  out.x_tilt = roll;
  out.y_tilt = pitch;
  out.flex_value = flexValue;
  out.mode_state = isDriveMode ? 0 : 1;

  // ------------------- 5) Send packet -------------------
  esp_now_send(broadcastAddress, (uint8_t*)&out, sizeof(out));

  // optional debug (uncomment if want to see values on the glove)
  /*
  Serial.print("mode="); Serial.print(out.mode_state);
  Serial.print(" roll="); Serial.print(out.x_tilt, 1);
  Serial.print(" pitch="); Serial.print(out.y_tilt, 1);
  Serial.print(" flex="); Serial.println(out.flex_value);
  */

  delay(20); // ~50Hz update rate
}