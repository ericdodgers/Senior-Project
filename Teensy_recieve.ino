#include <FlexCAN_T4.h>

FlexCAN_T4<CAN2, RX_SIZE_256, TX_SIZE_16> can2;

const uint32_t DIST_ID = 0x100;   // must match the ESP32

void canCallback(const CAN_message_t &msg) {
  if (msg.id == DIST_ID && msg.len >= 3) {
    uint16_t raw = msg.buf[0] | (msg.buf[1] << 8);   // low byte first
    uint8_t count = msg.buf[2];

    Serial.print("Touch raw: ");
    Serial.print(raw);
    Serial.print("   (counter ");
    Serial.print(count);
    Serial.println(")");
  }
}

void setup() {
  Serial.begin(115200);
  can2.begin();
  can2.setBaudRate(500000);
  can2.enableFIFO();
  can2.enableFIFOInterrupt();
  can2.onReceive(canCallback);
  Serial.println("Teensy receiver ready");
}

void loop() {
  can2.events();
}