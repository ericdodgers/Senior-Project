#include "driver/twai.h"

#define CAN_TX_PIN  17
#define CAN_RX_PIN  16
#define TOUCH_PIN    4    // jumper wire in GPIO 4, other end loose

const uint32_t SENSOR_ID = 0x100;   // message ID for this sensor
uint8_t counter = 0;                // rolling counter to spot dropped frames

void setup() {
  Serial.begin(115200);

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g, &t, &f) != ESP_OK) { 
    Serial.println("install FAILED"); while (true) delay(1000); 
  }
  if (twai_start() != ESP_OK) { 
    Serial.println("start FAILED");   while (true) delay(1000); 
  }
  Serial.println("Touch node ready (ID 0x100)");
}

void loop() {
  // Average 4 readings to smooth the noise
  uint32_t sum = 0;
  for (int i = 0; i < 4; i++) sum += touchRead(TOUCH_PIN);
  uint16_t raw = sum / 4;

  twai_message_t msg = {};
  msg.identifier = SENSOR_ID;
  msg.data_length_code = 3;
  msg.data[0] = raw & 0xFF;          // low byte  (little-endian)
  msg.data[1] = (raw >> 8) & 0xFF;   // high byte
  msg.data[2] = counter++;           // rolling counter

  if (twai_transmit(&msg, pdMS_TO_TICKS(50)) == ESP_OK) {
    Serial.print("TX raw: ");
    Serial.println(raw);
  } else {
    Serial.println("TX failed (check bus wiring / other node)");
  }

  delay(100);   // about 10 frames per second
}