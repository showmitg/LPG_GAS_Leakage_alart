#include <SPI.h>
#include <SD.h>
#include <Wire.h>
#include <EEPROM.h>
#include <Servo.h>
#include "HX711.h"
#include <U8g2lib.h>

U8G2_SSD1306_128X64_NONAME_1_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
HX711 scale;
Servo valve_servo;

// pin definitions
const int mq6_ao = A0;
const int mq6_do = 2;
const int hx711_dt = 3;
const int hx711_sck = 4;
const int green_led = 5;
const int red_led = 6;
const int buzzer_pin = 7;
const int servo_pin = 8;
const int relay_pin = 9;
const int sd_cs = 10;

// calibration and threshold settings
const float calibration_factor = -398.77;
const float lpg_capacity_g = 2000.0;
const float cylinder_tare_g = 0.0; // empty cylinder weight in grams
const float avg_daily_use_g = 50.0;
const float low_gas_limit_g = 200.0;
const int mq6_threshold = 500;

// relay polarity (active high: D9 high turns fan on)
const bool relay_active_low = false;
const byte relay_off = relay_active_low ? HIGH : LOW;
const byte relay_on = relay_active_low ? LOW : HIGH;

const unsigned long demo_ms = 10000UL;
const unsigned long warmup_ms = 60000UL;
const unsigned long log_ms = 10000UL;
const uint16_t eeprom_magic = 0x4C50;

enum system_status {
  status_warming,
  status_safe,
  status_low_gas,
  status_leak,
  status_scale_err
};

system_status current_status = status_warming;

float gross_weight = 0;
float gas_weight = 0;
float days_left = 0;
int mq_analog = 0;
byte mq_digital = HIGH;
byte alarm_count = 0;

bool zero_set = false;
bool scale_ok = false;
bool sd_ok = false;
bool oled_ok = false;
bool is_leaking = false;
bool demo_mode = false;

unsigned long last_log = 0;
unsigned long last_update = 0;
unsigned long demo_start = 0;

bool read_raw(byte samples, long &result) {
  long sum = 0;
  for (byte i = 0; i < samples; i++) {
    if (!scale.wait_ready_timeout(500)) {
      return false;
    }
    long r = scale.read();
    if (r == 0 || r == 8388607L || r == -8388608L) {
      return false;
    }
    sum += r;
  }
  result = sum / samples;
  return true;
}

void tare_scale() {
  long zero;
  if (!read_raw(20, zero)) {
    Serial.println(F("tare failed: check hx711"));
    return;
  }
  scale.set_offset(zero);
  EEPROM.put(0, eeprom_magic);
  EEPROM.put(2, zero);
  zero_set = true;
  Serial.println(F("tare saved"));
}

void load_zero() {
  uint16_t magic;
  EEPROM.get(0, magic);
  if (magic == eeprom_magic) {
    long zero;
    EEPROM.get(2, zero);
    scale.set_offset(zero);
    zero_set = true;
    Serial.println(F("saved zero loaded"));
  } else {
    tare_scale();
  }
}

void read_weight() {
  long raw;
  scale_ok = zero_set && read_raw(5, raw);
  if (!scale_ok) {
    return;
  }
  gross_weight = (raw - scale.get_offset()) / calibration_factor;
  gas_weight = constrain(gross_weight - cylinder_tare_g, 0.0, lpg_capacity_g);
  days_left = gas_weight / avg_daily_use_g;
}

void read_gas() {
  mq_analog = analogRead(mq6_ao);
  mq_digital = digitalRead(mq6_do);
  bool gas_detected = (mq_analog >= mq6_threshold || mq_digital == LOW);

  if (millis() < warmup_ms || !gas_detected) {
    alarm_count = 0;
  } else if (alarm_count < 3) {
    alarm_count++;
  }

  is_leaking = (millis() >= warmup_ms && alarm_count >= 3);
}

void update_status() {
  if (millis() < warmup_ms) {
    current_status = status_warming;
  } else if (is_leaking) {
    current_status = status_leak;
  } else if (!scale_ok) {
    current_status = status_scale_err;
  } else if (gas_weight <= low_gas_limit_g) {
    current_status = status_low_gas;
  } else {
    current_status = status_safe;
  }
}

const __FlashStringHelper *get_status_text() {
  switch (current_status) {
    case status_warming: return F("WARMING UP");
    case status_safe:    return F("SAFE");
    case status_low_gas: return F("LOW GAS");
    case status_leak:    return F("GAS ALERT!");
    default:             return F("SCALE ERROR");
  }
}

void control_outputs() {
  if (demo_mode && (millis() - demo_start >= demo_ms)) {
    demo_mode = false;
  }

  bool alert = is_leaking || demo_mode;
  bool red_state = alert || current_status == status_low_gas || current_status == status_scale_err;

  digitalWrite(green_led, current_status == status_safe && !demo_mode);
  digitalWrite(red_led, red_state);

  if (alert) {
    tone(buzzer_pin, 2500);
  } else if (current_status == status_low_gas) {
    tone(buzzer_pin, 1200, 150);
  } else {
    noTone(buzzer_pin);
  }

  // keep fan on when leak is detected or during demo
  bool fan_on = is_leaking || demo_mode;
  digitalWrite(relay_pin, fan_on ? relay_on : relay_off);

  // rotate servo to 40 degrees on leak, otherwise back to 0
  valve_servo.write(is_leaking ? 40 : 0);
}

void draw_centered(const char *text, byte y) {
  int x = (128 - (int)oled.getStrWidth(text)) / 2;
  oled.drawStr(x < 0 ? 0 : x, y, text);
}

void update_display() {
  if (!oled_ok) {
    return;
  }

  char line1[22] = "";
  char line2[22] = "";
  char line3[22] = "";
  char status_buf[14];
  char num_buf[8];

  strncpy_P(status_buf, (PGM_P)get_status_text(), sizeof(status_buf) - 1);
  status_buf[sizeof(status_buf) - 1] = '\0';

  if (demo_mode) {
    strcpy_P(status_buf, PSTR("SIM LEAK"));
  }

  if (current_status == status_warming) {
    strcpy_P(line1, PSTR("MQ-6 sensor"));
    strcpy_P(line2, PSTR("Please wait..."));
  } else if (scale_ok) {
    dtostrf(gas_weight, 1, 0, num_buf);
    snprintf_P(line1, sizeof(line1), PSTR("Remaining: %s g"), num_buf);
    dtostrf(gas_weight / lpg_capacity_g * 100.0, 1, 0, num_buf);
    snprintf_P(line2, sizeof(line2), PSTR("Gas level: %s%%"), num_buf);
    dtostrf(days_left, 1, 1, num_buf);
    snprintf_P(line3, sizeof(line3), PSTR("Lasts: %s days"), num_buf);
  } else {
    strcpy_P(line1, PSTR("Weight unavailable"));
    strcpy_P(line2, PSTR("Check HX711"));
  }

  oled.firstPage();
  do {
    oled.setFont(u8g2_font_6x10_tf);
    draw_centered("LPG MONITOR", 10);
    oled.drawHLine(0, 13, 128);
    draw_centered(line1, 26);
    draw_centered(line2, 38);
    draw_centered(line3, 50);
    draw_centered(status_buf, 63);
  } while (oled.nextPage());
}

void print_row(Print &out) {
  out.print(millis() / 1000);
  out.print(',');
  out.print(mq_analog);
  out.print(',');
  out.print(mq_digital);
  out.print(',');

  if (scale_ok) {
    out.print(gross_weight, 1);
    out.print(',');
    out.print(gas_weight, 1);
    out.print(',');
    out.print(days_left, 1);
  } else {
    out.print(F(",,"));
  }

  out.print(',');
  out.println(get_status_text());
}

void init_sd() {
  sd_ok = SD.begin(sd_cs);
  if (!sd_ok) {
    Serial.println(F("sd failed"));
    return;
  }

  if (!SD.exists("LPGDATA.CSV")) {
    File f = SD.open("LPGDATA.CSV", FILE_WRITE);
    if (f) {
      f.println(F("Time_s,MQ6_AO,MQ6_DO,Gross_g,LPG_g,Days,Status"));
      f.close();
    }
  }
}

void save_to_sd() {
  if (!sd_ok) {
    return;
  }

  File f = SD.open("LPGDATA.CSV", FILE_WRITE);
  if (!f) {
    Serial.println(F("sd write error"));
    return;
  }

  print_row(f);
  f.close();
  Serial.println(F("sd: data saved"));
}

void setup() {
  digitalWrite(relay_pin, relay_off);
  pinMode(relay_pin, OUTPUT);
  pinMode(mq6_do, INPUT);
  pinMode(green_led, OUTPUT);
  pinMode(red_led, OUTPUT);
  pinMode(buzzer_pin, OUTPUT);

  valve_servo.attach(servo_pin);
  valve_servo.write(0);

  Serial.begin(9600);
  Wire.begin();

  for (byte addr = 0x3C; addr <= 0x3D && !oled_ok; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      oled.setI2CAddress(addr << 1);
      oled.begin();
      oled_ok = true;
    }
  }

  if (!oled_ok) {
    Serial.println(F("oled not found"));
  }

  scale.begin(hx711_dt, hx711_sck);
  load_zero();
  init_sd();
  Serial.println(F("t = re-zero (empty platform), d = fan demo"));
}

void loop() {
  if (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 't') {
      tare_scale();
    }
    if (c == 'd' && current_status != status_warming && !is_leaking) {
      demo_mode = true;
      demo_start = millis();
    }
  }

  if (millis() - last_update >= 1000) {
    last_update = millis();
    read_gas();
    read_weight();
    update_status();
    control_outputs();
    update_display();
    print_row(Serial);
  }

  if (millis() - last_log >= log_ms) {
    last_log = millis();
    save_to_sd();
  }
}
