#include <Arduino.h>
#include <driver/ledc.h>

#include "esc_control.hpp"

namespace {
// GPIO4/5 are output-capable on the ESP32-S3 DevKit and do not use its
// UART0 (43/44), native USB (19/20), or flash/octal PSRAM pins.
constexpr int kSignalGpios[] = {4, 5};
constexpr ledc_channel_t kChannels[] = {LEDC_CHANNEL_0, LEDC_CHANNEL_1};
constexpr uint32_t kFrequencyHz = 50;
constexpr uint32_t kPeriodUs = 1000000 / kFrequencyHz;
constexpr uint32_t kDutySteps = 1U << 14;
esc::Control control;
uint16_t applied_us[] = {0, 0};
char line[48];
size_t used = 0;
bool discard_line = false;

uint32_t duty_for(uint16_t pulse_us) {
  return (static_cast<uint32_t>(pulse_us) * kDutySteps + kPeriodUs / 2) / kPeriodUs;
}

void report(const char *message) {
  // A disconnected or flooded serial reader must not block the failsafe loop.
  if (message != nullptr && Serial.availableForWrite() >= static_cast<int>(strlen(message) + 2)) {
    Serial.println(message);
  }
}

void apply_output() {
  for (unsigned i = 0; i < 2; ++i) {
    if (applied_us[i] == control.pulse_us(i)) {
      continue;
    }
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, kChannels[i],
                                duty_for(control.pulse_us(i))));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, kChannels[i]));
    applied_us[i] = control.pulse_us(i);
  }
}
}  // namespace

void setup() {
  for (int gpio : kSignalGpios) {
    pinMode(gpio, OUTPUT);
    digitalWrite(gpio, LOW);
  }
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  // Native USB must not stall the 200 ms failsafe waiting for a host reader.
  Serial.setTxTimeoutMs(1);
#endif

  ledc_timer_config_t timer{};
  timer.speed_mode = LEDC_LOW_SPEED_MODE;
  timer.duty_resolution = LEDC_TIMER_14_BIT;
  timer.timer_num = LEDC_TIMER_0;
  timer.freq_hz = kFrequencyHz;
  timer.clk_cfg = LEDC_AUTO_CLK;
  ESP_ERROR_CHECK(ledc_timer_config(&timer));

  for (unsigned i = 0; i < 2; ++i) {
    ledc_channel_config_t channel{};
    channel.gpio_num = kSignalGpios[i];
    channel.speed_mode = LEDC_LOW_SPEED_MODE;
    channel.channel = kChannels[i];
    channel.intr_type = LEDC_INTR_DISABLE;
    channel.timer_sel = LEDC_TIMER_0;
    channel.duty = duty_for(esc::kMinimumUs);
    ESP_ERROR_CHECK(ledc_channel_config(&channel));
    applied_us[i] = esc::kMinimumUs;
  }
  control = esc::Control(millis());
  report("READY PWM6 GPIO4 GPIO5 50Hz; WAIT 3s");
}

void loop() {
  if (control.tick(millis())) {
    apply_output();
    report("FAILSAFE TIMEOUT; DISARMED");
  }
  // Bound work even if a host continuously floods the UART.
  for (unsigned budget = 0; budget < 64 && Serial.available(); ++budget) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      if (!discard_line && used != 0) {
        line[used] = '\0';
        const char *reply = control.command(line, millis());
        apply_output();
        report(reply);
      }
      used = 0;
      discard_line = false;
    } else if (!discard_line) {
      if (c < 32 || c > 126 || used >= sizeof(line) - 1) {
        control.stop();
        apply_output();
        report("ERR INVALID_LINE; STOPPED");
        discard_line = true;
        used = 0;
      } else {
        line[used++] = c;
      }
    }
  }
  delay(1);
}
