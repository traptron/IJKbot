#pragma once

#include <cstdint>
#include <cstring>

namespace esc {
constexpr uint16_t kMinimumUs = 1000;
constexpr uint16_t kMaximumUs = 1885;  // Bench limit, not an RPM/power limit.
constexpr uint16_t kMaximumSpeed = 2600;
constexpr uint16_t kFullThrottleUs = 2000;
constexpr const char *kVersion = "PWM6 GPIO4 GPIO5 SPEED0_2300 HOLD";
constexpr uint32_t kTimeoutMs = 200;
constexpr uint32_t kStartupMs = 3000;

// Independent of Arduino so the failsafe can be tested without a motor.
class Control {
 public:
  explicit Control(uint32_t start_ms = 0) : start_ms_(start_ms) {}

  bool tick(uint32_t now) {
    if (armed_ && static_cast<uint32_t>(now - last_command_ms_) >= kTimeoutMs) {
      stop();
      return true;
    }
    return false;
  }

  const char *command(const char *line, uint32_t now) {
    tick(now);  // A late packet must never revive the previous armed state.
    if (std::strcmp(line, "stop") == 0) {
      stop();
      return "OK STOP";
    }
    if (std::strcmp(line, "status") == 0) {
      return armed_ ? "STATE ARMED" : "STATE DISARMED";
    }
    if (std::strcmp(line, "version") == 0) {
      return kVersion;
    }
    if (std::strcmp(line, "brush?") == 0) {
      return "BRUSH1";
    }
    const bool idle = std::strcmp(line, "brush idle") == 0;
    if (idle || std::strcmp(line, "brush active") == 0) {
      if (!armed_) return "ERR DISARMED";
      const uint16_t speed4 = idle ? 500 : 2300;
      pulse_us_[0] = speed_to_us(speed4);
      pulse_us_[1] = speed_to_us(speed4 / 2);
      last_command_ms_ = now;
      return idle ? "OK IDLE" : "OK ACTIVE";
    }
    if (std::strcmp(line, "arm") == 0) {
      if (armed_) {
        stop();
        return "ERR ALREADY_ARMED; STOPPED";
      }
      if (static_cast<uint32_t>(now - start_ms_) < kStartupMs) {
        return "ERR WAIT_3_SECONDS";
      }
      armed_ = true;
      pulse_us_[0] = pulse_us_[1] = kMinimumUs;
      last_command_ms_ = now;
      return "OK ARM";
    }
    if (std::strncmp(line, "speed ", 6) == 0) {
      uint16_t values[2] = {};
      const char *cursor = line + 6;
      for (unsigned i = 0; i < 2; ++i) {
        unsigned digits = 0;
        while (*cursor >= '0' && *cursor <= '9' && digits < 4) {
          values[i] = static_cast<uint16_t>(values[i] * 10 + *cursor++ - '0');
          ++digits;
        }
        if (digits == 0 || (i == 0 ? *cursor != ' ' : *cursor != '\0')) {
          stop();
          return "ERR SPEED_FORMAT; STOPPED";
        }
        if (values[i] > kMaximumSpeed) {
          stop();
          return "ERR SPEED_RANGE_0_2600; STOPPED";
        }
        if (i == 0) {
          ++cursor;
        }
      }
      if (!armed_) {
        return "ERR DISARMED";
      }
      for (unsigned i = 0; i < 2; ++i) {
        const uint16_t us = speed_to_us(values[i]);
        if (values[i] > 2300 || us > kMaximumUs) {
          stop();
          return "ERR RANGE_0_2300; STOPPED";
        }
      }
      for (unsigned i = 0; i < 2; ++i) {
        pulse_us_[i] = speed_to_us(values[i]);
      }
      last_command_ms_ = now;
      return nullptr;
    }
    if (std::strncmp(line, "set ", 4) == 0) {
      // Accept exactly four decimal digits, with no signs, suffixes or overflow.
      if (std::strlen(line) != 8) {
        stop();
        return "ERR FORMAT; STOPPED";
      }
      uint16_t value = 0;
      for (unsigned i = 4; i < 8; ++i) {
        if (line[i] < '0' || line[i] > '9') {
          stop();
          return "ERR FORMAT; STOPPED";
        }
        value = static_cast<uint16_t>(value * 10 + line[i] - '0');
      }
      if (value < kMinimumUs || value > kMaximumUs) {
        stop();
        return "ERR PULSE_1000_1885; STOPPED";
      }
      if (!armed_) {
        return "ERR DISARMED";
      }
      pulse_us_[0] = pulse_us_[1] = value;
      last_command_ms_ = now;
      return nullptr;  // No acknowledgement flood for 20 Hz keepalives.
    }
    stop();
    return "ERR COMMAND; STOPPED";
  }

  void stop() {
    armed_ = false;
    pulse_us_[0] = pulse_us_[1] = kMinimumUs;
  }

  static uint16_t speed_to_us(uint16_t speed) {
    return kMinimumUs + (static_cast<uint32_t>(speed) * (kFullThrottleUs - kMinimumUs) +
                         kMaximumSpeed / 2) / kMaximumSpeed;
  }

  uint16_t pulse_us(unsigned channel = 0) const { return pulse_us_[channel]; }
  bool armed() const { return armed_; }

 private:
  uint32_t start_ms_;
  uint32_t last_command_ms_ = 0;
  uint16_t pulse_us_[2] = {kMinimumUs, kMinimumUs};
  bool armed_ = false;
};
}  // namespace esc
