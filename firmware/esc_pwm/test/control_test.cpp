#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>

#include "esc_control.hpp"

int main() {
  esc::Control brushes;
  assert(std::strcmp(brushes.command("brush?", 3000), "BRUSH1") == 0);
  assert(std::strcmp(brushes.command("brush active", 3001), "ERR DISARMED") == 0);
  brushes.command("arm", 3002);
  brushes.command("brush idle", 3003);
  assert(brushes.pulse_us(0) == esc::Control::speed_to_us(500));
  assert(brushes.pulse_us(1) == esc::Control::speed_to_us(250));
  brushes.command("brush active", 3100);
  assert(brushes.pulse_us(0) == esc::Control::speed_to_us(2300));
  assert(brushes.pulse_us(1) == esc::Control::speed_to_us(1150));
  assert(brushes.tick(3300));
  brushes.command("brush idle", 3301);
  assert(!brushes.armed() && brushes.pulse_us(0) == 1000 && brushes.pulse_us(1) == 1000);
  esc::Control c;
  assert(c.pulse_us() == 1000 && !c.armed());
  assert(std::strcmp(c.command("arm", 2999), "ERR WAIT_3_SECONDS") == 0);
  c.command("set 1385", 3000);
  assert(!c.armed() && c.pulse_us() == 1000);
  c.command("arm", 3000);
  c.command("set 1385", 3050);
  assert(c.armed() && c.pulse_us() == 1385);
  assert(!c.tick(3249));
  assert(c.tick(3250));
  assert(!c.armed() && c.pulse_us() == 1000);
  // A delayed command cannot resume after loss of communication.
  c.command("set 1385", 3300);
  assert(!c.armed());
  c.command("arm", 3400);
  c.command("set 1385", 3600);
  assert(!c.armed());
  for (const char *bad : {"set 0999", "set 1886", "set 2000", "set -100", "set 1200x",
                          "set 999999999999999999", "set 12a0", "set  1000", "bogus"}) {
    c.command("arm", 4000);
    c.command("set 1385", 4050);
    c.command(bad, 4100);
    assert(!c.armed() && c.pulse_us() == 1000);
  }
  c.command("arm", 5000);
  c.command("set 1385", 5050);
  c.command("arm", 5100);
  assert(!c.armed() && c.pulse_us() == 1000);
  c.command("arm", 6000);
  c.command("set 1385", 6050);
  c.command("status", 6200);
  assert(c.tick(6250));  // Status queries do not extend the command lease.
  c.command("arm", 7000);
  c.command("set 1385", 7050);
  c.command("stop", 7051);
  assert(!c.armed() && c.pulse_us() == 1000);
  // millis() wraps after ~49 days; elapsed subtraction must still work.
  esc::Control wrap(UINT32_MAX - 3500);
  wrap.command("arm", UINT32_MAX - 100);
  wrap.command("set 1385", UINT32_MAX - 50);
  assert(wrap.armed());
  assert(!wrap.tick(148));
  assert(wrap.tick(149));

  // Two independent channels; a single command updates both atomically.
  esc::Control dual;
  assert(std::strcmp(dual.command("version", 0), esc::kVersion) == 0);
  dual.command("speed 2300 2300", 3000);
  assert(!dual.armed());
  dual.command("arm", 3000);
  dual.command("speed 0 2300", 3050);
  assert(dual.pulse_us(0) == 1000 && dual.pulse_us(1) == 1885);
  dual.command("speed 1650 0", 3100);
  assert(dual.pulse_us(0) == 1635 && dual.pulse_us(1) == 1000);
  dual.command("speed 2300 2300", 3150);
  assert(dual.pulse_us(0) == 1885 && dual.pulse_us(1) == 1885);
  dual.command("version", 3300);
  assert(!dual.tick(3349));
  assert(dual.tick(3350));  // Version queries cannot keep motors running.
  assert(!dual.armed() && dual.pulse_us(0) == 1000 && dual.pulse_us(1) == 1000);
  dual.command("speed 2300 2300", 3400);
  assert(!dual.armed());
  for (const char *bad : {"speed 2301 0", "speed 2600 0", "speed 2601 0", "speed 0 2601", "speed -1 0", "speed 0 -1",
                          "speed 1", "speed 1 2 3", "speed  1 2", "speed 1  2",
                          "speed 1 2 ", "speed 1 x", "speed 00000 0",
                          "speed 0 9999999999999999999999999999"}) {
    dual.command("arm", 4000);
    dual.command("speed 2300 2300", 4050);
    assert(dual.armed());
    dual.command(bad, 4100);
    assert(!dual.armed() && dual.pulse_us(0) == 1000 && dual.pulse_us(1) == 1000);
  }
  dual.command("arm", 5000);
  dual.command("speed 2300 1650", 5050);
  dual.command("stop", 5051);
  assert(!dual.armed() && dual.pulse_us(0) == 1000 && dual.pulse_us(1) == 1000);
  // Keepalives hold the chosen output until STOP, also across millis() wrap.
  for (const char *wire : {"speed 1000 0", "set 1385"}) {
    esc::Control held;
    held.command("arm", 3000);
    held.command(wire, 3050);
    for (uint32_t t = 3100; t <= 63050; t += 50) {
      held.command(wire, t);
      assert(held.armed() && held.pulse_us(0) == 1385);
    }
    held.command("stop", 63051);
    assert(!held.armed() && held.pulse_us(0) == 1000 && held.pulse_us(1) == 1000);
    held.command(wire, 63052);
    assert(!held.armed());
  }
  esc::Control held_wrap(UINT32_MAX - 5000);
  held_wrap.command("arm", UINT32_MAX - 750);
  const uint32_t first = UINT32_MAX - 700;
  held_wrap.command("speed 1000 0", first);
  for (uint32_t elapsed = 100; elapsed <= 10000; elapsed += 100) {
    held_wrap.command("speed 1000 0", first + elapsed);
    assert(held_wrap.armed());
  }
  assert(!held_wrap.tick(first + 10199));
  assert(held_wrap.tick(first + 10200));  // Losing keepalive still disarms in 200 ms.
  // Every small increment is accepted on the selected channel, without a 1000 jump.
  esc::Control steps;
  steps.command("arm", 3000);
  for (uint32_t value = 0; value <= 2300; value += 10) {
    char wire[32];
    std::snprintf(wire, sizeof(wire), "speed %u 0", static_cast<unsigned>(value));
    steps.command(wire, 3050 + value);
    assert(steps.armed());
    assert(steps.pulse_us(0) == esc::Control::speed_to_us(value));
    assert(steps.pulse_us(1) == 1000);
  }
  assert(esc::Control::speed_to_us(10) == 1004);
  steps.command("stop", 5351);
  assert(!steps.armed() && steps.pulse_us(0) == 1000);
  // The full scale must stay bounded and monotonic despite integer rounding.
  uint16_t previous = 1000;
  for (unsigned speed = 0; speed <= esc::kMaximumSpeed; ++speed) {
    const uint16_t pulse = esc::Control::speed_to_us(speed);
    assert(pulse >= previous && pulse >= 1000 && pulse <= 2000);
    previous = pulse;
  }
}
