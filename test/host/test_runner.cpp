#include <Arduino.h>
#include <unity.h>

void setup();

extern "C" void setUp(void) { host_fake_micros = 0; }
extern "C" void tearDown(void) {}

int main() {
    setup();
    return static_cast<int>(Unity.TestFailures);
}
