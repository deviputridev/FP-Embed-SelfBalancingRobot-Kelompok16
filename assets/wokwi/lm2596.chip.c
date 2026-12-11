#include "wokwi-api.h"

void chip_init(void) {
  pin_init("IN+", INPUT);
  pin_init("IN-", INPUT);
  pin_init("OUT-", OUTPUT_LOW);
  pin_init("OUT+", OUTPUT_HIGH);
}
