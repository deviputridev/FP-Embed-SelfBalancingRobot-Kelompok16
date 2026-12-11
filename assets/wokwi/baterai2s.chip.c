#include "wokwi-api.h"

void chip_init(void) {
  pin_init("B-", OUTPUT_LOW);
  pin_init("BM", INPUT);
  pin_init("B+", OUTPUT_HIGH);
}
