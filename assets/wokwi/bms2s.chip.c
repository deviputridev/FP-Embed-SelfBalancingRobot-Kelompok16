#include "wokwi-api.h"

void chip_init(void) {
  pin_init("B-", INPUT);
  pin_init("BM", INPUT);
  pin_init("B+", INPUT);
  pin_init("P-", OUTPUT_LOW);
  pin_init("P+", OUTPUT_HIGH);
}
