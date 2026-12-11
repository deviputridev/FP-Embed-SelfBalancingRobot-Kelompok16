#include "wokwi-api.h"

void chip_init(void) {
  pin_init("POS", INPUT);
  pin_init("NEG", INPUT);
}
