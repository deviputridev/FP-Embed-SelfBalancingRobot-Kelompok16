#include "wokwi-api.h"

void chip_init(void) {
  pin_init("M1", INPUT);
  pin_init("M2", INPUT);
}
