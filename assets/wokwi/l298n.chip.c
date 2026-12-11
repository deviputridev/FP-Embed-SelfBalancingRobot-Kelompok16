#include "wokwi-api.h"
#include <stdlib.h>

typedef struct {
  pin_t ena, in1, in2, in3, in4, enb;
  pin_t out1, out2, out3, out4;
} chip_state_t;

static void update(chip_state_t *c) {
  uint32_t a = pin_read(c->ena);
  uint32_t b = pin_read(c->enb);
  pin_write(c->out1, a && pin_read(c->in1));
  pin_write(c->out2, a && pin_read(c->in2));
  pin_write(c->out3, b && pin_read(c->in3));
  pin_write(c->out4, b && pin_read(c->in4));
}

static void on_change(void *user_data, pin_t pin, uint32_t value) {
  update((chip_state_t *)user_data);
}

void chip_init(void) {
  chip_state_t *c = malloc(sizeof(chip_state_t));
  c->ena = pin_init("ENA", INPUT);
  c->in1 = pin_init("IN1", INPUT);
  c->in2 = pin_init("IN2", INPUT);
  c->in3 = pin_init("IN3", INPUT);
  c->in4 = pin_init("IN4", INPUT);
  c->enb = pin_init("ENB", INPUT);
  c->out1 = pin_init("OUT1", OUTPUT_LOW);
  c->out2 = pin_init("OUT2", OUTPUT_LOW);
  c->out3 = pin_init("OUT3", OUTPUT_LOW);
  c->out4 = pin_init("OUT4", OUTPUT_LOW);
  pin_init("12V", INPUT);
  pin_init("GND", INPUT);
  pin_init("5V", INPUT);
  const pin_watch_config_t w = {.edge = BOTH, .pin_change = on_change, .user_data = c};
  pin_watch(c->ena, &w);
  pin_watch(c->enb, &w);
  pin_watch(c->in1, &w);
  pin_watch(c->in2, &w);
  pin_watch(c->in3, &w);
  pin_watch(c->in4, &w);
  update(c);
}
