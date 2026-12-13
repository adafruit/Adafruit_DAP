#pragma once

#include <stddef.h>
#include <stdint.h>

enum { LOW = 0, HIGH = 1 };
enum { INPUT, OUTPUT, INPUT_PULLUP };
void pinMode(int pin, int mode);
void digitalWrite(int pin, int value);
int digitalRead(int pin);
inline void delayMicroseconds(unsigned) {}
