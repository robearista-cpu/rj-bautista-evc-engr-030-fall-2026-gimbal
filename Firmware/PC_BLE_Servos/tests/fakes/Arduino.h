#pragma once
#include <stdint.h>
#include <stdlib.h>
template <typename T> T constrain(T value, T low, T high) {
  return value<low ? low : value>high ? high : value;
}
