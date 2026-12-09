#include <cassert>
#include <cstdint>
#include <iostream>

#include "utc_time.h"

int main() {
  assert(unixMillisFromUtc(2024, 1, 1, 0, 0, 0, 0) ==
         1704067200000ULL);
  assert(unixMillisFromUtc(2026, 10, 12, 12, 3, 41, 87) ==
         1791806621870ULL);
  assert(unixMillisFromUtc(2024, 2, 29, 23, 59, 59, 99) ==
         1709251199990ULL);
  assert(unixMillisFromUtc(2025, 2, 29, 0, 0, 0, 0) == 0);
  assert(unixMillisFromUtc(2026, 13, 1, 0, 0, 0, 0) == 0);
  assert(unixMillisFromUtc(2026, 10, 12, 24, 0, 0, 0) == 0);
  std::cout << "UTC conversion tests passed\n";
  return 0;
}
