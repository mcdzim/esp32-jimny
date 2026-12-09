#include "utc_time.h"

namespace {

bool leapYear(uint16_t year) {
  return year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
}

uint8_t daysInMonth(uint16_t year, uint8_t month) {
  constexpr uint8_t kDays[] = {31, 28, 31, 30, 31, 30,
                               31, 31, 30, 31, 30, 31};
  if (month < 1 || month > 12) return 0;
  if (month == 2 && leapYear(year)) return 29;
  return kDays[month - 1];
}

// Howard Hinnant's civil-date conversion, returning days since 1970-01-01.
int64_t daysFromCivil(int year, unsigned month, unsigned day) {
  year -= month <= 2;
  const int era = (year >= 0 ? year : year - 399) / 400;
  const unsigned year_of_era = static_cast<unsigned>(year - era * 400);
  const unsigned day_of_year =
      (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;
  const unsigned day_of_era =
      year_of_era * 365 + year_of_era / 4 - year_of_era / 100 + day_of_year;
  return static_cast<int64_t>(era) * 146097 +
         static_cast<int64_t>(day_of_era) - 719468;
}

}  // namespace

bool validUtcFields(uint16_t year, uint8_t month, uint8_t day, uint8_t hour,
                    uint8_t minute, uint8_t second, uint8_t centisecond) {
  return year >= 2024 && year <= 2099 && month >= 1 && month <= 12 &&
         day >= 1 && day <= daysInMonth(year, month) && hour <= 23 &&
         minute <= 59 && second <= 59 && centisecond <= 99;
}

uint64_t unixMillisFromUtc(uint16_t year, uint8_t month, uint8_t day,
                           uint8_t hour, uint8_t minute, uint8_t second,
                           uint8_t centisecond) {
  if (!validUtcFields(year, month, day, hour, minute, second, centisecond)) {
    return 0;
  }
  const uint64_t days = static_cast<uint64_t>(daysFromCivil(year, month, day));
  const uint64_t seconds =
      days * 86400ULL + static_cast<uint64_t>(hour) * 3600ULL +
      static_cast<uint64_t>(minute) * 60ULL + second;
  return seconds * 1000ULL + static_cast<uint64_t>(centisecond) * 10ULL;
}
