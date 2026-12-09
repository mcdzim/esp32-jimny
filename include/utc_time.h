#pragma once

#include <cstdint>

bool validUtcFields(uint16_t year, uint8_t month, uint8_t day, uint8_t hour,
                    uint8_t minute, uint8_t second, uint8_t centisecond);

uint64_t unixMillisFromUtc(uint16_t year, uint8_t month, uint8_t day,
                           uint8_t hour, uint8_t minute, uint8_t second,
                           uint8_t centisecond);
