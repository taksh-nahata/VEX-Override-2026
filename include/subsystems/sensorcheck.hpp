#pragma once

namespace sensorcheck {
// checks every device is plugged in as the right kind and gives a sane reading. returns how many problems; buf gets "OK" or a short list
int check(char* buf, int n);
}  // namespace sensorcheck
