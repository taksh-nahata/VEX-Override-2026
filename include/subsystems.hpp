#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"
#include "globals.hpp"

extern ez::Drive chassis;
extern ez::tracking_wheel horizontal_tracker;
extern ez::tracking_wheel vertical_tracker;

#include "subsystems/align.hpp"
#include "subsystems/sensorcheck.hpp"
#include "subsystems/claw.hpp"
#include "subsystems/lift.hpp"
#include "subsystems/livemap.hpp"
#include "subsystems/recorder.hpp"
#include "subsystems/toggles.hpp"
