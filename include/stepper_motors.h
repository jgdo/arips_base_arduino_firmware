#pragma once

#include <drive_control.h>

void steppersInit();
void steppersSetPower(uint32_t durationMs);
void steppersCommand(drive::Wheels target);
void steppersStop();

void steppersGetDist(double& left, double& right);
