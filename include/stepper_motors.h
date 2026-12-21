#pragma once

#include <geo_segment.h>

void steppersInit();
void steppersSetPower(uint32_t durationMs);
void steppersCommand(drive::Wheels target);
void steppersStop();

void steppersGetDist(double& left, double& right);

void steppersSegment(drive::Segment command);
drive::Progress steppersSample(double &left, double &right);
bool steppersNextSample(double &left, double &right);
