#pragma once

#include <stdint.h>

void initXcsoarBle();
void updateXcsoarBle(uint32_t now, int32_t pressurePa, bool speedValid, float speed);
