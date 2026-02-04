#pragma once
#include <stdbool.h>

void velmode_init();
void velmode_set(float vx_mm_s, float vy_mm_s);
void velmode_stop();
void velmode_pause(bool paused);

// Call this frequently from protocol_main_loop()
void velmode_service();
