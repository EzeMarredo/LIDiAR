#pragma once

void  safety_init(void);
void  safety_feed_watchdog(void);
float safety_filter_linear(float v);