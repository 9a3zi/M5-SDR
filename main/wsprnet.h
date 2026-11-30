#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <time.h>
void wsprnet_init(void);
bool wsprnet_enabled(void);
void wsprnet_set_enabled(bool enabled);
void wsprnet_status(char *out, size_t n);
void wsprnet_spot(const char *msg, uint32_t dial, float audio, int snr, float dt, int drift, time_t slot);
