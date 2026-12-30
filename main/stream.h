#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

void stream_init(void);
void stream_frame(const uint8_t *jpeg, size_t length, int64_t received_us, uint32_t seq);
void camera_start(void);
void camera_mode(unsigned width);
