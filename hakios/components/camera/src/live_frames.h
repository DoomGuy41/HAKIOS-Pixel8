/* live_frames.h: a Live Photo's frames kept by the Pixel's video encoder (live_frames.c) */
#pragma once
#include <objc/runtime.h>
#include <stdbool.h>

typedef bool (*replace_fn)(const char *class_name, const char *selector, const char *types, IMP with, IMP *original);
void live_frames_init(replace_fn replace, void (*log)(const char *format, ...));
