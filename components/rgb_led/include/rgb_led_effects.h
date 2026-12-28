#ifndef RGB_LED_EFFECTS_H
#define RGB_LED_EFFECTS_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t r, g, b;
} RgbEffectPixel;

enum RgbBuiltinEffect {
    RGB_BUILTIN_NONE,
    RGB_BUILTIN_SUNRISE,
    RGB_BUILTIN_SUNSET,
    RGB_BUILTIN_STAIRS_ON,
    RGB_BUILTIN_STAIRS_OFF,
    RGB_BUILTIN_AURORA,
    RGB_BUILTIN_FIRE,
    RGB_BUILTIN_LAVA,
    RGB_BUILTIN_WATERFALL,
    RGB_BUILTIN_RIPPLE,
    RGB_BUILTIN_WAVE_2D,
    RGB_BUILTIN_RAINBOW_WAVES,
    RGB_BUILTIN_AURORA_WARM,
};

RgbBuiltinEffect rgb_builtin_effect(const char *name);
uint32_t rgb_builtin_default_period(RgbBuiltinEffect effect);
void rgb_fade_out_frame(const RgbEffectPixel *start, RgbEffectPixel *out, int count,
                        uint64_t elapsed_ms, uint32_t duration_ms);
bool rgb_builtin_render(RgbBuiltinEffect effect, uint64_t elapsed_ms, uint32_t period_ms,
                        int cols, int rows, int steps, bool reverse,
                        const RgbEffectPixel *base, RgbEffectPixel *out,
                        uint32_t random_seed = 0,
                        const RgbEffectPixel *palette = nullptr,
                        int palette_count = 0);

#endif
