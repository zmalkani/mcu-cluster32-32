#pragma once

#include <stdint.h>

namespace Mandelbrot {
struct View {
    uint16_t width, height;
    float left, top, step;
    uint8_t maxIterations;
};

// Coordinates are sampled at the pixel centers, with positive imaginary up.
constexpr View FullView = {500, 500, -2.25f, 1.5f, 0.006f, 96};
constexpr View TinyView = {5, 3, -2.5f, 1.5f, 1.0f, 8};

inline float realAt(const View& view, uint16_t x) {
    return view.left + (x + 0.5f) * view.step;
}

inline float imaginaryAt(const View& view, uint16_t y) {
    return view.top - (y + 0.5f) * view.step;
}

// The worker and host use the same order of operations within each segment.
inline float segmentReal(float firstReal, float step, uint8_t index) {
    return firstReal + index * step;
}

struct Orbit {
    float real = 0;
    float imaginary = 0;
    uint8_t updates = 0;

    bool advance(float cReal, float cImaginary, uint8_t maxIterations) {
        const float nextReal = real * real - imaginary * imaginary + cReal;
        imaginary = 2.0f * real * imaginary + cImaginary;
        real = nextReal;
        ++updates;
        return real * real + imaginary * imaginary > 4.0f ||
               updates == maxIterations;
    }
};
}  // namespace Mandelbrot
