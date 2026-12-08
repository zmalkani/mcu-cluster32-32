#include <cassert>
#include <cstdio>

#include "cluster_spi.h"
#include "mandelbrot.h"

uint8_t escapeCount(float real, float imaginary, uint8_t limit) {
    Mandelbrot::Orbit orbit;
    while (!orbit.advance(real, imaginary, limit)) {
    }
    return orbit.updates;
}

int main() {
    assert(escapeCount(0.0f, 0.0f, 8) == 8);
    assert(escapeCount(2.0f, 0.0f, 8) == 2);
    assert(escapeCount(1.0f, 0.0f, 8) == 3);
    assert(escapeCount(1.0f, 0.0f, 2) == 2);
    assert(escapeCount(0.0f, 0.0f, 255) == 255);

    const auto& view = Mandelbrot::TinyView;
    const uint8_t expected[3][5] = {
        {1, 3, 8, 2, 1},
        {8, 8, 8, 3, 2},
        {1, 3, 8, 2, 1}
    };

    // Check wire encoding separately with known byte sequences.
    uint8_t bytes[4];
    Cluster::put32(bytes, 0x12345678);
    assert(bytes[0] == 0x78 && bytes[1] == 0x56 && bytes[2] == 0x34 && bytes[3] == 0x12);
    assert(Cluster::get32(bytes) == 0x12345678);
    Cluster::putFloat(bytes, -2.0f);
    assert(bytes[0] == 0 && bytes[1] == 0 && bytes[2] == 0 && bytes[3] == 0xc0);
    assert(Cluster::getFloat(bytes) == -2.0f);
    const uint8_t crcVector[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    assert(Cluster::crc8(crcVector, sizeof(crcVector)) == 0xf4);

    for (uint16_t y = 0; y < view.height; ++y) {
        const float imaginary = Mandelbrot::imaginaryAt(view, y);
        const float firstReal = Mandelbrot::realAt(view, 0);
        for (uint8_t x = 0; x < view.width; ++x) {
            const float real = Mandelbrot::segmentReal(firstReal, view.step, x);
            const uint8_t updates = escapeCount(real, imaginary, view.maxIterations);
            assert(updates == expected[y][x]);
            std::printf("%u ", updates);
        }
        std::puts("");
    }

    std::puts("Reference checks passed.");
}
