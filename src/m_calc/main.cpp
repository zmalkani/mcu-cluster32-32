/*
Replace [env:m_calc] in platformio.ini with this ESP32-S3 setup:

[env:m_calc]
platform = espressif32
board = esp32-s3-devkitc-1
framework = arduino
build_src_filter = +<m_calc/>
build_flags = -DARDUINO_USB_CDC_ON_BOOT=1
monitor_speed = 9600

Wiring to CH32V003: GPIO17 -> PC5 (SCK), GPIO18 -> PC6 (MOSI),
GPIO8 <- PC7 (MISO), GPIO4 -> PC1 (CS), and GND -> GND.
*/

#include <Arduino.h>
#include <SPI.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>

namespace {
constexpr int kSck = 17;
constexpr int kMosi = 18;
constexpr int kMiso = 8;
constexpr int kCs = 4;
constexpr uint8_t kRequest = 0xA5;
constexpr uint8_t kReply = 0x5A;
constexpr unsigned kByteGapUs = 100;

static_assert(sizeof(float) == 4, "SPI expects 32-bit floats");

uint8_t transferByte(uint8_t outgoing) {
    delayMicroseconds(kByteGapUs);
    return SPI.transfer(outgoing);
}

void calculate(const char* line) {
    char* end;
    const float base = strtof(line, &end);
    if (end == line || !isspace(static_cast<unsigned char>(*end))) {
        Serial.println("Enter a base and exponent, for example: 2 10");
        return;
    }

    const char* exponentStart = end;
    const float exponent = strtof(exponentStart, &end);
    if (end == exponentStart) {
        Serial.println("Enter an exponent after the base.");
        return;
    }
    while (isspace(static_cast<unsigned char>(*end))) {
        ++end;
    }
    if (*end != '\0' || !isfinite(base) || !isfinite(exponent)) {
        Serial.println("Enter two finite numbers.");
        return;
    }

    // Request and reply use native little-endian IEEE 754 floats on both boards.
    const float operands[] = {base, exponent};
    const auto* request = reinterpret_cast<const uint8_t*>(operands);
    float result;
    auto* reply = reinterpret_cast<uint8_t*>(&result);

    SPI.beginTransaction(SPISettings(100000, MSBFIRST, SPI_MODE3));
    digitalWrite(kCs, LOW);
    transferByte(kRequest);
    for (size_t i = 0; i < sizeof(operands); ++i) {
        transferByte(request[i]);
    }

    delay(25);  // Give the worker time to run powf before clocking in its reply.
    const uint8_t replyMarker = transferByte(0);
    for (size_t i = 0; i < sizeof(result); ++i) {
        reply[i] = transferByte(0);
    }
    delayMicroseconds(kByteGapUs);
    digitalWrite(kCs, HIGH);
    SPI.endTransaction();

    if (replyMarker != kReply) {
        Serial.println("No valid reply from the CH32 worker.");
    } else if (isnan(result)) {
        Serial.println("Result is undefined for those inputs.");
    } else if (isinf(result)) {
        Serial.println("Result is outside the finite float range.");
    } else {
        Serial.printf("%.9g\n", static_cast<double>(result));
    }
}
}  // namespace

void setup() {
    Serial.begin(9600);
    pinMode(kCs, OUTPUT);
    digitalWrite(kCs, HIGH);
    SPI.begin(kSck, kMiso, kMosi, kCs);
    Serial.println("Enter base and exponent, for example: 2 10");
}

void loop() {
    static char line[80];
    static size_t length = 0;
    static bool tooLong = false;

    while (Serial.available() > 0) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\n' || c == '\r') {
            if (tooLong) {
                Serial.println("Input line is too long.");
            } else if (length > 0) {
                line[length] = '\0';
                calculate(line);
            }
            length = 0;
            tooLong = false;
        } else if (length < sizeof(line) - 1) {
            line[length++] = c;
        } else {
            tooLong = true;
        }
    }
    delay(1);
}