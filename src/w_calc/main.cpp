/*
If PlatformIO cannot resolve ch32v, use this platform line in [env:w_calc]:
platform = https://github.com/Community-PIO-CH32V/platform-ch32v.git
*/

#include <Arduino.h>
#include <ch32v00x_gpio.h>
#include <ch32v00x_rcc.h>
#include <ch32v00x_spi.h>
#include <math.h>

#define STATUS PD5
#define USER PD4

namespace {
constexpr uint8_t kRequest = 0xA5;
constexpr uint8_t kReply = 0x5A;

static_assert(sizeof(float) == 4, "SPI expects 32-bit floats");

bool selected() {
    return GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_1) == Bit_RESET;
}

void resetSpi() {
    SPI_I2S_DeInit(SPI1);
    SPI_InitTypeDef spi;
    SPI_StructInit(&spi);
    spi.SPI_Mode = SPI_Mode_Slave;
    spi.SPI_NSS = SPI_NSS_Hard;
    spi.SPI_CPOL = SPI_CPOL_High;
    spi.SPI_CPHA = SPI_CPHA_2Edge;
    SPI_Init(SPI1, &spi);
    SPI_Cmd(SPI1, ENABLE);
}

bool receiveByte(uint8_t& incoming) {
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET) {
        if (!selected()) {
            return false;
        }
    }
    incoming = static_cast<uint8_t>(SPI_I2S_ReceiveData(SPI1));
    return true;
}

bool sendByte(uint8_t outgoing) {
    if (!selected()) {
        return false;
    }
    SPI_I2S_SendData(SPI1, outgoing);
    uint8_t unused;
    return receiveByte(unused);
}

void handleRequest() {
    uint8_t command;
    if (!receiveByte(command) || command != kRequest) {
        return;
    }

    // The ESP32 sends two little-endian floats: base, then exponent.
    digitalWrite(USER, HIGH);
    float operands[2];
    auto* request = reinterpret_cast<uint8_t*>(operands);
    for (size_t i = 0; i < sizeof(operands); ++i) {
        if (!receiveByte(request[i])) {
            return;
        }
    }

    const float result = powf(operands[0], operands[1]);
    const auto* reply = reinterpret_cast<const uint8_t*>(&result);
    if (!sendByte(kReply)) {
        return;
    }
    for (size_t i = 0; i < sizeof(result); ++i) {
        if (!sendByte(reply[i])) {
            return;
        }
    }

    delay(5);
    digitalWrite(USER, LOW);
}
}  // namespace

void setup() {
    pinMode(STATUS, OUTPUT);
    pinMode(USER, OUTPUT);
    for (int i = 0; i < 3; i++) {
        digitalWrite(STATUS, HIGH);
        digitalWrite(USER, HIGH);
        delay(100);
        digitalWrite(STATUS, LOW);
        digitalWrite(USER, LOW);
        delay(100);
    }
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC | RCC_APB2Periph_SPI1, ENABLE);

    GPIO_InitTypeDef inputs = {
        GPIO_Pin_5 | GPIO_Pin_6, GPIO_Speed_10MHz, GPIO_Mode_IN_FLOATING
    };
    GPIO_InitTypeDef miso = {GPIO_Pin_7, GPIO_Speed_10MHz, GPIO_Mode_AF_PP};
    GPIO_InitTypeDef cs = {GPIO_Pin_1, GPIO_Speed_10MHz, GPIO_Mode_IPU};
    GPIO_Init(GPIOC, &inputs);
    GPIO_Init(GPIOC, &miso);
    GPIO_Init(GPIOC, &cs);

    

    resetSpi();
}

void loop() {
    if (selected()) {
        handleRequest();
        while (selected()) {
        }
        // Clear any partial transfer before the next chip-select pulse.
        resetSpi();
    }
}