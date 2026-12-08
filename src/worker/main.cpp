#include <Arduino.h>
#include <ch32v00x_gpio.h>
#include <ch32v00x_rcc.h>
#include <ch32v00x_spi.h>
#include <math.h>

#include "cluster_spi.h"
#include "mandelbrot.h"

namespace {
using namespace Cluster;

// The calculator prototype lights PD4 while it runs a request.
constexpr auto PrgLed = PD5;
constexpr auto StatusLed = PD4;
constexpr uint8_t PrgLedOn = HIGH;
constexpr uint8_t StartupBlinkMs = 75;
constexpr uint32_t ByteTimeoutMs = 50;

struct Job {
    uint32_t id;
    float firstReal, imaginary, step;
    uint8_t count, maxIterations;
};

Job job = {};
State state = Idle;
uint8_t result[MaxPixels];
uint8_t request[StartBytes];
uint8_t pixelIndex;
float currentReal;
Mandelbrot::Orbit orbit;
uint32_t jobStartedMs, jobElapsedMs;
bool waitForChipSelectHigh;

bool selected() {
    return (GPIOC->INDR & GPIO_Pin_1) == 0;
}

void setMisoMode(GPIOMode_TypeDef mode) {
    GPIO_InitTypeDef pin = {GPIO_Pin_7, GPIO_Speed_10MHz, mode};
    GPIO_Init(GPIOC, &pin);
}

void resetSpi() {
    SPI_I2S_DeInit(SPI1);
    SPI_InitTypeDef spi;
    SPI_StructInit(&spi);
    spi.SPI_Mode = SPI_Mode_Slave;
    spi.SPI_NSS = SPI_NSS_Hard;
    spi.SPI_CPOL = SPI_CPOL_High;
    spi.SPI_CPHA = SPI_CPHA_2Edge;
    spi.SPI_FirstBit = SPI_FirstBit_MSB;
    SPI_Init(SPI1, &spi);
    SPI_Cmd(SPI1, ENABLE);
}

bool receiveByte(uint8_t& byte) {
    const uint32_t started = millis();
    while (selected()) {
        const uint16_t flags = SPI1->STATR;
        if (flags & SPI_I2S_FLAG_OVR) {
            return false;
        }
        if (flags & SPI_I2S_FLAG_RXNE) {
            byte = static_cast<uint8_t>(SPI1->DATAR);
            return true;
        }
        if (millis() - started >= ByteTimeoutMs) {
            return false;
        }
    }
    return false;
}

State startJob(const uint8_t* request, uint32_t id) {
    const Job incoming = {id, getFloat(request + 5), getFloat(request + 9),
                          getFloat(request + 13), request[17], request[18]};
    if (id == 0 || incoming.count == 0 || incoming.count > MaxPixels ||
        incoming.maxIterations == 0 || !isfinite(incoming.firstReal) ||
        !isfinite(incoming.imaginary) || !isfinite(incoming.step)) {
        return Error;
    }
    if (id == job.id) {
        if (incoming.firstReal == job.firstReal && incoming.imaginary == job.imaginary &&
            incoming.step == job.step && incoming.count == job.count &&
            incoming.maxIterations == job.maxIterations) {
            return state;
        }
        return Error;
    }
    if (state == Busy) {
        return Busy;
    }

    job = incoming;
    pixelIndex = 0;
    currentReal = job.firstReal;
    orbit = Mandelbrot::Orbit{};
    state = Busy;
    jobStartedMs = millis();
    digitalWrite(PrgLed, PrgLedOn);
    return Busy;
}

bool sendByte(uint8_t byte) {
    if (!selected()) {
        return false;
    }
    SPI1->DATAR = byte;
    uint8_t dummy;
    return receiveByte(dummy);
}

void exchange() {
    if (!receiveByte(request[0])) {
        return;
    }
    const uint8_t length = requestSize(request[0]);
    if (length == 0) {
        return;
    }
    for (uint8_t i = 1; i < length; ++i) {
        if (!receiveByte(request[i])) {
            return;
        }
    }
    if (request[length - 1] != crc8(request, length - 1)) {
        return;
    }

    uint8_t header[ResultOverhead - 1] = {};
    uint8_t headerLength = StatusBytes - 1;
    uint8_t resultLength = 0;
    State replyState = state;
    uint32_t replyId = job.id;
    if (request[0] == StartJob) {
        const uint32_t id = get32(request + 1);
        replyState = startJob(request, id);
        replyId = replyState == Error ? id : job.id;
    } else if (request[0] == ReadResult) {
        const uint8_t count = request[5];
        if (count == 0 || count > MaxPixels) {
            return;
        }
        headerLength = sizeof(header);
        resultLength = count;
        if (get32(request + 1) == job.id && count == job.count && state == Done) {
            header[6] = count;
            put32(header + 7, jobElapsedMs);
        } else {
            replyState = Error;
        }
    }
    header[0] = ReplyMarker;
    header[1] = replyState;
    put32(header + 2, replyId);

    if (!selected()) {
        return;
    }
    setMisoMode(GPIO_Mode_AF_PP);
    uint8_t crc = 0;
    for (uint8_t i = 0; i < headerLength; ++i) {
        if (!sendByte(header[i])) {
            return;
        }
        crc = crcByte(crc, header[i]);
    }
    for (uint8_t i = 0; i < resultLength; ++i) {
        const uint8_t updates = replyState == Done ? result[i] : 0;
        if (!sendByte(updates)) {
            return;
        }
        crc = crcByte(crc, updates);
    }
    sendByte(crc);
}

void computeStep() {
    if (!orbit.advance(currentReal, job.imaginary, job.maxIterations)) {
        return;
    }
    result[pixelIndex++] = orbit.updates;
    if (pixelIndex == job.count) {
        jobElapsedMs = millis() - jobStartedMs;
        state = Done;
        digitalWrite(PrgLed, !PrgLedOn);
    } else {
        currentReal = Mandelbrot::segmentReal(job.firstReal, job.step, pixelIndex);
        orbit = Mandelbrot::Orbit{};
    }
}
}  // namespace

void setup() {
    pinMode(PrgLed, OUTPUT);
    pinMode(StatusLed, OUTPUT);
    for (uint8_t blink = 0; blink < 3; ++blink) {
        digitalWrite(PrgLed, PrgLedOn);
        digitalWrite(StatusLed, HIGH);
        delay(StartupBlinkMs);
        digitalWrite(PrgLed, !PrgLedOn);
        digitalWrite(StatusLed, LOW);
        delay(StartupBlinkMs);
    }

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC | RCC_APB2Periph_SPI1, ENABLE);
    GPIO_InitTypeDef inputs = {
        GPIO_Pin_5 | GPIO_Pin_6, GPIO_Speed_10MHz, GPIO_Mode_IN_FLOATING
    };
    GPIO_InitTypeDef nss = {GPIO_Pin_1, GPIO_Speed_10MHz, GPIO_Mode_IPU};
    GPIO_Init(GPIOC, &inputs);
    GPIO_Init(GPIOC, &nss);
    setMisoMode(GPIO_Mode_IN_FLOATING);
    resetSpi();
}

void loop() {
    if (!selected()) {
        waitForChipSelectHigh = false;
    } else if (!waitForChipSelectHigh) {
        exchange();
        setMisoMode(GPIO_Mode_IN_FLOATING);
        // Discard a partial byte or pending transmit byte before the next frame.
        resetSpi();
        waitForChipSelectHigh = true;
    }

    // Check NSS between individual updates, including during a long job.
    if (state == Busy) {
        computeStep();
    }
}
