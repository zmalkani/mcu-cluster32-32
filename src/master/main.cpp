#include <Arduino.h>
#include <SPI.h>
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <driver/gpio.h>
#include <esp_gatt_common_api.h>

#include "cluster_spi.h"
#include "mandelbrot.h"

namespace {
using namespace Cluster;
using Mandelbrot::View;

constexpr int Sck = 17, Mosi = 18, Miso = 8;
constexpr gpio_num_t ChipSelect[] = {
    GPIO_NUM_4, GPIO_NUM_5, GPIO_NUM_6, GPIO_NUM_7, GPIO_NUM_15, GPIO_NUM_16
};
constexpr uint8_t SlotCount = sizeof(ChipSelect) / sizeof(ChipSelect[0]);
constexpr uint32_t SpiHz = 100000;
constexpr uint16_t ChipSelectGuardUs = 100;
constexpr uint16_t ByteGapUs = 100;
constexpr uint16_t ReplyGuardUs = 500;
constexpr uint32_t PollIntervalMs = 15;
constexpr uint32_t StatusReportIntervalMs = 5000;
constexpr uint32_t JobTimeoutMs = 2000;
constexpr uint8_t MaxAttempts = 3;

constexpr char ServiceUuid[] = "a5000001-7f3d-4d25-8b37-6a9e0c421000";
constexpr char NotifyUuid[] = "a5000002-7f3d-4d25-8b37-6a9e0c421000";
constexpr uint16_t DefaultMtu = 23;
constexpr uint16_t LocalMtu = 247;
constexpr uint16_t NoClient = UINT16_MAX;

constexpr uint8_t BandRows = 4;
constexpr uint8_t MaxSegments = BandRows * ((Mandelbrot::FullView.width + MaxPixels - 1) / MaxPixels);
uint8_t band[BandRows * Mandelbrot::FullView.width * 2];

enum SegmentState : uint8_t { Pending, Assigned, Complete };
struct Worker {
    bool online;
    bool submitted;
    uint8_t segment, failures;
    uint32_t jobId, assignedMs, lastActionMs;
    uint32_t pixels, longestJobMs;
};

Worker workers[SlotCount];
uint32_t nextJobId;
uint32_t lastStatusReportMs;
BLECharacteristic* imageCharacteristic;
BLE2902* notifyConfig;

struct BleClient {
    uint16_t id = NoClient;
    esp_gatt_if_t interface = ESP_GATT_IF_NONE;
    uint16_t mtu = DefaultMtu;
    uint32_t generation = 0;
    bool subscribed = false;
};
BleClient client;
portMUX_TYPE clientLock = portMUX_INITIALIZER_UNLOCKED;

BleClient currentClient() {
    portENTER_CRITICAL(&clientLock);
    const BleClient copy = client;
    portEXIT_CRITICAL(&clientLock);
    return copy;
}

void onGattEvent(esp_gatts_cb_event_t event, esp_gatt_if_t interface, esp_ble_gatts_cb_param_t* param) {
    if (event == ESP_GATTS_CONNECT_EVT) {
        portENTER_CRITICAL(&clientLock);
        client.id = param->connect.conn_id;
        client.interface = interface;
        client.mtu = DefaultMtu;
        client.subscribed = false;
        ++client.generation;
        portEXIT_CRITICAL(&clientLock);
        notifyConfig->setNotifications(false);
    } else if (event == ESP_GATTS_DISCONNECT_EVT) {
        portENTER_CRITICAL(&clientLock);
        const bool wasClient = client.id == param->disconnect.conn_id;
        if (wasClient) {
            client.id = NoClient;
            client.subscribed = false;
            ++client.generation;
        }
        portEXIT_CRITICAL(&clientLock);
        if (wasClient) {
            BLEDevice::startAdvertising();
        }
    } else if (event == ESP_GATTS_MTU_EVT) {
        portENTER_CRITICAL(&clientLock);
        if (client.id == param->mtu.conn_id) {
            client.mtu = param->mtu.mtu;
        }
        portEXIT_CRITICAL(&clientLock);
    } else if (event == ESP_GATTS_WRITE_EVT && param->write.handle == notifyConfig->getHandle() &&
               !param->write.is_prep && param->write.len == 2) {
        const bool enabled = (param->write.value[0] & 1) != 0;
        portENTER_CRITICAL(&clientLock);
        if (client.id == param->write.conn_id && client.subscribed != enabled) {
            client.subscribed = enabled;
            ++client.generation;
        }
        portEXIT_CRITICAL(&clientLock);
    }
}

void setupBle() {
    BLEDevice::init("Mandelbrot Cluster");
    BLEDevice::setMTU(LocalMtu);
    BLEServer* bleServer = BLEDevice::createServer();
    BLEService* service = bleServer->createService(ServiceUuid);
    imageCharacteristic = service->createCharacteristic(NotifyUuid, BLECharacteristic::PROPERTY_NOTIFY);
    notifyConfig = new BLE2902();
    imageCharacteristic->addDescriptor(notifyConfig);
    service->start();
    BLEDevice::setCustomGattsHandler(onGattEvent);
    BLEDevice::getAdvertising()->addServiceUUID(ServiceUuid);
    BLEDevice::startAdvertising();
}

bool sameSubscription(const BleClient& current, uint32_t generation) {
    return current.subscribed && current.generation == generation;
}

bool sendBand(uint32_t generation, uint32_t frameOffset, uint16_t bytes) {
    uint8_t packet[LocalMtu - 3];
    uint16_t sent = 0;
    uint32_t lastSendMs = millis();
    while (sent < bytes) {
        const BleClient current = currentClient();
        if (!sameSubscription(current, generation)) {
            return false;
        }
        // ATT uses 3 bytes. Each notification then has a 4-byte offset and whole pixels.
        const uint16_t mtu = min(current.mtu, LocalMtu);
        const uint16_t capacity = (mtu - 3 - 4) & ~1U;
        const uint16_t payload = min<uint16_t>(capacity, bytes - sent);
        if (esp_ble_get_cur_sendable_packets_num(current.id) > 0) {
            put32(packet, frameOffset + sent);
            memcpy(packet + 4, band + sent, payload);
            // The ESP-IDF call sends a notification when need_confirm is false.
            if (esp_ble_gatts_send_indicate(current.interface, current.id,
                    imageCharacteristic->getHandle(), payload + 4, packet, false) == ESP_OK) {
                sent += payload;
                lastSendMs = millis();
            }
        }
        if (millis() - lastSendMs >= 5000) {
            Serial.println("Error: BLE notification queue timed out");
            return false;
        }
        delay(1);
    }
    return true;
}

bool exchange(uint8_t slot, uint8_t* request, uint8_t* reply, uint8_t replyLength) {
    const uint8_t length = requestSize(request[0]);
    request[length - 1] = crc8(request, length - 1);
    SPI.beginTransaction(SPISettings(SpiHz, MSBFIRST, SPI_MODE3));
    gpio_set_level(ChipSelect[slot], 0);
    delayMicroseconds(ChipSelectGuardUs);
    for (uint8_t i = 0; i < length; ++i) {
        SPI.transfer(request[i]);
        delayMicroseconds(ByteGapUs);
    }
    delayMicroseconds(ReplyGuardUs);
    for (uint8_t i = 0; i < replyLength; ++i) {
        reply[i] = SPI.transfer(0);
        delayMicroseconds(ByteGapUs);
    }
    gpio_set_level(ChipSelect[slot], 1);
    SPI.endTransaction();
    delayMicroseconds(ChipSelectGuardUs);

    return reply[0] == ReplyMarker && reply[1] <= Error &&
           reply[replyLength - 1] == crc8(reply, replyLength - 1);
}

const char* stateName(uint8_t state) {
    switch (state) {
        case Idle: return "IDLE";
        case Busy: return "BUSY";
        case Done: return "DONE";
        case Error: return "ERROR";
        default: return "UNKNOWN";
    }
}

void printNodeStatus(bool rendering) {
    Serial.println("Node status");
    for (uint8_t slot = 0; slot < SlotCount; ++slot) {
        const Worker& worker = workers[slot];
        Serial.printf("  CS%u GPIO%d ", slot + 1, ChipSelect[slot]);
        if (rendering && !worker.online) {
            Serial.print("OFFLINE");
        } else {
            uint8_t request[] = {GetStatus, 0};
            uint8_t reply[StatusBytes];
            if (exchange(slot, request, reply, sizeof(reply))) {
                Serial.printf("%s", stateName(reply[1]));
                const uint32_t id = get32(reply + 2);
                if (id != 0) {
                    Serial.printf(" job %lu", static_cast<unsigned long>(id));
                }
            } else {
                Serial.print("NO REPLY");
            }
        }
        if (rendering) {
            Serial.printf(", %lu pixels placed", static_cast<unsigned long>(worker.pixels));
        }
        Serial.println();
    }
}

uint8_t discoverWorkers(uint8_t selectedSlot) {
    uint8_t found = 0;
    for (uint8_t slot = 0; slot < SlotCount; ++slot) {
        Worker& worker = workers[slot];
        worker = {};
        if (selectedSlot != SlotCount && slot != selectedSlot) {
            continue;
        }
        for (uint8_t attempt = 0; attempt < MaxAttempts; ++attempt) {
            uint8_t request[] = {Ping, 0};
            uint8_t reply[StatusBytes];
            if (exchange(slot, request, reply, sizeof(reply))) {
                worker.online = true;
                ++found;
                break;
            }
        }
        Serial.printf("CS%u GPIO%d: %s\n", slot + 1, ChipSelect[slot],
                      worker.online ? "PING OK" : "OFFLINE (no valid PING reply)");
    }
    return found;
}

bool submit(uint8_t slot, uint32_t id, const View& view, uint16_t x, uint16_t y,
            uint8_t count, uint8_t* reply) {
    uint8_t request[StartBytes] = {StartJob};
    put32(request + 1, id);
    putFloat(request + 5, Mandelbrot::realAt(view, x));
    putFloat(request + 9, Mandelbrot::imaginaryAt(view, y));
    putFloat(request + 13, view.step);
    request[17] = count;
    request[18] = view.maxIterations;
    return exchange(slot, request, reply, StatusBytes);
}

bool readResult(uint8_t slot, uint32_t id, uint8_t count, uint8_t limit, uint8_t* reply) {
    uint8_t request[7] = {ReadResult};
    put32(request + 1, id);
    request[5] = count;
    if (!exchange(slot, request, reply, ResultOverhead + count) ||
        reply[1] != Done || get32(reply + 2) != id || reply[6] != count) {
        return false;
    }
    for (uint8_t i = 0; i < count; ++i) {
        if (reply[11 + i] == 0 || reply[11 + i] > limit) {
            return false;
        }
    }
    return true;
}

uint16_t color(uint8_t updates, uint8_t limit) {
    if (updates == limit) {
        return 0;
    }
    const uint16_t red = (updates * 3) % 32;
    const uint16_t green = (updates * 5) % 64;
    const uint16_t blue = (16 + updates * 2) % 32;
    return (red << 11) | (green << 5) | blue;
}

void requeue(uint8_t slot, SegmentState* segments, const char* reason) {
    Worker& worker = workers[slot];
    Serial.printf("CS%u job %lu: %s, taking node offline and requeuing segment\n",
                  slot + 1, static_cast<unsigned long>(worker.jobId), reason);
    segments[worker.segment] = Pending;
    worker.jobId = 0;
    worker.online = false;
}

void retry(uint8_t slot, SegmentState* segments, const char* reason) {
    Worker& worker = workers[slot];
    if (++worker.failures == MaxAttempts) {
        requeue(slot, segments, reason);
        return;
    }
    Serial.printf("CS%u job %lu: %s, retry %u/%u\n", slot + 1,
                  static_cast<unsigned long>(worker.jobId), reason,
                  worker.failures, MaxAttempts - 1);
}

bool renderBand(const View& view, uint16_t firstRow, uint8_t rows,
                bool tiny, uint32_t generation) {
    const uint8_t segmentsPerRow = (view.width + MaxPixels - 1) / MaxPixels;
    const uint8_t segmentCount = rows * segmentsPerRow;
    SegmentState segments[MaxSegments] = {};
    uint8_t remaining = segmentCount;

    while (remaining > 0) {
        if (!tiny && !sameSubscription(currentClient(), generation)) {
            return false;
        }
        if (!tiny && millis() - lastStatusReportMs >= StatusReportIntervalMs) {
            printNodeStatus(true);
            lastStatusReportMs = millis();
        }
        uint8_t online = 0;
        for (uint8_t slot = 0; slot < SlotCount; ++slot) {
            Worker& worker = workers[slot];
            if (!worker.online) {
                continue;
            }
            ++online;
            const uint32_t now = millis();
            if (worker.jobId == 0) {
                uint8_t next = 0;
                while (next < segmentCount && segments[next] != Pending) {
                    ++next;
                }
                if (next == segmentCount) {
                    continue;
                }
                segments[next] = Assigned;
                worker.segment = next;
                worker.submitted = false;
                worker.failures = 0;
                if (++nextJobId == 0) {
                    ++nextJobId;
                }
                worker.jobId = nextJobId;
                worker.assignedMs = now;
                worker.lastActionMs = now - PollIntervalMs;
            }
            if (now - worker.assignedMs >= JobTimeoutMs) {
                requeue(slot, segments, "job timed out");
                continue;
            }
            if (now - worker.lastActionMs < PollIntervalMs) {
                continue;
            }
            worker.lastActionMs = now;

            const uint16_t x = (worker.segment % segmentsPerRow) * MaxPixels;
            const uint16_t row = worker.segment / segmentsPerRow;
            const uint8_t count = min<uint16_t>(MaxPixels, view.width - x);
            uint8_t status[StatusBytes];

            if (!worker.submitted) {
                if (!submit(slot, worker.jobId, view, x, firstRow + row, count, status)) {
                    retry(slot, segments, "START_JOB reply failed");
                    continue;
                }
                // A previous subscription may have left a job running.
                if (status[1] == Busy && get32(status + 2) != worker.jobId) {
                    continue;
                }
            } else {
                uint8_t request[] = {GetStatus, 0};
                if (!exchange(slot, request, status, sizeof(status))) {
                    retry(slot, segments, "GET_STATUS reply failed");
                    continue;
                }
                if (status[1] == Idle) {
                    // The worker rebooted. Resubmit with the original ID.
                    worker.submitted = false;
                    retry(slot, segments, "worker lost its job");
                    continue;
                }
            }

            if (get32(status + 2) != worker.jobId || (status[1] != Busy && status[1] != Done)) {
                retry(slot, segments, "unexpected job status");
                continue;
            }
            worker.submitted = true;
            if (status[1] == Busy) {
                continue;
            }

            uint8_t result[ResultOverhead + MaxPixels];
            if (!readResult(slot, worker.jobId, count, view.maxIterations, result)) {
                retry(slot, segments, "READ_RESULT reply failed");
                continue;
            }

            for (uint8_t i = 0; i < count; ++i) {
                const uint16_t offset = 2 * (row * view.width + x + i);
                const uint8_t updates = result[11 + i];
                const uint16_t pixel = color(updates, view.maxIterations);
                band[offset] = tiny ? updates : static_cast<uint8_t>(pixel);
                band[offset + 1] = pixel >> 8;
            }
            worker.pixels += count;
            worker.longestJobMs = max(worker.longestJobMs, get32(result + 7));
            segments[worker.segment] = Complete;
            worker.jobId = 0;
            --remaining;
        }
        if (online == 0) {
            Serial.println("Error: no workers remain to finish the frame");
            return false;
        }
        delay(1);
    }
    return true;
}

void render(const View& view, bool tiny, uint32_t generation, uint8_t selectedSlot = SlotCount) {
    const uint32_t startedMs = millis();
    if (discoverWorkers(selectedSlot) == 0) {
        Serial.println("Error: no SPI workers found");
        return;
    }
    lastStatusReportMs = millis();
    bool complete = true;
    uint32_t renderMs = 0;
    for (uint16_t firstRow = 0; firstRow < view.height; firstRow += BandRows) {
        const uint8_t rows = min<uint16_t>(BandRows, view.height - firstRow);
        const uint32_t bandStartedMs = millis();
        complete = renderBand(view, firstRow, rows, tiny, generation);
        renderMs += millis() - bandStartedMs;
        if (!complete) {
            break;
        }
        if (tiny) {
            for (uint8_t row = 0; row < rows; ++row) {
                for (uint16_t x = 0; x < view.width; ++x) {
                    Serial.printf("%u ", band[2 * (row * view.width + x)]);
                }
                Serial.println();
            }
        } else {
            complete = sendBand(generation, 2UL * firstRow * view.width, 2 * rows * view.width);
            if (!complete) {
                break;
            }
        }
    }
    for (uint8_t slot = 0; slot < SlotCount; ++slot) {
        if (selectedSlot != SlotCount && slot != selectedSlot) {
            continue;
        }
        Serial.printf("CS%u: %lu pixels, longest job %lu ms\n", slot + 1,
                      static_cast<unsigned long>(workers[slot].pixels),
                      static_cast<unsigned long>(workers[slot].longestJobMs));
    }
    Serial.printf("%s: render %lu ms, total %lu ms\n",
                  complete ? "Frame complete" : "Frame stopped",
                  static_cast<unsigned long>(renderMs),
                  static_cast<unsigned long>(millis() - startedMs));
}
}  // namespace

void setup() {
    Serial.begin(9600);
    for (gpio_num_t pin : ChipSelect) {
        gpio_set_level(pin, 1);
        gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    }
    SPI.begin(Sck, Miso, Mosi);
    gpio_pullup_en(static_cast<gpio_num_t>(Miso));
    // Start from a different ID after an ESP reset with workers still powered.
    nextJobId = esp_random();
    setupBle();
    Serial.println("Mandelbrot Cluster ready. Type s for node status or t for the SPI tiny render.");
    Serial.println("Type 1 through 6 to run the tiny render on just that CS slot.");
}

void loop() {
    static uint32_t renderedGeneration = 0;
    const BleClient current = currentClient();
    if (current.subscribed && current.generation != renderedGeneration) {
        renderedGeneration = current.generation;
        render(Mandelbrot::FullView, false, current.generation);
    }
    if (Serial.available() > 0) {
        const int command = Serial.read();
        if (command == 's') {
            printNodeStatus(false);
        } else if (command == 't') {
            render(Mandelbrot::TinyView, true, 0);
        } else if (command >= '1' && command < '1' + SlotCount) {
            render(Mandelbrot::TinyView, true, 0, command - '1');
        }
    }
    delay(10);
}
