#include "xcsoar_ble.h"

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLE2902.h>
#include <atomic>

namespace
{
constexpr char deviceName[] = "Glider Vario";
constexpr char serviceUuid[] = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
constexpr char rxUuid[] = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
constexpr char txUuid[] = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";
constexpr uint32_t telemetryIntervalMs = 200;
constexpr uint32_t reconnectDelayMs = 500;
constexpr size_t notificationBytes = 20; // Fits the minimum ATT MTU of 23.

BLEAdvertising *advertising;
BLECharacteristic *telemetry;
std::atomic<bool> connected{false};
std::atomic<bool> disconnected{false};

class VarioConnection : public BLEServerCallbacks
{
    void onConnect(BLEServer *) override { connected = true; }
    void onDisconnect(BLEServer *) override
    {
        connected = false;
        disconnected = true;
    }
};
VarioConnection connectionCallbacks;

int formatVarioSentence(char *line, size_t capacity, int32_t pressurePa,
                        bool speedValid, float speed)
{
    // LK8EX1 uses pascals and cm/s. The other fields are unavailable.
    const long speedCms = speedValid && isfinite(speed) && fabsf(speed) <= 99.98f
        ? lroundf(speed * 100.0f) : 9999;
    const int length = snprintf(line, capacity, "$LK8EX1,%ld,99999,%ld,99,999,",
                                static_cast<long>(pressurePa), speedCms);
    if (length <= 0 || static_cast<size_t>(length) + 5 >= capacity) return 0;
    unsigned checksum = 0;
    for (int i = 1; i < length; ++i) checksum ^= static_cast<uint8_t>(line[i]);
    const int suffix = snprintf(line + length, capacity - length, "*%02X\r\n", checksum);
    return suffix == 5 ? length + suffix : 0;
}
}

void initXcsoarBle()
{
    BLEDevice::init(deviceName);
    BLEServer *server = BLEDevice::createServer();
    if (!server) return;
    server->setCallbacks(&connectionCallbacks);

    BLEService *service = server->createService(serviceUuid);
    if (!service) return;
    BLECharacteristic *tx = service->createCharacteristic(txUuid, BLECharacteristic::PROPERTY_NOTIFY);
    // Expose the Nordic UART write endpoint for compatibility. Incoming data
    // is ignored, so XCSoar cannot change instrument settings.
    BLECharacteristic *rx = service->createCharacteristic(rxUuid,
        BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
    if (!tx || !rx) return;
#if defined(CONFIG_BLUEDROID_ENABLED)
    tx->addDescriptor(new BLE2902());
#endif
    if (!service->start()) return;

    BLEAdvertisementData packet;
    packet.setFlags(0x06);
    packet.setCompleteServices(BLEUUID(serviceUuid));
    BLEAdvertisementData scanResponse;
    scanResponse.setName(deviceName);
    advertising = server->getAdvertising();
    if (!advertising || !advertising->setAdvertisementData(packet) ||
        !advertising->setScanResponseData(scanResponse)) return;
    advertising->setScanResponse(true);
    telemetry = tx;
    if (!advertising->start()) disconnected = true;
}

void updateXcsoarBle(uint32_t now, int32_t pressurePa, bool speedValid, float speed)
{
    if (!telemetry) return;
    static uint32_t disconnectedAt, lastSentence;
    static bool restartPending;
    if (disconnected.exchange(false))
    {
        disconnectedAt = now;
        restartPending = true;
    }
    if (!connected)
    {
        if (restartPending && now - disconnectedAt >= reconnectDelayMs)
        {
            restartPending = !advertising->start();
            disconnectedAt = now;
        }
        return;
    }
    restartPending = false;
    if (pressurePa <= 0 || now - lastSentence < telemetryIntervalMs) return;
    lastSentence = now;

    char line[64];
    const size_t length = formatVarioSentence(line, sizeof(line), pressurePa, speedValid, speed);
    for (size_t offset = 0; offset < length && connected; offset += notificationBytes)
    {
        const size_t remaining = length - offset;
        const size_t count = remaining < notificationBytes ? remaining : notificationBytes;
        telemetry->setValue(reinterpret_cast<const uint8_t *>(line + offset), count);
        telemetry->notify();
    }
}
