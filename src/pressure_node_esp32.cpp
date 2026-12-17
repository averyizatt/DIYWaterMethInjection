// Engine pressure node: the ESP32 prototype board reading oil and fuel pressure, and
// nothing else (environment WaterMethPrototypeV2-PressureNode). For a car with the
// water/meth PCB doing the water/meth: this board stays on the bus for its two pressure
// sensors only.
//
//   reads    oil pressure (GPIO2) and fuel pressure (GPIO4): 0.5-4.5 V, 0-100 psi senders
//            through the board's 6.8k / 10k dividers, as the prototype firmware reads them
//   sends    one CAN frame, ID_ENGINE_PRESSURE_NODE (0x313, contract extension 12), every
//            250 ms. The PCB's Frogdash build passes both readings on in its 0x303, so the
//            dash shows them as before.
//   never    drives the pump (GPIO15 held low), sends any water/meth or knock frame, takes
//            commands, or answers a firmware update over CAN (the PCB answers those). Flash
//            it over USB.
//
// The serial monitor (115200) prints both readings once a second.
#include <Arduino.h>
#include <SPI.h>
#include <mcp2515.h>

#include "analog_inputs.h"
#include "can_contract/can_protocol.h"
#include "pins_esp32.h"
#if __has_include("fw_version.h")
#include "fw_version.h"
#endif
#ifndef METH_FW_VERSION
#define METH_FW_VERSION "dev"
#endif
#ifndef CAN_PROTOCOL_HAS_ENGINE_PRESSURE_NODE
#error "Update DIYComfortControlModule: the shared CAN contract needs the engine pressure node (extension 12)."
#endif

namespace {
constexpr uint32_t kSampleMs = 25;            // Each sensor read 40 times a second (the filter is in Pressure)
constexpr uint8_t kSamplesPerRead = 8;        // Averaged per reading: the ADC is noisy
constexpr uint32_t kReportMs = 1000;          // Serial line
constexpr uint32_t kCanRetryMs = 2000;        // MCP2515 set up again this often while it is not working
constexpr uint8_t kTxFailuresBeforeReset = 8; // Frames that could not be queued in a row (nobody acknowledging, bus-off)
constexpr uint32_t kSpiHz = 8000000;          // As the prototype firmware: the SPI wiring is soldered

MCP2515 mcp(pins::CAN_SPI_CS, kSpiHz, &SPI);
bool spiStarted = false, canOnline = false;
uint32_t lastCanTryMs = 0, lastSampleMs = 0, lastTxMs = 0, lastReportMs = 0;
uint8_t txFailures = 0;
uint32_t framesSent = 0, canResets = 0;
uint8_t sequence = 0;

analog_inputs::Pressure oil, fuel;
float oilMv = 0.0f, fuelMv = 0.0f;

bool elapsed(uint32_t now, uint32_t start, uint32_t ms) { return static_cast<uint32_t>(now - start) >= ms; }

float readMv(int pin) {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < kSamplesPerRead; ++i) sum += analogReadMilliVolts(pin);
  return static_cast<float>(sum) / kSamplesPerRead;
}

// Nothing is received: every filter matches 0x7FF, which no module sends, so the
// controller's receive buffers never fill and need no reading.
bool initCan() {
  if (!spiStarted) {
    SPI.begin(pins::CAN_SPI_SCK, pins::CAN_SPI_MISO, pins::CAN_SPI_MOSI, pins::CAN_SPI_CS);
    spiStarted = true;
  }
  const bool ok = mcp.reset() == MCP2515::ERROR_OK && mcp.setBitrate(CAN_500KBPS, MCP_8MHZ) == MCP2515::ERROR_OK &&
                  mcp.setFilterMask(MCP2515::MASK0, false, 0x7FF) == MCP2515::ERROR_OK &&
                  mcp.setFilterMask(MCP2515::MASK1, false, 0x7FF) == MCP2515::ERROR_OK &&
                  mcp.setFilter(MCP2515::RXF0, false, 0x7FF) == MCP2515::ERROR_OK &&
                  mcp.setFilter(MCP2515::RXF1, false, 0x7FF) == MCP2515::ERROR_OK &&
                  mcp.setFilter(MCP2515::RXF2, false, 0x7FF) == MCP2515::ERROR_OK &&
                  mcp.setFilter(MCP2515::RXF3, false, 0x7FF) == MCP2515::ERROR_OK &&
                  mcp.setFilter(MCP2515::RXF4, false, 0x7FF) == MCP2515::ERROR_OK &&
                  mcp.setFilter(MCP2515::RXF5, false, 0x7FF) == MCP2515::ERROR_OK &&
                  mcp.setNormalMode() == MCP2515::ERROR_OK;
  txFailures = 0;
  ++canResets;
  Serial.println(ok ? F("CAN: MCP2515 ready, 500 kbit/s") : F("CAN: MCP2515 not answering; will retry"));
  return ok;
}

void sendReadings() {
  can_protocol::EnginePressureNode n;
  n.oil_psi = oil.valid ? oil.psi : -1.0f;
  n.fuel_psi = fuel.valid ? fuel.psi : -1.0f;
  n.sequence = sequence++;
  const can_protocol::CanFrame f = can_protocol::packEnginePressureNode(n);
  can_frame out{};
  out.can_id = f.id;
  out.can_dlc = f.dlc;
  memcpy(out.data, f.data, f.dlc);
  if (mcp.sendMessage(&out) == MCP2515::ERROR_OK) {
    txFailures = 0;
    ++framesSent;
    return;
  }
  // All three transmit buffers still full: nobody is acknowledging (no other module on the
  // bus), or the controller went bus-off. Set it up again after a few.
  if (++txFailures >= kTxFailuresBeforeReset || (mcp.getErrorFlags() & MCP2515::EFLG_TXBO)) canOnline = false;
}
}  // namespace

void setup() {
  // The pump's MOSFET gate: held off. This build never drives it.
  pinMode(pins::PUMP_OUT, OUTPUT);
  digitalWrite(pins::PUMP_OUT, LOW);
  pinMode(pins::WARNING_LED, OUTPUT);
  digitalWrite(pins::WARNING_LED, LOW);
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(pins::OIL_PRESSURE_ADC, ADC_11db);
  analogSetPinAttenuation(pins::FUEL_PRESSURE_ADC, ADC_11db);
  delay(200);
  Serial.printf("BOOT: engine pressure node (oil, fuel), version %s, sending 0x%03X every %u ms\n", METH_FW_VERSION,
                can_protocol::ID_ENGINE_PRESSURE_NODE, can_protocol::ENGINE_PRESSURE_NODE_TX_MS);
  canOnline = initCan();
  lastCanTryMs = millis();
  enableLoopWDT();
}

void loop() {
  const uint32_t now = millis();
  if (elapsed(now, lastSampleMs, kSampleMs)) {
    lastSampleMs = now;
    oilMv = readMv(pins::OIL_PRESSURE_ADC);
    fuelMv = readMv(pins::FUEL_PRESSURE_ADC);
    oil.update(oilMv);
    fuel.update(fuelMv);
  }
  if (!canOnline && elapsed(now, lastCanTryMs, kCanRetryMs)) {
    lastCanTryMs = now;
    canOnline = initCan();
  }
  if (canOnline && elapsed(now, lastTxMs, can_protocol::ENGINE_PRESSURE_NODE_TX_MS)) {
    lastTxMs = now;
    sendReadings();
  }
  // Warning LED: a sensor reading out of range, or CAN not working.
  digitalWrite(pins::WARNING_LED, (!oil.valid || !fuel.valid || !canOnline) ? HIGH : LOW);
  if (elapsed(now, lastReportMs, kReportMs)) {
    lastReportMs = now;
    Serial.printf("NODE: oil %s%.1f psi (%.2f V)  fuel %s%.1f psi (%.2f V)  CAN %s, %lu frames sent\n",
                  oil.valid ? "" : "NO READING ", oil.psi, oil.sensorV, fuel.valid ? "" : "NO READING ", fuel.psi,
                  fuel.sensorV, canOnline ? "ok" : "down", static_cast<unsigned long>(framesSent));
  }
  delay(1);
}
