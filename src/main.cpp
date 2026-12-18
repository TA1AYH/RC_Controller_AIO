// Verici çıkışı ──[uygun seviye dönüştürücü]── ESP32-C3 Mini (GPIO4)
// GPIO5 (Button 4 / mod seçici) ──[anahtar]── GND
/*
- NimBLE-Arduino 2.6.0 veya üstü, BLE Gamepad kütüphanesi için gereklidir.
- GPIO5 ON/LOW iken PCM, OFF/HIGH iken PPM çözülür.
- PPM ve PCM giriş seviyesinin ESP32-C3 için güvenli 3,3 V lojik olduğunu doğrula.
*/
#include <Arduino.h>
#include <BleGamepad.h>
#include <NimBLEDevice.h>
#include "pcm_decoder.h"

#ifndef PPM_DEBUG
#define PPM_DEBUG 0
#endif

#if defined(JOYSTICK_PRODUCT_ID) && !defined(JOYSTICK_BLE_COMPANY_ID)
#error "JOYSTICK_PRODUCT_ID requires an authorized JOYSTICK_BLE_COMPANY_ID."
#endif
#if defined(JOYSTICK_BLE_COMPANY_ID) && !defined(JOYSTICK_PRODUCT_ID)
#define JOYSTICK_PRODUCT_ID 0x7A04
#endif

#if PPM_DEBUG
#define DEBUG_PRINT(...) Serial.print(__VA_ARGS__)
#define DEBUG_PRINTF(...) Serial.printf(__VA_ARGS__)
#define DEBUG_PRINTLN(...) Serial.println(__VA_ARGS__)
#else
#define DEBUG_PRINT(...) do { } while (0)
#define DEBUG_PRINTF(...) do { } while (0)
#define DEBUG_PRINTLN(...) do { } while (0)
#endif

namespace {
constexpr uint8_t SIGNAL_PIN = 4;
constexpr uint8_t BUZZER_PIN = 2;
constexpr uint8_t BATTERY_ADC_PIN = 0;
constexpr uint8_t BATTERY_ENABLE_PIN = 7;
constexpr uint8_t GPIO9_MONITOR_PIN = 9;
constexpr uint8_t BUTTON_PINS[] = {21, 20, 6, 5};
constexpr size_t BUTTON_COUNT = sizeof(BUTTON_PINS) / sizeof(BUTTON_PINS[0]);
constexpr size_t MODE_SELECTOR_INDEX = BUTTON_COUNT - 1;
enum class SignalMode : uint8_t { PPM, PCM };
volatile SignalMode signalMode = SignalMode::PPM;
constexpr uint8_t PPM_MAX_CHANNELS = 7;
constexpr uint8_t PPM_AXIS_COUNT = 7;
constexpr uint8_t MIN_PPM_CHANNELS = PPM_AXIS_COUNT;
constexpr uint8_t PPM_INVALID_COUNT = PPM_MAX_CHANNELS + 1;
constexpr uint32_t PPM_SYNC_US = 2400;
constexpr uint32_t PPM_MIN_EDGE_US = 600;
constexpr uint32_t PPM_MAX_CHANNEL_US = 2300;
constexpr uint32_t PPM_FRAME_TIMEOUT_US = 300000;
constexpr uint16_t PPM_X_CENTER_US = 1518;
constexpr uint16_t PPM_Y_CENTER_US = 1449;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 25;
constexpr uint32_t PIN_MONITOR_INTERVAL_MS = 1000;
constexpr uint32_t REPORT_INTERVAL_MS = 20;
constexpr uint32_t BUZZER_BEEP_DURATION_MS = 100;
constexpr uint32_t BUZZER_BEEP_GAP_MS = 100;
constexpr uint32_t MORSE_DIT_MS = 1200 / 23;
constexpr uint32_t DISCONNECTED_BEEP_INTERVAL_MS = 60000;
constexpr uint32_t BATTERY_MEASUREMENT_INTERVAL_MS = 60000;
constexpr uint32_t BATTERY_SETTLE_MS = 50;
constexpr uint8_t BATTERY_SAMPLES = 16;
constexpr uint32_t BATTERY_EMPTY_MV = 10500;
constexpr uint32_t BATTERY_FULL_MV = 12600;
constexpr uint32_t BATTERY_CALIBRATION_ADC_MV = 1899;
constexpr uint32_t BATTERY_CALIBRATION_REFERENCE_MV = 11740;
constexpr char BATTERY_SERVICE_UUID[] = "7f4a9000-2b9b-4c72-91d2-8f25d492c0a0";
constexpr char BATTERY_VOLTAGE_UUID[] = "7f4a9002-2b9b-4c72-91d2-8f25d492c0a0";

struct AxisCalibration {
    int16_t minimum;
    int16_t center;
    int16_t maximum;
};

constexpr AxisCalibration PPM_AXIS_CALIBRATION[] = {
    {-25427, (PPM_X_CENTER_US - 1500) * 32767L / 500, 28310},
    {-25880, (PPM_Y_CENTER_US - 1500) * 32767L / 500, 28310},
    {-25754, 0, 26660},
    {-25628, 0, 28310}
};

BleGamepad bleGamepad("RC Controller", "ESP32-C3", 0, true);
BleGamepadConfiguration gamepadConfig;
NimBLECharacteristic* batteryVoltageCharacteristic = nullptr;
uint16_t batteryMillivolts = 0xFFFF;
uint32_t lastBatteryMeasurementAtMs = 0;
uint32_t batteryEnabledAtMs = 0;
bool batteryMeasuring = false;

portMUX_TYPE ppmMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint16_t ppmWorking[PPM_MAX_CHANNELS] = {
    1500, 1500, 1500, 1500, 1500, 1500, 1500
};
volatile uint16_t ppmFrame[PPM_MAX_CHANNELS] = {
    1500, 1500, 1500, 1500, 1500, 1500, 1500
};
volatile uint8_t ppmCount = PPM_INVALID_COUNT;
volatile uint32_t lastPpmEdgeUs = 0;
volatile uint32_t lastPpmFrameUs = 0;
volatile bool hasPpmFrame = false;
#if PPM_DEBUG
volatile uint8_t ppmFrameChannelCount = 0;
volatile uint32_t ppmValidFrameCount = 0;
volatile uint32_t ppmInvalidEdgeCount = 0;
volatile uint32_t ppmEdgeCount = 0;
volatile uint32_t ppmFilteredEdgeCount = 0;
volatile uint32_t ppmIntervalUnder700Us = 0;
volatile uint32_t ppmInterval700To2600Us = 0;
volatile uint32_t ppmInterval2600To3000Us = 0;
volatile uint32_t ppmInterval3000UsOrMore = 0;
volatile uint16_t ppmLastIntervalUs = 0;
uint32_t lastPpmDebugAtMs = 0;
#endif

struct ButtonState {
    bool rawPressed;
    bool stablePressed;
    uint32_t changedAtMs;
};

ButtonState buttonStates[BUTTON_COUNT] = {};
uint32_t lastPinMonitorAtMs = 0;
uint32_t lastReportAtMs = 0;
uint32_t lastDisconnectedBeepAtMs = 0;
uint32_t buzzerNextAtMs = 0;
uint8_t buzzerBeepsRemaining = 0;
bool buzzerIsOn = false;
const char* morsePattern = nullptr;
uint8_t morseIndex = 0;
uint32_t morseNextAtMs = 0;
bool morseStarted = false;
bool morseMark = false;
bool wasConnected = false;
void IRAM_ATTR onPpmRisingEdge() {
    const uint32_t nowUs = micros();
    const uint32_t intervalUs = nowUs - lastPpmEdgeUs;
    if (intervalUs < PPM_MIN_EDGE_US) {
        // Gürültü/çınlama kenarı: son geçerli kenardan itibaren ölçmeye devam et.
#if PPM_DEBUG
        ++ppmFilteredEdgeCount;
#endif
        return;
    }
    lastPpmEdgeUs = nowUs;

    portENTER_CRITICAL_ISR(&ppmMux);
#if PPM_DEBUG
    ++ppmEdgeCount;
    ppmLastIntervalUs = intervalUs > 65535 ? 65535 : intervalUs;
    if (intervalUs < 700) {
        ++ppmIntervalUnder700Us;
    } else if (intervalUs <= 2600) {
        ++ppmInterval700To2600Us;
    } else if (intervalUs < PPM_SYNC_US) {
        ++ppmInterval2600To3000Us;
    } else {
        ++ppmInterval3000UsOrMore;
    }
#endif
    if (intervalUs >= PPM_SYNC_US) {
        if (ppmCount >= MIN_PPM_CHANNELS && ppmCount <= PPM_MAX_CHANNELS) {
            for (uint8_t i = 0; i < ppmCount; ++i) {
                ppmFrame[i] = ppmWorking[i];
            }
            for (uint8_t i = ppmCount; i < PPM_MAX_CHANNELS; ++i) {
                ppmFrame[i] = 1500;
            }
            lastPpmFrameUs = nowUs;
            hasPpmFrame = true;
#if PPM_DEBUG
            ppmFrameChannelCount = ppmCount;
            ++ppmValidFrameCount;
#endif
        }
        ppmCount = 0;
    } else if (intervalUs <= PPM_MAX_CHANNEL_US && ppmCount < PPM_MAX_CHANNELS) {
        ppmWorking[ppmCount] = static_cast<uint16_t>(intervalUs);
        ++ppmCount;
    } else {
        ppmCount = PPM_INVALID_COUNT;
#if PPM_DEBUG
        ++ppmInvalidEdgeCount;
#endif
    }
    portEXIT_CRITICAL_ISR(&ppmMux);
}

void IRAM_ATTR onSignalEdge() {
    if (signalMode == SignalMode::PCM) {
        PcmDecoder::onEdge();
    } else if (digitalRead(SIGNAL_PIN) == HIGH) {
        onPpmRisingEdge();
    }
}

int16_t pulseToAxis(uint16_t pulseUs) {
    const int32_t bounded = constrain(static_cast<int32_t>(pulseUs), 1000, 2000);
    return static_cast<int16_t>(((bounded - 1500) * 32767L) / 500L);
}

int16_t calibrateAxis(int16_t value, const AxisCalibration& calibration) {
    int32_t calibratedValue = 0;
    const int32_t centeredValue =
        static_cast<int32_t>(value) - calibration.center;
    if (centeredValue < 0) {
        calibratedValue =
            (centeredValue * 32767L) /
            (static_cast<int32_t>(calibration.center) - calibration.minimum);
    } else if (centeredValue > 0) {
        calibratedValue =
            (centeredValue * 32767L) /
            (static_cast<int32_t>(calibration.maximum) - calibration.center);
    }
    return static_cast<int16_t>(constrain(calibratedValue, -32767L, 32767L));
}

void finishBatteryMeasurement() {
    uint32_t sumMv = 0;
    for (uint8_t i = 0; i < BATTERY_SAMPLES; ++i) {
        sumMv += analogReadMilliVolts(BATTERY_ADC_PIN);
    }
    digitalWrite(BATTERY_ENABLE_PIN, LOW);
    DEBUG_PRINTLN("GPIO7=LOW (battery measurement disabled)");
    batteryMeasuring = false;
    lastBatteryMeasurementAtMs = millis();

    const uint32_t adcMv = (sumMv + BATTERY_SAMPLES / 2) / BATTERY_SAMPLES;
    const uint32_t measuredMv =
        (adcMv * BATTERY_CALIBRATION_REFERENCE_MV + BATTERY_CALIBRATION_ADC_MV / 2) /
        BATTERY_CALIBRATION_ADC_MV;
    if (measuredMv == 0 || measuredMv >= 0xFFFF) {
        DEBUG_PRINTLN("Battery voltage measurement failed; check the divider and ADC connection.");
        return;
    }

    batteryMillivolts = static_cast<uint16_t>(measuredMv);
    const uint32_t boundedMv = constrain(measuredMv, BATTERY_EMPTY_MV, BATTERY_FULL_MV);
    const uint8_t percentage = static_cast<uint8_t>(
        (boundedMv - BATTERY_EMPTY_MV) * 100 / (BATTERY_FULL_MV - BATTERY_EMPTY_MV));
    bleGamepad.setBatteryLevel(percentage);
    if (batteryVoltageCharacteristic != nullptr) {
        const uint8_t value[] = {
            static_cast<uint8_t>(batteryMillivolts & 0xFF),
            static_cast<uint8_t>(batteryMillivolts >> 8)
        };
        batteryVoltageCharacteristic->setValue(value, sizeof(value));
        batteryVoltageCharacteristic->notify();
    }
    DEBUG_PRINTF("Battery: %u mV, %u%% (ADC: %u mV)\n", batteryMillivolts, percentage, adcMv);
}

void updateBattery(uint32_t nowMs) {
    if (!batteryMeasuring &&
        nowMs - lastBatteryMeasurementAtMs >= BATTERY_MEASUREMENT_INTERVAL_MS) {
        digitalWrite(BATTERY_ENABLE_PIN, HIGH);
        DEBUG_PRINTLN("GPIO7=HIGH (battery measurement enabled)");
        batteryEnabledAtMs = nowMs;
        batteryMeasuring = true;
    } else if (batteryMeasuring && nowMs - batteryEnabledAtMs >= BATTERY_SETTLE_MS) {
        finishBatteryMeasurement();
    }
}

void updateButtons(uint32_t nowMs) {
    for (size_t i = 0; i < BUTTON_COUNT; ++i) {
        const bool pressed = digitalRead(BUTTON_PINS[i]) == LOW;
        if (pressed != buttonStates[i].rawPressed) {
            buttonStates[i].rawPressed = pressed;
            buttonStates[i].changedAtMs = nowMs;
            DEBUG_PRINTF(
                "Button %u GPIO%u raw=%s\n",
                static_cast<unsigned>(i + 1),
                static_cast<unsigned>(BUTTON_PINS[i]),
                pressed ? "LOW" : "HIGH");
        }
        if (pressed != buttonStates[i].stablePressed &&
            nowMs - buttonStates[i].changedAtMs >= BUTTON_DEBOUNCE_MS) {
            buttonStates[i].stablePressed = pressed;
            if (i == MODE_SELECTOR_INDEX) {
                DEBUG_PRINTF(
                    "Mode selector Button 4 %s: %s\n",
                    pressed ? "ON" : "OFF",
                    pressed ? "PCM" : "PPM");
            } else {
                if (pressed) {
                    bleGamepad.press(static_cast<uint8_t>(i + 1));
                } else {
                    bleGamepad.release(static_cast<uint8_t>(i + 1));
                }
                DEBUG_PRINTF(
                    "HID Button %u %s\n",
                    static_cast<unsigned>(i + 1),
                    pressed ? "pressed" : "released");
            }
        }
    }

    if (nowMs - lastPinMonitorAtMs >= PIN_MONITOR_INTERVAL_MS) {
        lastPinMonitorAtMs = nowMs;
        const bool rawPressed = digitalRead(BUTTON_PINS[MODE_SELECTOR_INDEX]) == LOW;
        const bool gpio7High = digitalRead(BATTERY_ENABLE_PIN) == HIGH;
        const bool gpio9High = digitalRead(GPIO9_MONITOR_PIN) == HIGH;
        DEBUG_PRINTF(
            "Mode selector GPIO%u raw=%s stable=%s | GPIO7=%s GPIO9=%s\n",
            static_cast<unsigned>(BUTTON_PINS[MODE_SELECTOR_INDEX]),
            rawPressed ? "LOW" : "HIGH",
            buttonStates[MODE_SELECTOR_INDEX].stablePressed ? "ON" : "OFF",
            gpio7High ? "HIGH" : "LOW",
            gpio9High ? "HIGH" : "LOW");
    }
}

void startModeMorse(SignalMode mode) {
    morsePattern = mode == SignalMode::PCM ? ".--. -.-. --" : ".--. .--. --";
    morseIndex = 0;
    morseStarted = false;
    morseMark = false;
    buzzerBeepsRemaining = 0;
}

void updateSignalMode() {
    const SignalMode requestedMode =
        buttonStates[MODE_SELECTOR_INDEX].stablePressed
            ? SignalMode::PCM
            : SignalMode::PPM;
    if (requestedMode == signalMode) {
        return;
    }

    signalMode = requestedMode;
    portENTER_CRITICAL(&ppmMux);
    ppmCount = PPM_INVALID_COUNT;
    lastPpmEdgeUs = micros();
    hasPpmFrame = false;
    for (uint8_t i = 0; i < PPM_MAX_CHANNELS; ++i) {
        ppmWorking[i] = 1500;
        ppmFrame[i] = 1500;
    }
    portEXIT_CRITICAL(&ppmMux);
    PcmDecoder::reset();
    startModeMorse(requestedMode);
    DEBUG_PRINTF("Input mode changed to %s\n",
                 requestedMode == SignalMode::PCM ? "PCM" : "PPM");
}

void startBeepPattern(uint8_t beepCount, uint32_t nowMs) {
    buzzerBeepsRemaining = beepCount;
    if (morsePattern != nullptr) {
        return;
    }
    buzzerIsOn = beepCount > 0;
    if (buzzerIsOn) {
        digitalWrite(BUZZER_PIN, HIGH);
        buzzerNextAtMs = nowMs + BUZZER_BEEP_DURATION_MS;
    }
}

void updateBuzzer(uint32_t nowMs) {
    if (morsePattern != nullptr) {
        if (!morseStarted) {
            digitalWrite(BUZZER_PIN, LOW);
            buzzerIsOn = false;
            morseNextAtMs = nowMs + 3 * MORSE_DIT_MS;
            morseStarted = true;
            return;
        }
        if (static_cast<int32_t>(nowMs - morseNextAtMs) < 0) {
            return;
        }
        if (morseMark) {
            digitalWrite(BUZZER_PIN, LOW);
            buzzerIsOn = false;
            morseMark = false;
            ++morseIndex;
            if (morsePattern[morseIndex] == '\0') {
                morsePattern = nullptr;
                buzzerNextAtMs = nowMs + BUZZER_BEEP_GAP_MS;
            } else if (morsePattern[morseIndex] == ' ') {
                ++morseIndex;
                morseNextAtMs = nowMs + 3 * MORSE_DIT_MS;
            } else {
                morseNextAtMs = nowMs + MORSE_DIT_MS;
            }
        } else {
            digitalWrite(BUZZER_PIN, HIGH);
            buzzerIsOn = true;
            morseMark = true;
            morseNextAtMs = nowMs +
                (morsePattern[morseIndex] == '-' ? 3 : 1) * MORSE_DIT_MS;
        }
        return;
    }

    if (buzzerBeepsRemaining == 0) {
        if (buzzerIsOn) {
            digitalWrite(BUZZER_PIN, LOW);
            buzzerIsOn = false;
        }
        return;
    }

    if (static_cast<int32_t>(nowMs - buzzerNextAtMs) < 0) {
        return;
    }

    if (buzzerIsOn) {
        digitalWrite(BUZZER_PIN, LOW);
        buzzerIsOn = false;
        --buzzerBeepsRemaining;
        buzzerNextAtMs = nowMs + BUZZER_BEEP_GAP_MS;
    } else {
        digitalWrite(BUZZER_PIN, HIGH);
        buzzerIsOn = true;
        buzzerNextAtMs = nowMs + BUZZER_BEEP_DURATION_MS;
    }
}

void addBatteryGattService() {
    NimBLEServer* server = NimBLEDevice::getServer();
    const uint32_t deadline = millis() + 8000;
    while (server == nullptr && static_cast<int32_t>(deadline - millis()) > 0) {
        delay(10);
        server = NimBLEDevice::getServer();
    }
    if (server == nullptr) {
        DEBUG_PRINTLN("BLE server did not start; battery voltage service is unavailable.");
        while (true) {
            delay(1000);
        }
    }

    NimBLEService* batteryService = server->createService(BATTERY_SERVICE_UUID);
    batteryVoltageCharacteristic = batteryService->createCharacteristic(
        BATTERY_VOLTAGE_UUID,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY,
        2);
    const uint8_t batteryValue[] = {
        static_cast<uint8_t>(batteryMillivolts & 0xFF),
        static_cast<uint8_t>(batteryMillivolts >> 8)
    };
    batteryVoltageCharacteristic->setValue(batteryValue, sizeof(batteryValue));
    NimBLEAdvertising* advertising = server->getAdvertising();
    advertising->enableScanResponse(true);
    if (!advertising->addServiceUUID(BATTERY_SERVICE_UUID)) {
        DEBUG_PRINTLN("Battery GATT UUID did not fit in the advertising packet; name-based scan remains available.");
    }
    if (!advertising->start()) {
        DEBUG_PRINTLN("BLE advertising failed; check the USB serial log and reset the board.");
    }
}

#if PPM_DEBUG
void printPcmDiagnostics(uint32_t nowMs) {
    static uint32_t lastPcmDebugAtMs = 0;
    if (nowMs - lastPcmDebugAtMs < 1000) {
        return;
    }
    lastPcmDebugAtMs = nowMs;

    uint32_t edges;
    portENTER_CRITICAL(&PcmDecoder::edgeMux);
    edges = PcmDecoder::totalEdges;
    portEXIT_CRITICAL(&PcmDecoder::edgeMux);
    DEBUG_PRINTF(
        "PCM: edges=%lu sync=%lu ok=%lu bad=%lu runerr=%lu frameovf=%lu "
        "overflow=%lu bits=%u head=%04X last_us=%u ch=%u/%u/%u/%u\n",
        static_cast<unsigned long>(edges),
        static_cast<unsigned long>(PcmDecoder::syncCount),
        static_cast<unsigned long>(PcmDecoder::validFrameCount),
        static_cast<unsigned long>(PcmDecoder::invalidFrameCount),
        static_cast<unsigned long>(PcmDecoder::invalidRunCount),
        static_cast<unsigned long>(PcmDecoder::frameOverflowCount),
        static_cast<unsigned long>(PcmDecoder::edgeOverflowCount),
        static_cast<unsigned>(PcmDecoder::lastFrameBitCount),
        static_cast<unsigned>(PcmDecoder::lastFramePrefix),
        static_cast<unsigned>(PcmDecoder::lastDurationUs),
        static_cast<unsigned>(PcmDecoder::channels[0]),
        static_cast<unsigned>(PcmDecoder::channels[1]),
        static_cast<unsigned>(PcmDecoder::channels[2]),
        static_cast<unsigned>(PcmDecoder::channels[3]));
}
#endif

}  // namespace

void setup() {
#if PPM_DEBUG
    Serial.begin(115200);
#endif

    digitalWrite(BATTERY_ENABLE_PIN, LOW);
    pinMode(BATTERY_ENABLE_PIN, OUTPUT);
    pinMode(BATTERY_ADC_PIN, INPUT);
    analogReadResolution(12);
    analogSetPinAttenuation(BATTERY_ADC_PIN, ADC_11db);
    digitalWrite(BATTERY_ENABLE_PIN, HIGH);
    DEBUG_PRINTLN("GPIO7=HIGH (battery measurement enabled)");
    delay(BATTERY_SETTLE_MS);
    finishBatteryMeasurement();

    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);
    lastDisconnectedBeepAtMs = millis();

    pinMode(SIGNAL_PIN, INPUT);
    pinMode(GPIO9_MONITOR_PIN, INPUT);

    for (size_t i = 0; i < BUTTON_COUNT; ++i) {
        pinMode(BUTTON_PINS[i], INPUT_PULLUP);
        buttonStates[i].rawPressed = digitalRead(BUTTON_PINS[i]) == LOW;
        buttonStates[i].stablePressed =
            i == MODE_SELECTOR_INDEX ? buttonStates[i].rawPressed : false;
        buttonStates[i].changedAtMs = millis();
    }
    signalMode = buttonStates[MODE_SELECTOR_INDEX].stablePressed
                     ? SignalMode::PCM
                     : SignalMode::PPM;
    startModeMorse(signalMode);
    lastPpmEdgeUs = micros();
    PcmDecoder::reset();
    attachInterrupt(digitalPinToInterrupt(SIGNAL_PIN), onSignalEdge, CHANGE);

    gamepadConfig.setAutoReport(false);
    gamepadConfig.setControllerType(CONTROLLER_TYPE_JOYSTICK);
    gamepadConfig.setButtonCount(static_cast<uint8_t>(BUTTON_COUNT - 1));
    gamepadConfig.setHatSwitchCount(0);
    gamepadConfig.setWhichAxes(true, true, true, true, true, true, true, true);
    gamepadConfig.setAxesMin(-32767);
    gamepadConfig.setAxesMax(32767);
#if defined(JOYSTICK_BLE_COMPANY_ID)
    static_assert(JOYSTICK_BLE_COMPANY_ID >= 0 && JOYSTICK_BLE_COMPANY_ID <= 0xFFFF, "Invalid Bluetooth Company ID");
    static_assert(JOYSTICK_PRODUCT_ID >= 0 && JOYSTICK_PRODUCT_ID <= 0xFFFF, "Invalid product ID");
    gamepadConfig.setVid(JOYSTICK_BLE_COMPANY_ID);
    gamepadConfig.setPid(JOYSTICK_PRODUCT_ID);
#endif
    bleGamepad.begin(&gamepadConfig);
    addBatteryGattService();
    DEBUG_PRINTLN("BLE HID joystick ready: Button 4 selects PCM (ON) or PPM (OFF).");
}

void loop() {
    const uint32_t nowMs = millis();
    updateButtons(nowMs);
    updateSignalMode();
    const SignalMode activeMode = signalMode;
    if (activeMode == SignalMode::PCM) {
        PcmDecoder::processEdgeDurations();
        PcmDecoder::updateFailsafe(nowMs);
    }

    NimBLEServer* bleServer = NimBLEDevice::getServer();
    const bool connected = bleServer != nullptr && bleServer->getConnectedCount() > 0;
    uint16_t channels[PPM_MAX_CHANNELS];
    uint32_t frameAtUs;
    bool frameAvailable;
#if PPM_DEBUG
    uint32_t validFrameCount;
    uint32_t invalidEdgeCount;
    uint32_t edgeCount;
    uint32_t intervalUnder700Us;
    uint32_t interval700To2600Us;
    uint32_t interval2600To3000Us;
    uint32_t interval3000UsOrMore;
    uint16_t lastIntervalUs;
    uint8_t frameChannelCount;
#endif

    if (connected != wasConnected) {
        wasConnected = connected;
        startBeepPattern(connected ? 2 : 3, nowMs);
        if (!connected) {
            lastDisconnectedBeepAtMs = nowMs;
        }
    } else if (!connected &&
               nowMs - lastDisconnectedBeepAtMs >= DISCONNECTED_BEEP_INTERVAL_MS) {
        startBeepPattern(1, nowMs);
        lastDisconnectedBeepAtMs = nowMs;
    }
    portENTER_CRITICAL(&ppmMux);
    for (uint8_t i = 0; i < PPM_MAX_CHANNELS; ++i) {
        channels[i] = ppmFrame[i];
    }
    frameAtUs = lastPpmFrameUs;
    frameAvailable = hasPpmFrame;
#if PPM_DEBUG
    frameChannelCount = ppmFrameChannelCount;
    validFrameCount = ppmValidFrameCount;
    invalidEdgeCount = ppmInvalidEdgeCount;
    edgeCount = ppmEdgeCount;
    intervalUnder700Us = ppmIntervalUnder700Us;
    interval700To2600Us = ppmInterval700To2600Us;
    interval2600To3000Us = ppmInterval2600To3000Us;
    interval3000UsOrMore = ppmInterval3000UsOrMore;
    lastIntervalUs = ppmLastIntervalUs;
#endif
    portEXIT_CRITICAL(&ppmMux);

    const bool ppmFresh = activeMode == SignalMode::PPM && frameAvailable &&
                          (micros() - frameAtUs < PPM_FRAME_TIMEOUT_US);
    if (!ppmFresh) {
        for (uint8_t i = 0; i < PPM_MAX_CHANNELS; ++i) {
            channels[i] = 1500;
        }
        channels[0] = PPM_X_CENTER_US;
        channels[1] = PPM_Y_CENTER_US;
    }

#if PPM_DEBUG
    if (activeMode == SignalMode::PPM &&
        nowMs - lastPpmDebugAtMs >= 1000) {
        lastPpmDebugAtMs = nowMs;
        DEBUG_PRINTF(
            "PPM: edges=%lu filtered=%lu frames=%lu invalid=%lu last=%uus pin=%u "
            "bands=<700:%lu 700-2600:%lu 2600-3000:%lu >=3000:%lu",
            static_cast<unsigned long>(edgeCount),
            static_cast<unsigned long>(ppmFilteredEdgeCount),
            static_cast<unsigned long>(validFrameCount),
            static_cast<unsigned long>(invalidEdgeCount),
            static_cast<unsigned>(lastIntervalUs),
            static_cast<unsigned>(digitalRead(SIGNAL_PIN)),
            static_cast<unsigned long>(intervalUnder700Us),
            static_cast<unsigned long>(interval700To2600Us),
            static_cast<unsigned long>(interval2600To3000Us),
            static_cast<unsigned long>(interval3000UsOrMore));
        if (ppmFresh) {
            DEBUG_PRINTF(" channels=%u CH=", static_cast<unsigned>(frameChannelCount));
            for (uint8_t i = 0; i < PPM_MAX_CHANNELS; ++i) {
                DEBUG_PRINTF("%u%s",
                    static_cast<unsigned>(channels[i]),
                    i + 1 < PPM_MAX_CHANNELS ? "," : "");
            }
        } else {
            DEBUG_PRINT(" CH=TIMEOUT");
        }
        DEBUG_PRINTLN();
    }
    if (activeMode == SignalMode::PCM) {
        printPcmDiagnostics(nowMs);
    }
#endif

    updateBuzzer(nowMs);
    updateBattery(nowMs);

    if (bleGamepad.isConnected() && nowMs - lastReportAtMs >= REPORT_INTERVAL_MS) {
        lastReportAtMs = nowMs;
        if (activeMode == SignalMode::PPM) {
            bleGamepad.setAxes(
                calibrateAxis(pulseToAxis(channels[0]), PPM_AXIS_CALIBRATION[0]),
                calibrateAxis(pulseToAxis(channels[1]), PPM_AXIS_CALIBRATION[1]),
                calibrateAxis(pulseToAxis(channels[2]), PPM_AXIS_CALIBRATION[2]),
                -calibrateAxis(pulseToAxis(channels[3]), PPM_AXIS_CALIBRATION[3]),
                pulseToAxis(channels[4]),
                pulseToAxis(channels[5]),
                pulseToAxis(channels[6]),
                0);
        } else {
            int16_t pcmAxes[8];
            PcmDecoder::getHidAxes(pcmAxes);
            bleGamepad.setAxes(
                pcmAxes[0], pcmAxes[1], pcmAxes[2], pcmAxes[3],
                pcmAxes[4], pcmAxes[5], pcmAxes[6], pcmAxes[7]);
        }
        bleGamepad.sendReport();
    }

    delay(2);
}
