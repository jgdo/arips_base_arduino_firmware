#include <battery.h>

#include <Arduino.h>

static constexpr auto PIN_BATTERY_SW = 8;
static constexpr auto PIN_BATTERY_VOLTAGE = A0;

static constexpr auto NUM_BATTERY_SAMPLES = 8;

void batteryInit()
{
    pinMode(PIN_BATTERY_SW, OUTPUT);
    digitalWrite(PIN_BATTERY_SW, 0);
}

void batterySet(bool on)
{
    digitalWrite(PIN_BATTERY_SW, on);
}

bool batteryGetState()
{
    return digitalRead(PIN_BATTERY_SW);
}

float batteryReadVoltage()
{
    static constexpr auto BATTERY_VOLTAGE_ADC_FACTOR = 3.3F * 4.0F / 4096.0F;
    uint32_t sum = 0;
    for(int i = 0; i < NUM_BATTERY_SAMPLES; i++) {
        sum += analogRead(PIN_BATTERY_VOLTAGE);
    }

    sum = (sum + NUM_BATTERY_SAMPLES/2) / NUM_BATTERY_SAMPLES;
    return sum * BATTERY_VOLTAGE_ADC_FACTOR;
}
