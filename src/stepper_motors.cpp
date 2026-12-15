#include <stepper_motors.h>

#include <Arduino.h>

static constexpr auto DUE_CLOCK_FREQ = 84000000;

static constexpr auto PIN_M0_ENABLE = 7;
static constexpr auto PIN_M0_DIR = 6;
static constexpr auto PIN_M1_ENABLE = 4;
static constexpr auto PIN_M1_DIR = 2;

static uint32_t lastSteppersTime_ms = 0;
static constexpr uint32_t STEPPERS_TIMEOUT_MS = 500;
uint32_t MOTOR_ZERO_SHUTDOWN_DELAY = 1000;
static uint32_t zeroSpeedSince_ms = 0;
static bool zeroSpeedPending = false;

static constexpr auto RIGHT_MOTOR_SIGN = 1;
static constexpr auto LEFT_MOTOR_SIGN = -1;

static constexpr auto GEAR_RATIO = 59.0F / 13.0F;
static constexpr auto STEPS_PER_ROUND = 3200;
static constexpr auto WHEEL_DIAM = 0.108F;

static volatile int64_t odomStepsLeft = 0, odomStepsRight = 0;

void steppersInit()
{
    pinMode(PIN_M0_ENABLE, OUTPUT);
    pinMode(PIN_M0_DIR, OUTPUT);
    pinMode(PIN_M1_ENABLE, OUTPUT);
    pinMode(PIN_M1_DIR, OUTPUT);

    steppersDisable();

    // see https://forum.arduino.cc/t/arduino-due-set-pwm-frequency-change/516496/3

    PMC->PMC_PCER1 |= PMC_PCER1_PID33; // TC7 power ON - Timer Counter 2 channel 1 IS TC7 - See page 38
    PIOC->PIO_PDR |= PIO_PDR_P25;      // The pin is no more driven by GPIO
    PIOC->PIO_ABSR |= PIO_PC25B_TIOA6; // Periperal type B  - See page 859

    TC2->TC_CHANNEL[0].TC_CMR = TC_CMR_TCCLKS_TIMER_CLOCK1 // MCK/2, clk on rising edge
                                | TC_CMR_WAVE              // Waveform mode
                                | TC_CMR_WAVSEL_UP_RC      // UP mode with automatic trigger on RC Compare
                                | TC_CMR_ACPA_CLEAR        // Clear TIOA7 on RA compare match  -- See page 883
                                | TC_CMR_ACPC_SET;         // Set TIOA7 on RC compare match

    TC2->TC_CHANNEL[0].TC_IER = TC_IER_CPCS; // Interrupt on RC compare match
    NVIC_EnableIRQ(TC6_IRQn);

    PMC->PMC_PCER1 |= PMC_PCER1_PID34; // TC7 power ON - Timer Counter 2 channel 1 IS TC7 - See page 38
    PIOC->PIO_PDR |= PIO_PDR_P28;      // The pin is no more driven by GPIO
    PIOC->PIO_ABSR |= PIO_PC28B_TIOA7; // Periperal type B  - See page 859

    TC2->TC_CHANNEL[1].TC_CMR = TC_CMR_TCCLKS_TIMER_CLOCK1 // MCK/2, clk on rising edge
                                | TC_CMR_WAVE              // Waveform mode
                                | TC_CMR_WAVSEL_UP_RC      // UP mode with automatic trigger on RC Compare
                                | TC_CMR_ACPA_CLEAR        // Clear TIOA7 on RA compare match  -- See page 883
                                | TC_CMR_ACPC_SET;         // Set TIOA7 on RC compare match

    TC2->TC_CHANNEL[1].TC_IER = TC_IER_CPCS; // Interrupt on RC compare match
    NVIC_EnableIRQ(TC7_IRQn);

    odomStepsLeft = odomStepsRight = 0;
}

void steppersEnable()
{
    digitalWrite(PIN_M0_ENABLE, 0);
    digitalWrite(PIN_M1_ENABLE, 0);
}

void steppersDisable()
{
    TC2->TC_CHANNEL[0].TC_CCR = 0;
    TC2->TC_CHANNEL[1].TC_CCR = 0;

    digitalWrite(PIN_M0_ENABLE, 1);
    digitalWrite(PIN_M1_ENABLE, 1);
    zeroSpeedPending = false;
}

bool steppersAreEnabled()
{
    return !digitalRead(PIN_M0_ENABLE) || !digitalRead(PIN_M1_ENABLE);
}

float distToSteps(float dist_m)
{
    return dist_m / (WHEEL_DIAM * static_cast<float>(PI)) * GEAR_RATIO * STEPS_PER_ROUND;
};

double stepsToDist(int64_t steps)
{
    return (double)steps / (GEAR_RATIO * STEPS_PER_ROUND) * WHEEL_DIAM * PI;
};

void steppersSetSpeed(float left_mps, float right_mps)
{
    steppersSetSpeedSteps(distToSteps(left_mps), distToSteps(right_mps));
}

void steppersSetSpeedSteps(float leftSteps_ps, float rightSteps_ps)
{
    static constexpr auto MIN_STEPS_PS = 1.0F;

    // reverse if necessary
    leftSteps_ps *= LEFT_MOTOR_SIGN;
    rightSteps_ps *= RIGHT_MOTOR_SIGN;

    // disable timers
    TC2->TC_CHANNEL[0].TC_CCR = 0;
    TC2->TC_CHANNEL[1].TC_CCR = 0;

    const bool leftMoving = abs(leftSteps_ps) >= MIN_STEPS_PS;
    const bool rightMoving = abs(rightSteps_ps) >= MIN_STEPS_PS;
    const bool shouldMove = leftMoving || rightMoving;

    // Stop stepping on a zero command while keeping the motors energized.
    if (!shouldMove)
    {
        // Serial.println("received zero speed command");

        // do nothing if already standing still
        if (!steppersAreEnabled())
        {
            // Serial.println("return");
            return;
        }
    }

    lastSteppersTime_ms = millis();

    if (!shouldMove && !zeroSpeedPending)
    {
        zeroSpeedSince_ms = millis();
        zeroSpeedPending = true;
    }
    else if (shouldMove)
    {
        zeroSpeedPending = false;
    }

    auto calcRC = [](float steps_ps) -> int
    {
        return roundf(DUE_CLOCK_FREQ / 2 / steps_ps);
    };

    auto calcStepsFromRc = [](int steps) -> float
    {
        return (float)DUE_CLOCK_FREQ / (float)2 / (float)steps;
    };

    const int leftRC = leftMoving ? calcRC(leftSteps_ps) : 0x8FFFFFFF;
    const int rightRC = rightMoving ? calcRC(rightSteps_ps) : 0x8FFFFFFF;

    char buffer[128];
    snprintf(buffer, sizeof(buffer), "speed setpoint - rc - real: [%f  %d  %f; %f  %d  %f]",
           leftSteps_ps, leftRC, calcStepsFromRc(leftRC), rightSteps_ps, rightRC, calcStepsFromRc(rightRC));
    Serial.println(buffer);

    // if (leftMoving)
    {
        TC2->TC_CHANNEL[0].TC_RC = abs(leftRC);     //<*********************  Frequency = (Mck/2)/TC_RC
        TC2->TC_CHANNEL[0].TC_RA = abs(leftRC / 2); //<********************   Duty cycle = (TC_RA/TC_RC) * 100  %
        TC2->TC_CHANNEL[0].TC_CV = 0;
    }

    // if (rightMoving)
    {
        TC2->TC_CHANNEL[1].TC_RC = abs(rightRC);     //<*********************  Frequency = (Mck/2)/TC_RC
        TC2->TC_CHANNEL[1].TC_RA = abs(rightRC / 2); //<********************   Duty cycle = (TC_RA/TC_RC) * 100  %
        TC2->TC_CHANNEL[1].TC_CV = 0;
    }

    if (leftMoving)
    {
        digitalWrite(PIN_M0_DIR, leftRC > 0);
    }
    if (rightMoving)
    {
        digitalWrite(PIN_M1_DIR, rightRC > 0);
    }
    steppersEnable();

    // enable timers
    // if (leftMoving)
    {
        // Serial.println("enabling left motor timer");
        TC2->TC_CHANNEL[0].TC_CCR = TC_CCR_SWTRG | TC_CCR_CLKEN;
    }
    // if (rightMoving)
    {
        // Serial.println("enabling right motor timer");
        TC2->TC_CHANNEL[1].TC_CCR = TC_CCR_SWTRG | TC_CCR_CLKEN;
    }

    if (!shouldMove)
    {
        // Serial.println("not enabling any motors");
    }
}

void stepperCheckTimeout()
{
    if (steppersAreEnabled())
    {
        const auto millisElapsed = millis() -
                                   (zeroSpeedPending ? zeroSpeedSince_ms : lastSteppersTime_ms);
        const auto timeout = zeroSpeedPending
                                 ? MOTOR_ZERO_SHUTDOWN_DELAY
                                 : STEPPERS_TIMEOUT_MS;

        if (millisElapsed >= timeout)
        {
            steppersDisable();
        }
    }
}

void steppersGetDist(double &left, double &right)
{
    NVIC_DisableIRQ(TC6_IRQn);
    NVIC_DisableIRQ(TC7_IRQn);

    const auto leftSteps = odomStepsLeft;
    const auto rightSteps = odomStepsRight;

    NVIC_EnableIRQ(TC6_IRQn);
    NVIC_EnableIRQ(TC7_IRQn);

    // Serial.print("steps: ");
    // Serial.print((int)leftSteps);
    // Serial.print(" ");
    // Serial.println((int)rightSteps);

    left = stepsToDist(leftSteps);
    right = stepsToDist(rightSteps);
}

void TC6_Handler()
{
    TC2->TC_CHANNEL[0].TC_SR; // clear interrupt flag

    if (digitalRead(PIN_M0_ENABLE) == 0)
    {
        if (digitalRead(PIN_M0_DIR))
        {
            odomStepsLeft += LEFT_MOTOR_SIGN;
        }
        else
        {
            odomStepsLeft -= LEFT_MOTOR_SIGN;
        }
    }
}

void TC7_Handler()
{
    TC2->TC_CHANNEL[1].TC_SR; // clear interrupt flag

    if (digitalRead(PIN_M1_ENABLE) == 0)
    {
        if (digitalRead(PIN_M1_DIR))
        {
            odomStepsRight += RIGHT_MOTOR_SIGN;
        }
        else
        {
            odomStepsRight -= RIGHT_MOTOR_SIGN;
        }
    }
}
