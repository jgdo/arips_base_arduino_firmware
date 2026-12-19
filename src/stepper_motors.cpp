#include <stepper_motors.h>

#include <Arduino.h>
#include <battery.h>

static constexpr uint32_t TIMER_HZ = F_CPU / 2;

static constexpr auto PIN_M0_ENABLE = 7;
static constexpr auto PIN_M0_DIR = 6;
static constexpr auto PIN_M1_ENABLE = 4;
static constexpr auto PIN_M1_DIR = 2;

static constexpr auto GEAR_RATIO = 59.0F / 13.0F;
static constexpr auto STEPS_PER_ROUND = 3200;
static constexpr auto WHEEL_DIAM = 0.10715F;

static constexpr double METRES_PER_STEP = WHEEL_DIAM * PI / (GEAR_RATIO * STEPS_PER_ROUND);
static volatile int64_t odomStepsLeft = 0, odomStepsRight = 0;
static volatile int32_t stepSign[2] = {};
static bool retryPeriod[2] = {};
static drive::Controller control;
static bool enabled = false;

// Foreground updates exclude only the 1 kHz controller, not step counting.
struct ControlLock {
    ControlLock() { NVIC_DisableIRQ(TC8_IRQn); __DSB(); __ISB(); }
    ~ControlLock() { __DMB(); NVIC_EnableIRQ(TC8_IRQn); }
};

static void setEnabled(bool on)
{
    digitalWrite(PIN_M0_ENABLE, !on);
    digitalWrite(PIN_M1_ENABLE, !on);
    enabled = on;
}

static void stopOutputs()
{
    TC2->TC_CHANNEL[0].TC_CCR = TC_CCR_CLKDIS;
    TC2->TC_CHANNEL[1].TC_CCR = TC_CCR_CLKDIS;
    stepSign[0] = stepSign[1] = 0;
    retryPeriod[0] = retryPeriod[1] = false;
    setEnabled(false);
}

void steppersInit()
{
    pinMode(PIN_M0_ENABLE, OUTPUT);
    pinMode(PIN_M0_DIR, OUTPUT);
    pinMode(PIN_M1_ENABLE, OUTPUT);
    pinMode(PIN_M1_DIR, OUTPUT);

    // see https://forum.arduino.cc/t/arduino-due-set-pwm-frequency-change/516496/3

    PMC->PMC_PCER1 = PMC_PCER1_PID33 | PMC_PCER1_PID34 | PMC_PCER1_PID35;
    stopOutputs();

    PIOC->PIO_PDR |= PIO_PDR_P25;      // The pin is no more driven by GPIO
    PIOC->PIO_ABSR |= PIO_PC25B_TIOA6; // Periperal type B  - See page 859

    TC2->TC_CHANNEL[0].TC_CMR = TC_CMR_TCCLKS_TIMER_CLOCK1 // MCK/2, clk on rising edge
                                | TC_CMR_WAVE              // Waveform mode
                                | TC_CMR_WAVSEL_UP_RC      // UP mode with automatic trigger on RC Compare
                                | TC_CMR_ASWTRG_CLEAR
                                | TC_CMR_ACPA_CLEAR
                                | TC_CMR_ACPC_SET;

    TC2->TC_CHANNEL[0].TC_IER = TC_IER_CPCS; // Interrupt on RC compare match
    NVIC_EnableIRQ(TC6_IRQn);

    PIOC->PIO_PDR |= PIO_PDR_P28;      // The pin is no more driven by GPIO
    PIOC->PIO_ABSR |= PIO_PC28B_TIOA7; // Periperal type B  - See page 859

    TC2->TC_CHANNEL[1].TC_CMR = TC_CMR_TCCLKS_TIMER_CLOCK1 // MCK/2, clk on rising edge
                                | TC_CMR_WAVE              // Waveform mode
                                | TC_CMR_WAVSEL_UP_RC      // UP mode with automatic trigger on RC Compare
                                | TC_CMR_ASWTRG_CLEAR
                                | TC_CMR_ACPA_CLEAR        // Clear TIOA7 on RA compare match  -- See page 883
                                | TC_CMR_ACPC_SET;         // Set TIOA7 on RC compare match

    TC2->TC_CHANNEL[1].TC_IER = TC_IER_CPCS; // Interrupt on RC compare match
    NVIC_EnableIRQ(TC7_IRQn);

    // Step IRQs preempt control math; both preempt USB service.
    NVIC_SetPriority(TC6_IRQn, 0);
    NVIC_SetPriority(TC7_IRQn, 0);
    NVIC_SetPriority(TC8_IRQn, 1);
    NVIC_SetPriority(UOTGHS_IRQn, 2);
    auto &tick = TC2->TC_CHANNEL[2];
    tick.TC_CMR = TC_CMR_TCCLKS_TIMER_CLOCK1 | TC_CMR_WAVE | TC_CMR_WAVSEL_UP_RC;
    tick.TC_RC = TIMER_HZ / 1000;
    tick.TC_IER = TC_IER_CPCS;
    NVIC_EnableIRQ(TC8_IRQn);
    tick.TC_CCR = TC_CCR_SWTRG | TC_CCR_CLKEN;
}

void steppersSetPower(uint32_t durationMs)
{
    ControlLock lock;
    control.power(durationMs);
    if (!durationMs) stopOutputs();
    batterySet(durationMs != 0);
}

void steppersStop()
{
    ControlLock lock;
    control.stop();
    stopOutputs();
}

void steppersCommand(drive::Wheels target)
{
    ControlLock lock;
    control.command(target);
}

static void setStepTimer(unsigned index, int32_t speed)
{
    auto &timer = TC2->TC_CHANNEL[index];
    retryPeriod[index] = false;
    if (!speed) {
        timer.TC_CCR = TC_CCR_CLKDIS;
        stepSign[index] = 0;
        return;
    }

    constexpr uint64_t numerator = TIMER_HZ * METRES_PER_STEP * 1e6 + 0.5;
    const uint32_t magnitude = abs(speed);
    const uint32_t period = (numerator + magnitude / 2) / magnitude;
    if (stepSign[index]) {
        // Preserve phase during a ramp. An RC behind CV would miss the
        // compare until the 32-bit counter wraps. Allow 2 us for the write.
        __disable_irq();
        const uint32_t earliest = timer.TC_CV + TIMER_HZ / 500000;
        timer.TC_RC = max(period, earliest);
        __enable_irq();
        // Restore the requested period after a delayed compare, even
        // if this update was the last increment of the ramp.
        retryPeriod[index] = period < earliest;
        return;
    }

    digitalWrite(index ? PIN_M1_DIR : PIN_M0_DIR, index ? speed > 0 : speed < 0);
    stepSign[index] = speed > 0 ? 1 : -1;
    timer.TC_RC = period;
    timer.TC_RA = TIMER_HZ / 200000; // Fixed 5 us STEP pulse.
    timer.TC_CCR = TC_CCR_SWTRG | TC_CCR_CLKEN;
}

void TC8_Handler()
{
    TC2->TC_CHANNEL[2].TC_SR;
    if (!control.powerMs) return;
    const auto previous = control.speed;
    control.tick();
    if (!control.powerMs) {
        stopOutputs();
        batterySet(false);
        return;
    }
    if (!enabled && control.holdRemaining) setEnabled(true);
    if (previous.left != control.speed.left || retryPeriod[0]) setStepTimer(0, control.speed.left);
    if (previous.right != control.speed.right || retryPeriod[1]) setStepTimer(1, control.speed.right);
    if (enabled && !control.holdRemaining) setEnabled(false);
}

void steppersGetDist(double &left, double &right)
{
    // One short atomic snapshot; never mask step IRQs across a control tick.
    __disable_irq();
    const auto leftSteps = odomStepsLeft;
    const auto rightSteps = odomStepsRight;
    __enable_irq();

    left = leftSteps * METRES_PER_STEP;
    right = rightSteps * METRES_PER_STEP;
}

void TC6_Handler()
{
    TC2->TC_CHANNEL[0].TC_SR; // clear interrupt flag

    odomStepsLeft += stepSign[0];
}

void TC7_Handler()
{
    TC2->TC_CHANNEL[1].TC_SR; // clear interrupt flag

    odomStepsRight += stepSign[1];
}
