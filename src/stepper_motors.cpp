#include <stepper_motors.h>

#include <Arduino.h>
#include <battery.h>

static constexpr uint32_t TIMER_HZ = F_CPU / 2;

static constexpr auto PIN_M0_ENABLE = 7;
static constexpr auto PIN_M0_DIR = 6;
static constexpr auto PIN_M1_ENABLE = 4;
static constexpr auto PIN_M1_DIR = 2;

static constexpr double METRES_PER_STEP = drive::stepMetres;
static drive::Trajectory trajectory;
// Preserve the order of wheel motion between USB odometry publications.
static drive::Steps samples[256];
static volatile uint8_t head, tail;
static uint8_t snapshotEnd;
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

static drive::Steps snapshot()
{
    __disable_irq();
    const drive::Steps s = {odomStepsLeft, odomStepsRight};
    __enable_irq();
    return s;
}

void steppersSegment(drive::Segment command)
{
    ControlLock lock;
    if (control.powerMs) trajectory.submit(command, snapshot(), control.speed);
}

void steppersSetPower(uint32_t durationMs)
{
    ControlLock lock;
    if (!durationMs || !control.powerMs) trajectory.clear();
    control.power(durationMs);
    if (!durationMs) stopOutputs();
    batterySet(durationMs != 0);
}

void steppersStop()
{
    ControlLock lock;
    trajectory.clear();
    control.stop();
    stopOutputs();
}

void steppersCommand(drive::Wheels target)
{
    ControlLock lock;
    trajectory.clear();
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
    const auto steps = snapshot();
    if (uint8_t(head + 1) != tail) {
        samples[head] = steps;
        __DMB();
        ++head;
    }
    trajectory.tick(control, steps);
    control.tick();
    if (!control.powerMs) {
        stopOutputs();
        trajectory.clear();
        batterySet(false);
        return;
    }
    if (!enabled && control.holdRemaining) setEnabled(true);
    if (previous.left != control.speed.left || retryPeriod[0]) setStepTimer(0, control.speed.left);
    if (previous.right != control.speed.right || retryPeriod[1]) setStepTimer(1, control.speed.right);
    if (enabled && !control.holdRemaining) setEnabled(false);
}

drive::Progress steppersSample(double &left, double &right)
{
    ControlLock lock;
    snapshotEnd = head;
    const auto s = snapshot();
    left = s.left * METRES_PER_STEP;
    right = s.right * METRES_PER_STEP;
    return trajectory.progress(s);
}

bool steppersNextSample(double &left, double &right)
{
    if (tail == snapshotEnd) return false;
    const auto s = samples[tail];
    __DMB();
    ++tail;
    left = s.left * METRES_PER_STEP;
    right = s.right * METRES_PER_STEP;
    return true;
}

void steppersGetDist(double &left, double &right)
{
    steppersSample(left, right);
    tail = snapshotEnd;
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
