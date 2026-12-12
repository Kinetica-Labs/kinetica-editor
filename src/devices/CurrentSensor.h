#pragma once
// A current sensor on a DC motor's winding, as a robot's motor board carries one (an Allegro ACS712 Hall sensor, a TI
// INA219 on a shunt): the winding's current, A. The probe of the running world (sim/LiveSensors.cpp) gives the current
// that made the motor's torque this substep (RobotWorld::motorCurrent) - not the joint's torque: a robot learns what its
// motor pulls only from this current and its motor's datasheet, K N I. This is the datasheet's part (CurrentSpec, a row of
// data/sensors/current.csv): samples at its rate, the noise of a sample, the unit's offset drawn once, the ADC's step, the
// reading held within its range (`saturated` says so). Its temperature drift and the Hall sensor's hysteresis are not
// modelled.
#include "devices/Signal.h"

namespace ke {

struct CurrentSpec {
    double rateHz = 1000;
    double rangeA = 5;     // +-
    double noiseA = 0.057; // a sample's noise, 3 sigma
    double offsetA = 0.075; // the unit's offset, +- (3 sigma)
    double stepA = 0.026;  // the ADC's count, 0: none
};

class CurrentSensor {
public:
    explicit CurrentSensor(const CurrentSpec& spec = CurrentSpec(), uint32_t seed = 1, bool noise = false);

    // Its clock on to `untilNs` with this true current holding since it last ran.
    void run(int64_t untilNs, double currentA);
    void skip(int64_t untilNs) { clock_.skip(untilNs); }

    double current() const { return current_; }   // A, the last sample
    int64_t sampleNs() const { return sampleNs_; } // when it was taken (-1: none yet)
    long long samples() const { return samples_; }
    bool saturated() const { return saturated_; }
    const CurrentSpec& spec() const { return spec_; }

private:
    CurrentSpec spec_;
    Random random_;
    bool noise_;
    SampleClock clock_;
    Channel3 channel_; // its x the current
    double current_ = 0;
    int64_t sampleNs_ = -1;
    long long samples_ = 0;
    bool saturated_ = false;
};

} // namespace ke
