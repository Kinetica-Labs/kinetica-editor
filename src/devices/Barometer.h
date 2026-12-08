#pragma once
// A barometer, as a drone or a rocket carries one for its height (a Bosch BMP388, a TE MS5611, an Infineon DPS310): the
// static air pressure at its place, Pa. The probe of the running world (sim/LiveSensors.cpp) gives the true pressure of
// its height in the standard atmosphere (standardPressure: the troposphere of ISA, sea level at the world's y = 0 -
// about -12 Pa a metre near the ground); this is the datasheet's part (BarometerSpec, a row of data/sensors/barometer.csv):
// samples at its rate, the noise of a sample (its RMS at the stated oversampling), the unit's offset drawn once (its
// absolute accuracy as 3 sigma), the reading held within its range (`saturated` says so). Its temperature, the drift of
// its months, the self-heating and the oversampling's trade of noise for time are not modelled - a row is one mode.
#include "devices/Signal.h"

namespace ke {

double standardPressure(double heightM); // Pa at a height above sea level, ISA troposphere: 101325 (1 - 2.25577e-5 h)^5.25588

struct BarometerSpec {
    double rateHz = 50;
    double minPa = 30000, maxPa = 110000; // its range
    double noisePa = 1.2;                 // a sample's noise (1 sigma)
    double offsetPa = 50;                 // the unit's offset, +- (3 sigma): its absolute accuracy
};

class Barometer {
public:
    explicit Barometer(const BarometerSpec& spec = BarometerSpec(), uint32_t seed = 1, bool noise = false);

    // Its clock on to `untilNs` with this true pressure holding since it last ran.
    void run(int64_t untilNs, double pressurePa);
    void skip(int64_t untilNs) { clock_.skip(untilNs); }

    double pressure() const { return pressure_; } // Pa, the last sample
    int64_t sampleNs() const { return sampleNs_; } // when it was taken (-1: none yet)
    long long samples() const { return samples_; }
    bool saturated() const { return saturated_; }
    const BarometerSpec& spec() const { return spec_; }

private:
    BarometerSpec spec_;
    Random random_;
    bool noise_;
    SampleClock clock_;
    Channel3 channel_; // its x the pressure
    double pressure_ = 0;
    int64_t sampleNs_ = -1;
    long long samples_ = 0;
    bool saturated_ = false;
};

} // namespace ke
