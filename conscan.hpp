
#pragma once

#include <cstdint>
#include <vector>
#include <atomic>
#include <functional>

// One UDP packet of power measurements
struct PowerBlock
{
    std::vector<float> samples;
    double receiveTime;
    uint64_t firstSampleindex;
};

// Individual power measurement
struct TimedPower
{
    double timeSec;
    double power;
};

// Individual phase measurement
struct TimedPhase
{
    double timeSec;
    double phaseDeg;
};

// Power measurement paired with interpolated phase
struct ScanSample
{
    double time;
    double power;
    double phaseRad;
};

// One complete feed revolution
struct ScanRevolution
{
    double startTimeSec = 0.0;
    double endTimeSec = 0.0;
    std::vector<ScanSample> samples;
};

// Estimated pointing offset from the report
struct ConscanOffset
{
    double p_m = 0.0;
    double s_a = 0.0;
    double s_e = 0.0;
};

using ScanOffsetHandler = std::function<void(const ScanRevolution&,
                                             const ConscanOffset&)>;

// UDP and serial communication
int createUdpSocket(uint16_t port);
bool receivePower(int sock, PowerBlock& block);
int openSerialPort(const char* port);

void logPowerMeasurements(int sock);
void logPhaseMeasurements(int fd);

// Send a start or stop command to the ESP32 feed controller
bool sendScanCommand(int fd, bool enable);
bool requestPhase(int fd);

// Synchronization
bool synchronizeMeasurements(
    const std::vector<TimedPower>& power,
    const std::vector<TimedPhase>& phase,
    std::vector<ScanSample>& synchronized,
    double maxPhaseGapSec = 0.06
);

// Complete revolution detection
bool collectScanRevolution(
    const std::vector<TimedPower>& power,
    const std::vector<TimedPhase>& phase,
    ScanRevolution& revolution
);

// Equations (4.90) and (4.91)
bool estimatePointingOffset(
    const ScanRevolution& revolution,
    double C,
    ConscanOffset& result
);



// Continuously process power and phase measurements.
// C is the scaling factor from Equation (4.86).
void runConscan(
    int powerSock,
    int phaseFd,
    double C,
    std::atomic_bool& running,
    std::atomic_bool& processingEnabled,
    bool logSamples,
    ScanOffsetHandler onScanOffset
);
