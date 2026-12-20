
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>

#include <cstdint>
#include <cstdio>
#include <cerrno>
#include <cmath>
#include <cctype>
#include <chrono>
#include <vector>
#include <fstream>
#include <iomanip>

#include <termios.h>
#include <fcntl.h>

#include <algorithm> 
#include <array>    
#include <cstring>   
#include <iterator>
#include <poll.h>
#include <atomic>
#include <future>


#include <string>    

#include <thread>
#include <mutex>
#include <algorithm>
#include <string>
#include <array>
#include <cstring>

#include "conscan.hpp"
#include "dc_runtime.hpp"



struct PowerSample {
    double power;
    double timestamp;
};




// Reception of phase samples from pico
struct PhaseSample {
    uint64_t picoTimeUs; // Pico measurement timestamp [us]
    double phaseDeg;     // Measured scan phase [degrees]
    double receiveTime;  // Host reception timestamp [s]
};

// Serial communication is continous byte stream. This struct exists to preserve unfinished commands.
struct PhaseReceiver {
    std::string pending; // unprocessed bytes
    double lastReadTime = 0.0;
};

constexpr double PI = 3.141592653589793;
constexpr double TWO_PI = 2 * PI;
constexpr double powerDelaySec = 0.0; // not used



// Unwrap phase for contionous revolution tracking
bool unwrapPhase(
    const std::vector<TimedPhase>& phase,
    std::vector<double>& unwrapped)
{
    if (phase.size() < 3)
        return false;

    unwrapped.clear();
    unwrapped.reserve(phase.size());

    // Initialize using the first phase measurement
    unwrapped.push_back(phase[0].phaseDeg * PI / 180.0);

    for (size_t i = 1; i < phase.size(); ++i)
    {
        // Measurements must be in chronological order
        if (phase[i].timeSec <= phase[i - 1].timeSec)
            return false;

        // Difference between consecutive phase measurements
        double delta =
            (phase[i].phaseDeg - phase[i - 1].phaseDeg)
            * PI / 180.0;

        // Correct discontinuities at 360 -> 0 degrees
        if (delta > PI)
            delta -= TWO_PI;

        if (delta < -PI)
            delta += TWO_PI;

        // Accumulate continuous phase
        unwrapped.push_back(unwrapped.back() + delta);
    }

    return true;
}


// Interpolate phase in the event that we cannot sample power and phase at the same timestamp (likely)
bool interpolatePhase(
    double t,
    const std::vector<TimedPhase>& phase,
    const std::vector<double>& unwrapped,
    double& result)
{
    // Find the first phase measurement after time t
    auto right = std::upper_bound(     // Find the first phase sample whose timestamp is greater than t 
        phase.begin(),
        phase.end(),
        t,
        [](double t, const TimedPhase& sample) {
            return t < sample.timeSec;
        }
    );

    // Need a phase measurement on each side of t
    if (right == phase.begin() || right == phase.end())
        return false;


    size_t i = right - phase.begin();

        // Interpolation fraction
    double a =
        (t - phase[i - 1].timeSec) /
        (phase[i].timeSec - phase[i - 1].timeSec);

    // Interpolate the unwrapped phase
    result = unwrapped[i - 1] +
             a * (unwrapped[i] - unwrapped[i - 1]);

    return true;

}



bool synchronizeMeasurements(
    const std::vector<TimedPower>& power,
    const std::vector<TimedPhase>& phase,
    std::vector<ScanSample>& synchronized,
    double maxPhaseGapSec)
{
    synchronized.clear();

    if (power.empty() || phase.size() < 3 || maxPhaseGapSec <= 0.0)
        return false;

    // 1. Convert wrapped phase values into continuous angles.
    std::vector<double> unwrapped;

    if (!unwrapPhase(phase, unwrapped))
        return false;

    synchronized.reserve(power.size());

    // 2. Process every individual power measurement.
    for (const auto& p : power)
    {
        if (!std::isfinite(p.timeSec) || !std::isfinite(p.power))
            continue;

        // Find first phase measurement AFTER power timestamp.
        auto right = std::upper_bound(
            phase.begin(),
            phase.end(),
            p.timeSec,
            [](double t, const TimedPhase& sample)
            {
                return t < sample.timeSec;
            }
        );

        // Cannot interpolate without measurements on both sides.
        if (right == phase.begin() || right == phase.end())
            continue;

        auto left = std::prev(right);

        // Reject interpolation across large gaps caused by
        // missing phase measurements.
        if (right->timeSec - left->timeSec > maxPhaseGapSec)
            continue;

        // 3. Calculate feed phase at the power measurement time.
        double phaseRad;

        if (!interpolatePhase(
                p.timeSec,
                phase,
                unwrapped,
                phaseRad))
            continue;

        // 4. Wrap interpolated phase back into [0, 2*pi).
        phaseRad = std::fmod(phaseRad, TWO_PI);

        if (phaseRad < 0.0)
            phaseRad += TWO_PI;

        // 5. Store synchronized power/phase pair.
        synchronized.push_back({
            p.timeSec,
            p.power,
            phaseRad
        });
    }

    return !synchronized.empty();
}

// Wait for an expected acknowledgement from the ESP32
bool receiveAcknowledgement(
    int fd,
    PhaseReceiver& receiver,
    const std::string& expected,
    int timeoutMs = 100)
{
    char buffer[256];

    // Establish maximum waiting time
    auto deadline = std::chrono::steady_clock::now()
                  + std::chrono::milliseconds(timeoutMs);

    while (std::chrono::steady_clock::now() < deadline)
    {
        // Check for a complete message
        size_t end = receiver.pending.find('\n');

        if (end != std::string::npos)
        {
            std::string line = receiver.pending.substr(0, end);
            receiver.pending.erase(0, end + 1);

            // Remove carriage return
            if (!line.empty() && line.back() == '\r')
                line.pop_back();

            // Check for expected acknowledgement
            if (line == expected)
                return true;

            // Check for error response
            if (line.rfind("ERR,", 0) == 0)
            {
                printf("ESP32 error: %s\n", line.c_str());
                return false;
            }

            // Ignore unrelated messages
            continue;
        }

        // Calculate remaining timeout
        auto remaining = std::chrono::duration_cast<
            std::chrono::milliseconds>(
                deadline - std::chrono::steady_clock::now()
            ).count();

        if (remaining <= 0)
            break;

        // Wait for incoming serial data
        pollfd pfd{fd, POLLIN, 0};

        int ready = poll(&pfd, 1, static_cast<int>(remaining));

        if (ready < 0)
        {
            if (errno == EINTR)
                continue;

            perror("Serial poll failed");
            return false;
        }

        if (ready == 0)
            break;

        if (!(pfd.revents & POLLIN))
            return false;

        // Read incoming serial data
        ssize_t bytesReceived = read(fd, buffer, sizeof(buffer));

        if (bytesReceived < 0 && errno == EINTR)
            continue;

        if (bytesReceived <= 0)
            return false;

        // Append received bytes to existing buffer
        receiver.pending.append(buffer, bytesReceived);

        if (receiver.pending.size() > 1024)
        {
            receiver.pending.clear();
            return false;
        }
    }

    printf("ESP32 acknowledgement timeout\n");
    return false;
}


bool receivePhase(
    int fd,
    PhaseReceiver& receiver,
    PhaseSample& sample,
    const std::atomic_bool* running = nullptr,
    int timeoutMs = -1)
{
    char buffer[256];
    // Establish deadline for receiving a complete phase measurement
    auto deadline = std::chrono::steady_clock::now()
                + std::chrono::milliseconds(timeoutMs);

    while(true)
    {

    if (running && !running->load())
        return false;


        // Check whether the response deadline has been exceeded
        if (timeoutMs >= 0 &&
            std::chrono::steady_clock::now() >= deadline)
        {
            printf("ESP32 phase response timeout\n");
            return false;
        }


        // Check for completed line
        size_t end = receiver.pending.find('\n');

        if (end != std::string::npos)
        {

            // Extract one line and keep any remaining data in buffer for next read
            std::string line = receiver.pending.substr(0, end);
            receiver.pending.erase(0, end +1);

            // Remove carriage return
            if (!line.empty() && line.back() == '\r') {
                line.pop_back();
            }

            unsigned long long timestamp;
            double phase;
            char extra;

            // Parse: PHASE,timestamp,phase
            int parsed = sscanf(
                line.c_str(),
                "PHASE,%llu,%lf%c",
                &timestamp,
                &phase,
                &extra
            );

            // Ignore invalid serial messages
            if (parsed != 2 || !std::isfinite(phase) ||
                phase < 0.0 || phase >= 360.0)
            {
                continue;
            }

            // Store the measurement
            sample.picoTimeUs = timestamp;
            sample.phaseDeg = phase;
            sample.receiveTime = receiver.lastReadTime;

            return true;
        }


// Default polling interval for checking the shutdown flag
int waitMs = 100;

// Limit polling time to the remaining response time
if (timeoutMs >= 0)
{
    auto remaining = std::chrono::ceil<std::chrono::milliseconds>(
        deadline - std::chrono::steady_clock::now()
    ).count();

    if (remaining <= 0)
    {
        printf("ESP32 phase response timeout\n");
        return false;
    }

    waitMs = std::min(100, static_cast<int>(remaining));
}

// Wait for incoming serial data
pollfd pfd{fd, POLLIN, 0};

        int ready = poll(&pfd, 1, waitMs);

        if (ready < 0)
        {
            if (errno == EINTR)
                continue;

            perror("Serial poll failed");
            return false;
        }

        if (ready == 0)
            continue;

        if ((pfd.revents & (POLLERR | POLLNVAL | POLLHUP)) &&
            !(pfd.revents & POLLIN))
            return false;

        if (!(pfd.revents & POLLIN))
            continue;

        // Read additional bytes from the pico
        ssize_t bytesReceived = read(fd, buffer, sizeof(buffer)); // writes serial data into buffer. return: bytesReceived = nubmer of bytes

        if (bytesReceived < 0) 
        {
            if (errno == EINTR) {
                continue;
            }


            perror("Serial receive failed");
            return false;
        }

        if (bytesReceived == 0) {
            printf("Serial connection closed\n");
            return false;
        }

        // Timestamp when the bytes reached the application
        auto now = std::chrono::steady_clock::now();

        // In seconds
        receiver.lastReadTime =
        std::chrono::duration<double>(
            now.time_since_epoch()).count();
        
        // Append received bytes to the pending buffer
        receiver.pending.append(buffer, bytesReceived);

        // limit growth
        if (receiver.pending.size() > 4096) {
            printf("Serial buffer overflow\n");
            receiver.pending.clear();
        }

    }


}


void logPhaseMeasurements(int fd)
{
    std::ofstream file("phase_log.csv");

    if (!file)
    {
        printf("Failed to open phase_log.csv\n");
        return;
    }

    file << "esp_time_us,host_receive_s,phase_deg\n";
    file << std::fixed << std::setprecision(6);

    PhaseReceiver receiver;
    PhaseSample sample;

    size_t count = 0;

    // Continuously receive phase measurements
    while (receivePhase(fd, receiver, sample))
    {
        file << sample.picoTimeUs << ","
             << sample.receiveTime << ","
             << sample.phaseDeg << "\n";

        if (++count % 50 == 0)
        {
            file.flush();

            printf("Received %zu phase samples\n", count);
        }
    }
}


void logPowerMeasurements(int sock)
{
    std::ofstream file("power_log.csv");

    if (!file)
    {
        printf("Failed to open power_log.csv\n");
        return;
    }

    // Preserve fractional-second timestamp precision
    file << std::fixed << std::setprecision(9);

    file << "sample_index,receive_time_s,power\n";

    PowerBlock block;

    while (receivePower(sock, block))
    {
        for (size_t i = 0; i < block.samples.size(); ++i)
        {
            file << block.firstSampleindex + i << ","
                << std::fixed << std::setprecision(9)
                << block.receiveTime << ","
                << std::scientific << std::setprecision(12)
                << block.samples[i] << "\n";
        }

        // Ensure all samples in this packet reach the CSV.
        // Fine for our low-rate 100 Hz test.
        file.flush();
    }
}



// Open serial port for communication with pico
int openSerialPort(const char* port)
{

// Open the serial device
int fd = open(port, O_RDWR | O_NOCTTY);

if (fd < 0) {
    perror("Could not open serial port");
    return -1;
}

// Read current serial port configuration
termios tty{};

if (tcgetattr(fd, &tty) != 0) {
    perror("Could not read serial settings");
    close(fd);
    return -1;
}

// Configure raw byte communication
cfmakeraw(&tty);

// Set baud rate
cfsetispeed(&tty, B115200);
cfsetospeed(&tty, B115200);

// 8 data bits, no parity, 1 stop bit
tty.c_cflag &= ~CSIZE;
tty.c_cflag |= CS8;
tty.c_cflag &= ~(PARENB | CSTOPB);

// Disable hardware flow control
tty.c_cflag &= ~CRTSCTS;

// Enable receiver and ignore modem controkl lines
tty.c_cflag |= (CLOCAL | CREAD);

// Block until at least one byte is available
tty.c_cc[VMIN] = 1;
tty.c_cc[VTIME] = 0;

// Apply configuration
if (tcsetattr(fd, TCSANOW, &tty) !=0) {
    perror("Could not configure serial port");
    close(fd);
    return -1;
}


// Discard serial input buffered before acquisition starts.
if (tcflush(fd, TCIFLUSH) != 0)
{
    perror("Could not flush serial input");
    close(fd);
    return -1;
}

return fd;





}


// Create UDP socket listening on specified port
int createUdpSocket(uint16_t port)
{
    // Create an IPv4 UDP socket
    int sock = socket(AF_INET, SOCK_DGRAM, 0);

    if (sock < 0) {
        printf("Socket creation failed");
        return -1;
    }

    // Configure the address and port to listen on
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    address.sin_addr.s_addr = htonl(INADDR_ANY);

    // Bbind the socket to the specified address
    if (bind(sock, (sockaddr*)&address, sizeof(address)) < 0) {
        perror("Socket binding failed %d\n");
        close(sock);
        return -1;
    }

    return sock;

};

// Collect (phase,power) measurement pairs at every revolution

bool collectScanRevolution(
    const std::vector<TimedPower>& power,
    const std::vector<TimedPhase>& phase,
    ScanRevolution& revolution)
{
    revolution = {};

    if (power.empty() || phase.size() < 3)
        return false;

    // Unwrap the measured feed phase.
    std::vector<double> unwrapped;

    if (!unwrapPhase(phase, unwrapped))
        return false;

    const double startTime = phase.front().timeSec;
    const double targetPhase = unwrapped.front() + TWO_PI;

    double endTime = 0.0;
    bool complete = false;

    // Find the instant at which one full revolution is completed.
    for (size_t i = 1; i < phase.size(); ++i)
    {
        const double dt =
            phase[i].timeSec - phase[i - 1].timeSec;

        const double dphi =
            unwrapped[i] - unwrapped[i - 1];


        // Permit small negative phase fluctuations caused by measurement noise or encoder quantization.
        constexpr double PHASE_TOLERANCE = PI / 180.0; // 1 degree

        if (dt <= 0.0 ||
            dt > 0.06 ||
            dphi < -PHASE_TOLERANCE)
            return false;


        if (unwrapped[i] >= targetPhase)
        {
            if (dphi <= 0.0)
                return false;

            // Interpolate the exact revolution completion time.
            const double a =
                (targetPhase - unwrapped[i - 1]) / dphi;

            endTime = phase[i - 1].timeSec +
                a * dt;

            complete = true;
            break;
        }
    }

    if (!complete)
        return false;

    // Synchronize individual power samples with feed phase.
    std::vector<ScanSample> synchronized;

    // A completed revolution may have missing power samples.
    // Let acceptableRevolution() reject it, so it can be discarded.
    synchronizeMeasurements(power, phase, synchronized);

    revolution.startTimeSec = startTime;
    revolution.endTimeSec = endTime;

    // Keep only measurements belonging to this revolution.
    for (const auto& sample : synchronized)
    {
        if (sample.time >= startTime &&
            sample.time < endTime)
        {
            revolution.samples.push_back(sample);
        }
    }

    // Basic numerical check, not yet final data-quality validation.
    return true;
}



// Receive UDP datagrams from SDR and store the power alongside a timestamp
bool receivePower(int sock, PowerBlock& block)
{

    static_assert(sizeof(float) == 4, "Float32 required");

    // Track number of samples received
    static uint64_t sampleCount = 0;

    // Measurement buffer
    std::array<uint8_t, 4096> buffer{};

    // Wait for a UDP datagram
    ssize_t bytesReceived = recvfrom(
        sock,
        buffer.data(),
        buffer.size(),
        0,
        nullptr,
        nullptr
    );

    if (bytesReceived < 0) {
        printf("UDP receive failed");
        return false;
    }

    // Record time of receiving packet
    auto now = std::chrono::steady_clock::now();

    // Convert to seconds & save
    block.receiveTime = std::chrono::duration<double>(now.time_since_epoch()).count();

    // Check if every UDP packet contains a whole number of Float32 measurements
    if (bytesReceived == 0 || bytesReceived % sizeof(float) != 0)
{
    printf("Invalid UDP packet size: %zd bytes\n", bytesReceived);
    return false;
}

    // Determine how many samples were received... UDP always sends an entire packet at a time
    size_t N = bytesReceived / sizeof(float); // e.g 40 byte packet received -> 40/4 = 10 power samples

    // Allocate memory for N samples
    block.samples.resize(N);

    // Copy the binary Float32 measurements
    std::memcpy(
        block.samples.data(),
        buffer.data(),
        bytesReceived
    );

    // Store first received sample index
    block.firstSampleindex = sampleCount;

    // Advance sample counter
    sampleCount += N;

    return true;


}


bool estimatePointingOffset(
    const ScanRevolution& revolution,
    double C,
    ConscanOffset& result)
{
    result = {};

    const auto& samples = revolution.samples;
    const size_t N = samples.size();

    if (N < 30 || !std::isfinite(C) || C <= 0.0)
        return false;

    // Equation (4.80): Estimate mean power over the revolution.
    double p_m = 0.0;

    for (const auto& sample : samples)
    {
        if (!std::isfinite(sample.power) ||
            !std::isfinite(sample.phaseRad))
            return false;

        p_m += sample.power;
    }

    p_m /= static_cast<double>(N);

    // Equations (4.90) and (4.91).
    double sum_a = 0.0;
    double sum_e = 0.0;

    for (const auto& sample : samples)
    {
        // Equation (4.83)
        const double z_k = sample.power - p_m;

        // Measured feed phase replaces omega*t_k.
        const double phi_k = sample.phaseRad;

        sum_a += z_k * std::cos(phi_k);
        sum_e += z_k * std::sin(phi_k);
    }

    // Estimated satellite offset from scan center.
    result.p_m = p_m;

    result.s_a =
        2.0 * sum_a / (static_cast<double>(N) * C);

    result.s_e =
        2.0 * sum_e / (static_cast<double>(N) * C);



    return true;
}




static bool acceptableRevolution(const ScanRevolution& rev)
{
    const double duration =
        rev.endTimeSec - rev.startTimeSec;

    // Reject implausible or incomplete revolutions.
    if (duration < 1.0 || duration > 60.0 ||
        rev.samples.size() < 0.8 * 100.0 * duration)
    {
        printf(
            "CONSCAN REJECT | duration=%.3f s | "
            "N=%zu | required N>=%.0f\n",
            duration,
            rev.samples.size(),
            0.8 * 100.0 * duration
        );

        return false;
    }

    constexpr double TWO_PI_SCAN = 6.283185307179586;

    // Verify that measurements cover all eight phase sectors.
    std::array<bool, 8> bins{};

    double previous = -1.0;

    for (const auto& s : rev.samples)
    {
        if (!std::isfinite(s.time) ||
            !std::isfinite(s.power) ||
            !std::isfinite(s.phaseRad) ||
            (previous >= 0.0 &&
            (s.time <= previous ||
            s.time - previous > 0.15)))
        {
            printf(
                "CONSCAN REJECT | Invalid sample/timestamp | "
                "t=%.6f | gap=%.6f s\n",
                s.time,
                previous >= 0.0 ? s.time - previous : 0.0
            );

            return false;
        }

        size_t bin = static_cast<size_t>(
            8.0 * s.phaseRad / TWO_PI_SCAN);

        bins[std::min(bin, size_t{7})] = true;
        previous = s.time;
    }

bool complete = std::all_of(
    bins.begin(), bins.end(),
    [](bool b) { return b; }
);

        if (!complete)
        {
            printf("CONSCAN REJECT | Missing phase sectors: ");

            for (size_t i = 0; i < bins.size(); ++i)
                if (!bins[i])
                    printf("%zu ", i);

            printf("\n");
        }

        return complete;
}



void runConscan(
    int sock,
    int phaseFd,
    double C,
    std::atomic_bool& running,
    std::atomic_bool& processingEnabled,
    bool logSamples,
    ScanOffsetHandler onScanOffset)
{
    constexpr double powerRateHz = 100.0;
    constexpr double maxHistorySec = 30.0;

    if (!(C > 0.0) || !std::isfinite(C))
    {
        printf("Invalid conical-scan scaling factor C\n");
        return;
    }

    // Optional conical scan measurement logging
    std::ofstream csv;

    std::future<void> pendingWrite;

    unsigned long long turn = 0;

    double t0 = 0.0;

    if (logSamples)
    {
        // Generate unique filename for each test
        const auto id =
            std::chrono::system_clock::now()
            .time_since_epoch().count();

        csv.open("conscan_" + std::to_string(id) + ".csv");

        // CSV column headers
        csv << "time_s,turn,phase_deg,power_linear,"
            "mean_linear,z_k\n"
            << std::setprecision(12);

        if (!csv)
        {
            std::perror("Cannot create conical scan CSV");
            logSamples = false;
        }
    }

    std::vector<TimedPower> power;
    std::vector<TimedPhase> phase;

    std::mutex phaseMutex;


    // 1. Continuously receive ESP32 phase measurements.
    std::atomic_bool scanActive{false};
    std::thread phaseThread([&]()
    {
        PhaseReceiver receiver;
        PhaseSample sample;

        bool firstPhase = true;

        uint64_t deviceStart = 0;
        uint64_t lastDeviceTime = 0;
        double hostStart = 0.0;

        // Phase measurement polling period (50 Hz)
        const auto pollingPeriod = std::chrono::milliseconds(20);

        // Scheduled time of the next phase request
        auto nextPoll = std::chrono::steady_clock::now();

        while (running.load())
        {

            // Start feed rotation if requested
            if (processingEnabled.load() && !scanActive.load())
            {
                if (!sendScanCommand(phaseFd, true) || 
                    !receiveAcknowledgement(phaseFd, receiver, "OK,STARTED"))
                {
                    printf("Failed to start feed rotation\n");
                    sendScanCommand(phaseFd, false);
                    break;
                }

                scanActive.store(true);
                // Start polling immediately when scanning is activated
                nextPoll = std::chrono::steady_clock::now();

                printf("Feed Rotation Started\n");

            }

            // Stop feed rotation if requested
            else if (!processingEnabled.load() && scanActive.load())
            {
                if (!sendScanCommand(phaseFd, false) || 
                    !receiveAcknowledgement(phaseFd, receiver, "OK,STOPPED"))
                {
                    printf("Failed to confirm feed rotation stop\n");
                    break;
                }

                scanActive.store(false);

                // Reset Time Synchronization for the next scan
                firstPhase = true;

                // Clear Previous phase measurements
                {
                    std::lock_guard<std::mutex> lock(phaseMutex);
                    phase.clear();
                }

                printf("Feed Rotation Stopped\n");
            }


                // Wait while scanning is inactive
                if (!scanActive.load())
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    continue;
                }

                // Wait until the next scheduled phase request
                std::this_thread::sleep_until(nextPoll);

                // Schedule the following phase request
                nextPoll += pollingPeriod;

                // Prevent accumulated delays from causing bursts of requests
                if (nextPoll < std::chrono::steady_clock::now())
                {
                    nextPoll = std::chrono::steady_clock::now() + pollingPeriod;
                }

                // Check whether scanning was disabled while waiting
                if (!processingEnabled.load() || !running.load())
                    continue;

                // TODO: Send GET_PHASE request
                if (!requestPhase(phaseFd)) {
                    printf("Failed to request feed phase\n");
                    break;
                }

                if (!receivePhase(phaseFd, receiver, sample, &running, 100))
                {
                    printf("Failed to receive feed phase\n");
                    break;
                }

                // Establish approximate ESP32-to-host timebase.
                // Reinitialize if the ESP32 timestamp resets.
                if (firstPhase ||
                    sample.picoTimeUs < lastDeviceTime)
                {
                deviceStart = sample.picoTimeUs;
                hostStart = sample.receiveTime;

                if (!firstPhase)
                {
                    std::lock_guard<std::mutex> lock(phaseMutex);
                    phase.clear();
                }

                firstPhase = false;
            }

            lastDeviceTime = sample.picoTimeUs;

            double t = hostStart +
                (static_cast<double>(sample.picoTimeUs) -
                 static_cast<double>(deviceStart)) / 1e6;

            // Store phase measurement.
            std::lock_guard<std::mutex> lock(phaseMutex);

            if (phase.empty() || t > phase.back().timeSec)
                phase.push_back({t, sample.phaseDeg});
        }

        // A disconnected serial stream stops the acquisition.
        running.store(false);
    });

    // 2. Continuously receive GNU Radio power measurements.
    PowerBlock block;

    bool firstPower = true;
    double powerStartTime = 0.0;
    uint64_t powerStartIndex = 0;

    printf("Conical scan acquisition started\n");

    while (running.load())
    {
        // Wait for UDP data, but periodically check shutdown.
        pollfd pfd{sock, POLLIN, 0};
        int ready = poll(&pfd, 1, 200);

        if (ready < 0)
        {
            if (errno == EINTR)
                continue;

            perror("UDP poll failed");
            break;
        }

        if (ready > 0 &&
            (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)))
            break;

        if (ready > 0 && (pfd.revents & POLLIN))
        {
            if (receivePower(sock, block))
            {
                // Approximate acquisition time of first sample.
                if (firstPower)
                {
                    powerStartTime = block.receiveTime -
                        (block.samples.size() - 1) / powerRateHz - powerDelaySec;

                    powerStartIndex = block.firstSampleindex;
                    firstPower = false;
                }

                // Reconstruct individual power timestamps.
                for (size_t i = 0; i < block.samples.size(); ++i)
                {
                    double t = powerStartTime +
                        (block.firstSampleindex + i -
                         powerStartIndex) / powerRateHz;

                    power.push_back({t, block.samples[i]});
                }
            }
        }


        // Continue receiving measurements even while scanning is inactive,
        // but discard them so the next scan starts with fresh data.
        if (!processingEnabled.load())
        {
            power.clear();

            {
                std::lock_guard<std::mutex> lock(phaseMutex);
                phase.clear();
            }

            continue;
        }



        // 3. Process all available complete revolutions.
        while (running.load())
        {
            std::vector<TimedPhase> phaseSnapshot;

            {
                std::lock_guard<std::mutex> lock(phaseMutex);
                phaseSnapshot = phase;
            }

            ScanRevolution revolution{};


        if (!collectScanRevolution(
                power, phaseSnapshot, revolution))
        {
            // If more than two full scan periods have accumulated
            // without completing a revolution, discard old data.
            // This prevents one bad phase sample from blocking processing until the 30-second history expires.
            if (phaseSnapshot.size() >= 3 &&
                phaseSnapshot.back().timeSec -
                phaseSnapshot.front().timeSec > 15.0) // RPM specific
            {
                const double cutoff =
                    phaseSnapshot.back().timeSec - 7.5; // RPM specific

                {
                    std::lock_guard<std::mutex> lock(phaseMutex);

                    auto keep = std::lower_bound(
                        phase.begin(), phase.end(), cutoff,
                        [](const TimedPhase& s, double t)
                        {
                            return s.timeSec < t;
                        });

                    phase.erase(phase.begin(), keep);
                }

                auto keepPower = std::lower_bound(
                    power.begin(), power.end(), cutoff,
                    [](const TimedPower& s, double t)
                    {
                        return s.timeSec < t;
                    });

                power.erase(power.begin(), keepPower);

                printf("CONSCAN | Resetting incomplete revolution\n");
            }

            break;
        }


            // Do not process the revolution until the SDR power stream has reached its ending timestamp.
            if (power.empty() ||
                power.back().timeSec < revolution.endTimeSec)
                break;

            ConscanOffset offset{};

            // Validate and estimate using report equations.
            if (acceptableRevolution(revolution) &&
                estimatePointingOffset(revolution, C, offset))
            {
                printf(
                    "CONSCAN | duration=%.3f s | N=%zu | "
                    "p_m=%.12e W (%.2f dBm) | s_a=%+.5f | s_e=%+.5f\n",
                    revolution.endTimeSec - revolution.startTimeSec,
                    revolution.samples.size(),
                    offset.p_m,
                    offset.p_m > 0.0 ? 10.0 * std::log10(offset.p_m) + 30.0 : -INFINITY,
                    offset.s_a,
                    offset.s_e
                );




            // Construct the observed satellite direction:
            // actual antenna position + CONSCAN offsets.
            // Pass the calculated offsets to the selected tracking mode
            if (onScanOffset)
            {
                onScanOffset(revolution, offset);
            }

        // Log synchronized power and phase measurements
        if (logSamples)
        {
            // Establish time reference at first measurement
            if (++turn == 1)
            {
                t0 = revolution.samples.front().time;
            }

            // Only start writing if the previous write has finished
            if (!pendingWrite.valid() ||
                pendingWrite.wait_for(std::chrono::seconds(0)) ==
                    std::future_status::ready)
            {
                try
                {
                    // Write a copy of the measurements asynchronously
                    pendingWrite = std::async(
                        std::launch::async,

                        [&csv, turn, t0,
                        mean = offset.p_m,
                        samples = revolution.samples]()
                        {
                            for (const auto& s : samples)
                            {
                                csv << s.time - t0 << ','
                                    << turn << ','
                                    << s.phaseRad * 180.0 / PI << ','
                                    << s.power << ','
                                    << mean << ','
                                    << s.power - mean << '\n';
                            }

                            // Save completed revolution to disk
                            csv.flush();
                        }
                    );
                }
                catch (...)
                {
                    // Disable logging if the writer cannot start
                    logSamples = false;
                }
            }
        }

            }


            // 4. Remove processed measurements.
            auto powerEnd = std::lower_bound(
                power.begin(),
                power.end(),
                revolution.endTimeSec,
                [](const TimedPower& p, double t)
                {
                    return p.timeSec < t;
                });

            power.erase(power.begin(), powerEnd);

            // Retain one phase sample preceding the boundary
            // for interpolation into the next revolution.
            {
                std::lock_guard<std::mutex> lock(phaseMutex);

                auto phaseEnd = std::lower_bound(
                    phase.begin(),
                    phase.end(),
                    revolution.endTimeSec,
                    [](const TimedPhase& p, double t)
                    {
                        return p.timeSec < t;
                    });

                if (phaseEnd != phase.begin())
                    phase.erase(
                        phase.begin(),
                        std::prev(phaseEnd));
            }
        }


        // 5. Bound memory usage if a revolution is incomplete.
        auto now = std::chrono::steady_clock::now();

        double cutoff =
            std::chrono::duration<double>(
                now.time_since_epoch()).count()
            - maxHistorySec;

        auto oldPowerEnd = std::lower_bound(
            power.begin(),
            power.end(),
            cutoff,
            [](const TimedPower& p, double t)
            {
                return p.timeSec < t;
            });

        power.erase(power.begin(), oldPowerEnd);

        {
            std::lock_guard<std::mutex> lock(phaseMutex);

            auto firstKeep = std::lower_bound(
                phase.begin(),
                phase.end(),
                cutoff,
                [](const TimedPhase& p, double t)
                {
                    return p.timeSec < t;
                });

            if (firstKeep != phase.begin())
                phase.erase(
                    phase.begin(),
                    std::prev(firstKeep));
        }
    }

    // 6. Stop and join the phase acquisition thread.
    running.store(false);
    phaseThread.join();

    printf("Conical scan acquisition stopped\n");
}








