#include "host_state.hpp"
#include "tle_updater.hpp"
#include <cstdio>
#include <cmath>
#include <chrono>
#include <thread>
#include <unistd.h>
#include <cerrno>
#include <string>
#include <fstream>
#include <functional>
#include <mutex>
#include <poll.h>
#include <iostream>
#include <termios.h>           // tcflush, TCIFLUSH
#include <condition_variable>  // std::condition_variable
#include <future>

#include <algorithm>
#include <cstdlib>
#include <sys/socket.h>

#include "dc_runtime.hpp"
#include "conscan.hpp"


// Shared pointing state between threads
PointingState pointing;
std::mutex pointingMutex;

std::condition_variable pointingCV;
uint64_t pointingGeneration = 0;



// transmit a complete message to the Pico over USB
bool writeSerial(int fd, const char* data, size_t length)
{
    size_t sent = 0;

    while (sent < length)
    {
        ssize_t n = write(fd, data + sent, length - sent);

        if (n < 0 && errno == EINTR)
            continue;

        if (n <= 0)
        {
            perror("Serial write failed");
            return false;
        }

        sent += static_cast<size_t>(n);
    }

    return true;
}

static bool readPicoPosition(
    int fd,
    double& azDeg,
    double& mechanicalElDeg,
    unsigned long long& sampleUs)
{
    using namespace std::chrono;

    const auto deadline = steady_clock::now() + milliseconds(300);
    std::string line;

    for (;;)
    {
        const auto remaining =
            ceil<milliseconds>(deadline - steady_clock::now()).count();

        if (remaining <= 0)
            return false;

        pollfd input{fd, POLLIN, 0};
        const int ready = poll(&input, 1, static_cast<int>(remaining));

        if (ready < 0 && errno == EINTR)
            continue;
        if (ready <= 0 || !(input.revents & POLLIN))
            return false;

        char chunk[128];
        const ssize_t count = read(fd, chunk, sizeof(chunk));

        if (count < 0 && errno == EINTR)
            continue;
        if (count <= 0)
            return false;

        for (ssize_t i = 0; i < count; ++i)
        {
            const char c = chunk[i];
            if (c == '\r')
                continue;

            if (c != '\n')
            {
                if (line.size() >= 160)
                    return false;
                line.push_back(c);
                continue;
            }

            if (line.rfind("ERR,", 0) == 0)
                return false;

            if (line.rfind("POS,", 0) == 0)
            {
                char extra;
                return std::sscanf(line.c_str(), "POS,%llu,%lf,%lf%c",
                                   &sampleUs, &azDeg, &mechanicalElDeg,
                                   &extra) == 3 &&
                       sampleUs != 0 &&
                       std::isfinite(azDeg) &&
                       std::isfinite(mechanicalElDeg);
            }

            line.clear();
        }
    }
}

// Send a position request to the Pico
static bool sendPositionRequest(int fd)
{
    constexpr char request[] = "GET_POS\n";

    return tcflush(fd, TCIFLUSH) == 0 &&
           writeSerial(fd, request, sizeof(request) - 1);
}


// Existing position request functionality for
// scan, combined and step tracking
static bool requestPicoPosition(
    int fd,
    double& azDeg,
    double& mechanicalElDeg)
{
    unsigned long long sampleUs = 0;

    return sendPositionRequest(fd) &&
           readPicoPosition(
               fd, azDeg, mechanicalElDeg, sampleUs
           );
}


// Implemented in sgp4_tracking.cpp
bool predictForLog(double unixSec, double& az, double& el);


// Log predicted and measured antenna positions
static void logTrack(int fd, int norad, std::mutex& picoIo)
{
    using namespace std::chrono;

    const auto start = steady_clock::now();

    // Generate a unique CSV filename for each test
    const auto epoch = duration_cast<seconds>(
        system_clock::now().time_since_epoch()
    );

    const auto name =
        "track_" + std::to_string(norad) + "_" +
        std::to_string(epoch.count()) + "_" +
        std::to_string(getpid()) + ".csv";

    std::ofstream csv(name);

    // CSV column headers
    csv << "elapsed_s,unix_s,pico_us,"
           "predicted_az_deg,predicted_el_deg,"
           "actual_az_deg,actual_el_deg,"
           "az_error_deg,el_error_deg,rtt_ms"
        << std::endl;

    if (!csv)
    {
        std::perror("Cannot create tracking CSV");
        return;
    }

    std::printf("Tracking CSV: %s\n", name.c_str());

    csv << std::fixed;
    csv.precision(6);

    unsigned long long lastUs = 0;

    bool missed = false;
    double offset = 0.0;

    auto next = start;

    while (true)
    {
        // Request encoder measurements at 20 Hz
        std::this_thread::sleep_until(next);

        next = std::max(
            next + milliseconds(50),
            steady_clock::now()
        );

        // Wait until a valid SGP4 prediction exists
        {
            std::lock_guard<std::mutex> state(pointingMutex);

            if (!pointing.predictionValid)
                continue;
        }

        // Prevent simultaneous serial transmissions
        std::unique_lock<std::mutex> writer(picoIo);

        // Record request transmission time
        const double tx = duration<double>(
            steady_clock::now() - start
        ).count();

        if (!sendPositionRequest(fd))
        {
            std::perror("GET_POS write failed");
            break;
        }

        // Allow motor commands while awaiting response
        writer.unlock();

        unsigned long long us = 0;

        double az;
        double mechanicalEl;

        const bool ok = readPicoPosition(
            fd, az, mechanicalEl, us
        );

        // Record response reception time
        const double rx = duration<double>(
            steady_clock::now() - start
        ).count();

        const double now = duration<double>(
            system_clock::now().time_since_epoch()
        ).count();

        // Reject missing, repeated or excessively delayed measurements
        if (!ok || us <= lastUs || rx - tx > 0.050)
        {
            std::fprintf(
                stderr,
                "LOG: Missing, stale or slow POS (%.1f ms)\n",
                (rx - tx) * 1000.0
            );

            if (ok && us < lastUs)
                lastUs = 0;

            next = steady_clock::now()
                 + milliseconds(missed ? 1000 : 50);

            missed = true;

            continue;
        }

        missed = false;

        // Convert Pico timestamp to seconds
        const double picoSec = us * 1e-6;

        // Establish initial Pico-to-host clock offset
        if (!lastUs)
            offset = (tx + rx) / 2.0 - picoSec;

        // Keep the estimated measurement time within
        // the request and response interval
        offset = std::clamp(
            offset,
            tx - picoSec,
            rx - picoSec
        );

        lastUs = us;

        // Estimated encoder measurement time
        const double t = picoSec + offset;

        // Convert measurement time to UTC Unix time
        const double utc = now - (rx - t);

        // Calculate satellite position at measurement time
        double predictedAz;
        double predictedEl;

        if (!predictForLog(utc, predictedAz, predictedEl))
            continue;

        // Convert mechanical elevation to sky elevation
        const double el = 90.0 + mechanicalEl;

        // Normalize azimuth
        az = std::fmod(az, 360.0);

        if (az < 0.0)
            az += 360.0;

        // Store synchronized measurements and tracking errors
        csv << t << ','
            << utc << ','
            << us << ','
            << predictedAz << ','
            << predictedEl << ','
            << az << ','
            << el << ','
            << std::remainder(az - predictedAz, 360.0) << ','
            << el - predictedEl << ','
            << (rx - tx) * 1000.0
            << std::endl;

        if (!csv)
        {
            std::fprintf(stderr, "LOG: CSV write failed\n");
            break;
        }
    }
}


// Send a start or stop command to the ESP32 feed controller
bool sendScanCommand(int fd, bool enable)
{
    if (fd < 0)
        return false;

    std::string command;

    if (enable)
        command = "SCAN_START\n";
    else
        command = "SCAN_STOP\n";

    return writeSerial(fd, command.c_str(), command.size());
}


bool requestPhase(int fd)
{
    constexpr char command[] = "GET_PHASE\n";

    return writeSerial(fd, command, sizeof(command) - 1);
}



// Send final AZ/EL motor targets to Pico
bool sendTargetsToPico(int fd, double az, double el)
{
    if (!std::isfinite(az) || !std::isfinite(el))
        return false;

    char command[80];

        // Convert conventional elevation to antenna mechanical elevation.
        // SGP4: 0° = horizon, 90° = zenith
        // Antenna: 0° = zenith, 90° = horizon
        double mechanicalEl = -(90.0 - el);

        int length = std::snprintf(
            command,
            sizeof(command),
            "AZ%.2f\nEL%.2f\n",
            az,
            mechanicalEl
        );

    if (length < 0 ||
        static_cast<size_t>(length) >= sizeof(command))
        return false;

    return writeSerial(fd, command, static_cast<size_t>(length));
}



// DEBUG
/* int main()
{
    // Reads tle.txt, initializes SGP4, and continuously
    // prints predicted AZ/EL and range every 500 ms.
    runSgp4();

    return 0;
} */


double currentJulianDate();

// Receive timestamped antenna angle from the Pico.
// Format: POS,<timestamp_us>,<az_enc>,<el_enc>
/* void receivePicoEncoders(int fd)
{
    FILE* input = fdopen(fd, "r");

    if (!input)
    {
        close(fd);
        return;
    }

    char line[128];

    bool first = true;
    unsigned long long firstPicoUs = 0;
    unsigned long long lastPicoUs = 0;
    double firstHostTime = 0.0;

    while (fgets(line, sizeof(line), input))
    {

        static int rawCount = 0;

        if (rawCount++ < 5)
            std::printf("PICO RAW: %s", line);

        unsigned long long picoUs;
        double azDeg, elDeg;

        if (std::sscanf(
                line, "POS,%llu,%lf,%lf",
                &picoUs, &azDeg, &elDeg) != 3)
            continue;

        static int parsedCount = 0;

        if (++parsedCount % 100 == 1)
        {
            std::printf(
                "PICO PARSED | AZ=%.3f | EL=%.3f\n",
                azDeg, elDeg
            );
        }

        if (!std::isfinite(azDeg) || !std::isfinite(elDeg))
            continue;


        double received =
            std::chrono::duration<double>(
                std::chrono::steady_clock::now()
                    .time_since_epoch()
            ).count();

        if (first || picoUs < lastPicoUs)
        {
            firstPicoUs = picoUs;
            firstHostTime = received;
            first = false;
        }

        lastPicoUs = picoUs;

        // Approximate measurement time in host coordinates.
        double t = firstHostTime +
            static_cast<double>(picoUs - firstPicoUs) / 1e6;

        dc::rememberEncoder(t, azDeg, 90.0 - elDeg);
    }

    fclose(input);
} */

static int runStep(int argc, char** argv)
{
    using namespace std::chrono_literals;

    auto fail = [](const char* msg)
    {
        std::puts(msg);
        return 1;
    };

    bool motors = false;
    bool log = false;

    // Read optional command-line arguments
    for (int i = 2; i < argc; ++i)
    {
        const std::string flag = argv[i];

        if (flag == "--motors")
            motors = true;
        else
            return fail("Usage: ground_host step [--motors]");
    }



    // Connect to GNU Radio and Pico
    const char* port = std::getenv("PICO_PORT");

    int sock = createUdpSocket(5005);

    if (sock < 0)
        return 1;

    int pico = openSerialPort(
        port ? port : "/dev/ttyACM0"
    );

    if (pico < 0)
        return 1;

    // Request encoder position, retry once if necessary
    auto position = [&](double& az, double& el)
    {
        return requestPicoPosition(pico, az, el) ||
               requestPicoPosition(pico, az, el);
    };

    // Obtain initial antenna position
    double center;
    double mechanicalEl;

    if (!position(center, mechanicalEl))
        return fail("GET_POS failed");

    // Maintain initial elevation throughout tracking
    double skyEl = 90.0 + mechanicalEl;

    // Convert linear power to dBm for display
    auto toDbm = [](double p)
    {
        return p > 0.0
            ? 10.0 * std::log10(p) + 30.0
            : -INFINITY;
    };

    // Move antenna if requested and measure received power
    auto measure = [&](double targetAz, double targetEl,
                   bool move, double& p)
    {
        if (move)
        {
            if (!motors || !sendTargetsToPico(pico, targetAz, targetEl))
            {
                return false;
            }

            // Allow antenna to settle
            std::this_thread::sleep_for(2000ms);
        }

        // Verify actual antenna position
        double az, el;

        if (!position(az, el))
            return false;

        if (motors &&
            (std::abs(az - targetAz) > 0.20 ||
            std::abs((90.0 + el) - targetEl) > 0.20))
        {
            return false;
        }

        // Discard UDP packets received during movement
        char drop;

        while (recv(sock, &drop, 1, MSG_DONTWAIT) >= 0)
        {
        }

        if (errno != EAGAIN && errno != EWOULDBLOCK)
            return false;

        // Calculate 15 separate packet averages
        constexpr int packetCount = 15;
        double means[packetCount]{};

        // Skip the first packet after settling
        for (int i = -1; i < packetCount; ++i)
        {
            pollfd fd{sock, POLLIN, 0};

            PowerBlock b;

            if (poll(&fd, 1, 1200) <= 0 ||
                !(fd.revents & POLLIN) ||
                !receivePower(sock, b) ||
                b.samples.size() != 10)
            {
                return false;
            }

            if (i < 0)
                continue;

            for (float v : b.samples)
            {
                if (!std::isfinite(v) || v < 0)
                    return false;

                means[i] += v / 10.0;

                if (log)
                {
                    std::printf(
                        "RX,%.6f,%.3f,%.8e\n",
                        b.receiveTime, az, v
                    );
                }
            }
        }

        // Select median packet average to reduce sensitivity to short interference bursts
        std::sort(means, means + packetCount);
        p = means[packetCount / 2];

        std::printf(
            "STEP | AZ=%.3f EL_sky=%.3f P=%.8e | %.2f dBm\n",
            az, 90.0 + el, p, toDbm(p)
        );

        std::fflush(stdout);

        // Stop tracking if signal disappears
        return true;
    };


    // Initial search direction and step size
     double p;

    // Start by searching in elevation
    bool searchAz = false;

    // Measure initial received power
    do
    {
        if (!measure(center, skyEl, false, p))
            return fail("STEP | Measurement failed");

    } while (!motors);

    // Continuous step tracking
    for (;;)
    {
        // Select active axis and step size
        const double da = searchAz ? 1.0 : 0.0;
        const double de = searchAz ? 0.0 : 1.0;

        // Require 10% improvement relative to starting power
        const double threshold = 1.10 * p;

        double plus, minus;

        // Measure one degree in the positive direction
        if (!measure(center + da, skyEl + de, true, plus))
            return fail("STEP | Measurement failed");

        // Measure one degree in the negative direction
        // relative to the original starting position
        if (!measure(center - da, skyEl - de, true, minus))
            return fail("STEP | Measurement failed");

        // Determine which position provides the highest power
        int dir = 0;

        if (plus > threshold && plus > minus)
        {
            dir = 1;
        }
        else if (minus > threshold && minus > plus)
        {
            dir = -1;
        }

        // Update accepted antenna position
        center += dir * da;
        skyEl  += dir * de;

        // Already at the negative measurement position
        if (dir == -1)
        {
            p = minus;
        }
        else
        {
            // Return to starting position or positive position
            // Obtain reference power for the next axis
            if (!measure(center, skyEl, true, p))
                return fail("STEP | Return failed");
        }

        // Print accepted antenna position
        std::printf(
            "KEEP | AZ=%.3f EL_mech=%.3f P=%.8e | %.2f dBm\n",
            center, skyEl - 90.0, p, toDbm(p)
        );

        // Alternate between elevation and azimuth
        searchAz = !searchAz;
    }
}

int main(int argc, char* argv[])
{
    // --------------------------------------------------------
    // 1. Select ground-station operating mode.
    // --------------------------------------------------------

    const auto usage = [&]()
    {
        std::printf(
            "Usage:\n"
            "  %s track <NORAD_ID> [--motors] [--log]\n"
            "  %s scan <ESP32_PORT> [--motors] [--log]\n"
            "  %s combined <NORAD_ID> <ESP32_PORT> [--motors] [--log]\n"
            "  %s step [--motors]\n",
            argv[0], argv[0], argv[0], argv[0]
        );
    };

    if (argc < 2)
    {
        usage();
        return 1;
    }

    const std::string mode = argv[1];

    // Analyse recorded motor logs for settling time
    if (mode == "settle")
    {
        if (argc != 4) return 1;

        const std::string axis = argv[2];
        const double ppd = std::atof(argv[3]);

        if ((axis != "AZ" && axis != "EL") ||
            !(ppd > 0) || !std::isfinite(ppd))
            return 1;

        std::string line;

        double t, az, el, azRef, elRef;
        double last = -1;
        double start = -1;
        double target = 0;
        double entry = -1;

        bool gap = false;

        // Print result for the completed movement
        auto report = [&]
        {
            if (start < 0) return;

            std::printf("Target %.3f deg | observed %.2f s | ",
                        target / ppd, (last - start) / 1e6);

            if (gap)
                std::puts("Check sample gap");
            else if (entry < 0)
                std::puts("Unsettled");
            else
                std::printf("Settling %.3f s\n",
                            (entry - start) / 1e6);
        };

        // Read existing Pico motor log
        while (std::getline(std::cin, line))
        {
            if (std::sscanf(line.c_str(),
                            "%lf;%lf;%lf;%lf;%lf",
                            &t, &az, &el, &azRef, &elRef) != 5)
                continue;

            double ref = axis == "AZ" ? azRef : elRef;
            double pos = axis == "AZ" ? az : el;

            // Detect a new commanded position
            if (last >= 0 && ref != target)
            {
                report();

                start = t;
                entry = -1;
                gap = false;
            }

            // Detect missing samples at nominal 50 Hz
            if (last >= 0 && (t <= last || t - last > 35000))
                gap = true;

            target = ref;
            last = t;

            // Reset settling timestamp if outside tolerance
            if (std::abs(target - pos) > 0.32 * ppd)
                entry = -1;

            // Record entry into tolerance
            else if (entry < 0)
                entry = t;
        }

        report();

        if (start < 0)
            std::puts("No target change found. Log before moving.");

        return start < 0 ? 1 : 0;
    }


    // Received power based step tracking
    if (mode == "step")
    {
        return runStep(argc, argv);
    }

    const bool tracking =
        mode == "track" || mode == "combined";

    const bool scanning =
        mode == "scan" || mode == "combined";

    if (!tracking && !scanning)
    {
        usage();
        return 1;
    }

    const int requiredArgs =
        mode == "combined" ? 4 : 3;

    if (argc < requiredArgs)
    {
        usage();
        return 1;
    }

    bool enableMotorCommands = false;
    bool logSamples = false;
    bool trackLog = false;

    for (int i = requiredArgs; i < argc; ++i)
    {
        const std::string option = argv[i];

    if (option == "--motors")
        enableMotorCommands = true;

    else if (option == "--log")
    {
        trackLog = (mode == "track");
        logSamples = scanning;
    }

    else
    {
        usage();
        return 1;
}
    }

    // --------------------------------------------------------
    // 2. Read NORAD ID only when tracking is enabled.
    // --------------------------------------------------------

    int noradId = 0;

    if (tracking)
    {
        const std::string id = argv[2];

        if (id.empty() ||
            id.size() > 9 ||
            id.find_first_not_of("0123456789") != std::string::npos)
        {
            std::printf("Invalid NORAD ID\n");
            return 1;
        }

        noradId = std::stoi(id);

        if (noradId <= 0)
            return 1;

        std::printf("Selected NORAD ID: %d\n", noradId);
    }

    // --------------------------------------------------------
    // 3. Open only the hardware required by this mode.
    // --------------------------------------------------------

    int powerSock = -1;
    int phaseFd = -1;
    int picoFd = -1;

    if (scanning)
    {
        // GNU Radio power stream.
        powerSock = createUdpSocket(5005);

        if (powerSock < 0)
            return 1;

        // ESP32 phase stream, separate from the Pico.
        const char* phasePort =
            tracking ? argv[3] : argv[2];

        phaseFd = openSerialPort(phasePort);

        if (phaseFd < 0)
        {
            close(powerSock);
            return 1;
        }
    }

    // Pico Access
    if (scanning || enableMotorCommands || trackLog)
    {
        // Use a virtual Pico port for testing when specified.
        // Otherwise use the real Pico USB serial port.
        const char* picoPort = std::getenv("PICO_PORT");

        picoFd = openSerialPort(
            picoPort ? picoPort : "/dev/ttyACM0"
);

        if (picoFd < 0)
        {
            if (phaseFd >= 0) close(phaseFd);
            if (powerSock >= 0) close(powerSock);
            return 1;
        }
    }

    // TEST scaling factor only.
    // No physical antenna calibration has been performed.
    constexpr double hpbwDeg = 3.2;
    const double mu = 4.0 * std::log(2.0);
    const double p0 = 0.000001845;  // Reference power level (W)
    const double scanRadiusDeg = 0.25;  // Scan radius (degrees)


    const double C_scan =
        2.0 * p0 * mu * scanRadiusDeg / (hpbwDeg * hpbwDeg);

/*     const double C_scan =
        2.0 * p0 * mu * scanRadiusDeg / (hpbwDeg * hpbwDeg)
        * std::exp(-mu * scanRadiusDeg * scanRadiusDeg
                / (hpbwDeg * hpbwDeg)); */

    std::atomic_bool scanRunning{true};
    // Scan-only mode starts processing immediately.
    // Combined mode waits for an explicit scan command.
    std::atomic_bool scanEnabled{mode == "scan"};

    // --------------------------------------------------------
    // MODE A: CONSCAN ONLY
    // --------------------------------------------------------

        if (!tracking)
        {
            std::puts("Mode: CONSCAN only");

    bool motorsActive = enableMotorCommands;


    ScanOffsetHandler handleOffset =
        [&](const ScanRevolution& rev, const ConscanOffset& offset)
    {

        double az = 0.0;
        double mechanicalEl = 0.0;

        if (!requestPicoPosition(picoFd, az, mechanicalEl))
        {
            std::puts("SCAN: GET_POS failed; skipping correction");
            return;
        }

        // Work in sky elevation. The mirrored Pico axis is zero at zenith.
        const double skyEl = 90.0 + mechanicalEl;
        const double targetEl = skyEl + offset.s_e;

        // The Pico's AZ command handler uses signed mechanical setpoints.
        // Keep the correction near the measured position.
        const double targetAz = az + offset.s_a;

        std::printf(
            "SCAN | measured AZ=%.3f EL_sky=%.3f | "
            "offset AZ=%+.3f EL=%+.3f | target AZ=%.3f EL_sky=%.3f\n",
            az, skyEl, offset.s_a, offset.s_e, targetAz, targetEl);

        if (!motorsActive)
            return;

        if (!std::isfinite(targetAz) || !std::isfinite(targetEl) ||
            targetEl < 10.0 || targetEl > 90.0)
        {
            std::puts("SCAN: target outside elevation range or invalid");
            return;
        }

        // Apply existing AZ travel limits here as well, if they are enforced in the host.
        if (!sendTargetsToPico(picoFd, targetAz, targetEl))
        {
            std::puts("SCAN: Pico write failed; motor output disabled");
            motorsActive = false;
            return;
        }

    };

    runConscan(powerSock, phaseFd, C_scan, scanRunning, scanEnabled,
            logSamples, handleOffset);

    close(picoFd);
    close(phaseFd);
    close(powerSock);
    return 0;
        }

    // --------------------------------------------------------
    // MODE B/C: TRACKING, optionally with CONSCAN
    // --------------------------------------------------------


    std::mutex picoIo;
    std::thread scanThread;

    if (scanning)
    {
        std::printf("Mode: Combined tracking and conscan\n");

        // Called after each valid feed revolution
        ScanOffsetHandler onCombined =
            [&](const ScanRevolution&,
                const ConscanOffset& offset)
        {
            double az;
            double mechanicalEl;

            std::lock_guard<std::mutex> lock(picoIo);

            if (!scanEnabled || !scanRunning)
                return;

            // Request current antenna position
            if (!requestPicoPosition(picoFd, az, mechanicalEl))
            {
                std::puts("RF: GET_POS failed, skipping this scan");
                return;
            }

            // Current observation time
            const double jd = currentJulianDate();

            if (!scanEnabled || !scanRunning)
                return;

            // Add CONSCAN offsets to measured antenna position
            const double observedAz = az + offset.s_a;

            const double observedEl =
                90.0 + mechanicalEl + offset.s_e;

            // Store observation for RF tracking and DC
            if (dc::publishObservation(
                    {jd, observedAz, observedEl}))
            {
                std::printf(
                    "RF | POS %.3f %.3f | observed %.3f %.3f\n",
                    az, 90.0 + mechanicalEl,
                    observedAz, observedEl);
            }
            else
            {
                std::puts("RF: invalid observation");
            }
        };

        scanThread = std::thread(
            runConscan,
            powerSock,
            phaseFd,
            C_scan,
            std::ref(scanRunning),
            std::ref(scanEnabled),
            logSamples,
            onCombined
        );
    }
    else
    {
        std::printf("Mode: TLE tracking only\n");
    }

    // Start the existing TLE updater and SGP4 propagator.
    std::thread tleThread(runTleUpdater, noradId);
    std::thread sgp4Thread(runSgp4, noradId);
    // Optional TLE tracking logger
    std::thread logThread;

    if (trackLog)
    {
        logThread = std::thread(
            logTrack,
            picoFd,
            noradId,
            std::ref(picoIo)
        );
    }


    bool motorsActive = enableMotorCommands;

    uint64_t lastGeneration = 0;

    // --------------------------------------------------------
    // 4. Main SGP4 target loop.
    // --------------------------------------------------------

    while (true)
    {
        // If the ESP32 disconnects, stop the scan task
        // without stopping TLE tracking.
        if (scanning &&
            !scanRunning.load() &&
            scanThread.joinable())
        {

            dc::rfEnabled.store(false);
            scanThread.join();

            close(phaseFd);
            close(powerSock);

            std::printf(
                "Conical scan stopped; TLE tracking continues\n"
            );
        }


PointingState current;

bool newPrediction = false;

{
    std::unique_lock<std::mutex> lock(pointingMutex);

    // Wait for a new SGP4 prediction.
    // Timeout allows terminal commands to be processed.
    newPrediction = pointingCV.wait_for(
        lock,
        std::chrono::milliseconds(50),
        [&]()
        {
            return pointingGeneration != lastGeneration;
        }
    );

    if (newPrediction)
    {
        current = pointing;
        lastGeneration = pointingGeneration;
    }
}

if (newPrediction && current.predictionValid)
        {
            double targetAz = current.predictedAz;
            double targetEl = current.predictedEl;

            // Existing correction interface.
            // Conscan does NOT update these values yet.
            if (dc::rfEnabled && current.correctionValid)
            {
                targetAz += current.correctionAz;
                targetEl += current.correctionEl;
            }

            targetAz = std::fmod(targetAz, 360.0);

            if (targetAz < 0.0)
                targetAz += 360.0;

            // Print debug information every 5 seconds
            static auto lastDebug = std::chrono::steady_clock::now();

            auto now = std::chrono::steady_clock::now();

            if (now - lastDebug >= std::chrono::seconds(5))
            {
                std::printf(
                    "TARGET AZ = %.2f | EL = %.2f\n",
                    targetAz,
                    targetEl
                );

                lastDebug = now;
            }

            if (motorsActive)
            {
                if (targetEl >= 10.0)
                {
                    std::lock_guard<std::mutex> lock(picoIo);

                    if (!sendTargetsToPico(
                            picoFd, targetAz, targetEl))
                    {
                        std::printf(
                            "Motor communication failed; "
                            "disabling further commands\n"
                        );

                        motorsActive = false;
                    }
                }
                else
                {
                    std::printf(
                        "Target below horizon; not sending\n"
                    );
                }
            }
        }


        // Check whether the operator entered a command.
        // poll() avoids blocking the continuous SGP4 target loop.
        if (scanning)
        {
            pollfd input{STDIN_FILENO, POLLIN, 0};

            if (poll(&input, 1, 0) > 0 &&
                (input.revents & POLLIN))
            {
                std::string command;
                std::getline(std::cin, command);

                if (command == "scan on")
                {
                    if (!scanRunning.load())
                    {
                        printf("ESP32 communication unavailable\n");
                    }
                    else if (scanEnabled.load())
                    {
                        printf("Conical scan already requested\n");
                    }
                    else
                    {
                        scanEnabled.store(true);
                        printf("Requesting feed rotation\n");
                    }

                }
                else if (command == "scan off")
                {
                    scanEnabled.store(false);
                    dc::rfEnabled.store(false);

                    printf("Conical scan processing disabled\n");
                }

                else if (command == "rf on")
                {
                    if (!scanRunning.load() || !scanEnabled.load())
                    {
                        printf("RF unavailable: enable scanning first\n");
                    }
                    else
                    {
                        dc::rfEnabled.store(true);
                        printf("RF-assisted tracking enabled\n");
                    }
                }
                else if (command == "rf off")
                {
                    dc::rfEnabled.store(false);
                    printf("TLE-only tracking enabled\n");
                }


                else if (command == "dc on")
                {
                    dc::enabled.store(true);

                    std::printf("DC ON: collecting observations\n");
                }
                else if (command == "dc off")
                {
                    dc::enabled.store(false);


                    std::printf("DC OFF requested\n");
                }



                else
                {
                    printf("Unknown command\n");
                }


                
            }
        }


    }
}




