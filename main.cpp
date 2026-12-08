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
        double mechanicalEl = 90.0 - el;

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


// Receive timestamped antenna angle from the Pico.
// Format: POS,<timestamp_us>,<az_enc>,<el_enc>
void receivePicoEncoders(int fd)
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
            "  %s track <NORAD_ID> [--motors]\n"
            "  %s scan <ESP32_PORT>\n"
            "  %s combined <NORAD_ID> <ESP32_PORT> [--motors]\n",
            argv[0], argv[0], argv[0]
        );
    };

    if (argc < 2)
    {
        usage();
        return 1;
    }

    const std::string mode = argv[1];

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

    const bool enableMotorCommands =
        tracking &&
        argc == requiredArgs + 1 &&
        std::string(argv[requiredArgs]) == "--motors";

    if (argc != requiredArgs &&
        !(argc == requiredArgs + 1 && enableMotorCommands))
    {
        usage();
        return 1;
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

    if (mode == "combined" || enableMotorCommands)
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
    constexpr double C_scan = 0.805745;

    std::atomic_bool scanRunning{true};
    // Scan-only mode starts processing immediately.
    // Combined mode waits for an explicit scan command.
    std::atomic_bool scanEnabled{mode == "scan"};

    // --------------------------------------------------------
    // MODE A: CONSCAN ONLY
    // --------------------------------------------------------

    if (!tracking)
    {
        std::printf("Mode: Conical scan only\n");

        // No TLE updating, SGP4, or Pico motor commands.
        runConscan(
            powerSock,
            phaseFd,
            C_scan,
            scanRunning,
            scanEnabled
        );

        close(phaseFd);
        close(powerSock);

        return 0;
    }

    // --------------------------------------------------------
    // MODE B/C: TRACKING, optionally with CONSCAN
    // --------------------------------------------------------

    std::thread scanThread;

    if (scanning)
    {
        std::printf("Mode: Combined tracking and conscan\n");

        scanThread = std::thread(
            runConscan,
            powerSock,
            phaseFd,
            C_scan,
            std::ref(scanRunning),
            std::ref(scanEnabled)
        );
    }
    else
    {
        std::printf("Mode: TLE tracking only\n");
    }

    // Receive physical antenna position independently of motor commands.
        if (scanning && picoFd >= 0)
        {
            // Give the receiver its own descriptor for reading.
            int readFd = dup(picoFd);

            if (readFd < 0)
            {
                perror("Could not duplicate Pico serial descriptor");
                return 1;
            }

            std::thread(receivePicoEncoders, readFd).detach();
        }

    // Start the existing TLE updater and SGP4 propagator.
    std::thread tleThread(runTleUpdater, noradId);
    std::thread sgp4Thread(runSgp4, noradId);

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
            if (current.correctionValid)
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




