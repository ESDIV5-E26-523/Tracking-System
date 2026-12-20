#pragma once

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <mutex>
#include <vector>

// One satellite observation at a specific UTC time.
struct Observation
{
    double jd;         // Julian Date
    double azimuth;    // degrees
    double elevation;  // degrees
};

namespace dc
{
    inline std::atomic_bool enabled{false};
    inline std::atomic_bool rfEnabled{false};

    inline std::mutex observationMutex;
    inline std::deque<Observation> observations;
    inline std::uint64_t observationVersion = 0;

    // Clear observations, e.g. when a new TLE is accepted.
    inline void clearObservations()
    {
        std::lock_guard<std::mutex> lock(observationMutex);

        observations.clear();
        ++observationVersion;
    }

    // Receive an observation from the measurement system.
    inline bool publishObservation(const Observation& obs)
    {
        if (
            !std::isfinite(obs.jd) ||
            !std::isfinite(obs.azimuth) ||
            !std::isfinite(obs.elevation) ||
            std::abs(obs.elevation) > 90.0)
            return false;

        std::lock_guard<std::mutex> lock(observationMutex);

        // Observations must arrive in chronological order.
        if (!observations.empty() &&
            obs.jd <= observations.back().jd)
            return false;

        observations.push_back(obs);

        // Keep only the latest 30 observations.
        while (observations.size() > 30)
            observations.pop_front();

        ++observationVersion;
        return true;
    }

    // Copy observations for differential correction.
    inline std::vector<Observation> observationSnapshot(
        std::uint64_t& version)
    {
        std::lock_guard<std::mutex> lock(observationMutex);

        version = observationVersion;

        return {
            observations.begin(),
            observations.end()
        };
    }
}
