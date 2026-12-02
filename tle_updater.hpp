#pragma once

#include <string>

struct Tle
{
    std::string line1;
    std::string line2;

    double epochKey = 0.0;
};

// Continuously check CelesTrak for newer TLEs
void runTleUpdater(int noradId);

// Read and validate the currently stored TLE
bool loadLocalTle(int noradId, Tle& result);