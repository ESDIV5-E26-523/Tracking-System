#pragma once

#include <mutex>
#include <chrono>
#include <condition_variable>
#include <cstdint>

// for shared pointing state between threads
struct PointingState
{
    double predictedAz = 0.0;
    double predictedEl = 0.0;

    double correctionAz = 0.0;
    double correctionEl = 0.0;

    bool predictionValid = false;
    bool correctionValid = false; 
};

// Shared between the different host threads
extern PointingState pointing;
extern std::mutex pointingMutex;

extern std::condition_variable pointingCV;
extern uint64_t pointingGeneration;


void runSgp4(int noradId);


int createUdpSocket(uint16_t port);
int openSerialPort(const char* port);
