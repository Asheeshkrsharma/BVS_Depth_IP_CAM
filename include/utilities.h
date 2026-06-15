#pragma once
#define _CRT_SECURE_NO_WARNINGS
#include <k4a/k4a.h>

volatile bool keepRunning = true;

BOOL WINAPI consoleHandler(DWORD signal) {
    if (signal == CTRL_C_EVENT) {
        std::cout << "Ctrl-C detected! Shutting down...\n";
        keepRunning = false;
        return TRUE;
    }
    return FALSE;
}

int64_t k4a_unittest_get_max_sync_delay_us(k4a_fps_t fps)
{
    int64_t max_delay = 0;
    switch (fps)
    {
    case K4A_FRAMES_PER_SECOND_5:
        max_delay = 660;
        break;
    case K4A_FRAMES_PER_SECOND_15:
        max_delay = 220;
        break;
    case K4A_FRAMES_PER_SECOND_30:
        max_delay = 110;
        break;
    }
    return max_delay * 1000;
}

std::string getTime() {
    time_t rawtime;
    struct tm timeinfo;
    char buffer[80];

    time(&rawtime);
    localtime_s(&timeinfo, &rawtime);

    strftime(buffer, sizeof(buffer), "%d-%m-%Y-%H-%M-%S", &timeinfo);
    std::string str(buffer);
    return str;
}