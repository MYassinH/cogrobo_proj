#include <HD/hd.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

struct Sample {
    HHD device;
    HDdouble position[3]{}, joints[3]{}, gimbal[3]{};
    HDint buttons{};
    HDenum calibration{};
    bool pollCalibration{true};
    HDErrorInfo error{};
    unsigned long frames{};
};

HDCallbackCode HDCALLBACK readSample(void* data) {
    auto& s = *static_cast<Sample*>(data);
    hdBeginFrame(s.device);
    hdGetDoublev(HD_CURRENT_POSITION, s.position);
    hdGetDoublev(HD_CURRENT_JOINT_ANGLES, s.joints);
    hdGetDoublev(HD_CURRENT_GIMBAL_ANGLES, s.gimbal);
    hdGetIntegerv(HD_CURRENT_BUTTONS, &s.buttons);
    // The SDK asks callers to check calibration intermittently, not per servo frame.
    if (s.pollCalibration && s.frames % 1000 == 0) s.calibration = hdCheckCalibration();
    hdEndFrame(s.device);
    const auto error = hdGetError();
    if (HD_DEVICE_ERROR(error)) s.error = error;
    ++s.frames;
    return HD_CALLBACK_CONTINUE;
}

struct Snapshot { Sample* source; Sample value; };
HDCallbackCode HDCALLBACK copySample(void* data) {
    auto& snapshot = *static_cast<Snapshot*>(data);
    snapshot.value = *snapshot.source;
    return HD_CALLBACK_DONE;
}

int main(int argc, char** argv) {
    const int seconds = argc > 1 ? std::atoi(argv[1]) : 30;
    const bool skipCalibration = argc == 3 && std::strcmp(argv[2], "--no-calibration") == 0;
    if (seconds < 1 || seconds > 300 || argc > 3 ||
        (argc == 3 && !skipCalibration)) {
        std::fprintf(stderr, "Usage: check_input [1-300 seconds] [--no-calibration]\n");
        return 2;
    }
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    HHD device = hdInitDevice(HD_DEFAULT_DEVICE);
    HDErrorInfo error = hdGetError();
    if (HD_DEVICE_ERROR(error)) {
        std::fprintf(stderr, "Initialization failed: %s (0x%x), internal=%d\n",
                     hdGetErrorString(error.errorCode), error.errorCode, error.internalErrorCode);
        return 1;
    }
    hdDisable(HD_FORCE_OUTPUT);
    std::printf("Model: %s\nSerial: %s\nDriver: %s\nForce output: %s\n",
                hdGetString(HD_DEVICE_MODEL_TYPE), hdGetString(HD_DEVICE_SERIAL_NUMBER),
                hdGetString(HD_DEVICE_DRIVER_VERSION),
                hdIsEnabled(HD_FORCE_OUTPUT) ? "ENABLED (unexpected)" : "disabled");
    std::printf("Calibration polling: %s\n", skipCalibration ? "disabled" : "about 1 Hz");
    if (hdIsEnabled(HD_FORCE_OUTPUT)) { hdDisableDevice(device); return 1; }
    Sample live{}; live.device = device; live.pollCalibration = !skipCalibration;
    const auto callback = hdScheduleAsynchronous(readSample, &live, HD_MAX_SCHEDULER_PRIORITY);
    hdStartScheduler();
    error = hdGetError();
    if (HD_DEVICE_ERROR(error)) {
        std::fprintf(stderr, "Scheduler failed: %s\n", hdGetErrorString(error.errorCode));
        hdStopScheduler(); hdDisableDevice(device); return 1;
    }
    Sample sample{}; sample.device = device;
    Snapshot snapshot{&live, sample};
    std::array<double, 3> low{}, high{}, glow{}, ghigh{};
    int count = 0, errors = 0, buttonMask = 0, previousButtons = -1;
    std::puts("time_s,x_mm,y_mm,z_mm,buttons,calibration,gimbal_x_rad,gimbal_y_rad,gimbal_z_rad");
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(seconds)) {
        hdScheduleSynchronous(copySample, &snapshot, HD_DEFAULT_SCHEDULER_PRIORITY);
        sample = snapshot.value;
        if (HD_DEVICE_ERROR(sample.error)) {
            std::fprintf(stderr, "Read error: %s (0x%x), internal=%d\n",
                         hdGetErrorString(sample.error.errorCode), sample.error.errorCode,
                         sample.error.internalErrorCode);
            ++errors; break;
        }
        for (int i = 0; i < 3; ++i) {
            if (!std::isfinite(sample.position[i]) || !std::isfinite(sample.gimbal[i])) {
                std::fprintf(stderr, "Nonfinite sensor value\n"); ++errors;
            }
            if (count == 0) {
                low[i] = high[i] = sample.position[i];
                glow[i] = ghigh[i] = sample.gimbal[i];
            }
            low[i] = std::min(low[i], sample.position[i]);
            high[i] = std::max(high[i], sample.position[i]);
            glow[i] = std::min(glow[i], sample.gimbal[i]);
            ghigh[i] = std::max(ghigh[i], sample.gimbal[i]);
        }
        buttonMask |= sample.buttons;
        if (count % 10 == 0 || sample.buttons != previousButtons) {
            const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
            std::printf("%.3f,%.3f,%.3f,%.3f,%d,0x%x,%.5f,%.5f,%.5f\n", elapsed,
                        sample.position[0], sample.position[1], sample.position[2],
                        sample.buttons, sample.calibration,
                        sample.gimbal[0], sample.gimbal[1], sample.gimbal[2]);
        }
        previousButtons = sample.buttons; ++count;
        if (errors) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    hdStopScheduler();
    hdUnschedule(callback);
    hdDisableDevice(device);
    std::printf("SUMMARY samples=%d servo_frames=%lu errors=%d button_mask=%d calibration=0x%x\n", count, sample.frames, errors, buttonMask, sample.calibration);
    std::printf("Position ranges (mm): %.3f %.3f %.3f\n", high[0]-low[0], high[1]-low[1], high[2]-low[2]);
    std::printf("Gimbal ranges (rad): %.5f %.5f %.5f\n", ghigh[0]-glow[0], ghigh[1]-glow[1], ghigh[2]-glow[2]);
    return errors ? 1 : 0;
}
