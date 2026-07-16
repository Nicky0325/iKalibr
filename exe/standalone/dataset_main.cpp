#include "dataset/standalone_cli.h"
#ifdef IKALIBR_CALIBRATION_ENGINE
#include "dataset/calibration_runner.h"
#endif

#include <iostream>
#include <string>
#include <vector>

int main(int argc, char **argv) {
    std::vector<std::string> arguments(argv, argv + argc);
#ifdef IKALIBR_IMU_INTRINSIC_CLI
    constexpr bool kIMUIntrinsicOnly = true;
#else
    constexpr bool kIMUIntrinsicOnly = false;
#endif
#ifdef IKALIBR_CALIBRATION_ENGINE
    return ns_ikalibr::RunStandaloneDatasetCLI(arguments, std::cout, std::cerr,
                                               kIMUIntrinsicOnly,
                                               ns_ikalibr::RunCalibrationEngine);
#else
    return ns_ikalibr::RunStandaloneDatasetCLI(arguments, std::cout, std::cerr,
                                               kIMUIntrinsicOnly);
#endif
}
