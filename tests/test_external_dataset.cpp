#include "dataset/directory_dataset_source.h"
#include "dataset/preflight_validator.h"

#include <filesystem>
#include <iostream>
#include <stdexcept>

namespace fs = std::filesystem;

void Require(bool condition, const std::string &message) {
    if (!condition) throw std::runtime_error(message);
}

int main(int argc, char **argv) {
    try {
        if (argc != 3) throw std::runtime_error("expected DATASET_ROOT PROFILE_DIRECTORY");
        const fs::path root(argv[1]);
        const fs::path profiles(argv[2]);
        auto source = ns_ikalibr::DirectoryDatasetSource::Open(profiles / "dataset.yaml", root);
        const auto validate = [&](const std::string &name) {
            return ns_ikalibr::PreflightValidator::Validate(
                *source, ns_ikalibr::WorkflowProfile::Load(profiles / name));
        };

        Require(validate("profile-multi-lidar-imu.yaml").Ok(),
                "six-LiDAR–IMU validation failed");
        Require(validate("profile-joint-lidar-camera-imu.yaml").Ok(),
                "joint validation failed");
        Require(!validate("profile-sfm-multi-camera-imu.yaml").Ok(),
                "single-camera SfM profile should report missing second camera");
        const auto sfmFree = validate("profile-sfm-free-multi-camera-imu.yaml");
        Require(!sfmFree.Ok() && sfmFree.Format().find("30 Hz") != std::string::npos,
                "SfM-free profile should report camera count/rate diagnostics");
        Require(!validate("profile-rolling-shutter-camera-imu.yaml").Ok(),
                "global-shutter capture should report missing RS metadata");
        Require(!validate("profile-imu-intrinsic.yaml").Ok(),
                "U-turn capture should report missing six-position intervals");

        const auto &cameraMetadata = source->Metadata().at("cam_fcf");
        const auto frame = source->ReadCamera(
            "cam_fcf", {cameraMetadata.time_range.begin, cameraMetadata.time_range.begin});
        Require(frame.size() == 1 && frame.front()->GetImage().cols == 3840 &&
                    frame.front()->GetImage().rows == 2160,
                "single-camera adapter smoke test failed");
        std::cout << "external dataset validation passed\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
