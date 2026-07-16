#ifndef IKALIBR_PREFLIGHT_VALIDATOR_H
#define IKALIBR_PREFLIGHT_VALIDATOR_H

#include "dataset/dataset_source.h"

#include <array>
#include <filesystem>
#include <string>
#include <vector>

namespace ns_ikalibr {

enum class WorkflowKind {
    IMU_INTRINSIC,
    MULTI_LIDAR_IMU,
    SFM_MULTI_CAMERA_IMU,
    SFM_FREE_MULTI_CAMERA_IMU,
    ROLLING_SHUTTER_CAMERA_IMU,
    JOINT_LIDAR_CAMERA_IMU
};

struct StaticInterval {
    std::string imu;
    double begin{};
    double end{};
    std::array<double, 3> gravity_direction{};
};

class WorkflowProfile {
public:
    static WorkflowProfile Load(const std::filesystem::path &path);

    [[nodiscard]] WorkflowKind Kind() const { return _kind; }
    [[nodiscard]] const std::filesystem::path &DatasetManifest() const { return _manifest; }
    [[nodiscard]] std::filesystem::path ResolveDatasetManifest(
        const std::filesystem::path &dataset_root = {}) const;
    [[nodiscard]] const std::vector<std::string> &IMUs() const { return _imus; }
    [[nodiscard]] const std::vector<std::string> &Cameras() const { return _cameras; }
    [[nodiscard]] const std::vector<std::string> &LiDARs() const { return _lidars; }
    [[nodiscard]] const std::vector<StaticInterval> &StaticIntervals() const {
        return _static_intervals;
    }
    [[nodiscard]] const std::string &SfMWorkspace() const { return _sfm_workspace; }
    [[nodiscard]] const std::filesystem::path &CalibrationConfig() const {
        return _calibration_config;
    }
    [[nodiscard]] double GravityNorm() const { return _gravity_norm; }
    [[nodiscard]] const std::filesystem::path &OutputPath() const { return _output_path; }

private:
    WorkflowKind _kind{};
    std::filesystem::path _manifest;
    std::filesystem::path _profile_directory;
    std::vector<std::string> _imus;
    std::vector<std::string> _cameras;
    std::vector<std::string> _lidars;
    std::vector<StaticInterval> _static_intervals;
    std::string _sfm_workspace;
    std::filesystem::path _calibration_config;
    std::filesystem::path _output_path{"output"};
    double _gravity_norm{9.80665};
};

struct ValidationReport {
    std::vector<std::string> errors;
    std::vector<std::string> warnings;

    [[nodiscard]] bool Ok() const { return errors.empty(); }
    [[nodiscard]] std::string Format() const;
};

class PreflightValidator {
public:
    static ValidationReport Validate(const DatasetSource &source, const WorkflowProfile &profile);
};

}  // namespace ns_ikalibr

#endif  // IKALIBR_PREFLIGHT_VALIDATOR_H
