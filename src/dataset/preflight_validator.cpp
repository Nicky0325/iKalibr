#include "dataset/preflight_validator.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <set>
#include <sstream>

namespace ns_ikalibr {
namespace {

template <typename T>
T WorkflowRequired(const YAML::Node &node, const std::string &key, const std::string &where) {
    if (!node[key]) throw DatasetError(where + ": missing required field '" + key + "'");
    try {
        return node[key].as<T>();
    } catch (const YAML::Exception &error) {
        throw DatasetError(where + ": invalid field '" + key + "': " + error.what());
    }
}

WorkflowKind ParseWorkflow(const std::string &value) {
    if (value == "IMU_INTRINSIC") return WorkflowKind::IMU_INTRINSIC;
    if (value == "MULTI_LIDAR_IMU") return WorkflowKind::MULTI_LIDAR_IMU;
    if (value == "SFM_MULTI_CAMERA_IMU") return WorkflowKind::SFM_MULTI_CAMERA_IMU;
    if (value == "SFM_FREE_MULTI_CAMERA_IMU") return WorkflowKind::SFM_FREE_MULTI_CAMERA_IMU;
    if (value == "ROLLING_SHUTTER_CAMERA_IMU") {
        return WorkflowKind::ROLLING_SHUTTER_CAMERA_IMU;
    }
    if (value == "JOINT_LIDAR_CAMERA_IMU") return WorkflowKind::JOINT_LIDAR_CAMERA_IMU;
    throw DatasetError("workflow: unsupported workflow '" + value + "'");
}

std::vector<std::string> SensorList(const YAML::Node &sensors, const std::string &key) {
    if (!sensors[key]) throw DatasetError("workflow.sensors: missing required field '" + key + "'");
    try {
        return sensors[key].as<std::vector<std::string>>();
    } catch (const YAML::Exception &error) {
        throw DatasetError("workflow.sensors." + key + ": expected a sequence: " + error.what());
    }
}

void ValidateSelected(const DatasetSource &source,
                      const std::vector<std::string> &ids,
                      SensorKind expected,
                      const std::string &label,
                      ValidationReport &report) {
    std::set<std::string> unique;
    for (const auto &id : ids) {
        if (!unique.insert(id).second) {
            report.errors.push_back("workflow selects duplicate " + label + " '" + id + "'");
            continue;
        }
        const auto iterator = source.Metadata().find(id);
        if (iterator == source.Metadata().end()) {
            report.errors.push_back("workflow selects unknown " + label + " '" + id + "'");
        } else if (iterator->second.kind != expected) {
            report.errors.push_back("workflow selects sensor '" + id + "' as a " + label +
                                    ", but its manifest type differs");
        }
    }
}

void RequireCount(std::size_t actual,
                  std::size_t minimum,
                  const std::string &description,
                  ValidationReport &report) {
    if (actual < minimum) {
        const auto minimumText = minimum == 1 ? std::string("one")
                                              : minimum == 2 ? std::string("two")
                                                             : std::to_string(minimum);
        report.errors.push_back(description + " requires at least " + minimumText +
                                "; profile selects " + std::to_string(actual));
    }
}

}  // namespace

WorkflowProfile WorkflowProfile::Load(const std::filesystem::path &path) {
    YAML::Node document;
    try {
        document = YAML::LoadFile(path.string());
    } catch (const YAML::Exception &error) {
        throw DatasetError("cannot parse workflow profile '" + path.string() + "': " + error.what());
    }
    if (WorkflowRequired<int>(document, "schema_version", "workflow") != 1) {
        throw DatasetError("workflow.schema_version: supported version is 1");
    }
    WorkflowProfile profile;
    profile._profile_directory = std::filesystem::absolute(path).parent_path();
    profile._kind =
        ParseWorkflow(WorkflowRequired<std::string>(document, "workflow", "workflow"));
    profile._manifest =
        WorkflowRequired<std::string>(document, "dataset_manifest", "workflow");
    const auto sensors = document["sensors"];
    if (!sensors) throw DatasetError("workflow: missing required field 'sensors'");
    if (!sensors.IsMap()) throw DatasetError("workflow.sensors must be a map");
    profile._imus = SensorList(sensors, "imus");
    profile._cameras = SensorList(sensors, "cameras");
    profile._lidars = SensorList(sensors, "lidars");
    if (document["sfm_workspace"]) {
        profile._sfm_workspace =
            WorkflowRequired<std::string>(document, "sfm_workspace", "workflow");
    }
    const auto solver = document["solver"];
    if (solver && !solver.IsMap()) {
        throw DatasetError("workflow.solver must be a map");
    }
    if (solver) {
        const std::set<std::string> supported{"calibration_config", "output_path", "gravity_norm",
                                              "use_evaluation_extrinsics_as_priors"};
        for (const auto &entry : solver) {
            const auto key = entry.first.as<std::string>();
            if (supported.count(key) == 0) {
                throw DatasetError("workflow.solver: unsupported field '" + key + "'");
            }
        }
    }
    if (solver && solver["calibration_config"]) {
        profile._calibration_config = WorkflowRequired<std::string>(
            solver, "calibration_config", "workflow.solver");
        if (profile._calibration_config.is_relative()) {
            profile._calibration_config = profile._profile_directory / profile._calibration_config;
        }
        if (!std::filesystem::exists(profile._calibration_config)) {
            throw DatasetError("workflow.solver.calibration_config does not exist: " +
                               profile._calibration_config.string());
        }
    }
    if (solver && solver["output_path"]) {
        profile._output_path =
            WorkflowRequired<std::string>(solver, "output_path", "workflow.solver");
    }
    if (solver && solver["gravity_norm"]) {
        profile._gravity_norm =
            WorkflowRequired<double>(solver, "gravity_norm", "workflow.solver");
        if (!(profile._gravity_norm > 0.0) || !std::isfinite(profile._gravity_norm)) {
            throw DatasetError("workflow.solver.gravity_norm must be positive and finite");
        }
    }
    if (solver && solver["use_evaluation_extrinsics_as_priors"]) {
        bool useEvaluationExtrinsics{};
        try {
            useEvaluationExtrinsics =
                solver["use_evaluation_extrinsics_as_priors"].as<bool>();
        } catch (const YAML::Exception &error) {
            throw DatasetError(
                "workflow.solver.use_evaluation_extrinsics_as_priors must be boolean: " +
                std::string(error.what()));
        }
        if (useEvaluationExtrinsics) {
            throw DatasetError(
                "workflow solver cannot use evaluation extrinsics as implicit priors");
        }
    }
    if (document["static_intervals"]) {
        if (!document["static_intervals"].IsSequence()) {
            throw DatasetError("workflow.static_intervals must be a sequence");
        }
        for (const auto &node : document["static_intervals"]) {
            StaticInterval interval;
            interval.imu =
                WorkflowRequired<std::string>(node, "imu", "workflow.static_intervals");
            interval.begin =
                WorkflowRequired<double>(node, "begin", "workflow.static_intervals");
            interval.end =
                WorkflowRequired<double>(node, "end", "workflow.static_intervals");
            const auto direction = WorkflowRequired<std::vector<double>>(
                node, "gravity_direction", "workflow.static_intervals");
            if (direction.size() != 3) {
                throw DatasetError(
                    "workflow.static_intervals.gravity_direction must have three values");
            }
            std::copy(direction.begin(), direction.end(), interval.gravity_direction.begin());
            profile._static_intervals.push_back(interval);
        }
    }
    return profile;
}

std::filesystem::path WorkflowProfile::ResolveDatasetManifest(
    const std::filesystem::path &) const {
    if (_manifest.is_absolute()) return _manifest;
    return _profile_directory / _manifest;
}

std::string ValidationReport::Format() const {
    std::ostringstream output;
    for (const auto &error : errors) output << "ERROR: " << error << '\n';
    for (const auto &warning : warnings) output << "WARNING: " << warning << '\n';
    return output.str();
}

ValidationReport PreflightValidator::Validate(const DatasetSource &source,
                                              const WorkflowProfile &profile) {
    ValidationReport report;
    ValidateSelected(source, profile.IMUs(), SensorKind::IMU, "IMU", report);
    ValidateSelected(source, profile.Cameras(), SensorKind::CAMERA, "camera", report);
    ValidateSelected(source, profile.LiDARs(), SensorKind::LIDAR, "LiDAR", report);

    const auto requireIMU = [&]() {
        RequireCount(profile.IMUs().size(), 1, "workflow", report);
    };
    switch (profile.Kind()) {
        case WorkflowKind::IMU_INTRINSIC:
            requireIMU();
            if (profile.IMUs().size() != 1) {
                report.errors.push_back(
                    "IMU intrinsic workflow requires exactly one selected IMU; profile selects " +
                    std::to_string(profile.IMUs().size()));
            }
            if (profile.StaticIntervals().size() < 6) {
                report.errors.push_back(
                    "IMU intrinsic workflow requires six declared static intervals with distinct "
                    "gravity directions");
            }
            break;
        case WorkflowKind::MULTI_LIDAR_IMU:
            requireIMU();
            if (profile.LiDARs().size() < 2) {
                report.errors.push_back("multi-LiDAR–IMU workflow requires at least two LiDARs; "
                                        "profile selects " +
                                        std::to_string(profile.LiDARs().size()));
            }
            break;
        case WorkflowKind::SFM_MULTI_CAMERA_IMU:
            requireIMU();
            RequireCount(profile.Cameras().size(), 2, "SfM multi-camera workflow", report);
            if (profile.SfMWorkspace().empty()) {
                report.errors.push_back(
                    "SfM multi-camera workflow requires a non-empty sfm_workspace");
            }
            break;
        case WorkflowKind::SFM_FREE_MULTI_CAMERA_IMU:
            requireIMU();
            RequireCount(profile.Cameras().size(), 2, "SfM-free multi-camera workflow", report);
            for (const auto &camera : profile.Cameras()) {
                const auto iterator = source.Metadata().find(camera);
                if (iterator != source.Metadata().end() && iterator->second.measured_rate_hz <= 30.0) {
                    report.errors.push_back("SfM-free camera '" + camera + "' measured rate " +
                                            std::to_string(iterator->second.measured_rate_hz) +
                                            " Hz does not exceed the required 30 Hz");
                }
            }
            break;
        case WorkflowKind::ROLLING_SHUTTER_CAMERA_IMU: {
            requireIMU();
            RequireCount(profile.Cameras().size(), 1, "rolling-shutter camera–IMU workflow", report);
            bool hasRolling = false;
            for (const auto &camera : profile.Cameras()) {
                try {
                    const auto &metadata = source.CameraInfo(camera);
                    hasRolling = hasRolling || metadata.shutter == ShutterType::ROLLING;
                } catch (const DatasetError &) {
                }
            }
            if (!hasRolling) {
                report.errors.push_back(
                    "rolling-shutter workflow requires a camera with timestamp_row and positive "
                    "nominal_readout metadata");
            }
            break;
        }
        case WorkflowKind::JOINT_LIDAR_CAMERA_IMU:
            requireIMU();
            RequireCount(profile.Cameras().size(), 1, "joint workflow camera selection", report);
            RequireCount(profile.LiDARs().size(), 1, "joint workflow LiDAR selection", report);
            break;
    }

    if (profile.Kind() == WorkflowKind::IMU_INTRINSIC) {
        std::vector<std::array<double, 3>> directions;
        for (const auto &interval : profile.StaticIntervals()) {
            if (!(interval.begin < interval.end) || !std::isfinite(interval.begin) ||
                !std::isfinite(interval.end)) {
                report.errors.push_back("static interval for IMU '" + interval.imu +
                                        "' must have finite begin < end");
                continue;
            }
            const auto selected =
                std::find(profile.IMUs().begin(), profile.IMUs().end(), interval.imu) !=
                profile.IMUs().end();
            if (!selected) {
                report.errors.push_back("static interval references unselected IMU '" + interval.imu +
                                        "'");
                continue;
            }
            const auto samples = source.ReadIMU(interval.imu, {interval.begin, interval.end});
            if (samples.empty()) {
                report.errors.push_back("static interval [" + std::to_string(interval.begin) + ", " +
                                        std::to_string(interval.end) + "] for IMU '" + interval.imu +
                                        "' contains no samples");
            }
            const auto &g = interval.gravity_direction;
            const auto norm = std::sqrt(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
            if (!(norm > 0.0) || !std::isfinite(norm)) {
                report.errors.push_back("static interval gravity_direction must be finite and nonzero");
                continue;
            }
            std::array<double, 3> normalized{g[0] / norm, g[1] / norm, g[2] / norm};
            for (const auto &previous : directions) {
                const auto dot = normalized[0] * previous[0] + normalized[1] * previous[1] +
                                 normalized[2] * previous[2];
                if (dot > 0.95) {
                    report.errors.push_back(
                        "IMU intrinsic static intervals do not declare six distinct gravity "
                        "directions");
                    break;
                }
            }
            directions.push_back(normalized);
        }
    }

    double overlapBegin = -std::numeric_limits<double>::infinity();
    double overlapEnd = std::numeric_limits<double>::infinity();
    std::size_t selectedCount = 0;
    const auto addOverlap = [&](const std::vector<std::string> &ids) {
        for (const auto &id : ids) {
            const auto iterator = source.Metadata().find(id);
            if (iterator == source.Metadata().end()) continue;
            ++selectedCount;
            overlapBegin = std::max(overlapBegin, iterator->second.time_range.begin);
            overlapEnd = std::min(overlapEnd, iterator->second.time_range.end);
        }
    };
    addOverlap(profile.IMUs());
    addOverlap(profile.Cameras());
    addOverlap(profile.LiDARs());
    if (selectedCount > 1 && overlapBegin > overlapEnd) {
        report.errors.push_back("selected sensors have no common timestamp overlap");
    }

    if (profile.Kind() != WorkflowKind::IMU_INTRINSIC) {
        report.warnings.push_back(
            "preflight cannot prove full 3D motion observability; planar vehicle motion may leave "
            "some calibration directions weakly observable");
    }
    return report;
}

}  // namespace ns_ikalibr
