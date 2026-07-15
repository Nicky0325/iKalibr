#include "dataset/calibration_runner.h"

#include "calib/calib_data_manager.h"
#include "calib/calib_param_manager.h"
#include "config/configor.h"
#include "nofree/imu_intri_calib.h"
#include "solver/calib_solver.h"
#include "solver/calib_solver_io.h"
#include "util/status.hpp"
#include "util/utils.h"

#include <algorithm>
#include <filesystem>
#include <ostream>
#include <set>

namespace ns_ikalibr {
namespace {

std::filesystem::path ResolveOutput(const WorkflowProfile &profile,
                                    const std::filesystem::path &datasetRoot) {
    auto output = profile.OutputPath();
    if (output.is_relative()) output = datasetRoot / output;
    return output;
}

template <typename ConfigMap>
void RequireSameSelection(const std::vector<std::string> &profileSensors,
                          const ConfigMap &configuredSensors,
                          const std::string &kind) {
    const std::set<std::string> selected(profileSensors.begin(), profileSensors.end());
    std::set<std::string> configured;
    for (const auto &entry : configuredSensors) configured.insert(entry.first);
    if (selected != configured) {
        throw Status(Status::CRITICAL,
                     "workflow {} selection does not match solver.calibration_config topics",
                     kind);
    }
}

void RequireCameraTimingMatchesManifest(const DatasetSource &source) {
    for (const auto &[camera, config] : Configor::DataStream::CameraTopics) {
        const auto &metadata = source.CameraInfo(camera);
        std::set<std::string> accepted;
        if (metadata.shutter == ShutterType::GLOBAL) {
            accepted = {"SENSOR_IMAGE_GS", "SENSOR_IMAGE_COMP_GS"};
        } else {
            switch (metadata.timestamp_row) {
                case TimestampRow::FIRST:
                    accepted = {"SENSOR_IMAGE_RS_FIRST", "SENSOR_IMAGE_COMP_RS_FIRST"};
                    break;
                case TimestampRow::MIDDLE:
                    accepted = {"SENSOR_IMAGE_RS_MID", "SENSOR_IMAGE_COMP_RS_MID"};
                    break;
                case TimestampRow::LAST:
                    accepted = {"SENSOR_IMAGE_RS_LAST", "SENSOR_IMAGE_COMP_RS_LAST"};
                    break;
            }
        }
        if (accepted.count(config.Type) == 0) {
            std::string expected;
            for (const auto &type : accepted) {
                if (!expected.empty()) expected += " or ";
                expected += type;
            }
            throw Status(Status::CRITICAL,
                         "dataset camera '{}' shutter/timestamp_row metadata requires solver "
                         "camera Type {}, but calibration config declares '{}'",
                         camera, expected, config.Type);
        }
    }
}

}  // namespace

int RunCalibrationEngine(const WorkflowProfile &profile,
                         const DatasetSource::Ptr &source,
                         const std::filesystem::path &datasetRoot,
                         std::ostream &output,
                         std::ostream &errors) {
    try {
        ConfigSpdlog();
        const auto outputPath = ResolveOutput(profile, datasetRoot);
        std::filesystem::create_directories(outputPath);

        if (profile.Kind() == WorkflowKind::IMU_INTRINSIC) {
            const auto &imu = profile.IMUs().front();
            auto solver = IMUIntriCalibSolver::Create(source, imu, profile.StaticIntervals(),
                                                      profile.GravityNorm(), outputPath.string());
            solver->Process();
            auto filename = imu + "-intri.yaml";
            std::replace(filename.begin(), filename.end(), '/', '-');
            solver->GetIntrinsics().Save((outputPath / filename).string());
            output << "IMU intrinsic calibration written to " << (outputPath / filename) << '\n';
            return 0;
        }

        if (profile.CalibrationConfig().empty()) {
            errors << "workflow.solver.calibration_config is required to run the calibration "
                      "engine; --validate-only does not require it\n";
            return 2;
        }
        if (!Configor::LoadConfigure(profile.CalibrationConfig().string(),
                                     CerealArchiveType::Enum::YAML, false)) {
            errors << "failed to load calibration engine config " << profile.CalibrationConfig()
                   << '\n';
            return 1;
        }
        RequireSameSelection(profile.IMUs(), Configor::DataStream::IMUTopics, "IMU");
        RequireSameSelection(profile.Cameras(), Configor::DataStream::CameraTopics, "camera");
        RequireSameSelection(profile.LiDARs(), Configor::DataStream::LiDARTopics, "LiDAR");
        RequireCameraTimingMatchesManifest(*source);
        if (!Configor::DataStream::RadarTopics.empty() ||
            !Configor::DataStream::RGBDTopics.empty() ||
            !Configor::DataStream::EventTopics.empty()) {
            throw Status(Status::CRITICAL,
                         "file-native workflow profile cannot silently enable radar, RGBD, or "
                         "event topics from solver.calibration_config");
        }
        Configor::DataStream::OutputPath = outputPath.string();
        auto parameters = CalibParamManager::InitParamsFromConfigor(source.get());
        auto data = CalibDataManager::Create(source);
        data->LoadCalibData();
        auto solver = CalibSolver::Create(data, parameters);
        solver->Process();
        const auto result = outputPath /
                            ("ikalibr_param" + Configor::GetFormatExtension());
        parameters->Save(result.string(), Configor::Preference::OutputDataFormat);
        CalibSolverIO::Create(solver)->SaveByProductsToDisk();
        output << "calibration written to " << result << '\n';
        return 0;
    } catch (const IKalibrStatus &status) {
        errors << "calibration failed: " << status.what << '\n';
        return 1;
    } catch (const std::exception &error) {
        errors << "calibration failed: " << error.what() << '\n';
        return 1;
    }
}

}  // namespace ns_ikalibr
