#include "dataset/standalone_cli.h"

#include "dataset/directory_dataset_source.h"
#include "dataset/preflight_validator.h"

#include <filesystem>
#include <iomanip>
#include <iostream>

namespace ns_ikalibr {
namespace {

std::string KindName(SensorKind kind) {
    switch (kind) {
        case SensorKind::IMU: return "IMU";
        case SensorKind::CAMERA: return "CAMERA";
        case SensorKind::LIDAR: return "LIDAR";
    }
    return "UNKNOWN";
}

void Usage(std::ostream &stream, const std::string &program) {
    stream << "usage: " << program
           << " --config <workflow.yaml> --dataset-root <path> [--validate-only]\n";
}

}  // namespace

int RunStandaloneDatasetCLI(const std::vector<std::string> &arguments,
                            std::ostream &output,
                            std::ostream &errors,
                            bool imuIntrinsicOnly,
                            const CalibrationRunner &runner) {
    const auto program = arguments.empty() ? std::string("ikalibr_prog") : arguments.front();
    std::filesystem::path config;
    std::filesystem::path datasetRoot;
    bool validateOnly = false;
    for (std::size_t index = 1; index < arguments.size(); ++index) {
        const auto &argument = arguments[index];
        if (argument == "--help" || argument == "-h") {
            Usage(output, program);
            return 0;
        }
        if (argument == "--validate-only") {
            validateOnly = true;
            continue;
        }
        if (argument == "--config" || argument == "--dataset-root") {
            if (++index >= arguments.size()) {
                errors << argument << " requires a value\n";
                Usage(errors, program);
                return 2;
            }
            if (argument == "--config") config = arguments[index];
            else datasetRoot = arguments[index];
            continue;
        }
        errors << "unknown argument: " << argument << '\n';
        Usage(errors, program);
        return 2;
    }
    if (config.empty()) {
        errors << "--config is required\n";
        Usage(errors, program);
        return 2;
    }
    if (datasetRoot.empty()) {
        errors << "--dataset-root is required so dataset manifests remain portable\n";
        Usage(errors, program);
        return 2;
    }

    try {
        const auto profile = WorkflowProfile::Load(config);
        if (imuIntrinsicOnly && profile.Kind() != WorkflowKind::IMU_INTRINSIC) {
            errors << "ikalibr_imu_intri_calib requires an IMU_INTRINSIC workflow profile\n";
            return 2;
        }
        auto source = DirectoryDatasetSource::Open(profile.ResolveDatasetManifest(datasetRoot),
                                                   datasetRoot);
        const auto report = PreflightValidator::Validate(*source, profile);
        output << std::fixed << std::setprecision(6);
        for (const auto &[id, metadata] : source->Metadata()) {
            output << KindName(metadata.kind) << ' ' << id << ": " << metadata.sample_count
                   << " samples, " << metadata.measured_rate_hz << " Hz, ["
                   << metadata.time_range.begin << ", " << metadata.time_range.end << "]\n";
        }
        output << report.Format();
        if (!report.Ok()) {
            errors << "validation failed with " << report.errors.size() << " error(s)\n";
            return 1;
        }
        output << "validation passed\n";
        if (!validateOnly) {
            if (runner) return runner(profile, source, datasetRoot, output, errors);
            errors << "this standalone target currently exposes file-native ingestion and "
                      "preflight; use --validate-only or build the calibration engine target\n";
            return 3;
        }
        return 0;
    } catch (const DatasetError &error) {
        errors << "dataset contract error: " << error.what() << '\n';
        return 1;
    } catch (const std::exception &error) {
        errors << "fatal error: " << error.what() << '\n';
        return 1;
    }
}

}  // namespace ns_ikalibr
