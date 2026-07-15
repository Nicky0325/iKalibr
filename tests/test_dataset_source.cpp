#include "dataset/directory_dataset_source.h"
#include "dataset/preflight_validator.h"
#include "dataset/standalone_cli.h"

#ifdef IKALIBR_WITH_CEREAL
#include <cereal/archives/json.hpp>
#endif
#include <opencv2/imgcodecs.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace fs = std::filesystem;
using ns_ikalibr::CameraGeometry;
using ns_ikalibr::DirectoryDatasetSource;
using ns_ikalibr::TimeRange;
using ns_ikalibr::PreflightValidator;
using ns_ikalibr::WorkflowProfile;

namespace {

void Require(bool condition, const std::string &message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void Write(const fs::path &path, const std::string &contents) {
    fs::create_directories(path.parent_path());
    std::ofstream stream(path);
    stream << contents;
}

std::string Read(const fs::path &path) {
    std::ifstream stream(path);
    return {std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>()};
}

fs::path MakeFixture() {
    const auto root = fs::temp_directory_path() / "ikalibr-dataset-source-test";
    fs::remove_all(root);
    fs::create_directories(root / "cam0");
    fs::create_directories(root / "lidar0");

    Write(root / "imu.csv",
          "stamp,gx,gy,gz,ax,ay,az\n"
          "10.00,1,2,3,4,5,6\n"
          "10.01,2,3,4,5,6,7\n"
          "10.02,3,4,5,6,7,8\n");

    cv::Mat image(2, 3, CV_8UC3, cv::Scalar(10, 20, 30));
    Require(cv::imwrite((root / "cam0/10.000.png").string(), image), "write test image");
    Require(cv::imwrite((root / "cam0/10.050.png").string(), image), "write test image");

    Write(root / "lidar0/10.000.pcd",
          "# .PCD v0.7\nVERSION 0.7\n"
          "FIELDS x y z intensity ring raw_timestamp\n"
          "SIZE 4 4 4 4 2 4\nTYPE F F F F U U\nCOUNT 1 1 1 1 1 1\n"
          "WIDTH 3\nHEIGHT 1\nPOINTS 3\nDATA ascii\n"
          "1 2 3 4 7 10\n"
          "nan 2 3 4 8 20\n"
          "4 5 6 7 9 25\n");

    Write(root / "camera.yaml",
          "intrinsic: {width: 3, height: 2, fx: 100, fy: 101, cx: 1, cy: 0.5}\n"
          "intrinsic_raw: {width: 3, height: 2, fx: 90, fy: 91, cx: 1.1, cy: 0.6}\n"
          "intrinsic_hal: {width: 1, height: 1, fx: 1, fy: 1, cx: 0, cy: 0}\n"
          "distortion: {model: BROWN_CONRADY, coefficients: [0.1, 0.2, 0.3, 0.4, 0.5]}\n");

    Write(root / "dataset.yaml",
          "schema_version: 1\n"
          "imus:\n"
          "  imu0:\n"
          "    path: imu.csv\n"
          "    delimiter: ','\n"
          "    columns: {timestamp: stamp, gyro_x: gx, gyro_y: gy, gyro_z: gz, accel_x: ax, accel_y: ay, accel_z: az}\n"
          "    units: {timestamp: s, angular_velocity: rad/s, acceleration: m/s^2}\n"
          "cameras:\n"
          "  cam0:\n"
          "    path: cam0\n"
          "    filename_timestamp: {unit: s}\n"
          "    image_geometry: UNDISTORTED\n"
          "    calibration: camera.yaml\n"
          "    shutter: {type: GLOBAL}\n"
          "lidars:\n"
          "  lidar0:\n"
          "    path: lidar0\n"
          "    filename_timestamp: {unit: s, reference: SCAN_START}\n"
          "    fields: {x: x, y: y, z: z, intensity: intensity, ring: ring, point_time: raw_timestamp}\n"
          "    point_time: {unit: 2us, reference: SCAN_START}\n");
    return root;
}

void TestReadsNativeFramesAndTimeWindows() {
    const auto root = MakeFixture();
    auto source = DirectoryDatasetSource::Open(root / "dataset.yaml", root);

    const auto imu = source->ReadIMU("imu0", TimeRange{10.005, 10.02});
    Require(imu.size() == 2, "IMU time-window selection is inclusive");
    Require(std::abs(imu.front()->GetGyro().x() - 2.0) < 1e-12, "IMU named columns");
    Require(std::abs(imu.back()->GetAcce().z() - 8.0) < 1e-12, "IMU SI values");

    const auto cameras = source->ReadCamera("cam0", TimeRange::All());
    Require(cameras.size() == 2, "camera files discovered");
    Require(cameras.front()->GetImage().cols == 3 && cameras.front()->GetImage().rows == 2,
            "camera image decoded with declared dimensions");
    Require(cameras.front()->GetId() == 0 && cameras.back()->GetId() == 1,
            "camera frame IDs are stable file-order indexes");
    const auto &camera = source->CameraInfo("cam0");
    Require(camera.geometry == CameraGeometry::UNDISTORTED, "explicit camera geometry");
    Require(camera.intrinsic.fx == 100.0, "UNDISTORTED selects intrinsic");
    Require(camera.intrinsic.distortion.empty(), "UNDISTORTED has zero distortion");

    const auto relativeManifest = fs::relative(root / "dataset.yaml", fs::current_path());
    const auto relativeSource = DirectoryDatasetSource::Open(relativeManifest);
    Require(relativeSource->Metadata().size() == source->Metadata().size(),
            "relative manifest paths open without duplicating their parent directory");

    const auto scans = source->ReadLiDAR("lidar0", TimeRange::All());
    Require(scans.size() == 1, "LiDAR files discovered");
    Require(scans.front()->GetScan()->size() == 2, "LiDAR NaN positions filtered");
    Require(std::abs(scans.front()->GetScan()->at(0).timestamp - 10.000020) < 1e-12,
            "2 microsecond point time scale");
    Require(std::abs(scans.front()->GetScan()->at(1).timestamp - 10.000050) < 1e-12,
            "point time is relative to scan start");
    Require(scans.front()->GetScan()->at(0).ring == 7 &&
                scans.front()->GetScan()->at(1).ring == 9,
            "LiDAR ring values are preserved after NaN filtering");

    const auto metadata = source->Metadata();
    Require(metadata.at("imu0").measured_rate_hz > 99.0, "measured IMU rate");
    Require(metadata.at("cam0").time_range.begin == 10.0, "metadata time range");
}

#ifdef IKALIBR_WITH_CEREAL
void TestIMUFrameSerializationCompatibility() {
    ns_ikalibr::IMUFrame original(12.5, Eigen::Vector3d(1.0, 2.0, 3.0),
                                  Eigen::Vector3d(4.0, 5.0, 6.0));
    std::stringstream buffer;
    {
        cereal::JSONOutputArchive archive(buffer);
        archive(cereal::make_nvp("frame", original));
    }
    ns_ikalibr::IMUFrame restored;
    {
        cereal::JSONInputArchive archive(buffer);
        archive(cereal::make_nvp("frame", restored));
    }
    Require(restored.GetTimestamp() == 12.5 && restored.GetGyro().isApprox(original.GetGyro()) &&
                restored.GetAcce().isApprox(original.GetAcce()),
            "IMUFrame preserves the existing cereal archive contract");
}
#endif

void TestRawCameraSelectsRawIntrinsicAndDistortion() {
    const auto root = MakeFixture();
    auto manifest = fs::path(root / "dataset.yaml");
    auto text = Read(manifest);
    const auto pos = text.find("UNDISTORTED");
    text.replace(pos, std::string("UNDISTORTED").size(), "RAW_DISTORTED");
    Write(manifest, text);

    auto source = DirectoryDatasetSource::Open(manifest, root);
    const auto &camera = source->CameraInfo("cam0");
    Require(camera.intrinsic.fx == 90.0, "RAW_DISTORTED selects intrinsic_raw");
    Require(camera.intrinsic.distortion.size() == 5, "Brown coefficients preserved");
    Require(camera.intrinsic.distortion.at(4) == 0.5, "coefficient order preserved");
}

void TestCameraGeometryIgnoresUnselectedCalibrationFields() {
    auto root = MakeFixture();
    auto calibration = root / "camera.yaml";
    auto text = Read(calibration);
    const auto rawBegin = text.find("intrinsic_raw:");
    const auto rawEnd = text.find('\n', rawBegin);
    text.replace(rawBegin, rawEnd - rawBegin, "intrinsic_raw: malformed-but-ignored");
    const auto halBegin = text.find("intrinsic_hal:");
    const auto halEnd = text.find('\n', halBegin);
    text.replace(halBegin, halEnd - halBegin, "intrinsic_hal: malformed-but-ignored");
    const auto distortionBegin = text.find("distortion:");
    text.replace(distortionBegin, text.find('\n', distortionBegin) - distortionBegin,
                 "distortion: malformed-but-ignored");
    Write(calibration, text);
    auto source = DirectoryDatasetSource::Open(root / "dataset.yaml", root);
    Require(source->CameraInfo("cam0").intrinsic.fx == 100.0,
            "UNDISTORTED ignores raw, HAL, and distortion fields");

    root = MakeFixture();
    auto manifest = root / "dataset.yaml";
    auto manifestText = Read(manifest);
    manifestText.replace(manifestText.find("UNDISTORTED"), std::string("UNDISTORTED").size(),
                         "RAW_DISTORTED");
    Write(manifest, manifestText);
    calibration = root / "camera.yaml";
    text = Read(calibration);
    const auto intrinsicBegin = text.find("intrinsic:");
    const auto intrinsicEnd = text.find('\n', intrinsicBegin);
    text.replace(intrinsicBegin, intrinsicEnd - intrinsicBegin, "intrinsic: malformed-but-ignored");
    const auto rawHalBegin = text.find("intrinsic_hal:");
    const auto rawHalEnd = text.find('\n', rawHalBegin);
    text.replace(rawHalBegin, rawHalEnd - rawHalBegin, "intrinsic_hal: malformed-but-ignored");
    Write(calibration, text);
    source = DirectoryDatasetSource::Open(manifest, root);
    Require(source->CameraInfo("cam0").intrinsic.fx == 90.0,
            "RAW_DISTORTED ignores undistorted and HAL fields");
}

void TestUnitsAndRollingEquidistantMetadata() {
    const auto root = MakeFixture();
    Write(root / "imu.csv",
          "stamp,gx,gy,gz,ax,ay,az\n"
          "10000,180,0,0,1,0,0\n"
          "10010,0,180,0,0,1,0\n");
    auto manifest = root / "dataset.yaml";
    auto text = Read(manifest);
    text.replace(text.find("timestamp: s, angular_velocity: rad/s, acceleration: m/s^2"),
                 std::string("timestamp: s, angular_velocity: rad/s, acceleration: m/s^2").size(),
                 "timestamp: ms, angular_velocity: deg/s, acceleration: g");
    text.replace(text.find("image_geometry: UNDISTORTED"),
                 std::string("image_geometry: UNDISTORTED").size(),
                 "image_geometry: RAW_DISTORTED");
    text.replace(text.find("shutter: {type: GLOBAL}"),
                 std::string("shutter: {type: GLOBAL}").size(),
                 "shutter: {type: ROLLING, timestamp_row: LAST, nominal_readout: {value: 20, unit: ms}}");
    Write(manifest, text);
    auto calibration = root / "camera.yaml";
    auto calibrationText = Read(calibration);
    calibrationText.replace(calibrationText.find("BROWN_CONRADY"),
                            std::string("BROWN_CONRADY").size(), "EQUIDISTANT");
    calibrationText.replace(calibrationText.find("[0.1, 0.2, 0.3, 0.4, 0.5]"),
                            std::string("[0.1, 0.2, 0.3, 0.4, 0.5]").size(),
                            "[0.1, 0.2, 0.3, 0.4]");
    Write(calibration, calibrationText);

    const auto source = DirectoryDatasetSource::Open(manifest, root);
    const auto imu = source->ReadIMU("imu0", TimeRange::All());
    Require(std::abs(imu.front()->GetTimestamp() - 10.0) < 1e-12,
            "millisecond IMU timestamps convert to seconds");
    Require(std::abs(imu.front()->GetGyro().x() - M_PI) < 1e-12,
            "degree-per-second IMU values convert to radians");
    Require(std::abs(imu.front()->GetAcce().x() - 9.80665) < 1e-12,
            "g IMU values convert to SI acceleration");
    const auto &camera = source->CameraInfo("cam0");
    Require(camera.intrinsic.distortion_model == ns_ikalibr::DistortionModel::EQUIDISTANT &&
                camera.intrinsic.distortion.size() == 4,
            "equidistant distortion mapping preserves four coefficients");
    Require(camera.shutter == ns_ikalibr::ShutterType::ROLLING &&
                camera.timestamp_row == ns_ikalibr::TimestampRow::LAST &&
                std::abs(camera.nominal_readout_seconds - 0.020) < 1e-12,
            "rolling-shutter row and nominal readout metadata are converted");
}

void TestRejectsAmbiguousCameraGeometry() {
    const auto root = MakeFixture();
    auto manifest = fs::path(root / "dataset.yaml");
    auto text = Read(manifest);
    const auto line = text.find("    image_geometry: UNDISTORTED\n");
    text.erase(line, std::string("    image_geometry: UNDISTORTED\n").size());
    Write(manifest, text);

    try {
        (void)DirectoryDatasetSource::Open(manifest, root);
        throw std::runtime_error("missing geometry was accepted");
    } catch (const ns_ikalibr::DatasetError &error) {
        Require(std::string(error.what()).find("image_geometry") != std::string::npos,
                "geometry diagnostic is actionable");
    }
}

void TestRejectsDistortionAndOrderingContracts() {
    auto root = MakeFixture();
    auto manifest = root / "dataset.yaml";
    auto manifestText = Read(manifest);
    auto geometry = manifestText.find("UNDISTORTED");
    manifestText.replace(geometry, std::string("UNDISTORTED").size(), "RAW_DISTORTED");
    Write(manifest, manifestText);
    auto calibration = root / "camera.yaml";
    auto calibrationText = Read(calibration);
    calibrationText.replace(calibrationText.find("[0.1, 0.2, 0.3, 0.4, 0.5]"),
                            std::string("[0.1, 0.2, 0.3, 0.4, 0.5]").size(),
                            "[0.1, 0.2]");
    Write(calibration, calibrationText);
    try {
        (void)DirectoryDatasetSource::Open(manifest, root);
        throw std::runtime_error("bad Brown coefficient count was accepted");
    } catch (const ns_ikalibr::DatasetError &error) {
        Require(std::string(error.what()).find("requires 5 coefficients") != std::string::npos,
                "coefficient-count diagnostic");
    }

    root = MakeFixture();
    manifest = root / "dataset.yaml";
    manifestText = Read(manifest);
    geometry = manifestText.find("UNDISTORTED");
    manifestText.replace(geometry, std::string("UNDISTORTED").size(), "RAW_DISTORTED");
    Write(manifest, manifestText);
    calibration = root / "camera.yaml";
    calibrationText = Read(calibration);
    calibrationText.replace(calibrationText.find("BROWN_CONRADY"),
                            std::string("BROWN_CONRADY").size(), "UNSUPPORTED_MODEL");
    Write(calibration, calibrationText);
    try {
        (void)DirectoryDatasetSource::Open(manifest, root);
        throw std::runtime_error("unsupported distortion model was accepted");
    } catch (const ns_ikalibr::DatasetError &error) {
        Require(std::string(error.what()).find("unsupported distortion model") != std::string::npos,
                "unsupported-model diagnostic");
    }

    root = MakeFixture();
    Write(root / "imu.csv",
          "stamp,gx,gy,gz,ax,ay,az\n"
          "10.00,1,2,3,4,5,6\n"
          "10.00,2,3,4,5,6,7\n");
    try {
        (void)DirectoryDatasetSource::Open(root / "dataset.yaml", root);
        throw std::runtime_error("duplicate IMU timestamps were accepted");
    } catch (const ns_ikalibr::DatasetError &error) {
        Require(std::string(error.what()).find("strictly increasing") != std::string::npos,
                "duplicate timestamp diagnostic");
    }

    root = MakeFixture();
    auto pcd = Read(root / "lidar0/10.000.pcd");
    pcd.replace(pcd.find("raw_timestamp"), std::string("raw_timestamp").size(), "other_time");
    Write(root / "lidar0/10.000.pcd", pcd);
    try {
        (void)DirectoryDatasetSource::Open(root / "dataset.yaml", root);
        throw std::runtime_error("missing declared PCD field was accepted");
    } catch (const ns_ikalibr::DatasetError &error) {
        Require(std::string(error.what()).find("missing declared field 'raw_timestamp'") !=
                    std::string::npos,
                "missing-PCD-field diagnostic");
    }
}

void TestRejectsDimensionFiniteAndOverlapContracts() {
    auto root = MakeFixture();
    auto calibration = root / "camera.yaml";
    auto calibrationText = Read(calibration);
    calibrationText.replace(calibrationText.find("width: 3"), std::string("width: 3").size(),
                            "width: 4");
    Write(calibration, calibrationText);
    try {
        (void)DirectoryDatasetSource::Open(root / "dataset.yaml", root);
        throw std::runtime_error("inconsistent image dimensions were accepted");
    } catch (const ns_ikalibr::DatasetError &error) {
        Require(std::string(error.what()).find("do not match selected intrinsic dimensions") !=
                    std::string::npos,
                "image-dimension diagnostic");
    }

    root = MakeFixture();
    auto imuText = Read(root / "imu.csv");
    imuText.replace(imuText.find("10.01,2"), std::string("10.01,2").size(), "10.01,nan");
    Write(root / "imu.csv", imuText);
    try {
        (void)DirectoryDatasetSource::Open(root / "dataset.yaml", root);
        throw std::runtime_error("non-finite IMU data were accepted");
    } catch (const ns_ikalibr::DatasetError &error) {
        Require(std::string(error.what()).find("finite number") != std::string::npos,
                "non-finite table diagnostic");
    }

    root = MakeFixture();
    auto manifestText = Read(root / "dataset.yaml");
    manifestText.replace(manifestText.find("  cam0:\n"), std::string("  cam0:\n").size(),
                         "  imu0:\n");
    Write(root / "dataset.yaml", manifestText);
    try {
        (void)DirectoryDatasetSource::Open(root / "dataset.yaml", root);
        throw std::runtime_error("duplicate cross-kind sensor id was accepted");
    } catch (const ns_ikalibr::DatasetError &error) {
        Require(std::string(error.what()).find("duplicate sensor id 'imu0'") != std::string::npos,
                "cross-kind duplicate sensor diagnostic");
    }

    root = MakeFixture();
    fs::rename(root / "cam0/10.000.png", root / "cam0/20.000.png");
    fs::rename(root / "cam0/10.050.png", root / "cam0/20.050.png");
    Write(root / "joint.yaml",
          "schema_version: 1\n"
          "dataset_manifest: dataset.yaml\n"
          "workflow: JOINT_LIDAR_CAMERA_IMU\n"
          "sensors: {imus: [imu0], cameras: [cam0], lidars: [lidar0]}\n");
    const auto source = DirectoryDatasetSource::Open(root / "dataset.yaml", root);
    const auto report =
        PreflightValidator::Validate(*source, WorkflowProfile::Load(root / "joint.yaml"));
    Require(!report.Ok() && report.Format().find("no common timestamp overlap") != std::string::npos,
            "common-overlap diagnostic");
}

void TestWorkflowContractsAndDiagnostics() {
    const auto root = MakeFixture();
    auto source = DirectoryDatasetSource::Open(root / "dataset.yaml", root);

    Write(root / "joint.yaml",
          "schema_version: 1\n"
          "dataset_manifest: dataset.yaml\n"
          "workflow: JOINT_LIDAR_CAMERA_IMU\n"
          "sensors: {imus: [imu0], cameras: [cam0], lidars: [lidar0]}\n");
    auto report = PreflightValidator::Validate(*source, WorkflowProfile::Load(root / "joint.yaml"));
    Require(report.Ok(), "joint workflow accepts one IMU, camera, and LiDAR");
    Require(!report.warnings.empty(), "planar-motion observability is a warning");

    Write(root / "multi-lidar.yaml",
          "schema_version: 1\n"
          "dataset_manifest: dataset.yaml\n"
          "workflow: MULTI_LIDAR_IMU\n"
          "sensors: {imus: [imu0], cameras: [], lidars: [lidar0]}\n");
    report = PreflightValidator::Validate(*source, WorkflowProfile::Load(root / "multi-lidar.yaml"));
    Require(!report.Ok() && report.Format().find("at least two LiDARs") != std::string::npos,
            "multi-LiDAR workflow requirement is actionable");

    Write(root / "imu-intrinsic.yaml",
          "schema_version: 1\n"
          "dataset_manifest: dataset.yaml\n"
          "workflow: IMU_INTRINSIC\n"
          "sensors: {imus: [imu0], cameras: [], lidars: []}\n"
          "static_intervals:\n"
          "  - {imu: imu0, begin: 10.000, end: 10.010, gravity_direction: [1, 0, 0]}\n"
          "  - {imu: imu0, begin: 10.000, end: 10.010, gravity_direction: [-1, 0, 0]}\n"
          "  - {imu: imu0, begin: 10.000, end: 10.010, gravity_direction: [0, 1, 0]}\n"
          "  - {imu: imu0, begin: 10.000, end: 10.010, gravity_direction: [0, -1, 0]}\n"
          "  - {imu: imu0, begin: 10.000, end: 10.010, gravity_direction: [0, 0, 1]}\n"
          "  - {imu: imu0, begin: 10.000, end: 10.010, gravity_direction: [0, 0, -1]}\n");
    report = PreflightValidator::Validate(*source, WorkflowProfile::Load(root / "imu-intrinsic.yaml"));
    Require(report.Ok(), "six-position IMU intrinsic profile passes");

    auto twoImuManifest = Read(root / "dataset.yaml");
    const auto cameraSection = twoImuManifest.find("cameras:\n");
    Require(cameraSection != std::string::npos, "fixture camera section exists");
    twoImuManifest.insert(
        cameraSection,
        "  imu1:\n"
        "    path: imu.csv\n"
        "    delimiter: ','\n"
        "    columns: {timestamp: stamp, gyro_x: gx, gyro_y: gy, gyro_z: gz, accel_x: ax, accel_y: ay, accel_z: az}\n"
        "    units: {timestamp: s, angular_velocity: rad/s, acceleration: m/s^2}\n");
    Write(root / "two-imu-dataset.yaml", twoImuManifest);
    auto twoImuProfile = Read(root / "imu-intrinsic.yaml");
    const auto manifestField = twoImuProfile.find("dataset_manifest: dataset.yaml");
    twoImuProfile.replace(manifestField, std::string("dataset_manifest: dataset.yaml").size(),
                          "dataset_manifest: two-imu-dataset.yaml");
    const auto imuSelection = twoImuProfile.find("imus: [imu0]");
    twoImuProfile.replace(imuSelection, std::string("imus: [imu0]").size(),
                          "imus: [imu0, imu1]");
    Write(root / "two-imu-intrinsic.yaml", twoImuProfile);
    const auto twoImuSource =
        DirectoryDatasetSource::Open(root / "two-imu-dataset.yaml", root);
    report = PreflightValidator::Validate(
        *twoImuSource, WorkflowProfile::Load(root / "two-imu-intrinsic.yaml"));
    Require(!report.Ok() && report.Format().find("exactly one selected IMU") != std::string::npos,
            "IMU intrinsic rejects ambiguous multiple-IMU selection");

    Write(root / "bad-prior.yaml",
          "schema_version: 1\n"
          "dataset_manifest: dataset.yaml\n"
          "workflow: JOINT_LIDAR_CAMERA_IMU\n"
          "sensors: {imus: [imu0], cameras: [cam0], lidars: [lidar0]}\n"
          "solver: {use_evaluation_extrinsics_as_priors: true}\n");
    try {
        (void)WorkflowProfile::Load(root / "bad-prior.yaml");
        throw std::runtime_error("evaluation extrinsics were accepted as solver priors");
    } catch (const ns_ikalibr::DatasetError &error) {
        Require(std::string(error.what()).find("evaluation extrinsics") != std::string::npos,
                "evaluation-only extrinsic diagnostic");
    }

    Write(root / "unknown-solver-field.yaml",
          "schema_version: 1\n"
          "dataset_manifest: dataset.yaml\n"
          "workflow: JOINT_LIDAR_CAMERA_IMU\n"
          "sensors: {imus: [imu0], cameras: [cam0], lidars: [lidar0]}\n"
          "solver: {camera_weight: 50.0}\n");
    try {
        (void)WorkflowProfile::Load(root / "unknown-solver-field.yaml");
        throw std::runtime_error("unknown solver profile field was silently ignored");
    } catch (const ns_ikalibr::DatasetError &error) {
        Require(std::string(error.what()).find("unsupported field 'camera_weight'") !=
                    std::string::npos,
                "unknown solver field diagnostic");
    }
}

void TestStandaloneCLIValidation() {
    const auto root = MakeFixture();
    Write(root / "joint.yaml",
          "schema_version: 1\n"
          "dataset_manifest: dataset.yaml\n"
          "workflow: JOINT_LIDAR_CAMERA_IMU\n"
          "sensors: {imus: [imu0], cameras: [cam0], lidars: [lidar0]}\n");
    std::ostringstream output;
    std::ostringstream errors;
    const std::vector<std::string> args = {"ikalibr_prog", "--config",
                                           (root / "joint.yaml").string(), "--dataset-root",
                                           root.string(), "--validate-only"};
    Require(ns_ikalibr::RunStandaloneDatasetCLI(args, output, errors, false) == 0,
            "standalone validate-only CLI succeeds");
    Require(output.str().find("validation passed") != std::string::npos,
            "CLI reports validation outcome");
    Require(output.str().find("imu0") != std::string::npos,
            "CLI reports selected sensor metadata");

    output.str("");
    errors.str("");
    bool runnerCalled = false;
    const std::vector<std::string> runArgs = {"ikalibr_prog", "--config",
                                              (root / "joint.yaml").string(), "--dataset-root",
                                              root.string()};
    const auto runResult = ns_ikalibr::RunStandaloneDatasetCLI(
        runArgs, output, errors, false,
        [&](const ns_ikalibr::WorkflowProfile &,
            const ns_ikalibr::DatasetSource::Ptr &,
            const fs::path &,
            std::ostream &,
            std::ostream &) {
            runnerCalled = true;
            return 17;
        });
    Require(runResult == 17 && runnerCalled,
            "non-validation CLI hands the validated source to the calibration engine");

    output.str("");
    errors.str("");
    Require(ns_ikalibr::RunStandaloneDatasetCLI({"ikalibr_prog", "--validate-only"}, output,
                                                 errors, false) == 2,
            "CLI rejects missing config");
    Require(errors.str().find("--config") != std::string::npos,
            "CLI missing-config diagnostic is actionable");
}

}  // namespace

int main() {
    try {
        TestReadsNativeFramesAndTimeWindows();
#ifdef IKALIBR_WITH_CEREAL
        TestIMUFrameSerializationCompatibility();
#endif
        TestRawCameraSelectsRawIntrinsicAndDistortion();
        TestCameraGeometryIgnoresUnselectedCalibrationFields();
        TestUnitsAndRollingEquidistantMetadata();
        TestRejectsAmbiguousCameraGeometry();
        TestRejectsDistortionAndOrderingContracts();
        TestRejectsDimensionFiniteAndOverlapContracts();
        TestWorkflowContractsAndDiagnostics();
        TestStandaloneCLIValidation();
        std::cout << "dataset source tests passed\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
