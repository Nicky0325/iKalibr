#include "dataset/directory_dataset_source.h"

#include <yaml-cpp/yaml.h>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <pcl/PCLPointCloud2.h>
#include <pcl/io/pcd_io.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <fstream>
#include <set>
#include <sstream>
#include <unordered_map>

namespace fs = std::filesystem;

namespace ns_ikalibr {
namespace {

template <typename T>
T Required(const YAML::Node &node, const std::string &key, const std::string &where) {
    if (!node[key]) {
        throw DatasetError(where + ": missing required field '" + key + "'");
    }
    try {
        return node[key].as<T>();
    } catch (const YAML::Exception &error) {
        throw DatasetError(where + ": invalid field '" + key + "': " + error.what());
    }
}

YAML::Node RequiredNode(const YAML::Node &node,
                        const std::string &key,
                        const std::string &where) {
    if (!node[key]) {
        throw DatasetError(where + ": missing required field '" + key + "'");
    }
    return node[key];
}

fs::path Resolve(const fs::path &root, const std::string &value, const std::string &where) {
    fs::path path(value);
    if (path.is_relative()) {
        path = root / path;
    }
    if (!fs::exists(path)) {
        throw DatasetError(where + ": path does not exist: " + path.string());
    }
    return fs::weakly_canonical(path);
}

std::string Trim(std::string value) {
    const auto first = std::find_if_not(value.begin(), value.end(), [](unsigned char ch) {
        return std::isspace(ch) != 0;
    });
    const auto last = std::find_if_not(value.rbegin(), value.rend(), [](unsigned char ch) {
                          return std::isspace(ch) != 0;
                      }).base();
    return first < last ? std::string(first, last) : std::string();
}

std::vector<std::string> Split(const std::string &line, char delimiter) {
    std::vector<std::string> values;
    std::stringstream stream(line);
    std::string value;
    while (std::getline(stream, value, delimiter)) {
        values.push_back(Trim(value));
    }
    if (!line.empty() && line.back() == delimiter) {
        values.emplace_back();
    }
    return values;
}

double ParseFinite(const std::string &value, const std::string &where) {
    std::size_t used = 0;
    double parsed{};
    try {
        parsed = std::stod(value, &used);
    } catch (const std::exception &) {
        throw DatasetError(where + ": expected a number, got '" + value + "'");
    }
    if (used != value.size() || !std::isfinite(parsed)) {
        throw DatasetError(where + ": expected a finite number, got '" + value + "'");
    }
    return parsed;
}

double TimeScale(const std::string &unit, const std::string &where) {
    if (unit == "s") return 1.0;
    if (unit == "ms") return 1e-3;
    if (unit == "us" || unit == "µs") return 1e-6;
    if (unit == "ns") return 1e-9;
    if (unit == "2us" || unit == "2µs") return 2e-6;
    throw DatasetError(where + ": unsupported time unit '" + unit + "'");
}

double GyroScale(const std::string &unit, const std::string &where) {
    if (unit == "rad/s") return 1.0;
    if (unit == "deg/s") return M_PI / 180.0;
    throw DatasetError(where + ": unsupported angular_velocity unit '" + unit + "'");
}

double AccelScale(const std::string &unit, const std::string &where) {
    if (unit == "m/s^2" || unit == "m/s2") return 1.0;
    if (unit == "g") return 9.80665;
    if (unit == "-g") return -9.80665;
    throw DatasetError(where + ": unsupported acceleration unit '" + unit + "'");
}

double Rate(const std::vector<double> &timestamps) {
    if (timestamps.size() < 2 || timestamps.back() <= timestamps.front()) return 0.0;
    return static_cast<double>(timestamps.size() - 1) /
           (timestamps.back() - timestamps.front());
}

void CheckStrictlyOrdered(const std::vector<double> &timestamps, const std::string &where) {
    for (std::size_t index = 1; index < timestamps.size(); ++index) {
        if (timestamps[index] <= timestamps[index - 1]) {
            throw DatasetError(where + ": timestamps must be strictly increasing; duplicate or "
                                 "out-of-order value " +
                               std::to_string(timestamps[index]));
        }
    }
}

double FilenameTimestamp(const fs::path &path, double scale, const std::string &where) {
    return ParseFinite(path.stem().string(), where + " filename '" + path.filename().string() +
                                                   "'") *
           scale;
}

std::vector<std::pair<double, fs::path>> TimestampedFiles(const fs::path &directory,
                                                          double scale,
                                                          const std::set<std::string> &extensions,
                                                          const std::string &where) {
    if (!fs::is_directory(directory)) {
        throw DatasetError(where + ": expected a directory: " + directory.string());
    }
    std::vector<std::pair<double, fs::path>> files;
    for (const auto &entry : fs::directory_iterator(directory)) {
        if (!entry.is_regular_file()) continue;
        auto extension = entry.path().extension().string();
        std::transform(extension.begin(), extension.end(), extension.begin(), ::tolower);
        if (extensions.count(extension) == 0) continue;
        files.emplace_back(FilenameTimestamp(entry.path(), scale, where), entry.path());
    }
    std::sort(files.begin(), files.end(), [](const auto &lhs, const auto &rhs) {
        return lhs.first < rhs.first;
    });
    if (files.empty()) {
        throw DatasetError(where + ": no supported files found in " + directory.string());
    }
    std::vector<double> timestamps;
    timestamps.reserve(files.size());
    for (const auto &file : files) timestamps.push_back(file.first);
    CheckStrictlyOrdered(timestamps, where);
    return files;
}

CameraGeometry ParseGeometry(const YAML::Node &camera, const std::string &where) {
    const auto value = Required<std::string>(camera, "image_geometry", where);
    if (value == "UNDISTORTED") return CameraGeometry::UNDISTORTED;
    if (value == "RAW_DISTORTED") return CameraGeometry::RAW_DISTORTED;
    throw DatasetError(where + ": image_geometry must be UNDISTORTED or RAW_DISTORTED, got '" +
                       value + "'");
}

CameraIntrinsic ParseIntrinsicNode(const YAML::Node &node, const std::string &where) {
    CameraIntrinsic intrinsic;
    if (node.IsMap()) {
        intrinsic.width = Required<int>(node, "width", where);
        intrinsic.height = Required<int>(node, "height", where);
        intrinsic.fx = Required<double>(node, "fx", where);
        intrinsic.fy = Required<double>(node, "fy", where);
        intrinsic.cx = Required<double>(node, "cx", where);
        intrinsic.cy = Required<double>(node, "cy", where);
    } else {
        throw DatasetError(where + ": intrinsic field must be a map");
    }
    if (intrinsic.width <= 0 || intrinsic.height <= 0 || !(intrinsic.fx > 0.0) ||
        !(intrinsic.fy > 0.0) || !std::isfinite(intrinsic.fx) ||
        !std::isfinite(intrinsic.fy) || !std::isfinite(intrinsic.cx) ||
        !std::isfinite(intrinsic.cy)) {
        throw DatasetError(where + ": dimensions and focal lengths must be positive and finite");
    }
    return intrinsic;
}

DistortionModel ParseDistortionModel(const std::string &model, const std::string &where) {
    if (model == "BROWN_CONRADY" || model == "PINHOLE_BROWN" ||
        model == "pinhole_brown_t2") {
        return DistortionModel::BROWN_CONRADY;
    }
    if (model == "EQUIDISTANT" || model == "FISHEYE" || model == "pinhole_fisheye") {
        return DistortionModel::EQUIDISTANT;
    }
    throw DatasetError(where + ": unsupported distortion model '" + model + "'");
}

CameraMetadata ParseCameraMetadata(const YAML::Node &camera,
                                   const fs::path &calibrationRoot,
                                   const std::string &where) {
    CameraMetadata result;
    result.geometry = ParseGeometry(camera, where);
    const auto calibrationPath = Resolve(calibrationRoot, Required<std::string>(camera, "calibration", where),
                                         where + ".calibration");
    YAML::Node calibration;
    try {
        calibration = YAML::LoadFile(calibrationPath.string());
    } catch (const YAML::Exception &error) {
        throw DatasetError(where + ": cannot parse calibration file: " + error.what());
    }

    if (result.geometry == CameraGeometry::UNDISTORTED) {
        result.intrinsic = ParseIntrinsicNode(
            RequiredNode(calibration, "intrinsic", where + ".calibration"),
            where + ".calibration.intrinsic");
        result.intrinsic.distortion_model = DistortionModel::NONE;
        result.intrinsic.distortion.clear();
    } else {
        result.intrinsic = ParseIntrinsicNode(
            RequiredNode(calibration, "intrinsic_raw", where + ".calibration"),
            where + ".calibration.intrinsic_raw");
        const auto distortion = RequiredNode(calibration, "distortion", where + ".calibration");
        result.intrinsic.distortion_model = ParseDistortionModel(
            Required<std::string>(distortion, "model", where + ".calibration.distortion"),
            where + ".calibration.distortion");
        result.intrinsic.distortion =
            Required<std::vector<double>>(distortion, "coefficients",
                                          where + ".calibration.distortion");
        const std::size_t expected = result.intrinsic.distortion_model ==
                                             DistortionModel::BROWN_CONRADY
                                         ? 5
                                         : 4;
        if (result.intrinsic.distortion.size() != expected) {
            throw DatasetError(where + ": distortion model requires " +
                               std::to_string(expected) + " coefficients, got " +
                               std::to_string(result.intrinsic.distortion.size()));
        }
        if (!std::all_of(result.intrinsic.distortion.begin(), result.intrinsic.distortion.end(),
                         [](double value) { return std::isfinite(value); })) {
            throw DatasetError(where + ": distortion coefficients must be finite");
        }
    }

    const auto shutter = RequiredNode(camera, "shutter", where);
    const auto shutterType = Required<std::string>(shutter, "type", where + ".shutter");
    if (shutterType == "GLOBAL") {
        result.shutter = ShutterType::GLOBAL;
        if (shutter["timestamp_row"] || shutter["nominal_readout"]) {
            throw DatasetError(where +
                               ": GLOBAL shutter must not declare timestamp_row or nominal_readout");
        }
    } else if (shutterType == "ROLLING") {
        result.shutter = ShutterType::ROLLING;
        const auto row = Required<std::string>(shutter, "timestamp_row", where + ".shutter");
        if (row == "FIRST") result.timestamp_row = TimestampRow::FIRST;
        else if (row == "MIDDLE") result.timestamp_row = TimestampRow::MIDDLE;
        else if (row == "LAST") result.timestamp_row = TimestampRow::LAST;
        else throw DatasetError(where + ": timestamp_row must be FIRST, MIDDLE, or LAST");
        const auto readout = RequiredNode(shutter, "nominal_readout", where + ".shutter");
        result.nominal_readout_seconds =
            Required<double>(readout, "value", where + ".shutter.nominal_readout") *
            TimeScale(Required<std::string>(readout, "unit",
                                            where + ".shutter.nominal_readout"),
                      where + ".shutter.nominal_readout");
        if (!(result.nominal_readout_seconds > 0.0) ||
            !std::isfinite(result.nominal_readout_seconds)) {
            throw DatasetError(where + ": nominal rolling-shutter readout must be positive");
        }
    } else {
        throw DatasetError(where + ": shutter.type must be GLOBAL or ROLLING");
    }
    return result;
}

const pcl::PCLPointField &Field(const pcl::PCLPointCloud2 &cloud,
                               const std::string &name,
                               const std::string &where) {
    const auto iterator = std::find_if(cloud.fields.begin(), cloud.fields.end(),
                                       [&](const auto &field) { return field.name == name; });
    if (iterator == cloud.fields.end()) {
        throw DatasetError(where + ": PCD is missing declared field '" + name + "'");
    }
    if (iterator->count != 1) {
        throw DatasetError(where + ": PCD field '" + name + "' must have COUNT 1");
    }
    return *iterator;
}

double Scalar(const std::uint8_t *point,
              const pcl::PCLPointField &field,
              const std::string &where) {
    const auto *data = point + field.offset;
#define IKALIBR_READ_PCL_SCALAR(type) \
    {                                \
        type value{};                \
        std::memcpy(&value, data, sizeof(value)); \
        return static_cast<double>(value);         \
    }
    switch (field.datatype) {
        case pcl::PCLPointField::INT8: IKALIBR_READ_PCL_SCALAR(std::int8_t)
        case pcl::PCLPointField::UINT8: IKALIBR_READ_PCL_SCALAR(std::uint8_t)
        case pcl::PCLPointField::INT16: IKALIBR_READ_PCL_SCALAR(std::int16_t)
        case pcl::PCLPointField::UINT16: IKALIBR_READ_PCL_SCALAR(std::uint16_t)
        case pcl::PCLPointField::INT32: IKALIBR_READ_PCL_SCALAR(std::int32_t)
        case pcl::PCLPointField::UINT32: IKALIBR_READ_PCL_SCALAR(std::uint32_t)
        case pcl::PCLPointField::FLOAT32: IKALIBR_READ_PCL_SCALAR(float)
        case pcl::PCLPointField::FLOAT64: IKALIBR_READ_PCL_SCALAR(double)
        default: throw DatasetError(where + ": unsupported PCD field datatype");
    }
#undef IKALIBR_READ_PCL_SCALAR
}

}  // namespace

struct DirectoryDatasetSource::Impl {
    struct IMUSpec {
        std::vector<IMUFrame::Ptr> frames;
    };
    struct CameraSpec {
        std::vector<std::pair<double, fs::path>> files;
        CameraMetadata metadata;
    };
    struct LiDARSpec {
        std::vector<std::pair<double, fs::path>> files;
        std::string x;
        std::string y;
        std::string z;
        std::string intensity;
        std::string ring;
        std::string point_time;
        double point_time_scale{};
    };

    std::map<std::string, IMUSpec> imus;
    std::map<std::string, CameraSpec> cameras;
    std::map<std::string, LiDARSpec> lidars;
    std::map<std::string, SensorMetadata> metadata;
};

DirectoryDatasetSource::DirectoryDatasetSource(std::shared_ptr<Impl> impl)
    : _impl(std::move(impl)) {}

DirectoryDatasetSource::Ptr DirectoryDatasetSource::Open(const fs::path &manifest,
                                                         const fs::path &datasetRoot) {
    fs::path manifestPath;
    fs::path root;
    if (datasetRoot.empty()) {
        manifestPath = manifest.is_absolute() ? manifest : fs::absolute(manifest);
        root = manifestPath.parent_path();
    } else {
        root = fs::weakly_canonical(datasetRoot);
        manifestPath = manifest.is_absolute() ? manifest : root / manifest;
    }
    manifestPath = fs::weakly_canonical(manifestPath);
    root = fs::weakly_canonical(root.empty() ? fs::current_path() : root);
    if (!fs::exists(manifestPath)) {
        throw DatasetError("dataset manifest does not exist: " + manifestPath.string());
    }

    YAML::Node document;
    try {
        document = YAML::LoadFile(manifestPath.string());
    } catch (const YAML::Exception &error) {
        throw DatasetError("cannot parse dataset manifest: " + std::string(error.what()));
    }
    const auto version = Required<int>(document, "schema_version", "dataset");
    if (version != 1) {
        throw DatasetError("dataset.schema_version: supported version is 1, got " +
                           std::to_string(version));
    }

    auto impl = std::make_shared<Impl>();
    if (document["imus"]) {
        if (!document["imus"].IsMap()) throw DatasetError("dataset.imus must be a map");
        for (const auto &entry : document["imus"]) {
            const auto id = entry.first.as<std::string>();
            if (id.empty()) throw DatasetError("dataset.imus contains an empty sensor id");
            if (impl->metadata.count(id) != 0) {
                throw DatasetError("dataset: duplicate sensor id '" + id + "'");
            }
            const auto node = entry.second;
            const auto where = "dataset.imus." + id;
            const auto path = Resolve(root, Required<std::string>(node, "path", where), where);
            const auto delimiterText = Required<std::string>(node, "delimiter", where);
            if (delimiterText.size() != 1) {
                throw DatasetError(where + ": delimiter must be exactly one character");
            }
            const auto columns = RequiredNode(node, "columns", where);
            const std::vector<std::string> roles = {"timestamp", "gyro_x", "gyro_y", "gyro_z",
                                                    "accel_x", "accel_y", "accel_z"};
            std::map<std::string, std::string> names;
            std::set<std::string> selectedColumns;
            for (const auto &role : roles) {
                names[role] = Required<std::string>(columns, role, where);
                if (!selectedColumns.insert(names[role]).second) {
                    throw DatasetError(where + ": multiple IMU roles select column '" +
                                       names[role] + "'");
                }
            }
            const auto units = RequiredNode(node, "units", where);
            const auto timeScale = TimeScale(Required<std::string>(units, "timestamp", where), where);
            const auto gyroScale =
                GyroScale(Required<std::string>(units, "angular_velocity", where), where);
            const auto accelScale =
                AccelScale(Required<std::string>(units, "acceleration", where), where);

            std::ifstream stream(path);
            if (!stream) throw DatasetError(where + ": cannot open " + path.string());
            std::string line;
            if (!std::getline(stream, line)) throw DatasetError(where + ": table is empty");
            const auto header = Split(line, delimiterText.front());
            std::map<std::string, std::size_t> indexes;
            for (const auto &role : roles) {
                const auto iterator = std::find(header.begin(), header.end(), names.at(role));
                if (iterator == header.end()) {
                    throw DatasetError(where + ": table is missing declared column '" +
                                       names.at(role) + "'");
                }
                indexes[role] = static_cast<std::size_t>(iterator - header.begin());
            }
            auto &frames = impl->imus[id].frames;
            std::size_t row = 1;
            while (std::getline(stream, line)) {
                ++row;
                if (Trim(line).empty()) continue;
                const auto values = Split(line, delimiterText.front());
                if (values.size() != header.size()) {
                    throw DatasetError(where + ": row " + std::to_string(row) + " has " +
                                       std::to_string(values.size()) + " fields; expected " +
                                       std::to_string(header.size()));
                }
                const auto at = [&](const std::string &role) {
                    return ParseFinite(values.at(indexes.at(role)), where + " row " +
                                                                    std::to_string(row));
                };
                frames.push_back(IMUFrame::Create(
                    at("timestamp") * timeScale,
                    Eigen::Vector3d(at("gyro_x"), at("gyro_y"), at("gyro_z")) * gyroScale,
                    Eigen::Vector3d(at("accel_x"), at("accel_y"), at("accel_z")) * accelScale));
            }
            if (frames.empty()) throw DatasetError(where + ": table has no data rows");
            std::vector<double> timestamps;
            for (const auto &frame : frames) timestamps.push_back(frame->GetTimestamp());
            CheckStrictlyOrdered(timestamps, where);
            impl->metadata[id] = {id, SensorKind::IMU, frames.size(),
                                  {timestamps.front(), timestamps.back()}, Rate(timestamps)};
        }
    }

    if (document["cameras"]) {
        if (!document["cameras"].IsMap()) throw DatasetError("dataset.cameras must be a map");
        for (const auto &entry : document["cameras"]) {
            const auto id = entry.first.as<std::string>();
            if (id.empty()) throw DatasetError("dataset.cameras contains an empty sensor id");
            if (impl->metadata.count(id) != 0) {
                throw DatasetError("dataset: duplicate sensor id '" + id + "'");
            }
            const auto node = entry.second;
            const auto where = "dataset.cameras." + id;
            const auto path = Resolve(root, Required<std::string>(node, "path", where), where);
            const auto timestamp = RequiredNode(node, "filename_timestamp", where);
            const auto scale = TimeScale(Required<std::string>(timestamp, "unit", where), where);
            auto &spec = impl->cameras[id];
            spec.metadata = ParseCameraMetadata(node, manifestPath.parent_path(), where);
            spec.files = TimestampedFiles(path, scale,
                                          {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"},
                                          where);
            for (const auto &[stamp, imagePath] : spec.files) {
                const auto image = cv::imread(imagePath.string(), cv::IMREAD_UNCHANGED);
                if (image.empty()) throw DatasetError(where + ": cannot decode " + imagePath.string());
                if (image.cols != spec.metadata.intrinsic.width ||
                    image.rows != spec.metadata.intrinsic.height) {
                    throw DatasetError(where + ": image dimensions " + std::to_string(image.cols) +
                                       "x" + std::to_string(image.rows) +
                                       " do not match selected intrinsic dimensions " +
                                       std::to_string(spec.metadata.intrinsic.width) + "x" +
                                       std::to_string(spec.metadata.intrinsic.height) + " in " +
                                       imagePath.string());
                }
            }
            std::vector<double> timestamps;
            for (const auto &file : spec.files) timestamps.push_back(file.first);
            impl->metadata[id] = {id, SensorKind::CAMERA, spec.files.size(),
                                  {timestamps.front(), timestamps.back()}, Rate(timestamps)};
        }
    }

    if (document["lidars"]) {
        if (!document["lidars"].IsMap()) throw DatasetError("dataset.lidars must be a map");
        for (const auto &entry : document["lidars"]) {
            const auto id = entry.first.as<std::string>();
            if (id.empty()) throw DatasetError("dataset.lidars contains an empty sensor id");
            if (impl->metadata.count(id) != 0) {
                throw DatasetError("dataset: duplicate sensor id '" + id + "'");
            }
            const auto node = entry.second;
            const auto where = "dataset.lidars." + id;
            const auto path = Resolve(root, Required<std::string>(node, "path", where), where);
            const auto timestamp = RequiredNode(node, "filename_timestamp", where);
            if (Required<std::string>(timestamp, "reference", where) != "SCAN_START") {
                throw DatasetError(where + ": filename_timestamp.reference must be SCAN_START");
            }
            const auto scale = TimeScale(Required<std::string>(timestamp, "unit", where), where);
            auto &spec = impl->lidars[id];
            spec.files = TimestampedFiles(path, scale, {".pcd"}, where);
            const auto fields = RequiredNode(node, "fields", where);
            spec.x = Required<std::string>(fields, "x", where);
            spec.y = Required<std::string>(fields, "y", where);
            spec.z = Required<std::string>(fields, "z", where);
            spec.point_time = Required<std::string>(fields, "point_time", where);
            if (fields["intensity"]) spec.intensity = fields["intensity"].as<std::string>();
            if (fields["ring"]) spec.ring = fields["ring"].as<std::string>();
            std::set<std::string> selectedFields{spec.x, spec.y, spec.z, spec.point_time};
            const std::size_t mappedFieldCount = 4U + (!spec.intensity.empty() ? 1U : 0U) +
                                                 (!spec.ring.empty() ? 1U : 0U);
            if (!spec.intensity.empty()) selectedFields.insert(spec.intensity);
            if (!spec.ring.empty()) selectedFields.insert(spec.ring);
            if (selectedFields.size() != mappedFieldCount) {
                throw DatasetError(where + ": point-field roles must map to distinct PCD fields");
            }
            const auto pointTime = RequiredNode(node, "point_time", where);
            if (Required<std::string>(pointTime, "reference", where) != "SCAN_START") {
                throw DatasetError(where + ": point_time.reference must be SCAN_START");
            }
            spec.point_time_scale =
                TimeScale(Required<std::string>(pointTime, "unit", where), where);

            for (const auto &[stamp, pcdPath] : spec.files) {
                pcl::PCLPointCloud2 cloud;
                pcl::PCDReader reader;
                if (reader.readHeader(pcdPath.string(), cloud) != 0) {
                    throw DatasetError(where + ": cannot read PCD header " + pcdPath.string());
                }
                (void)Field(cloud, spec.x, where);
                (void)Field(cloud, spec.y, where);
                (void)Field(cloud, spec.z, where);
                (void)Field(cloud, spec.point_time, where);
                if (!spec.intensity.empty()) (void)Field(cloud, spec.intensity, where);
                if (!spec.ring.empty()) (void)Field(cloud, spec.ring, where);
            }
            std::vector<double> timestamps;
            for (const auto &file : spec.files) timestamps.push_back(file.first);
            impl->metadata[id] = {id, SensorKind::LIDAR, spec.files.size(),
                                  {timestamps.front(), timestamps.back()}, Rate(timestamps)};
        }
    }

    if (impl->metadata.empty()) throw DatasetError("dataset: no sensors declared");
    return Ptr(new DirectoryDatasetSource(std::move(impl)));
}

const std::map<std::string, SensorMetadata> &DirectoryDatasetSource::Metadata() const {
    return _impl->metadata;
}

const CameraMetadata &DirectoryDatasetSource::CameraInfo(const std::string &id) const {
    const auto iterator = _impl->cameras.find(id);
    if (iterator == _impl->cameras.end()) throw DatasetError("unknown camera '" + id + "'");
    return iterator->second.metadata;
}

std::vector<IMUFrame::Ptr> DirectoryDatasetSource::ReadIMU(const std::string &id,
                                                           TimeRange range) const {
    const auto iterator = _impl->imus.find(id);
    if (iterator == _impl->imus.end()) throw DatasetError("unknown IMU '" + id + "'");
    std::vector<IMUFrame::Ptr> output;
    for (const auto &frame : iterator->second.frames) {
        if (range.Contains(frame->GetTimestamp())) output.push_back(frame);
    }
    return output;
}

std::vector<CameraFrame::Ptr> DirectoryDatasetSource::ReadCamera(const std::string &id,
                                                                 TimeRange range) const {
    const auto iterator = _impl->cameras.find(id);
    if (iterator == _impl->cameras.end()) throw DatasetError("unknown camera '" + id + "'");
    std::vector<CameraFrame::Ptr> output;
    std::uint64_t frameId = 0;
    for (const auto &[timestamp, path] : iterator->second.files) {
        if (!range.Contains(timestamp)) {
            ++frameId;
            continue;
        }
        auto color = cv::imread(path.string(), cv::IMREAD_COLOR);
        if (color.empty()) throw DatasetError("cannot decode camera image " + path.string());
        cv::Mat grey;
        cv::cvtColor(color, grey, cv::COLOR_BGR2GRAY);
        output.push_back(CameraFrame::Create(timestamp, grey, color, frameId));
        ++frameId;
    }
    return output;
}

std::vector<LiDARFrame::Ptr> DirectoryDatasetSource::ReadLiDAR(const std::string &id,
                                                               TimeRange range) const {
    const auto iterator = _impl->lidars.find(id);
    if (iterator == _impl->lidars.end()) throw DatasetError("unknown LiDAR '" + id + "'");
    const auto &spec = iterator->second;
    std::vector<LiDARFrame::Ptr> output;
    for (const auto &[timestamp, path] : spec.files) {
        if (!range.Contains(timestamp)) continue;
        pcl::PCLPointCloud2 raw;
        const auto where = "LiDAR '" + id + "' file " + path.string();
        if (pcl::io::loadPCDFile(path.string(), raw) != 0) {
            throw DatasetError(where + ": cannot load PCD");
        }
        const auto &xField = Field(raw, spec.x, where);
        const auto &yField = Field(raw, spec.y, where);
        const auto &zField = Field(raw, spec.z, where);
        const auto &timeField = Field(raw, spec.point_time, where);
        const auto *ringField = spec.ring.empty() ? nullptr : &Field(raw, spec.ring, where);
        auto cloud = boost::make_shared<IKalibrPointCloud>();
        cloud->reserve(static_cast<std::size_t>(raw.width) * raw.height);
        const auto count = static_cast<std::size_t>(raw.width) * raw.height;
        for (std::size_t index = 0; index < count; ++index) {
            const auto row = index / raw.width;
            const auto column = index % raw.width;
            const auto *point = raw.data.data() + row * raw.row_step + column * raw.point_step;
            const auto x = Scalar(point, xField, where);
            const auto y = Scalar(point, yField, where);
            const auto z = Scalar(point, zField, where);
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
            const auto pointTime = Scalar(point, timeField, where);
            if (!std::isfinite(pointTime)) {
                throw DatasetError(where + ": point_time contains a non-finite value");
            }
            IKalibrPoint converted{};
            converted.x = static_cast<float>(x);
            converted.y = static_cast<float>(y);
            converted.z = static_cast<float>(z);
            converted.timestamp = timestamp + pointTime * spec.point_time_scale;
            if (ringField != nullptr) {
                const auto ring = Scalar(point, *ringField, where);
                if (ring < 0.0 || ring > 65535.0 || std::floor(ring) != ring) {
                    throw DatasetError(where + ": ring value is outside uint16 range");
                }
                converted.ring = static_cast<std::uint16_t>(ring);
            }
            cloud->push_back(converted);
        }
        if (cloud->empty()) throw DatasetError(where + ": no finite XYZ points");
        cloud->width = static_cast<std::uint32_t>(cloud->size());
        cloud->height = 1;
        cloud->is_dense = true;
        output.push_back(LiDARFrame::Create(timestamp, cloud));
    }
    return output;
}

}  // namespace ns_ikalibr
