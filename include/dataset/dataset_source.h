#ifndef IKALIBR_DATASET_SOURCE_H
#define IKALIBR_DATASET_SOURCE_H

#include "sensor/camera.h"
#include "sensor/imu.h"
#include "sensor/lidar.h"

#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace ns_ikalibr {

class DatasetError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

struct TimeRange {
    double begin{-std::numeric_limits<double>::infinity()};
    double end{std::numeric_limits<double>::infinity()};

    static TimeRange All() { return {}; }
    [[nodiscard]] bool Contains(double timestamp) const {
        return timestamp >= begin && timestamp <= end;
    }
};

enum class SensorKind { IMU, CAMERA, LIDAR };

struct SensorMetadata {
    std::string id;
    SensorKind kind{};
    std::size_t sample_count{};
    TimeRange time_range{};
    double measured_rate_hz{};
};

enum class CameraGeometry { UNDISTORTED, RAW_DISTORTED };
enum class DistortionModel { NONE, BROWN_CONRADY, EQUIDISTANT };
enum class ShutterType { GLOBAL, ROLLING };
enum class TimestampRow { FIRST, MIDDLE, LAST };

struct CameraIntrinsic {
    int width{};
    int height{};
    double fx{};
    double fy{};
    double cx{};
    double cy{};
    DistortionModel distortion_model{DistortionModel::NONE};
    std::vector<double> distortion;
};

struct CameraMetadata {
    CameraGeometry geometry{};
    CameraIntrinsic intrinsic;
    ShutterType shutter{ShutterType::GLOBAL};
    TimestampRow timestamp_row{TimestampRow::FIRST};
    double nominal_readout_seconds{};
};

class DatasetSource {
public:
    using Ptr = std::shared_ptr<DatasetSource>;
    virtual ~DatasetSource() = default;

    [[nodiscard]] virtual const std::map<std::string, SensorMetadata> &Metadata() const = 0;
    [[nodiscard]] virtual const CameraMetadata &CameraInfo(const std::string &id) const = 0;

    [[nodiscard]] virtual std::vector<IMUFrame::Ptr> ReadIMU(
        const std::string &id, TimeRange range = TimeRange::All()) const = 0;
    [[nodiscard]] virtual std::vector<CameraFrame::Ptr> ReadCamera(
        const std::string &id, TimeRange range = TimeRange::All()) const = 0;
    [[nodiscard]] virtual std::vector<LiDARFrame::Ptr> ReadLiDAR(
        const std::string &id, TimeRange range = TimeRange::All()) const = 0;
};

}  // namespace ns_ikalibr

#endif  // IKALIBR_DATASET_SOURCE_H
