#ifndef IKALIBR_DIRECTORY_DATASET_SOURCE_H
#define IKALIBR_DIRECTORY_DATASET_SOURCE_H

#include "dataset/dataset_source.h"

#include <filesystem>
#include <memory>

namespace ns_ikalibr {

class DirectoryDatasetSource final : public DatasetSource {
public:
    using Ptr = std::shared_ptr<DirectoryDatasetSource>;

    static Ptr Open(const std::filesystem::path &manifest,
                    const std::filesystem::path &dataset_root = {});

    [[nodiscard]] const std::map<std::string, SensorMetadata> &Metadata() const override;
    [[nodiscard]] const CameraMetadata &CameraInfo(const std::string &id) const override;
    [[nodiscard]] std::vector<IMUFrame::Ptr> ReadIMU(
        const std::string &id, TimeRange range = TimeRange::All()) const override;
    [[nodiscard]] std::vector<CameraFrame::Ptr> ReadCamera(
        const std::string &id, TimeRange range = TimeRange::All()) const override;
    [[nodiscard]] std::vector<LiDARFrame::Ptr> ReadLiDAR(
        const std::string &id, TimeRange range = TimeRange::All()) const override;

private:
    struct Impl;
    explicit DirectoryDatasetSource(std::shared_ptr<Impl> impl);
    std::shared_ptr<Impl> _impl;
};

}  // namespace ns_ikalibr

#endif  // IKALIBR_DIRECTORY_DATASET_SOURCE_H
