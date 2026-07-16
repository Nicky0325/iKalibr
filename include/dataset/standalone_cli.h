#ifndef IKALIBR_STANDALONE_CLI_H
#define IKALIBR_STANDALONE_CLI_H

#include "dataset/dataset_source.h"
#include "dataset/preflight_validator.h"

#include <filesystem>
#include <functional>
#include <iosfwd>
#include <string>
#include <vector>

namespace ns_ikalibr {

using CalibrationRunner = std::function<int(const WorkflowProfile &,
                                            const DatasetSource::Ptr &,
                                            const std::filesystem::path &,
                                            std::ostream &,
                                            std::ostream &)>;

int RunStandaloneDatasetCLI(const std::vector<std::string> &arguments,
                            std::ostream &output,
                            std::ostream &errors,
                            bool imu_intrinsic_only,
                            const CalibrationRunner &runner = {});

}  // namespace ns_ikalibr

#endif  // IKALIBR_STANDALONE_CLI_H
