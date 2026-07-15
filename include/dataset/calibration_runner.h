#ifndef IKALIBR_CALIBRATION_RUNNER_H
#define IKALIBR_CALIBRATION_RUNNER_H

#include "dataset/standalone_cli.h"

namespace ns_ikalibr {

int RunCalibrationEngine(const WorkflowProfile &profile,
                         const DatasetSource::Ptr &source,
                         const std::filesystem::path &dataset_root,
                         std::ostream &output,
                         std::ostream &errors);

}  // namespace ns_ikalibr

#endif  // IKALIBR_CALIBRATION_RUNNER_H
