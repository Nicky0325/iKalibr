// iKalibr: Unified Targetless Spatiotemporal Calibration Framework
// Copyright 2024, the School of Geodesy and Geomatics (SGG), Wuhan University, China
// https://github.com/Unsigned-Long/iKalibr.git
//
// Author: Shuolong Chen (shlchen@whu.edu.cn)
// GitHub: https://github.com/Unsigned-Long
//  ORCID: 0000-0002-5283-9057
//
// Purpose: See .h/.hpp file.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// * Redistributions of source code must retain the above copyright notice,
//   this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above copyright notice,
//   this list of conditions and the following disclaimer in the documentation
//   and/or other materials provided with the distribution.
// * The names of its contributors can not be
//   used to endorse or promote products derived from this software without
//   specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#ifndef IKALIBR_IMU_H
#define IKALIBR_IMU_H

#include <Eigen/Core>
#if defined(IKALIBR_WITH_CEREAL) || defined(IKALIBR_WITH_ROS)
#include <cereal/cereal.hpp>
#endif

#include <memory>
#include <ostream>
#include <string>

namespace ns_ikalibr {
class IMUFrame {
public:
    using Ptr = std::shared_ptr<IMUFrame>;

    explicit IMUFrame(double timestamp = -1.0,
                      Eigen::Vector3d gyro = Eigen::Vector3d::Zero(),
                      Eigen::Vector3d acce = Eigen::Vector3d::Zero());

    static Ptr Create(double timestamp = -1.0,
                      const Eigen::Vector3d &gyro = Eigen::Vector3d::Zero(),
                      const Eigen::Vector3d &acce = Eigen::Vector3d::Zero());

    [[nodiscard]] double GetTimestamp() const;
    [[nodiscard]] const Eigen::Vector3d &GetGyro() const;
    [[nodiscard]] const Eigen::Vector3d &GetAcce() const;
    void SetTimestamp(double timestamp);

    friend std::ostream &operator<<(std::ostream &os, const IMUFrame &frame);

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

#if defined(IKALIBR_WITH_CEREAL) || defined(IKALIBR_WITH_ROS)
    template <class Archive>
    void serialize(Archive &archive) {
        Vector3Archive acce{_acce};
        Vector3Archive gyro{_gyro};
        archive(cereal::make_nvp("timestamp", _timestamp),
                cereal::make_nvp("linear_acce", acce),
                cereal::make_nvp("angular_velo", gyro));
    }
#endif

private:
#if defined(IKALIBR_WITH_CEREAL) || defined(IKALIBR_WITH_ROS)
    struct Vector3Archive {
        Eigen::Vector3d &value;

        template <class Archive>
        void serialize(Archive &archive) {
            archive(cereal::make_nvp("r0c0", value.x()),
                    cereal::make_nvp("r1c0", value.y()),
                    cereal::make_nvp("r2c0", value.z()));
        }
    };
#endif

    double _timestamp;
    Eigen::Vector3d _gyro;
    Eigen::Vector3d _acce;
};
}

#endif  // IKALIBR_IMU_H
