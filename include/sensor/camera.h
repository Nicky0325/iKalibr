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

#ifndef IKALIBR_CAMERA_H
#define IKALIBR_CAMERA_H

#include "opencv4/opencv2/core.hpp"

#include <cstdint>
#include <limits>
#include <memory>
#include <ostream>

namespace ns_ikalibr {

class CameraFrame {
public:
    using Ptr = std::shared_ptr<CameraFrame>;

protected:
    double _timestamp;
    cv::Mat _greyImg, _colorImg;
    std::uint64_t _id;

public:
    // constructor
    explicit CameraFrame(double timestamp = -1.0,
                         cv::Mat greyImg = cv::Mat(),
                         cv::Mat colorImg = cv::Mat(),
                         std::uint64_t id = std::numeric_limits<std::uint64_t>::max());

    // creator
    static CameraFrame::Ptr Create(double timestamp = -1.0,
                                   const cv::Mat &greyImg = cv::Mat(),
                                   const cv::Mat &colorImg = cv::Mat(),
                                   std::uint64_t id = std::numeric_limits<std::uint64_t>::max());

    cv::Mat &GetImage();

    cv::Mat &GetColorImage();

    // release the image mat data to save memory when needed
    virtual void ReleaseMat();

    [[nodiscard]] double GetTimestamp() const;

    void SetTimestamp(double timestamp);

    [[nodiscard]] std::uint64_t GetId() const;

    void SetId(std::uint64_t id);

    friend std::ostream &operator<<(std::ostream &os, const CameraFrame &frame);

    virtual ~CameraFrame() = default;
};
}  // namespace ns_ikalibr

#endif  // IKALIBR_CAMERA_H
