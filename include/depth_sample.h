#pragma once

#include <cmath>
#include <cstdint>
#include <limits>

#include <opencv2/core/mat.hpp>

namespace mlmapping
{
inline bool readValidDepth(const cv::Mat &image, int row, int col, double max_depth, double &depth)
{
    if (image.type() == CV_16UC1)
    {
        const auto millimeters = image.at<std::uint16_t>(row, col);
        if (millimeters == std::numeric_limits<std::uint16_t>::max())
            return false;
        depth = millimeters / 1000.0;
    }
    else if (image.type() == CV_32FC1)
    {
        depth = image.at<float>(row, col);
    }
    else
    {
        return false;
    }

    return std::isfinite(depth) && depth > 0.0 && depth < max_depth;
}
}
