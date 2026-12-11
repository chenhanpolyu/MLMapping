#pragma once

#include <algorithm>
#include <array>
#include <random>

#include <Eigen/Core>
#include <boost/endian/conversion.hpp>
#include <sensor_msgs/PointCloud2.h>

namespace mlmapping
{
inline bool sampleRegisteredCloud(const sensor_msgs::PointCloud2& cloud, size_t limit,
                                  std::mt19937& sampler, std::vector<Eigen::Vector3d>& points)
{
    points.clear();
    if (cloud.width == 0 || cloud.height == 0 ||
        static_cast<uint64_t>(cloud.width) * cloud.point_step > cloud.row_step ||
        static_cast<uint64_t>(cloud.height) * cloud.row_step > cloud.data.size())
        return false;

    const std::array<const char*, 3> coordinates{{"x", "y", "z"}};
    std::array<size_t, 3> offsets;
    for (size_t axis = 0; axis < coordinates.size(); ++axis)
    {
        const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(), [&](const auto& entry) {
            return entry.name == coordinates[axis];
        });
        if (field == cloud.fields.end() || field->datatype != sensor_msgs::PointField::FLOAT32 ||
            field->count != 1 || static_cast<uint64_t>(field->offset) + sizeof(float) > cloud.point_step)
            return false;
        offsets[axis] = field->offset;
    }

    points.reserve(std::min(limit, static_cast<size_t>(cloud.width) * cloud.height));
    size_t valid_count = 0;
    for (size_t row = 0; row < cloud.height; ++row)
    {
        const auto* data = cloud.data.data() + row * cloud.row_step;
        for (size_t col = 0; col < cloud.width; ++col, data += cloud.point_step)
        {
            Eigen::Vector3d point;
            for (size_t axis = 0; axis < offsets.size(); ++axis)
            {
                const auto* field = data + offsets[axis];
                point[axis] = cloud.is_bigendian
                    ? boost::endian::endian_load<float, sizeof(float), boost::endian::order::big>(field)
                    : boost::endian::endian_load<float, sizeof(float), boost::endian::order::little>(field);
            }
            if (!point.allFinite())
                continue;
            ++valid_count;
            if (points.size() < limit)
                points.emplace_back(point);
            else if (limit > 0)
            {
                const size_t index = std::uniform_int_distribution<size_t>(0, valid_count - 1)(sampler);
                if (index < limit)
                    points[index] = point;
            }
        }
    }
    return true;
}
}
