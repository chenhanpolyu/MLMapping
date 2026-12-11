#include <gtest/gtest.h>
#include <limits>

#include "depth_sample.h"
#include "map_awareness.h"
#include "map_local.h"
#include "registered_cloud.h"

TEST(DepthFilter, RejectsMillimeterSamplesAtAndBeyondTheConfiguredLimit)
{
    const cv::Mat image = (cv::Mat_<uint16_t>(1, 5) << 0, 7999, 8000, 20000, 65535);
    double depth = 0.0;

    EXPECT_FALSE(mlmapping::readValidDepth(image, 0, 0, 8.0, depth));
    ASSERT_TRUE(mlmapping::readValidDepth(image, 0, 1, 8.0, depth));
    EXPECT_DOUBLE_EQ(depth, 7.999);
    EXPECT_FALSE(mlmapping::readValidDepth(image, 0, 2, 8.0, depth));
    EXPECT_FALSE(mlmapping::readValidDepth(image, 0, 3, 20.0, depth));
    EXPECT_FALSE(mlmapping::readValidDepth(image, 0, 4, 70.0, depth));
}

TEST(DepthFilter, ValidatesFloatDepthBeforeAnyMillimeterRounding)
{
    const cv::Mat image = (cv::Mat_<float>(1, 5) <<
        std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(),
        -1.0f, 7.9996f, 8.0f);
    double depth = 0.0;

    EXPECT_FALSE(mlmapping::readValidDepth(image, 0, 0, 8.0, depth));
    EXPECT_FALSE(mlmapping::readValidDepth(image, 0, 1, 8.0, depth));
    EXPECT_FALSE(mlmapping::readValidDepth(image, 0, 2, 8.0, depth));
    ASSERT_TRUE(mlmapping::readValidDepth(image, 0, 3, 8.0, depth));
    EXPECT_NEAR(depth, 7.9996, 1e-6);
    EXPECT_FALSE(mlmapping::readValidDepth(image, 0, 4, 8.0, depth));
}

TEST(DepthFilter, KeepsOutOfRangeEndpointsOutOfTheDirectOccupancyMap)
{
    awareness_map_cylindrical awareness;
    awareness.init_map(0.2, 1.0, 0.2, 40, 10, 15, true, 1e-6);
    awareness.setTbs(SE3());
    local_map_cartesian local;
    local.init_map(0.2, 10, -2.0, 4.2, 0.7, -0.5, 2.0, false);
    local.apply_odds_fusion_awareness = false;

    const Vec3 outside(7.9, 2.0, 0.1);
    awareness.input_pc_pose({outside, outside, outside}, SE3());
    EXPECT_FALSE(awareness.miss_idx_set.empty());
    local.input_pc_pose_direct(&awareness);
    Vec3I block;
    size_t voxel;
    local.get_global_idx(outside, block, voxel);
    const auto outside_block = local.observed_group_map.find(block);
    if (outside_block != local.observed_group_map.end())
    {
        EXPECT_NE(outside_block->second.occupancy.at(voxel), 'o');
    }

    const Vec3 inside(2.1, 0.1, 0.1);
    awareness.input_pc_pose({inside, inside, inside}, SE3());
    local.input_pc_pose_direct(&awareness);
    local.get_global_idx(inside, block, voxel);
    ASSERT_NE(local.observed_group_map.find(block), local.observed_group_map.end());
    EXPECT_EQ(local.observed_group_map.at(block).occupancy.at(voxel), 'o');
}

TEST(AwarenessMap, CountsEachRayWhenUsingTheArchiveDefault)
{
    awareness_map_cylindrical awareness;
    awareness.init_map(0.2, 1.0, 0.2, 40, 10, 15, true, 1e-6);
    awareness.setTbs(SE3());
    const Vec3 endpoint(2.1, 0.1, 0.1);

    awareness.input_pc_pose({endpoint}, SE3());
    const size_t cells_per_ray = awareness.miss_idx_set.size();
    ASSERT_GT(cells_per_ray, 0u);

    awareness.input_pc_pose({endpoint, endpoint}, SE3());
    EXPECT_EQ(awareness.miss_idx_set.size(), 2 * cells_per_ray);
}

TEST(AwarenessMap, DeduplicatesRayMissesOnTheE2ESSettingAndResetsBetweenFrames)
{
    awareness_map_cylindrical awareness;
    awareness.init_map(0.2, 1.0, 0.2, 40, 10, 15, true, 1e-6, false, true);
    const Vec3 endpoint(2.1, 0.1, 0.1);

    awareness.pcl_w = {endpoint};
    awareness.input_pc_reg(SE3());
    const size_t cells_per_ray = awareness.miss_idx_set.size();
    ASSERT_GT(cells_per_ray, 0u);

    awareness.pcl_w = {endpoint, endpoint};
    awareness.input_pc_reg(SE3());
    EXPECT_EQ(awareness.miss_idx_set.size(), cells_per_ray);
}

TEST(AwarenessMap, KeepsRegisteredWorldPointsInPlaceAndGatesHitsByRange)
{
    awareness_map_cylindrical awareness;
    awareness.init_map(0.2, 1.0, 0.2, 40, 10, 15, false, 1e-6, false);
    local_map_cartesian local;
    local.init_map(0.2, 10, -2.0, 4.2, 0.7, -0.5, 2.0, false);
    local.apply_odds_fusion_awareness = false;

    const Vec3 inside(12.1, 1.1, 0.1);
    const Vec3 outside(18.1, 0.1, 0.1);
    awareness.pcl_w = {inside, inside, inside, outside, outside, outside};
    awareness.input_pc_reg(SE3(SO3(), Vec3(10.0, 0.0, 0.0)));
    local.input_pc_pose_direct(&awareness);

    Vec3I block;
    size_t voxel;
    local.get_global_idx(inside, block, voxel);
    ASSERT_NE(local.observed_group_map.find(block), local.observed_group_map.end());
    EXPECT_EQ(local.observed_group_map.at(block).occupancy.at(voxel), 'o');
    local.get_global_idx(outside, block, voxel);
    EXPECT_EQ(local.observed_group_map.find(block), local.observed_group_map.end());
}

TEST(LocalMapInflation, PreservesAnInflatedNeighborAcrossASubboxFace)
{
    local_map_cartesian map;
    map.init_map(0.2, 10, -2.0, 4.2, 0.9, -0.5, 2.0, false);
    map.inflate_n = 2;

    Vec3I wall_block, neighbor_block;
    size_t wall_voxel, neighbor_voxel;
    map.get_global_idx(Vec3(1.9, 5.9, 1.5), wall_block, wall_voxel);
    map.get_global_idx(Vec3(2.06025, 5.87708, 1.45535), neighbor_block, neighbor_voxel);
    ASSERT_NE(wall_block, neighbor_block);
    ASSERT_TRUE(map.allocate_ram(wall_block));
    ASSERT_TRUE(map.allocate_ram(neighbor_block));
    map.observed_group_map.at(wall_block).occupancy.at(wall_voxel) = 'o';

    map.rebuild_inflation(neighbor_block, 5);
    EXPECT_EQ(map.observed_group_map.at(neighbor_block).inflate_occupancy.at(neighbor_voxel), 'o');
    EXPECT_EQ(map.observed_group_map.at(neighbor_block).occupancy.at(neighbor_voxel), 'u');

    map.observed_group_map.at(wall_block).occupancy.at(wall_voxel) = 'f';
    map.rebuild_inflation(neighbor_block, 5);
    EXPECT_EQ(map.observed_group_map.at(neighbor_block).inflate_occupancy.at(neighbor_voxel), 'u');
}

TEST(RegisteredCloud, ReadsPaddedRowsAndRejectsNonFiniteCoordinates)
{
    sensor_msgs::PointCloud2 cloud;
    cloud.width = 1;
    cloud.height = 3;
    cloud.point_step = 12;
    cloud.row_step = 16;
    cloud.is_bigendian = true;
    cloud.data.resize(cloud.row_step * cloud.height);
    const std::array<std::string, 3> coordinates{{"x", "y", "z"}};
    for (size_t axis = 0; axis < coordinates.size(); ++axis)
    {
        sensor_msgs::PointField field;
        field.name = coordinates[axis];
        field.offset = axis * sizeof(float);
        field.datatype = sensor_msgs::PointField::FLOAT32;
        field.count = 1;
        cloud.fields.emplace_back(field);
    }
    const float xyz[3][3] = {{1.0f, 2.0f, -3.0f}, {4.0f, 5.0f, 6.0f},
                              {0.0f, std::numeric_limits<float>::quiet_NaN(), 0.0f}};
    for (size_t row = 0; row < cloud.height; ++row)
        for (size_t axis = 0; axis < coordinates.size(); ++axis)
            boost::endian::endian_store<float, sizeof(float), boost::endian::order::big>(
                cloud.data.data() + row * cloud.row_step + axis * sizeof(float), xyz[row][axis]);

    std::mt19937 sampler(7);
    std::vector<Vec3> points;
    ASSERT_TRUE(mlmapping::sampleRegisteredCloud(cloud, 3, sampler, points));
    ASSERT_EQ(points.size(), 2u);
    EXPECT_EQ(points[0], Vec3(1.0, 2.0, -3.0));
    EXPECT_EQ(points[1], Vec3(4.0, 5.0, 6.0));
    cloud.data.pop_back();
    EXPECT_FALSE(mlmapping::sampleRegisteredCloud(cloud, 3, sampler, points));
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
