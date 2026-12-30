#include <gtest/gtest.h>

#include "xju_elevator/scan_slice.hpp"

using namespace xju_elevator;

namespace
{
// 前方 wall 米处有一面墙，地面在 base_link 下面 0.07 m。返回方向 d 上的距离
double cast(const tf2::Vector3& origin, const tf2::Vector3& d, double wall)
{
    double best = d.x() > 1e-6 ? (wall - origin.x()) / d.x() : 1e9;
    if (d.z() < -1e-6)
    {
        best = std::min(best, (-0.07 - origin.z()) / d.z());
    }
    return best;
}

float get_front(const sensor_msgs::msg::LaserScan& scan)
{
    return scan.ranges[scan.ranges.size() / 2];
}
} // namespace

// 三维激光装在 0.61 m 高处，地面不能算障碍
TEST(ScanSlice, Cloud)
{
    const tf2::Vector3 origin(0.1, 0.0, 0.61);
    const tf2::Transform to_base(tf2::Quaternion::getIdentity(), origin);
    sensor_msgs::msg::PointCloud2 cloud;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    std::vector<tf2::Vector3> points;
    for (int i = 0; i < 360; ++i)
    {
        for (int k = 0; k < 16; ++k)
        {
            const double azimuth = i * M_PI / 180.0;
            const double elevation = (-15.0 + 2.0 * k) * M_PI / 180.0;
            const tf2::Vector3 d(std::cos(elevation) * std::cos(azimuth), std::cos(elevation) * std::sin(azimuth),
                                 std::sin(elevation));
            const double range = cast(origin, d, 4.0);
            if (range < 30.0)
            {
                points.push_back(d * range);
            }
        }
    }
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
    for (const auto& p : points)
    {
        *x = static_cast<float>(p.x());
        *y = static_cast<float>(p.y());
        *z = static_cast<float>(p.z());
        ++x;
        ++y;
        ++z;
    }
    const auto scan = slice_cloud(cloud, to_base, to_base.inverse(), SliceParams());
    ASSERT_EQ(scan.ranges.size(), 720U);
    EXPECT_NEAR(get_front(scan), 3.9, 0.01);
    // 后面什么都没有，只有地面
    EXPECT_TRUE(std::isnan(scan.ranges[0]));
    // 墙在能用的距离以外
    SliceParams near;
    near.range_max = 3.0;
    EXPECT_TRUE(std::isinf(get_front(slice_cloud(cloud, to_base, to_base.inverse(), near))));
}

// 深度相机往下倾斜 10 度，m 和 mm 两种格式结果一样
TEST(ScanSlice, Depth)
{
    tf2::Quaternion pitch;
    pitch.setRPY(0.0, 0.174, 0.0);
    tf2::Quaternion optical;
    optical.setRPY(-M_PI / 2.0, 0.0, -M_PI / 2.0);
    const tf2::Vector3 origin(0.305, 0.0, 0.495);
    const tf2::Transform to_base = tf2::Transform(pitch, origin) * tf2::Transform(optical);
    const tf2::Transform to_scan =
        tf2::Transform(tf2::Quaternion::getIdentity(), tf2::Vector3(0.29, 0.0, -0.01)).inverse();

    sensor_msgs::msg::CameraInfo info;
    info.k = {225.0, 0.0, 160.0, 0.0, 225.0, 90.0, 0.0, 0.0, 1.0};
    sensor_msgs::msg::Image image;
    image.width = 320;
    image.height = 180;
    image.encoding = "32FC1";
    image.step = image.width * 4;
    image.data.resize(static_cast<size_t>(image.step) * image.height);
    sensor_msgs::msg::Image image_mm = image;
    image_mm.encoding = "16UC1";
    image_mm.step = image.width * 2;
    for (uint32_t row = 0; row < image.height; ++row)
    {
        for (uint32_t col = 0; col < image.width; ++col)
        {
            const tf2::Vector3 ray((col - 160.0) / 225.0, (row - 90.0) / 225.0, 1.0);
            const float depth = static_cast<float>(cast(origin, to_base.getBasis() * ray, 2.0));
            const auto depth_mm = static_cast<uint16_t>(std::lround(std::min(depth, 60.0F) * 1000.0F));
            std::memcpy(&image.data[row * image.step + col * 4], &depth, 4);
            std::memcpy(&image_mm.data[row * image_mm.step + col * 2], &depth_mm, 2);
        }
    }
    for (const auto& input : {image, image_mm})
    {
        const auto scan = slice_depth(input, info, to_base, to_scan, SliceParams(), 2);
        EXPECT_NEAR(get_front(scan), 1.71, 0.01);
        // 视野两侧看不到的方向没有数据
        EXPECT_TRUE(std::isnan(scan.ranges[scan.ranges.size() / 4]));
    }

    // 前面是空的：深度是 inf，说明能用的距离以内没有东西；深度是 nan 或者 0，说明不知道
    SliceParams near;
    near.range_max = 4.5;
    for (uint32_t i = 0; i < image.width * image.height; ++i)
    {
        const float depth = std::numeric_limits<float>::infinity();
        const uint16_t zero = 0;
        std::memcpy(&image.data[i * 4], &depth, 4);
        std::memcpy(&image_mm.data[i * 2], &zero, 2);
    }
    EXPECT_TRUE(std::isinf(get_front(slice_depth(image, info, to_base, to_scan, near, 2))));
    EXPECT_TRUE(std::isnan(get_front(slice_depth(image_mm, info, to_base, to_scan, near, 2))));
}

// 变成点云给代价地图用：看到的在原来的位置，没有东西的方向在 range_max，不知道的不要
TEST(ScanSlice, ToCloud)
{
    sensor_msgs::msg::LaserScan scan;
    scan.header.frame_id = "camera_back_scan";
    scan.header.stamp.sec = 7;
    scan.angle_min = -M_PI / 2.0;
    scan.angle_increment = M_PI / 2.0;
    scan.range_max = 4.5F;
    scan.ranges = {1.5F, std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN()};
    const auto cloud = to_cloud(scan);
    EXPECT_EQ(cloud.header, scan.header);
    ASSERT_EQ(cloud.width * cloud.height, 2U);
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
    EXPECT_NEAR(*x, 0.0, 1e-4);
    EXPECT_NEAR(*y, -1.5, 1e-4);
    ++x;
    ++y;
    EXPECT_NEAR(*x, 4.5, 1e-4);
    EXPECT_NEAR(*y, 0.0, 1e-4);
    scan.ranges.assign(3, std::numeric_limits<float>::quiet_NaN()); // 相机关了，发一帧空的
    EXPECT_EQ(to_cloud(scan).width, 0U);
}
