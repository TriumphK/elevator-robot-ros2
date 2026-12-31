// 两路 LaserScan 共用一个 LaserProjection，一路在接收数据的线程里算，另一路在接收 TF 的线程里算。
// 用法 race <趟数> <old|new>：old 后相机也走 projectLaser，new 后相机走 to_cloud
#include <atomic>
#include <cstdio>
#include <cstring>
#include <thread>
#include <laser_geometry/laser_geometry.hpp>
#include "xju_elevator/scan_slice.hpp"
int main(int argc, char** argv)
{
    const int n = atoi(argv[1]);
    const bool old = !strcmp(argv[2], "old");
    laser_geometry::LaserProjection projector;
    sensor_msgs::msg::LaserScan front, back;
    front.angle_min = -1.937315F; front.angle_max = 1.937315F; front.angle_increment = 2 * 1.937315F / 1386; front.range_max = 10;
    front.ranges.assign(1387, 2.0F);
    back = xju_elevator::ScanSlice(xju_elevator::SliceParams()).scan; back.range_max = 10; back.ranges.assign(720, 1.0F);
    std::atomic<bool> go{false};
    std::atomic<int> both{0}, bad{0};
    auto run = [&](const sensor_msgs::msg::LaserScan& scan, bool project, double want) {
        while (!go) {}
        for (int i = 0; i < n; ++i)
        {
            sensor_msgs::msg::PointCloud2 cloud;
            if (project) projector.projectLaser(scan, cloud); else cloud = xju_elevator::to_cloud(scan);
            const float* p = reinterpret_cast<const float*>(cloud.data.data());
            const double r = std::hypot(p[0], p[1]);
            if (std::abs(r - want) > 0.01) ++bad;
            ++both;
        }
    };
    std::thread a([&] { run(front, true, 2.0); }), b([&] { run(back, old, 1.0); });
    go = true; a.join(); b.join();
    printf("%s：%d 次，算错的 %d 次，没有崩溃\n", argv[2], both.load(), bad.load());
}
