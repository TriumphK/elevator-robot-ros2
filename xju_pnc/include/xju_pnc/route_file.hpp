#pragma once

#include <list>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav_msgs/msg/path.hpp"

#include "xju_pnc/half_struct_planner.hpp"

/*
    路径文件和车道文件的读写
    ---路径文件：每行 x y yaw，一条路径以 EOP 结尾，一个文件可以有多条
    ---车道文件：每行 x1 y1 === x2 y2 [能接着走的车道编号 ...]，编号就是行号，从 0 开始
*/
namespace xju_pnc
{
bool write_path_file(const std::string& file, const std::vector<nav_msgs::msg::Path>& paths);

std::list<nav_msgs::msg::Path> read_path_file(const std::string& file, const std::string& frame);

// 每两个点是一条车道，追加到文件末尾；车道之间的连接关系要自己在文件里补上
bool append_traffic_route(const std::string& file, const std::vector<geometry_msgs::msg::PointStamped>& points);

std::vector<Line> read_traffic_route(const std::string& file);
} // namespace xju_pnc
