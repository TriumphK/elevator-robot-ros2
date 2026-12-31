#include <sstream>
#include <xtensor/xmath.hpp>
#include <xtensor/xview.hpp>
#include <xtensor/xsort.hpp>
#define private public
#define protected public
#include "nav2_mppi_controller/controller.hpp"
#include "nav2_rotation_shim_controller/nav2_rotation_shim_controller.hpp"
#undef private
#undef protected
#include <cstdio>
void dbg(nav2_core::Controller* c)
{
    auto* s = dynamic_cast<nav2_rotation_shim_controller::RotationShimController*>(c); auto* m = dynamic_cast<nav2_mppi_controller::MPPIController*>(s ? s->primary_controller_.get() : c); if (!m) { puts("不是 MPPI"); return; }
    auto& o = m->optimizer_; auto& t = o.generated_trajectories_; auto& k = o.costs_;
    const size_t n = k.shape(0), T = t.x.shape(1); float lo = 1e9, hi = -1e9; size_t a = 0, b = 0;
    for (size_t i = 0; i < n; ++i) { if (k(i) < lo) lo = k(i), a = i; if (k(i) > hi) hi = k(i), b = i; }
    printf("费用最低 %.3f 终点 (%.2f %.2f)，最高 %.3f 终点 (%.2f %.2f)；起点 (%.2f %.2f %.2f)；路径 %zu 点 第一点 (%.2f %.2f) 最后 (%.2f %.2f)；最远到 %d；vx %.3f %.3f %.3f 约束 %.2f %.2f\n", lo, t.x(a, T - 1), t.y(a, T - 1), hi, t.x(b, T - 1), t.y(b, T - 1), t.x(0, 0), t.y(0, 0), t.yaws(0, 0), o.path_.x.shape(0), o.path_.x(0), o.path_.y(0), o.path_.x(o.path_.x.shape(0) - 1), o.path_.y(o.path_.y.shape(0) - 1), o.critics_data_.furthest_reached_path_point ? (int)*o.critics_data_.furthest_reached_path_point : -1, o.control_sequence_.vx(0), o.control_sequence_.vx(1), o.control_sequence_.vx(30), o.settings_.constraints.vx_min, o.settings_.constraints.vx_max);
    double W = 0, A[3] = {0, 0, 0}, B[3] = {0, 0, 0}; const size_t J[3] = {0, 1, 30};
    for (size_t i = 0; i < n; ++i) { const double w = std::exp(-(k(i) - lo) / o.settings_.temperature); W += w; for (int q = 0; q < 3; ++q) { A[q] += w * o.state_.cvx(i, J[q]); B[q] += o.state_.cvx(i, J[q]) / n; } }
    printf("   手算 vx %.3f %.3f %.3f，不加权平均 %.3f %.3f %.3f，温度 %.3f gamma %.3f\n", A[0] / W, A[1] / W, A[2] / W, B[0], B[1], B[2], o.settings_.temperature, o.settings_.gamma);
}
