#pragma once
#include "pluginlib/class_loader.hpp"
#define PL_CAT2(a, b) a##b
#define PL_CAT(a, b) PL_CAT2(a, b)
#define PLUGINLIB_EXPORT_CLASS(T, B) static const bool PL_CAT(pl_reg_, __COUNTER__) = (pluginlib::registry<B>()[#T] = []() -> B* { return new T; }, true);
