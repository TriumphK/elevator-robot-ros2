#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>

namespace xju_elevator
{
// 数值和 xju_interfaces/msg/SensorHealth 里的一致
enum class SensorState
{
    OK = 0,
    LOST = 1,
    FROZEN = 2,
    INVALID = 3
};

// 一帧数据的摘要，用来判断内容有没有变化
inline uint64_t get_digest(const void* data, size_t size, size_t stride = 1)
{
    const auto* bytes = static_cast<const uint8_t*>(data);
    uint64_t hash = 1469598103934665603ULL;
    for (size_t i = 0; i < size; i += stride)
    {
        hash = (hash ^ bytes[i]) * 1099511628211ULL;
    }
    return hash;
}

/*
    一个传感器的健康状况
    ---超过 timeout 没有数据：LOST
    ---数据一直一模一样超过 frozen_time：FROZEN。真实的传感器都有噪声，不会一直不变
    ---数值不合理超过 invalid_time：INVALID，合不合理由调用者判断
    ---变坏立刻生效；恢复要连续正常 recover_time 才算，避免时好时坏来回切换
*/
class SensorMonitor
{
public:
    struct Params
    {
        double timeout = 0.5;
        double frozen_time = 1.0;    // 0 表示不检查
        double invalid_time = 0.5;
        double recover_time = 2.0;
    };

    SensorMonitor() = default;

    explicit SensorMonitor(const Params& params): params(params)
    {
    }

    // 重新订阅以后从头开始判断，收到第一帧就算正常
    void reset()
    {
        *this = SensorMonitor(params);
    }

    void add(double time, uint64_t digest, bool valid = true, const std::string& reason = "")
    {
        if (!received || digest != last_digest)
        {
            last_digest = digest;
            change_time = time;
        }
        if (valid)
        {
            invalid_since = -1.0;
        }
        else
        {
            invalid_since = invalid_since < 0.0 ? time : invalid_since;
            this->reason = reason;
        }
        receive_time = time;
        received = true;
    }

    // 定时调用，返回现在的状态
    SensorState update(double time)
    {
        const SensorState current = check(time);
        if (current != SensorState::OK)
        {
            state = current;
            ok_since = -1.0;
            return state;
        }
        if (state == SensorState::OK)
        {
            return state;
        }
        if (ok_since < 0.0)
        {
            ok_since = time;
        }
        // 第一次收到数据不用等
        if (!was_ok || time - ok_since >= params.recover_time)
        {
            state = SensorState::OK;
            was_ok = true;
            detail.clear();
        }
        return state;
    }

    SensorState get_state() const
    {
        return state;
    }

    bool is_ok() const
    {
        return state == SensorState::OK;
    }

    const std::string& get_detail() const
    {
        return detail;
    }

private:
    SensorState check(double time)
    {
        if (!received || time - receive_time > params.timeout)
        {
            detail = received ? "no data" : "never received";
            return SensorState::LOST;
        }
        if (params.frozen_time > 0.0 && time - change_time > params.frozen_time)
        {
            detail = "data does not change";
            return SensorState::FROZEN;
        }
        // 一上来就不对的不用等
        if (invalid_since >= 0.0 && (!was_ok || time - invalid_since > params.invalid_time))
        {
            detail = reason;
            return SensorState::INVALID;
        }
        return SensorState::OK;
    }

    Params params;
    SensorState state = SensorState::LOST;
    std::string detail = "never received";
    std::string reason;
    bool received = false;
    bool was_ok = false;
    uint64_t last_digest = 0;
    double receive_time = 0.0;
    double change_time = 0.0;
    double invalid_since = -1.0;
    double ok_since = -1.0;
};
} // namespace xju_elevator
