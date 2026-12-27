#pragma once

#include <algorithm>
#include <string>

namespace xju_elevator
{
// 整数用中文怎么念，1 到 999
inline std::string get_chinese_number(int value)
{
    static const char* digits[] = {"零", "一", "二", "三", "四", "五", "六", "七", "八", "九"};
    std::string text;
    const bool hundreds = value >= 100;
    if (hundreds)
    {
        text = std::string(digits[value / 100]) + "百";
        value %= 100;
        if (value == 0)
        {
            return text;
        }
        text += value < 10 ? "零" : "";
    }
    if (value >= 10)
    {
        // 十五不念一十五，但是一百一十五要念
        text += value >= 20 || hundreds ? digits[value / 10] : "";
        text += "十";
    }
    text += value % 10 != 0 ? digits[value % 10] : "";
    return text;
}

// 楼层的名字怎么念：F5、5F、L5、5 都念“五楼”，B1、-1 念“负一楼”，其他的照原样念
inline std::string get_spoken_floor(const std::string& name)
{
    size_t begin = 0;
    size_t end = name.size();
    const auto is_one_of = [&](size_t i, const std::string& letters)
    { return i < name.size() && letters.find(name[i]) != std::string::npos; };
    const bool below = is_one_of(0, "Bb-");
    if (below || is_one_of(0, "FfLl"))
    {
        ++begin;
    }
    else if (end > 1 && is_one_of(end - 1, "FfLl"))
    {
        --end;
    }
    const std::string number = name.substr(begin, end - begin);
    if (number.empty() || number.size() > 3 ||
        !std::all_of(number.begin(), number.end(), [](char c) { return c >= '0' && c <= '9'; }) ||
        std::stoi(number) == 0)
    {
        return name;
    }
    return (below ? "负" : "") + get_chinese_number(std::stoi(number)) + "楼";
}
} // namespace xju_elevator
