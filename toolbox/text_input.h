#ifndef IONOSPP_TOOLBOX_TEXT_INPUT_H
#define IONOSPP_TOOLBOX_TEXT_INPUT_H

#include <charconv>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

static std::string_view trim(std::string_view field)
{
    constexpr auto spaces = " \t\r\n";
    const auto start = field.find_first_not_of(spaces);
    if (start == field.npos) return {};
    return field.substr(start, field.find_last_not_of(spaces) - start + 1);
}

static std::vector<std::string_view> comma_fields(std::string_view input)
{
    std::vector<std::string_view> fields;
    for (;;) {
        const auto comma = input.find(',');
        fields.push_back(input.substr(0, comma));
        if (comma == input.npos) return fields;
        input.remove_prefix(comma + 1);
    }
}

template<typename T> static T input_integer(std::string_view field, T fallback = {})
{
    field = trim(field);
    if (field.empty()) return fallback;
    T number;
    const auto end = field.data() + field.size();
    const auto parsed = std::from_chars(field.data(), end, number);
    if (parsed.ec != std::errc{} || parsed.ptr != end)
        throw std::runtime_error("invalid integer: " + std::string(field));
    return number;
}

static double input_real(std::string_view field, double fallback = NAN)
{
    field = trim(field);
    if (field.empty()) return fallback;
    const std::string text(field);
    char *end;
    const double number = std::strtod(text.c_str(), &end);
    if (end != text.c_str() + text.size())
        throw std::runtime_error("invalid number: " + text);
    return number;
}
#endif
