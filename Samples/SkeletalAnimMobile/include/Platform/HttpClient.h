#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace RAnimation
{
    bool HttpGet(const std::string& url,
                 int timeoutMs,
                 std::vector<uint8_t>& outBody,
                 int& outStatusCode,
                 std::string& outError);

    bool HttpPut(const std::string& url,
                 const uint8_t* data,
                 size_t size,
                 const char* contentType,
                 int timeoutMs,
                 int& outStatusCode,
                 std::string& outError);
} // namespace RAnimation
