#pragma once

#include <array>
#include <cstdint>
#include <string>

#include "common/sha256.h"
#include "data.h"

namespace format
{
    constexpr char lighting_preview_lump[] = "GF_LIGHTING_PREVIEW";

    struct light_merge_report
    {
        std::uint32_t reused = 0;
        std::uint32_t ambient = 0;
        std::uint32_t skipped = 0;
    };

    struct lighting_preview_info
    {
        hashing::sha256_digest baseline{};
        hashing::sha256_digest profile{};
        hashing::sha256_digest snapshot{};
        light_merge_report faces;
        std::array<byte, 3> ambient{};
        std::uint64_t unix_seconds = 0;
    };

    bool validate_baked_lighting(const map_data &map, std::string &error);
    bool validate_lighting(const map_data &map, std::string &error);
    bool merge_lighting(map_data &current, const map_data &baseline,
                        const std::array<byte, 3> &ambient,
                        light_merge_report &report, std::string &error);
    bspx_lump encode_lighting_preview(const lighting_preview_info &info);
    bool decode_lighting_preview(const bspx_lump &lump, lighting_preview_info &info);
}
