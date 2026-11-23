#pragma once

#include <functional>
#include <string>
#include <vector>

#include "convex_decomp.h"
#include "format/miptex/texture.h"
#include "map_parser.h"

namespace csg
{
    using studio_model_loader = std::function<bool(const std::string &, std::vector<byte> &)>;

    // Extract world-space triangles from raw GoldSrc .mdl bytes using the same
    // AngleMatrix / pitch / scale transform and body/skin pose rules as inject_studio_brushes.
    // Input angles are raw MAP entity angles (pitch not pre-negated).
    bool extract_studio_model_triangles(
        const std::vector<byte> &data,
        const math::vec3v &origin,
        const math::vec3v &angles,
        const math::vec3v &scale,
        int body,
        int skin,
        std::vector<decomp_triangle> &out_triangles,
        std::string *error = nullptr);

    // Bakes every point entity carrying zhlt_studiobsp into world space
    // brushes. The entity becomes a func_wall (or its brushes join worldspawn
    // and the marker becomes info_null when zhlt_studiobsp_world is set).
    // Returns the model skins the miptex lump has to embed.
    std::vector<format::mip_texture> inject_studio_brushes(
        map_source &map, const std::string &map_path, const studio_model_loader &load_model = {});
}
