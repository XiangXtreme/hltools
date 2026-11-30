#include "light_merge.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstring>
#include <limits>
#include <string_view>
#include <unordered_map>

#include "common/binary.h"
#include "common/limits.h"
#include "entity_lump.h"
#include "face_extents.h"
#include "texture_lump.h"

namespace format
{
    namespace
    {
        constexpr byte unused_style = 255;
        constexpr int tex_special = 1;
        constexpr std::size_t style_count = 64;

        struct surface
        {
            std::string key;
            std::size_t rgb_size = 0;
            std::size_t styles = 0;
        };

        void append(std::string &key, int value)
        {
            key.append(reinterpret_cast<const char *>(&value), sizeof(value));
        }

        void append(std::string &key, const std::string &value)
        {
            append(key, static_cast<int>(value.size()));
            key += value;
        }

        // Compare the actual BSP floats, normalizing signed zero. Any other
        // numeric drift falls back, even when it leaves the extents unchanged.
        bool append_float(std::string &key, float value)
        {
            if (!std::isfinite(value))
                return false;
            if (value == 0)
                value = 0.0f;
            key.append(reinterpret_cast<const char *>(&value), sizeof(value));
            return true;
        }

        bool integer(const char *text, int &value)
        {
            const auto *end = text + std::strlen(text);
            const auto result = std::from_chars(text, end, value);
            return result.ec == std::errc{} && result.ptr == end;
        }

        using style_bindings = std::array<std::vector<std::vector<entity::pair>>, style_count>;

        style_bindings bindings(const std::vector<entity> &entities)
        {
            style_bindings result;
            for (const entity &ent : entities)
            {
                int style;
                if (!integer(ent.value("style"), style) || style < 32 || style >= int(style_count))
                    continue;
                auto pairs = ent.pairs();
                std::sort(pairs.begin(), pairs.end());
                result[style].push_back(std::move(pairs));
            }
            for (auto &style : result)
                std::sort(style.begin(), style.end());
            return result;
        }

        bool collect(const map_data &map, const std::vector<entity> &entities,
                     std::vector<surface> &surfaces, std::string &error)
        {
            const auto names = bsp_texture_names(map.textures);
            std::vector<int> owners(map.faces.size(), -1);
            std::vector<std::string> model_keys(map.models.size());
            std::vector<int> model_entities(map.models.size());
            for (const entity &ent : entities)
            {
                const char *model = ent.value("model");
                int index;
                if (*model != '*' || !integer(model + 1, index)
                    || index <= 0 || std::size_t(index) >= map.models.size())
                    continue;
                ++model_entities[index];
                append(model_keys[index], std::string(ent.value("classname")));
                append(model_keys[index], std::string(ent.value("targetname")));
                append(model_keys[index], std::string(ent.value("origin")));
            }

            const auto fail = [&](const char *reason, std::size_t index) {
                error = std::string(reason) + " at BSP index " + std::to_string(index);
                return false;
            };
            for (std::size_t i = 0; i < map.models.size(); ++i)
            {
                const auto &m = map.models[i];
                if (m.firstface < 0 || m.numfaces < 0 || std::size_t(m.firstface) > owners.size()
                    || std::size_t(m.numfaces) > owners.size() - m.firstface)
                    return fail("invalid model face range", i);
                auto &key = model_keys[i];
                if (!i)
                    key = "world";
                else if (model_entities[i] == 1)
                {
                    for (int axis = 0; axis < 3; ++axis)
                        if (!append_float(key, m.origin[axis]) || !append_float(key, m.mins[axis])
                            || !append_float(key, m.maxs[axis]))
                            return fail("nonfinite brush model bounds", i);
                }
                else
                    key.clear();
                for (int j = 0; j < m.numfaces; ++j)
                {
                    auto &owner = owners[std::size_t(m.firstface) + j];
                    if (owner >= 0)
                        return fail("overlapping model face ranges", i);
                    owner = static_cast<int>(i);
                }
            }

            surfaces.resize(map.faces.size());
            std::vector<std::array<float, 3>> vertices;
            for (std::size_t i = 0; i < map.faces.size(); ++i)
            {
                const auto &f = map.faces[i];
                auto &surface = surfaces[i];
                if (owners[i] < 0 || f.planenum >= map.planes.size()
                    || f.side < 0 || f.side > 1 || f.texinfo < 0
                    || std::size_t(f.texinfo) >= map.texinfo.size()
                    || f.firstedge < 0 || f.numedges < 3
                    || std::size_t(f.firstedge) > map.surfedges.size()
                    || std::size_t(f.numedges) > map.surfedges.size() - f.firstedge)
                    return fail("invalid face references", i);
                const auto &tex = map.texinfo[f.texinfo];
                const auto &plane = map.planes[f.planenum];
                const auto &model_key = model_keys[owners[i]];
                auto &key = surface.key;
                append(key, model_key);
                append(key, f.side);
                for (float v : plane.normal)
                    if (!append_float(key, v))
                        return fail("nonfinite plane normal", i);
                if (!append_float(key, plane.dist))
                    return fail("nonfinite plane distance", i);

                const bool special = (tex.flags & tex_special) != 0;
                if (!special)
                {
                    if (tex.miptex < 0 || std::size_t(tex.miptex) >= names.size()
                        || names[tex.miptex].empty())
                        return fail("invalid face texture", i);
                    append(key, names[tex.miptex]);
                }
                append(key, tex.flags);
                append(key, f.numedges);
                for (const auto &axis : tex.vecs)
                    for (float v : axis)
                        if (!append_float(key, v))
                            return fail("nonfinite texture mapping", i);

                vertices.clear();
                const auto &extent_tex = map.texinfo[parse_texinfo_for_face(map, &f)];
                for (int j = 0; j < f.numedges; ++j)
                {
                    const auto edge = std::int64_t(map.surfedges[std::size_t(f.firstedge) + j]);
                    const auto index = std::size_t(edge < 0 ? -edge : edge);
                    if (index >= map.edges.size() || map.edges[index].v[0] >= map.vertexes.size()
                        || map.edges[index].v[1] >= map.vertexes.size())
                        return fail("invalid face edge", i);
                    const auto &p = map.vertexes[map.edges[index].v[edge < 0]].point;
                    if (!std::all_of(p, p + 3, [](float v) { return std::isfinite(v); }))
                        return fail("nonfinite face vertex", i);
                    vertices.push_back({p[0], p[1], p[2]});
                    if (!special)
                    {
                        for (const auto &axis : extent_tex.vecs)
                        {
                            const auto coordinate = calculate_point_vecs_product(p, axis);
                            // get_face_extents uses finite initial extrema.
                            if (!std::isfinite(coordinate) || coordinate < -99999 || coordinate > 999999)
                                return fail("face texture coordinate out of range", i);
                        }
                    }
                }
                if (special)
                {
                    if (f.lightofs != -1)
                        return fail("special surface has lighting", i);
                    key.clear();
                    continue;
                }

                // A polygon has a unique starting vertex. Preserve winding.
                const auto first = std::min_element(vertices.begin(), vertices.end());
                const bool unique_first = std::count(vertices.begin(), vertices.end(), *first) == 1;
                std::rotate(vertices.begin(), first, vertices.end());
                for (const auto &vertex : vertices)
                    for (float v : vertex)
                        append_float(key, v);

                int mins[2], maxs[2];
                get_face_extents(map, static_cast<int>(i), mins, maxs);
                std::size_t samples = 1;
                for (int axis = 0; axis < 2; ++axis)
                {
                    const int extent = maxs[axis] - mins[axis];
                    if (extent < 0 || extent > limits::max_surface_extent)
                        return fail("invalid lightmap extents", i);
                    append(key, mins[axis]);
                    append(key, maxs[axis]);
                    samples *= std::size_t(extent + 1);
                }
                surface.rgb_size = samples * 3;
                if (model_key.empty() || !unique_first)
                    key.clear();

                if (f.lightofs == -1)
                    continue;
                std::array<bool, style_count> seen{};
                for (const byte style : f.styles)
                {
                    if (style == unused_style)
                        break;
                    if (style >= style_count || seen[style])
                        return fail("invalid face lighting style", i);
                    seen[style] = true;
                    ++surface.styles;
                }
                for (std::size_t slot = surface.styles; slot < max_lightmaps; ++slot)
                    if (f.styles[slot] != unused_style)
                        return fail("noncontiguous face lighting styles", i);
                // RAD can cull every style on a dark face, keeping its
                // original position in the lump with a zero-length range.
                if (f.lightofs < 0
                    || std::size_t(f.lightofs) > map.lighting.size()
                    || surface.styles * surface.rgb_size > map.lighting.size() - f.lightofs)
                    return fail("invalid face lighting range", i);
            }
            return true;
        }
    }

    bool validate_lighting(const map_data &map, std::string &error)
    {
        std::vector<surface> surfaces;
        return collect(map, parse_entities(map.entities), surfaces, error);
    }

    bool validate_baked_lighting(const map_data &map, std::string &error)
    {
        if (map.lighting.empty() || std::none_of(map.faces.begin(), map.faces.end(),
                [](const dface_t &face) { return face.lightofs >= 0; }))
            error = "BSP has no baked lighting";
        else if (std::any_of(map.bspx.begin(), map.bspx.end(), [](const bspx_lump &lump) {
                     return lump.name == lighting_preview_lump;
                 }))
            error = "a preview BSP cannot be a lighting baseline";
        else
            return validate_lighting(map, error);
        return false;
    }

    bool merge_lighting(map_data &current, const map_data &baseline,
                        const std::array<byte, 3> &ambient,
                        light_merge_report &report, std::string &error)
    {
        const auto old_entities = parse_entities(baseline.entities);
        const auto new_entities = parse_entities(current.entities);
        std::vector<surface> old_surfaces, new_surfaces;
        if (!collect(baseline, old_entities, old_surfaces, error)
            || !collect(current, new_entities, new_surfaces, error))
            return false;
        const auto old_styles = bindings(old_entities);
        const auto new_styles = bindings(new_entities);

        std::unordered_map<std::string_view, std::size_t> candidates;
        std::unordered_map<std::string_view, std::size_t> occurrences;
        const auto ambiguous = old_surfaces.size();
        for (std::size_t i = 0; i < old_surfaces.size(); ++i)
        {
            if (old_surfaces[i].key.empty())
                continue;
            const auto [it, inserted] = candidates.emplace(old_surfaces[i].key, i);
            if (!inserted)
                it->second = ambiguous;
        }
        for (const auto &surface : new_surfaces)
            ++occurrences[surface.key];

        auto faces = current.faces;
        std::vector<byte> lighting;
        light_merge_report counts;
        for (std::size_t i = 0; i < faces.size(); ++i)
        {
            const auto &surface = new_surfaces[i];
            auto &face = faces[i];
            if (surface.rgb_size == 0)
            {
                ++counts.skipped;
                continue;
            }
            const dface_t *reuse = nullptr;
            std::size_t styles = 1;
            const auto match = candidates.find(surface.key);
            if (match != candidates.end() && match->second != ambiguous
                && occurrences.at(surface.key) == 1)
            {
                const auto &old = baseline.faces[match->second];
                const auto count = old_surfaces[match->second].styles;
                const auto compatible = [&](byte style) {
                    return style < 32 || (!new_styles[style].empty() && new_styles[style] == old_styles[style]);
                };
                if (count && (!surface.styles || std::equal(std::begin(face.styles),
                        std::end(face.styles), std::begin(old.styles)))
                    && std::all_of(old.styles, old.styles + count, compatible))
                {
                    reuse = &old;
                    styles = count;
                }
            }
            const auto size = surface.rgb_size * styles;
            if (size > std::size_t(limits::max_map_lightdata) - lighting.size())
            {
                error = "merged lighting exceeds the BSP v30 lighting limit";
                return false;
            }
            face.lightofs = static_cast<int>(lighting.size());
            if (reuse)
            {
                std::copy(std::begin(reuse->styles), std::end(reuse->styles), std::begin(face.styles));
                const auto *samples = baseline.lighting.data() + reuse->lightofs;
                lighting.insert(lighting.end(), samples, samples + size);
                ++counts.reused;
            }
            else
            {
                std::fill(std::begin(face.styles), std::end(face.styles), unused_style);
                face.styles[0] = 0;
                for (std::size_t sample = 0; sample < size; sample += ambient.size())
                    lighting.insert(lighting.end(), ambient.begin(), ambient.end());
                ++counts.ambient;
            }
        }
        if (lighting.empty())
        {
            error = "no eligible lightmapped surfaces";
            return false;
        }
        current.faces = std::move(faces);
        current.lighting = std::move(lighting);
        report = counts;
        return true;
    }

    bspx_lump encode_lighting_preview(const lighting_preview_info &info)
    {
        bspx_lump lump{lighting_preview_lump, {}};
        binary::writer out(lump.data);
        out.u32(1);
        for (const auto *hash : {&info.baseline, &info.profile, &info.snapshot})
            out.raw(hash->data(), hash->size());
        out.u32(info.faces.reused);
        out.u32(info.faces.ambient);
        out.u32(info.faces.skipped);
        out.raw(info.ambient.data(), info.ambient.size());
        out.u32(static_cast<std::uint32_t>(info.unix_seconds));
        out.u32(static_cast<std::uint32_t>(info.unix_seconds >> 32));
        return lump;
    }

    bool decode_lighting_preview(const bspx_lump &lump, lighting_preview_info &info)
    {
        if (lump.name != lighting_preview_lump || lump.data.size() != 123)
            return false;
        binary::reader in(lump.data);
        lighting_preview_info decoded;
        std::uint32_t version, low, high;
        if (!in.u32(version) || version != 1
            || !in.take(decoded.baseline.data(), decoded.baseline.size())
            || !in.take(decoded.profile.data(), decoded.profile.size())
            || !in.take(decoded.snapshot.data(), decoded.snapshot.size())
            || !in.u32(decoded.faces.reused) || !in.u32(decoded.faces.ambient)
            || !in.u32(decoded.faces.skipped)
            || !in.take(decoded.ambient.data(), decoded.ambient.size())
            || !in.u32(low) || !in.u32(high))
            return false;
        decoded.unix_seconds = (std::uint64_t(high) << 32) | low;
        info = decoded;
        return true;
    }
}
