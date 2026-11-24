#pragma once

#include <array>
#include <utility>
#include <vector>

#include "../math/vector.h"

namespace csg
{
    struct decomp_triangle
    {
        math::vec3v points[3];
    };

    struct convex_decomp_options
    {
        int max_hulls = 16;
        double concavity = 2.0;
        double min_thickness = 1.0;
        int plane_candidates = 6;
        int max_hull_vertices = 0; // 0 = unlimited; >0 caps per-hull vertices (>= 6)
    };

    struct convex_piece_plane
    {
        math::vec3v normal;
        double dist = 0.0;
    };

    struct convex_piece
    {
        std::vector<math::vec3v> vertices;
        std::vector<std::array<int, 3>> triangles;
        std::vector<std::pair<int, int>> edges;
        std::vector<convex_piece_plane> planes;
        math::vec3v mins{};
        math::vec3v maxs{};
        double volume = 0.0;
        bool was_extruded = false;
    };

    // Build a closed 3D convex hull from arbitrary world-space points.
    // Nearly planar point sets are extruded symmetrically along a valid normal
    // by min_thickness so the result always has positive 3D volume.
    bool build_convex_hull_3d(
        const std::vector<math::vec3v> &points,
        convex_piece &out,
        double min_thickness = 1.0,
        const math::vec3v *preferred_normal = nullptr);

    // Decompose an arbitrary (potentially non-watertight or disconnected)
    // triangle soup into at most options.max_hulls convex pieces whose
    // maximum directional concavity depth is within options.concavity.
    std::vector<convex_piece> decompose_triangles_convex(
        const std::vector<decomp_triangle> &triangles,
        const convex_decomp_options &options = {});
}
