#include "convex_decomp.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <numeric>
#include <queue>
#include <unordered_map>
#include <utility>
#include <vector>

namespace csg
{
    namespace
    {
        struct dvec3
        {
            double x = 0.0;
            double y = 0.0;
            double z = 0.0;

            dvec3 operator+(const dvec3 &o) const { return {x + o.x, y + o.y, z + o.z}; }
            dvec3 operator-(const dvec3 &o) const { return {x - o.x, y - o.y, z - o.z}; }
            dvec3 operator*(double s) const { return {x * s, y * s, z * s}; }
            dvec3 operator-() const { return {-x, -y, -z}; }
            dvec3 &operator+=(const dvec3 &o) { x += o.x; y += o.y; z += o.z; return *this; }
        };

        double dot(const dvec3 &a, const dvec3 &b)
        {
            return a.x * b.x + a.y * b.y + a.z * b.z;
        }

        dvec3 cross(const dvec3 &a, const dvec3 &b)
        {
            return {
                a.y * b.z - a.z * b.y,
                a.z * b.x - a.x * b.z,
                a.x * b.y - a.y * b.x
            };
        }

        double length_sq(const dvec3 &v)
        {
            return dot(v, v);
        }

        double length(const dvec3 &v)
        {
            return std::sqrt(length_sq(v));
        }

        bool normalize(dvec3 &v, double eps = 1e-12)
        {
            const double len = length(v);
            if (len <= eps)
                return false;
            const double inv = 1.0 / len;
            v.x *= inv;
            v.y *= inv;
            v.z *= inv;
            return true;
        }

        dvec3 to_dvec(const math::vec3v &v)
        {
            return {(double)v.x, (double)v.y, (double)v.z};
        }

        math::vec3v to_vec3v(const dvec3 &v)
        {
            return {(vec_t)v.x, (vec_t)v.y, (vec_t)v.z};
        }

        struct cell_key
        {
            std::int64_t x = 0;
            std::int64_t y = 0;
            std::int64_t z = 0;

            bool operator==(const cell_key &o) const
            {
                return x == o.x && y == o.y && z == o.z;
            }
        };

        struct cell_hash
        {
            std::size_t operator()(const cell_key &k) const
            {
                std::size_t h = (std::size_t)(k.x * 73856093LL);
                h ^= (std::size_t)(k.y * 19349663LL);
                h ^= (std::size_t)(k.z * 83492791LL);
                return h;
            }
        };

        std::vector<dvec3> deduplicate_points(const std::vector<dvec3> &raw, double tol = 1e-4)
        {
            std::vector<dvec3> out;
            out.reserve(raw.size());
            const double inv_cell = 1.0 / std::max(tol, 1e-6);
            const double tol_sq = tol * tol;
            std::unordered_map<cell_key, std::vector<int>, cell_hash> grid;
            grid.reserve(raw.size());

            for (const dvec3 &p : raw)
            {
                if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
                    continue;

                const std::int64_t gx = (std::int64_t)std::llround(p.x * inv_cell);
                const std::int64_t gy = (std::int64_t)std::llround(p.y * inv_cell);
                const std::int64_t gz = (std::int64_t)std::llround(p.z * inv_cell);

                bool dup = false;
                for (int dx = -1; dx <= 1 && !dup; dx++)
                {
                    for (int dy = -1; dy <= 1 && !dup; dy++)
                    {
                        for (int dz = -1; dz <= 1 && !dup; dz++)
                        {
                            const auto it = grid.find({gx + dx, gy + dy, gz + dz});
                            if (it == grid.end())
                                continue;
                            for (int idx : it->second)
                            {
                                if (length_sq(out[(std::size_t)idx] - p) <= tol_sq)
                                {
                                    dup = true;
                                    break;
                                }
                            }
                        }
                    }
                }
                if (!dup)
                {
                    const int new_idx = (int)out.size();
                    out.push_back(p);
                    grid[{gx, gy, gz}].push_back(new_idx);
                }
            }
            return out;
        }

        struct qh_face
        {
            int v[3] = {-1, -1, -1};
            int adj[3] = {-1, -1, -1};
            dvec3 normal{};
            double dist = 0.0;
            std::vector<int> outside;
            int max_point = -1;
            double max_dist = 0.0;
            bool alive = false;
        };

        void recompute_face_plane(qh_face &face, const std::vector<dvec3> &pts, const dvec3 &interior)
        {
            const dvec3 &a = pts[(std::size_t)face.v[0]];
            const dvec3 &b = pts[(std::size_t)face.v[1]];
            const dvec3 &c = pts[(std::size_t)face.v[2]];
            dvec3 n = cross(b - a, c - a);
            if (!normalize(n, 1e-14))
            {
                face.normal = {0.0, 0.0, 1.0};
                face.dist = 0.0;
                return;
            }
            double d = dot(n, a);
            if (dot(n, interior) - d > 0.0)
            {
                std::swap(face.v[1], face.v[2]);
                std::swap(face.adj[0], face.adj[2]);
                n = -n;
                d = -d;
            }
            face.normal = n;
            face.dist = d;
        }

        int find_edge_slot(const qh_face &face, int a, int b)
        {
            for (int e = 0; e < 3; e++)
            {
                if (face.v[e] == a && face.v[(e + 1) % 3] == b)
                    return e;
            }
            return -1;
        }

        void replace_neighbor(qh_face &face, int old_f, int new_f, int edge_a, int edge_b)
        {
            for (int e = 0; e < 3; e++)
            {
                if (face.adj[e] == old_f && face.v[e] == edge_a && face.v[(e + 1) % 3] == edge_b)
                {
                    face.adj[e] = new_f;
                    return;
                }
            }
            for (int e = 0; e < 3; e++)
            {
                if (face.adj[e] == old_f)
                {
                    face.adj[e] = new_f;
                    return;
                }
            }
        }

        struct horizon_edge
        {
            int a = -1;
            int b = -1;
            int surviving_face = -1;
            int visible_face = -1;
        };

        bool run_quickhull(const std::vector<dvec3> &pts, std::vector<std::array<int, 3>> &out_tris)
        {
            out_tris.clear();
            const int n = (int)pts.size();
            if (n < 4)
                return false;

            // Find extreme indices along 3 axes to pick well-separated seed tetrahedron.
            int min_idx[3] = {0, 0, 0};
            int max_idx[3] = {0, 0, 0};
            for (int i = 1; i < n; i++)
            {
                const dvec3 &p = pts[(std::size_t)i];
                if (p.x < pts[(std::size_t)min_idx[0]].x) min_idx[0] = i;
                if (p.x > pts[(std::size_t)max_idx[0]].x) max_idx[0] = i;
                if (p.y < pts[(std::size_t)min_idx[1]].y) min_idx[1] = i;
                if (p.y > pts[(std::size_t)max_idx[1]].y) max_idx[1] = i;
                if (p.z < pts[(std::size_t)min_idx[2]].z) min_idx[2] = i;
                if (p.z > pts[(std::size_t)max_idx[2]].z) max_idx[2] = i;
            }

            int i0 = 0;
            int i1 = 0;
            double best_pair_sq = -1.0;
            int cand_idx[6] = {min_idx[0], max_idx[0], min_idx[1], max_idx[1], min_idx[2], max_idx[2]};
            for (int a = 0; a < 6; a++)
            {
                for (int b = a + 1; b < 6; b++)
                {
                    const double dsq = length_sq(pts[(std::size_t)cand_idx[b]] - pts[(std::size_t)cand_idx[a]]);
                    if (dsq > best_pair_sq)
                    {
                        best_pair_sq = dsq;
                        i0 = cand_idx[a];
                        i1 = cand_idx[b];
                    }
                }
            }
            if (best_pair_sq < 1e-10)
                return false;

            dvec3 line_dir = pts[(std::size_t)i1] - pts[(std::size_t)i0];
            normalize(line_dir, 1e-12);

            int i2 = -1;
            double best_line_sq = 1e-10;
            for (int i = 0; i < n; i++)
            {
                if (i == i0 || i == i1)
                    continue;
                const dvec3 delta = pts[(std::size_t)i] - pts[(std::size_t)i0];
                const dvec3 perp = cross(delta, line_dir);
                const double dsq = length_sq(perp);
                if (dsq > best_line_sq)
                {
                    best_line_sq = dsq;
                    i2 = i;
                }
            }
            if (i2 < 0)
                return false;

            dvec3 base_n = cross(pts[(std::size_t)i1] - pts[(std::size_t)i0],
                                 pts[(std::size_t)i2] - pts[(std::size_t)i0]);
            if (!normalize(base_n, 1e-12))
                return false;
            const double base_d = dot(base_n, pts[(std::size_t)i0]);

            int i3 = -1;
            double best_plane_dist = 1e-6;
            for (int i = 0; i < n; i++)
            {
                if (i == i0 || i == i1 || i == i2)
                    continue;
                const double dist = std::fabs(dot(base_n, pts[(std::size_t)i]) - base_d);
                if (dist > best_plane_dist)
                {
                    best_plane_dist = dist;
                    i3 = i;
                }
            }
            if (i3 < 0)
                return false;

            const dvec3 tet_interior =
                (pts[(std::size_t)i0] + pts[(std::size_t)i1] + pts[(std::size_t)i2] + pts[(std::size_t)i3]) * 0.25;

            double max_coord = 1.0;
            for (const dvec3 &p : pts)
            {
                max_coord = std::max(max_coord, std::fabs(p.x));
                max_coord = std::max(max_coord, std::fabs(p.y));
                max_coord = std::max(max_coord, std::fabs(p.z));
            }
            const double eps_vis = std::max(1e-6, max_coord * 1e-7);

            std::vector<qh_face> faces(4);
            const int tet_verts[4][3] = {
                {i0, i1, i2},
                {i0, i3, i1},
                {i1, i3, i2},
                {i2, i3, i0}
            };
            for (int f = 0; f < 4; f++)
            {
                faces[(std::size_t)f].v[0] = tet_verts[f][0];
                faces[(std::size_t)f].v[1] = tet_verts[f][1];
                faces[(std::size_t)f].v[2] = tet_verts[f][2];
                faces[(std::size_t)f].alive = true;
                recompute_face_plane(faces[(std::size_t)f], pts, tet_interior);
            }
            for (int f = 0; f < 4; f++)
            {
                for (int e = 0; e < 3; e++)
                {
                    const int a = faces[(std::size_t)f].v[e];
                    const int b = faces[(std::size_t)f].v[(e + 1) % 3];
                    for (int g = 0; g < 4; g++)
                    {
                        if (g == f)
                            continue;
                        if (find_edge_slot(faces[(std::size_t)g], b, a) >= 0)
                        {
                            faces[(std::size_t)f].adj[e] = g;
                            break;
                        }
                    }
                }
            }

            std::vector<uint8_t> consumed((std::size_t)n, 0);
            consumed[(std::size_t)i0] = 1;
            consumed[(std::size_t)i1] = 1;
            consumed[(std::size_t)i2] = 1;
            consumed[(std::size_t)i3] = 1;

            auto assign_point = [&](int pt_idx, const std::vector<int> &candidate_faces) {
                if (consumed[(std::size_t)pt_idx])
                    return;
                const dvec3 &p = pts[(std::size_t)pt_idx];
                int best_f = -1;
                double best_d = eps_vis;
                for (int f_idx : candidate_faces)
                {
                    const qh_face &face = faces[(std::size_t)f_idx];
                    if (!face.alive)
                        continue;
                    const double d = dot(face.normal, p) - face.dist;
                    if (d > best_d)
                    {
                        best_d = d;
                        best_f = f_idx;
                    }
                }
                if (best_f >= 0)
                {
                    qh_face &target = faces[(std::size_t)best_f];
                    target.outside.push_back(pt_idx);
                    if (best_d > target.max_dist)
                    {
                        target.max_dist = best_d;
                        target.max_point = pt_idx;
                    }
                }
            };

            const std::vector<int> initial_faces = {0, 1, 2, 3};
            for (int i = 0; i < n; i++)
                assign_point(i, initial_faces);

            const int max_iterations = n + 16;
            for (int iter = 0; iter < max_iterations; iter++)
            {
                int seed_face = -1;
                double seed_dist = eps_vis;
                for (int f = 0; f < (int)faces.size(); f++)
                {
                    const qh_face &face = faces[(std::size_t)f];
                    if (!face.alive || face.max_point < 0)
                        continue;
                    if (consumed[(std::size_t)face.max_point])
                        continue;
                    if (face.max_dist > seed_dist)
                    {
                        seed_dist = face.max_dist;
                        seed_face = f;
                    }
                }
                if (seed_face < 0)
                    break;

                const int apex = faces[(std::size_t)seed_face].max_point;
                const dvec3 &apex_pt = pts[(std::size_t)apex];
                consumed[(std::size_t)apex] = 1;

                // Collect connected visible region from seed_face.
                std::vector<uint8_t> visible(faces.size(), 0);
                std::vector<int> visible_list;
                std::vector<int> stack = {seed_face};
                visible[(std::size_t)seed_face] = 1;
                while (!stack.empty())
                {
                    const int f = stack.back();
                    stack.pop_back();
                    visible_list.push_back(f);
                    for (int e = 0; e < 3; e++)
                    {
                        const int nb = faces[(std::size_t)f].adj[e];
                        if (nb < 0 || !faces[(std::size_t)nb].alive || visible[(std::size_t)nb])
                            continue;
                        if (dot(faces[(std::size_t)nb].normal, apex_pt) - faces[(std::size_t)nb].dist > eps_vis)
                        {
                            visible[(std::size_t)nb] = 1;
                            stack.push_back(nb);
                        }
                    }
                }

                // Extract directed horizon edges bounding visible_list, repairing any
                // pinched vertex by folding adjacent nearly-coplanar faces into visible.
                std::vector<horizon_edge> unordered_horizon;
                bool horizon_valid = false;
                for (int repair = 0; repair < 32; repair++)
                {
                    unordered_horizon.clear();
                    for (int f : visible_list)
                    {
                        const qh_face &face = faces[(std::size_t)f];
                        for (int e = 0; e < 3; e++)
                        {
                            const int nb = face.adj[e];
                            if (nb >= 0 && !visible[(std::size_t)nb] && faces[(std::size_t)nb].alive)
                            {
                                unordered_horizon.push_back({face.v[e], face.v[(e + 1) % 3], nb, f});
                            }
                        }
                    }
                    if (unordered_horizon.size() < 3)
                        break;

                    std::unordered_map<int, int> out_count;
                    std::unordered_map<int, int> in_count;
                    int pinch_vertex = -1;
                    for (const horizon_edge &he : unordered_horizon)
                    {
                        out_count[he.a]++;
                        in_count[he.b]++;
                    }
                    for (const horizon_edge &he : unordered_horizon)
                    {
                        if (out_count[he.a] != 1 || in_count[he.a] != 1)
                        {
                            pinch_vertex = he.a;
                            break;
                        }
                    }
                    if (pinch_vertex >= 0)
                    {
                        bool expanded = false;
                        for (const horizon_edge &he : unordered_horizon)
                        {
                            if ((he.a == pinch_vertex || he.b == pinch_vertex)
                                && !visible[(std::size_t)he.surviving_face])
                            {
                                visible[(std::size_t)he.surviving_face] = 1;
                                visible_list.push_back(he.surviving_face);
                                expanded = true;
                            }
                        }
                        if (!expanded)
                            break;
                        continue;
                    }

                    // Ensure every cone triangle (a, b, apex) is strictly non-degenerate
                    // and faces outward relative to tet_interior. If a surviving neighbor
                    // makes an inward fold, absorb that neighbor into visible.
                    bool bad_cone = false;
                    for (const horizon_edge &he : unordered_horizon)
                    {
                        const dvec3 &pa = pts[(std::size_t)he.a];
                        const dvec3 &pb = pts[(std::size_t)he.b];
                        const dvec3 tri_n = cross(pb - pa, apex_pt - pa);
                        if (length_sq(tri_n) <= 1e-20 || dot(tri_n, tet_interior - pa) >= -1e-12)
                        {
                            if (!visible[(std::size_t)he.surviving_face])
                            {
                                visible[(std::size_t)he.surviving_face] = 1;
                                visible_list.push_back(he.surviving_face);
                                bad_cone = true;
                            }
                        }
                    }
                    if (bad_cone)
                        continue;

                    // Ensure ordering is a single simple closed loop.
                    std::unordered_map<int, horizon_edge> next_edge;
                    for (const horizon_edge &he : unordered_horizon)
                        next_edge[he.a] = he;

                    std::vector<horizon_edge> ordered;
                    ordered.reserve(unordered_horizon.size());
                    int cur = unordered_horizon[0].a;
                    for (std::size_t k = 0; k < unordered_horizon.size(); k++)
                    {
                        const auto it = next_edge.find(cur);
                        if (it == next_edge.end())
                            break;
                        ordered.push_back(it->second);
                        cur = it->second.b;
                    }
                    if (ordered.size() == unordered_horizon.size() && cur == ordered[0].a)
                    {
                        unordered_horizon = std::move(ordered);
                        horizon_valid = true;
                    }
                    break;
                }

                if (!horizon_valid || unordered_horizon.size() < 3)
                    continue;

                // Gather orphaned outside points from visible faces before killing them.
                std::vector<int> orphan_pts;
                for (int f : visible_list)
                {
                    qh_face &face = faces[(std::size_t)f];
                    orphan_pts.insert(orphan_pts.end(), face.outside.begin(), face.outside.end());
                    face.outside.clear();
                    face.alive = false;
                }

                const int k = (int)unordered_horizon.size();
                const int first_new = (int)faces.size();
                faces.resize((std::size_t)(first_new + k));
                std::vector<int> new_indices((std::size_t)k);

                for (int i = 0; i < k; i++)
                {
                    const int nf = first_new + i;
                    new_indices[(std::size_t)i] = nf;
                    const horizon_edge &he = unordered_horizon[(std::size_t)i];
                    qh_face &face = faces[(std::size_t)nf];
                    face.v[0] = he.a;
                    face.v[1] = he.b;
                    face.v[2] = apex;
                    face.adj[0] = he.surviving_face;
                    face.adj[1] = first_new + ((i + 1) % k);
                    face.adj[2] = first_new + ((i + k - 1) % k);
                    face.alive = true;
                    recompute_face_plane(face, pts, tet_interior);

                    // Ensure our assumed winding wasn't flipped by recompute_face_plane.
                    // In recompute_face_plane, adj[0] is untouched because edge 0 stays across v0-v1?
                    // Note: if recompute_face_plane swapped v1 & v2, adj[0] swapped with adj[2]!
                    // Re-link explicitly by shared vertex pair below so adjacency stays exact.
                    replace_neighbor(faces[(std::size_t)he.surviving_face], he.visible_face, nf, he.b, he.a);
                }

                // Enforce exact edge-mate symmetry among the cone's k new faces.
                for (int i = 0; i < k; i++)
                {
                    const int nf = first_new + i;
                    const int next_f = first_new + ((i + 1) % k);
                    const int prev_f = first_new + ((i + k - 1) % k);
                    qh_face &face = faces[(std::size_t)nf];
                    for (int e = 0; e < 3; e++)
                    {
                        const int ea = face.v[e];
                        const int eb = face.v[(e + 1) % 3];
                        if (ea == unordered_horizon[(std::size_t)i].a && eb == unordered_horizon[(std::size_t)i].b)
                            face.adj[e] = unordered_horizon[(std::size_t)i].surviving_face;
                        else if (eb == apex)
                            face.adj[e] = next_f;
                        else
                            face.adj[e] = prev_f;
                    }
                }

                for (int pt_idx : orphan_pts)
                    assign_point(pt_idx, new_indices);
            }

            for (const qh_face &face : faces)
            {
                if (!face.alive)
                    continue;
                out_tris.push_back({face.v[0], face.v[1], face.v[2]});
            }
            return out_tris.size() >= 4;
        }

        void finalize_convex_piece(
            const std::vector<dvec3> &pts,
            const std::vector<std::array<int, 3>> &tris,
            const dvec3 &origin_shift,
            bool was_extruded,
            convex_piece &out)
        {
            out = {};
            out.was_extruded = was_extruded;

            std::vector<int> remap(pts.size(), -1);
            for (const auto &t : tris)
            {
                std::array<int, 3> mapped{};
                for (int k = 0; k < 3; k++)
                {
                    const int old_v = t[(std::size_t)k];
                    if (remap[(std::size_t)old_v] < 0)
                    {
                        remap[(std::size_t)old_v] = (int)out.vertices.size();
                        out.vertices.push_back(to_vec3v(pts[(std::size_t)old_v] + origin_shift));
                    }
                    mapped[(std::size_t)k] = remap[(std::size_t)old_v];
                }
                if (mapped[0] != mapped[1] && mapped[1] != mapped[2] && mapped[2] != mapped[0])
                    out.triangles.push_back(mapped);
            }

            if (out.vertices.size() < 4 || out.triangles.size() < 4)
            {
                out = {};
                return;
            }

            // Center-shifted vertices in double for tight planes & volume.
            std::vector<dvec3> world_pts(out.vertices.size());
            dvec3 center{};
            for (std::size_t i = 0; i < out.vertices.size(); i++)
            {
                world_pts[i] = to_dvec(out.vertices[i]);
                center += world_pts[i];
            }
            center = center * (1.0 / (double)out.vertices.size());

            out.mins = out.vertices[0];
            out.maxs = out.vertices[0];
            for (const math::vec3v &v : out.vertices)
            {
                out.mins.x = std::min(out.mins.x, v.x);
                out.mins.y = std::min(out.mins.y, v.y);
                out.mins.z = std::min(out.mins.z, v.z);
                out.maxs.x = std::max(out.maxs.x, v.x);
                out.maxs.y = std::max(out.maxs.y, v.y);
                out.maxs.z = std::max(out.maxs.z, v.z);
            }

            std::vector<dvec3> tri_normals(out.triangles.size());
            double volume6 = 0.0;
            for (std::size_t ti = 0; ti < out.triangles.size(); ti++)
            {
                auto &t = out.triangles[ti];
                dvec3 &a = world_pts[(std::size_t)t[0]];
                dvec3 &b = world_pts[(std::size_t)t[1]];
                dvec3 &c = world_pts[(std::size_t)t[2]];
                dvec3 n = cross(b - a, c - a);
                if (dot(n, center - a) > 0.0)
                {
                    std::swap(t[1], t[2]);
                    n = -n;
                }
                dvec3 unit = n;
                normalize(unit, 1e-14);
                tri_normals[ti] = unit;
                volume6 += dot(a - center, cross(b - center, c - center));
            }
            out.volume = std::max(0.0, volume6 / 6.0);

            // Extract sharp/outer edges (skip purely coplanar interior diagonals).
            std::map<std::pair<int, int>, std::vector<int>> edge_faces;
            for (std::size_t ti = 0; ti < out.triangles.size(); ti++)
            {
                const auto &t = out.triangles[ti];
                for (int e = 0; e < 3; e++)
                {
                    const int a = t[(std::size_t)e];
                    const int b = t[(std::size_t)((e + 1) % 3)];
                    edge_faces[{std::min(a, b), std::max(a, b)}].push_back((int)ti);
                }
            }
            for (const auto &entry : edge_faces)
            {
                if (entry.second.size() == 2)
                {
                    const dvec3 &n0 = tri_normals[(std::size_t)entry.second[0]];
                    const dvec3 &n1 = tri_normals[(std::size_t)entry.second[1]];
                    if (dot(n0, n1) > 0.99995)
                        continue;
                }
                out.edges.push_back(entry.first);
            }

            // Merge coplanar planes while recomputing exact enclosing support dist.
            for (const dvec3 &n : tri_normals)
            {
                if (length_sq(n) < 0.5)
                    continue;
                bool merged = false;
                for (convex_piece_plane &pl : out.planes)
                {
                    if (dot(to_dvec(pl.normal), n) > 0.9995)
                    {
                        merged = true;
                        break;
                    }
                }
                if (!merged)
                {
                    double support = -std::numeric_limits<double>::max();
                    for (const dvec3 &wp : world_pts)
                        support = std::max(support, dot(n, wp));
                    out.planes.push_back({to_vec3v(n), support});
                }
            }
        }

        bool build_hull_dvec(
            const std::vector<dvec3> &raw_points,
            convex_piece &out,
            double min_thickness,
            const dvec3 *preferred_normal)
        {
            out = {};
            std::vector<dvec3> unique = deduplicate_points(raw_points, 1e-4);
            if (unique.size() < 3)
                return false;

            dvec3 origin{};
            for (const dvec3 &p : unique)
                origin += p;
            origin = origin * (1.0 / (double)unique.size());
            for (dvec3 &p : unique)
                p = p - origin;

            // Measure flatness against best seed plane.
            int i0 = 0;
            int i1 = 0;
            double best_pair_sq = -1.0;
            for (int axis = 0; axis < 3; axis++)
            {
                int lo = 0;
                int hi = 0;
                for (int i = 1; i < (int)unique.size(); i++)
                {
                    const double v = axis == 0 ? unique[(std::size_t)i].x : (axis == 1 ? unique[(std::size_t)i].y : unique[(std::size_t)i].z);
                    const double vlo = axis == 0 ? unique[(std::size_t)lo].x : (axis == 1 ? unique[(std::size_t)lo].y : unique[(std::size_t)lo].z);
                    const double vhi = axis == 0 ? unique[(std::size_t)hi].x : (axis == 1 ? unique[(std::size_t)hi].y : unique[(std::size_t)hi].z);
                    if (v < vlo) lo = i;
                    if (v > vhi) hi = i;
                }
                const double dsq = length_sq(unique[(std::size_t)hi] - unique[(std::size_t)lo]);
                if (dsq > best_pair_sq)
                {
                    best_pair_sq = dsq;
                    i0 = lo;
                    i1 = hi;
                }
            }
            if (best_pair_sq < 1e-8)
                return false;

            dvec3 line_dir = unique[(std::size_t)i1] - unique[(std::size_t)i0];
            normalize(line_dir, 1e-12);
            int i2 = -1;
            double best_line_sq = 1e-8;
            for (int i = 0; i < (int)unique.size(); i++)
            {
                if (i == i0 || i == i1)
                    continue;
                const double dsq = length_sq(cross(unique[(std::size_t)i] - unique[(std::size_t)i0], line_dir));
                if (dsq > best_line_sq)
                {
                    best_line_sq = dsq;
                    i2 = i;
                }
            }
            if (i2 < 0)
                return false;

            dvec3 base_n = cross(unique[(std::size_t)i1] - unique[(std::size_t)i0],
                                 unique[(std::size_t)i2] - unique[(std::size_t)i0]);
            if (!normalize(base_n, 1e-12))
                return false;

            double max_depth = 0.0;
            const double base_d = dot(base_n, unique[(std::size_t)i0]);
            for (const dvec3 &p : unique)
                max_depth = std::max(max_depth, std::fabs(dot(base_n, p) - base_d));

            const double clamped_thickness = std::max(0.1, min_thickness);
            const bool flat = max_depth < std::max(0.05, clamped_thickness * 0.25);

            std::vector<dvec3> hull_input;
            if (flat)
            {
                dvec3 extrude_n = base_n;
                if (preferred_normal && length_sq(*preferred_normal) > 0.25 && dot(extrude_n, *preferred_normal) < 0.0)
                    extrude_n = -extrude_n;
                const dvec3 half_offset = extrude_n * (0.5 * clamped_thickness);
                hull_input.reserve(unique.size() * 2);
                for (const dvec3 &p : unique)
                {
                    hull_input.push_back(p + half_offset);
                    hull_input.push_back(p - half_offset);
                }
                hull_input = deduplicate_points(hull_input, 1e-4);
            }
            else
            {
                hull_input = std::move(unique);
            }

            std::vector<std::array<int, 3>> tris;
            if (!run_quickhull(hull_input, tris))
                return false;

            finalize_convex_piece(hull_input, tris, origin, flat, out);
            return out.vertices.size() >= 4 && out.planes.size() >= 4;
        }

        struct work_tri
        {
            dvec3 p[3];
            dvec3 normal;
            double area = 0.0;
        };

        std::vector<dvec3> extract_points(const std::vector<work_tri> &tris)
        {
            std::vector<dvec3> pts;
            pts.reserve(tris.size() * 3);
            for (const work_tri &t : tris)
            {
                pts.push_back(t.p[0]);
                pts.push_back(t.p[1]);
                pts.push_back(t.p[2]);
            }
            return pts;
        }

        dvec3 average_triangle_normal(const std::vector<work_tri> &tris)
        {
            dvec3 sum{};
            for (const work_tri &t : tris)
                sum += t.normal * t.area;
            normalize(sum, 1e-12);
            return sum;
        }

        // Compute principal axes via 3x3 Jacobi symmetric eigensolver (sorted largest variance first).
        std::array<dvec3, 3> compute_pca_axes(const std::vector<work_tri> &tris)
        {
            dvec3 mean{};
            double total_weight = 0.0;
            for (const work_tri &t : tris)
            {
                const dvec3 c = (t.p[0] + t.p[1] + t.p[2]) * (1.0 / 3.0);
                mean += c * t.area;
                total_weight += t.area;
            }
            if (total_weight <= 1e-12)
                return {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
            mean = mean * (1.0 / total_weight);

            double cov[3][3] = {};
            for (const work_tri &t : tris)
            {
                for (int k = 0; k < 3; k++)
                {
                    const dvec3 d = t.p[k] - mean;
                    const double w = t.area;
                    cov[0][0] += w * d.x * d.x;
                    cov[0][1] += w * d.x * d.y;
                    cov[0][2] += w * d.x * d.z;
                    cov[1][1] += w * d.y * d.y;
                    cov[1][2] += w * d.y * d.z;
                    cov[2][2] += w * d.z * d.z;
                }
            }
            cov[1][0] = cov[0][1];
            cov[2][0] = cov[0][2];
            cov[2][1] = cov[1][2];

            double v[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
            for (int sweep = 0; sweep < 16; sweep++)
            {
                int p = 0;
                int q = 1;
                double max_off = std::fabs(cov[0][1]);
                if (std::fabs(cov[0][2]) > max_off) { p = 0; q = 2; max_off = std::fabs(cov[0][2]); }
                if (std::fabs(cov[1][2]) > max_off) { p = 1; q = 2; max_off = std::fabs(cov[1][2]); }
                if (max_off < 1e-12)
                    break;

                const double app = cov[p][p];
                const double aqq = cov[q][q];
                const double apq = cov[p][q];
                const double tau = (aqq - app) / (2.0 * apq);
                const double t = tau >= 0.0
                    ? 1.0 / (tau + std::sqrt(1.0 + tau * tau))
                    : -1.0 / (-tau + std::sqrt(1.0 + tau * tau));
                const double c = 1.0 / std::sqrt(1.0 + t * t);
                const double s = t * c;

                cov[p][p] = app - t * apq;
                cov[q][q] = aqq + t * apq;
                cov[p][q] = cov[q][p] = 0.0;
                for (int r = 0; r < 3; r++)
                {
                    if (r == p || r == q)
                        continue;
                    const double arp = cov[r][p];
                    const double arq = cov[r][q];
                    cov[r][p] = cov[p][r] = c * arp - s * arq;
                    cov[r][q] = cov[q][r] = s * arp + c * arq;
                }
                for (int r = 0; r < 3; r++)
                {
                    const double vrp = v[r][p];
                    const double vrq = v[r][q];
                    v[r][p] = c * vrp - s * vrq;
                    v[r][q] = s * vrp + c * vrq;
                }
            }

            std::array<int, 3> order = {0, 1, 2};
            std::sort(order.begin(), order.end(), [&](int a, int b) {
                return cov[a][a] > cov[b][b];
            });

            std::array<dvec3, 3> axes;
            for (int k = 0; k < 3; k++)
            {
                const int col = order[(std::size_t)k];
                axes[(std::size_t)k] = {v[0][col], v[1][col], v[2][col]};
                normalize(axes[(std::size_t)k], 1e-12);
            }
            return axes;
        }

        double point_clearance_in_hull(const convex_piece &hull, const dvec3 &pt)
        {
            double best = std::numeric_limits<double>::max();
            for (const convex_piece_plane &pl : hull.planes)
            {
                best = std::min(best, pl.dist - dot(to_dvec(pl.normal), pt));
            }
            return std::max(0.0, best);
        }

        struct concavity_info
        {
            double max_depth = 0.0;
            dvec3 deepest_point{};
        };

        concavity_info measure_concavity(const convex_piece &hull, const std::vector<work_tri> &tris)
        {
            concavity_info info;
            if (hull.was_extruded || hull.planes.empty() || tris.empty())
                return info;

            auto check_pt = [&](const dvec3 &pt) {
                const double d = point_clearance_in_hull(hull, pt);
                if (d > info.max_depth)
                {
                    info.max_depth = d;
                    info.deepest_point = pt;
                }
            };

            for (const work_tri &t : tris)
            {
                check_pt(t.p[0]);
                check_pt(t.p[1]);
                check_pt(t.p[2]);
                check_pt((t.p[0] + t.p[1] + t.p[2]) * (1.0 / 3.0));
                check_pt((t.p[0] + t.p[1]) * 0.5);
                check_pt((t.p[1] + t.p[2]) * 0.5);
                check_pt((t.p[2] + t.p[0]) * 0.5);
            }
            return info;
        }

        void append_polygon_as_tris(
            const std::vector<dvec3> &poly,
            const dvec3 &normal,
            std::vector<work_tri> &out)
        {
            if (poly.size() < 3)
                return;
            for (std::size_t i = 1; i + 1 < poly.size(); i++)
            {
                const dvec3 c = cross(poly[i] - poly[0], poly[i + 1] - poly[0]);
                const double area = 0.5 * length(c);
                if (area <= 1e-6)
                    continue;
                work_tri t;
                t.p[0] = poly[0];
                t.p[1] = poly[i];
                t.p[2] = poly[i + 1];
                t.normal = normal;
                t.area = area;
                out.push_back(t);
            }
        }

        void split_triangles_by_plane(
            const std::vector<work_tri> &tris,
            const dvec3 &normal,
            double dist,
            std::vector<work_tri> &front_out,
            std::vector<work_tri> &back_out)
        {
            front_out.clear();
            back_out.clear();
            front_out.reserve(tris.size());
            back_out.reserve(tris.size());

            constexpr double split_eps = 1e-4;
            for (const work_tri &t : tris)
            {
                double sd[3];
                bool any_front = false;
                bool any_back = false;
                for (int k = 0; k < 3; k++)
                {
                    sd[k] = dot(normal, t.p[k]) - dist;
                    if (sd[k] > split_eps) any_front = true;
                    if (sd[k] < -split_eps) any_back = true;
                }
                if (!any_back)
                {
                    if (any_front)
                        front_out.push_back(t);
                    else
                    {
                        if (dot(t.normal, normal) >= 0.0)
                            front_out.push_back(t);
                        else
                            back_out.push_back(t);
                    }
                    continue;
                }
                if (!any_front)
                {
                    back_out.push_back(t);
                    continue;
                }

                std::vector<dvec3> front_poly;
                std::vector<dvec3> back_poly;
                front_poly.reserve(4);
                back_poly.reserve(4);
                for (int k = 0; k < 3; k++)
                {
                    const int next = (k + 1) % 3;
                    const dvec3 &a = t.p[k];
                    const dvec3 &b = t.p[next];
                    const double da = sd[k];
                    const double db = sd[next];

                    if (da >= -split_eps) front_poly.push_back(a);
                    if (da <= split_eps) back_poly.push_back(a);

                    if ((da > split_eps && db < -split_eps) || (da < -split_eps && db > split_eps))
                    {
                        const double frac = da / (da - db);
                        const dvec3 inter = a + (b - a) * frac;
                        front_poly.push_back(inter);
                        back_poly.push_back(inter);
                    }
                }
                append_polygon_as_tris(front_poly, t.normal, front_out);
                append_polygon_as_tris(back_poly, t.normal, back_out);
            }
        }

        // Partition triangles into vertex-welded connected components (3x3x3 neighbor probe).
        std::vector<std::vector<int>> find_connected_components(const std::vector<work_tri> &tris)
        {
            if (tris.empty())
                return {};

            constexpr double weld_tol = 0.08;
            constexpr double weld_tol_sq = weld_tol * weld_tol;
            const double inv_cell = 1.0 / weld_tol;

            struct hash_entry
            {
                dvec3 pt;
                int tri = -1;
            };
            std::unordered_map<cell_key, std::vector<hash_entry>, cell_hash> grid;
            grid.reserve(tris.size() * 3);

            std::vector<int> parent(tris.size());
            std::iota(parent.begin(), parent.end(), 0);
            auto find_root = [&](int x) {
                while (parent[(std::size_t)x] != x)
                {
                    parent[(std::size_t)x] = parent[(std::size_t)parent[(std::size_t)x]];
                    x = parent[(std::size_t)x];
                }
                return x;
            };
            auto unite = [&](int a, int b) {
                const int ra = find_root(a);
                const int rb = find_root(b);
                if (ra != rb)
                    parent[(std::size_t)rb] = ra;
            };

            for (int ti = 0; ti < (int)tris.size(); ti++)
            {
                for (int k = 0; k < 3; k++)
                {
                    const dvec3 &p = tris[(std::size_t)ti].p[k];
                    const std::int64_t gx = (std::int64_t)std::llround(p.x * inv_cell);
                    const std::int64_t gy = (std::int64_t)std::llround(p.y * inv_cell);
                    const std::int64_t gz = (std::int64_t)std::llround(p.z * inv_cell);

                    for (int dx = -1; dx <= 1; dx++)
                    {
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            for (int dz = -1; dz <= 1; dz++)
                            {
                                const auto it = grid.find({gx + dx, gy + dy, gz + dz});
                                if (it == grid.end())
                                    continue;
                                for (const hash_entry &e : it->second)
                                {
                                    if (length_sq(e.pt - p) <= weld_tol_sq)
                                        unite(e.tri, ti);
                                }
                            }
                        }
                    }
                    grid[{gx, gy, gz}].push_back({p, ti});
                }
            }

            std::unordered_map<int, std::vector<int>> grouped;
            for (int ti = 0; ti < (int)tris.size(); ti++)
                grouped[find_root(ti)].push_back(ti);

            std::vector<std::vector<int>> components;
            components.reserve(grouped.size());
            for (auto &entry : grouped)
                components.push_back(std::move(entry.second));

            std::sort(components.begin(), components.end(), [](const auto &a, const auto &b) {
                return a.size() > b.size();
            });
            return components;
        }

        struct decomp_node
        {
            std::vector<work_tri> tris;
            convex_piece hull;
            concavity_info conc;
            double split_priority = 0.0;
        };

        double compute_split_priority(const decomp_node &node)
        {
            // Prioritize deepest pockets; mildly weight larger spatial spans on ties.
            const double span = std::max(
                {(double)(node.hull.maxs.x - node.hull.mins.x),
                 (double)(node.hull.maxs.y - node.hull.mins.y),
                 (double)(node.hull.maxs.z - node.hull.mins.z),
                 1.0});
            return node.conc.max_depth + 1e-4 * span;
        }

        bool build_node(
            std::vector<work_tri> &&tris,
            double min_thickness,
            decomp_node &out)
        {
            if (tris.empty())
                return false;
            const dvec3 pref = average_triangle_normal(tris);
            if (!build_hull_dvec(extract_points(tris), out.hull, min_thickness, &pref))
                return false;
            out.tris = std::move(tris);
            out.conc = measure_concavity(out.hull, out.tris);
            out.split_priority = compute_split_priority(out);
            return true;
        }

        void simplify_convex_piece(convex_piece &piece, int max_vertices, double min_thickness)
        {
            if (max_vertices <= 0)
                return;
            const int target = std::clamp(max_vertices, 6, 128);
            if ((int)piece.vertices.size() <= target)
                return;

            for (int pass = 0; pass < 32 && (int)piece.vertices.size() > target; pass++)
            {
                const int v_count = (int)piece.vertices.size();
                if (v_count <= 4)
                    break;

                std::vector<dvec3> pts((std::size_t)v_count);
                dvec3 mins{1e30, 1e30, 1e30};
                dvec3 maxs{-1e30, -1e30, -1e30};
                for (int i = 0; i < v_count; i++)
                {
                    pts[(std::size_t)i] = to_dvec(piece.vertices[(std::size_t)i]);
                    mins.x = std::min(mins.x, pts[(std::size_t)i].x);
                    mins.y = std::min(mins.y, pts[(std::size_t)i].y);
                    mins.z = std::min(mins.z, pts[(std::size_t)i].z);
                    maxs.x = std::max(maxs.x, pts[(std::size_t)i].x);
                    maxs.y = std::max(maxs.y, pts[(std::size_t)i].y);
                    maxs.z = std::max(maxs.z, pts[(std::size_t)i].z);
                }

                std::vector<std::vector<int>> neighbors((std::size_t)v_count);
                std::vector<dvec3> vert_normal((std::size_t)v_count);
                std::vector<double> vert_area((std::size_t)v_count, 0.0);
                for (const auto &tri : piece.triangles)
                {
                    const dvec3 &a = pts[(std::size_t)tri[0]];
                    const dvec3 &b = pts[(std::size_t)tri[1]];
                    const dvec3 &c = pts[(std::size_t)tri[2]];
                    const dvec3 n = cross(b - a, c - a);
                    const double area = 0.5 * length(n);
                    for (int k = 0; k < 3; k++)
                    {
                        const int v = tri[(std::size_t)k];
                        vert_normal[(std::size_t)v] += n;
                        vert_area[(std::size_t)v] += area;
                        neighbors[(std::size_t)v].push_back(tri[(std::size_t)((k + 1) % 3)]);
                        neighbors[(std::size_t)v].push_back(tri[(std::size_t)((k + 2) % 3)]);
                    }
                }

                struct vert_score
                {
                    int idx = 0;
                    double score = 0.0;
                };
                std::vector<vert_score> scores((std::size_t)v_count);
                for (int i = 0; i < v_count; i++)
                {
                    auto &nbs = neighbors[(std::size_t)i];
                    std::sort(nbs.begin(), nbs.end());
                    nbs.erase(std::unique(nbs.begin(), nbs.end()), nbs.end());

                    dvec3 nb_sum{};
                    for (int nb : nbs)
                        nb_sum += pts[(std::size_t)nb];
                    const dvec3 nb_center = nbs.empty() ? pts[(std::size_t)i] : nb_sum * (1.0 / (double)nbs.size());
                    dvec3 vn = vert_normal[(std::size_t)i];
                    if (!normalize(vn, 1e-12))
                        vn = {0.0, 0.0, 1.0};

                    const double protrusion = std::max(0.01, dot(vn, pts[(std::size_t)i] - nb_center));
                    double s = protrusion * (1.0 + 0.1 * std::sqrt(std::max(0.0, vert_area[(std::size_t)i])));
                    const dvec3 &p = pts[(std::size_t)i];
                    if (std::fabs(p.x - mins.x) < 0.05 || std::fabs(p.x - maxs.x) < 0.05
                        || std::fabs(p.y - mins.y) < 0.05 || std::fabs(p.y - maxs.y) < 0.05
                        || std::fabs(p.z - mins.z) < 0.05 || std::fabs(p.z - maxs.z) < 0.05)
                    {
                        s *= 1.5;
                    }
                    scores[(std::size_t)i] = {i, s};
                }

                std::sort(scores.begin(), scores.end(), [](const vert_score &a, const vert_score &b) {
                    return a.score < b.score;
                });

                const int excess = v_count - target;
                const int drop_budget = std::max(1, std::min(excess, (excess + 1) / 2));
                std::vector<uint8_t> dropped((std::size_t)v_count, 0);
                std::vector<uint8_t> blocked((std::size_t)v_count, 0);
                int drop_count = 0;
                for (const vert_score &vs : scores)
                {
                    if (drop_count >= drop_budget || v_count - drop_count <= 4)
                        break;
                    if (blocked[(std::size_t)vs.idx])
                        continue;
                    dropped[(std::size_t)vs.idx] = 1;
                    drop_count++;
                    for (int nb : neighbors[(std::size_t)vs.idx])
                        blocked[(std::size_t)nb] = 1;
                }
                if (drop_count == 0)
                    break;

                std::vector<dvec3> remaining;
                remaining.reserve((std::size_t)(v_count - drop_count));
                for (int i = 0; i < v_count; i++)
                {
                    if (!dropped[(std::size_t)i])
                        remaining.push_back(pts[(std::size_t)i]);
                }

                convex_piece rebuilt;
                if (!build_hull_dvec(remaining, rebuilt, min_thickness, nullptr)
                    || (int)rebuilt.vertices.size() >= v_count)
                {
                    break;
                }
                piece = std::move(rebuilt);
            }
        }
    }

    bool build_convex_hull_3d(
        const std::vector<math::vec3v> &points,
        convex_piece &out,
        double min_thickness,
        const math::vec3v *preferred_normal)
    {
        std::vector<dvec3> pts;
        pts.reserve(points.size());
        for (const math::vec3v &p : points)
            pts.push_back(to_dvec(p));

        dvec3 pref{};
        const dvec3 *pref_ptr = nullptr;
        if (preferred_normal)
        {
            pref = to_dvec(*preferred_normal);
            if (normalize(pref, 1e-12))
                pref_ptr = &pref;
        }
        return build_hull_dvec(pts, out, min_thickness, pref_ptr);
    }

    std::vector<convex_piece> decompose_triangles_convex(
        const std::vector<decomp_triangle> &triangles,
        const convex_decomp_options &options)
    {
        const int max_hulls = std::clamp(options.max_hulls, 1, 64);
        const double concavity_limit = std::max(0.05, options.concavity);
        const double min_thickness = std::max(0.1, options.min_thickness);
        const int plane_cuts = std::clamp(options.plane_candidates, 2, 16);

        std::vector<work_tri> root_tris;
        root_tris.reserve(triangles.size());
        for (const decomp_triangle &tri : triangles)
        {
            const dvec3 p0 = to_dvec(tri.points[0]);
            const dvec3 p1 = to_dvec(tri.points[1]);
            const dvec3 p2 = to_dvec(tri.points[2]);
            dvec3 n = cross(p1 - p0, p2 - p0);
            const double len = length(n);
            if (len < 1e-8)
                continue;
            n = n * (1.0 / len);
            root_tris.push_back({{p0, p1, p2}, n, 0.5 * len});
        }
        if (root_tris.empty())
            return {};

        decomp_node root;
        if (!build_node(std::move(root_tris), min_thickness, root))
            return {};

        std::vector<decomp_node> nodes;
        nodes.reserve((std::size_t)max_hulls);
        nodes.push_back(std::move(root));

        struct queue_item
        {
            std::size_t index = 0;
            double priority = 0.0;
            bool operator<(const queue_item &o) const { return priority < o.priority; }
        };
        std::priority_queue<queue_item> pq;
        if (nodes[0].conc.max_depth > concavity_limit && max_hulls > 1)
            pq.push({0, nodes[0].split_priority});

        while (!pq.empty() && (int)nodes.size() < max_hulls)
        {
            const std::size_t idx = pq.top().index;
            pq.pop();

            const decomp_node &parent = nodes[idx];
            if (parent.conc.max_depth <= concavity_limit || parent.tris.size() < 2)
                continue;

            const double parent_vol = std::max(parent.hull.volume, 1e-6);
            double best_cost = parent_vol * 0.998;
            bool found_split = false;
            decomp_node best_left;
            decomp_node best_right;

            auto try_candidate_nodes = [&](std::vector<work_tri> &&lt, std::vector<work_tri> &&rt, bool component_split) {
                if (lt.empty() || rt.empty())
                    return;
                decomp_node left_node;
                decomp_node right_node;
                if (!build_node(std::move(lt), min_thickness, left_node))
                    return;
                if (!build_node(std::move(rt), min_thickness, right_node))
                    return;

                const double child_vol = left_node.hull.volume + right_node.hull.volume;
                const double child_conc = std::max(left_node.conc.max_depth, right_node.conc.max_depth);
                const bool shrinks_volume = child_vol < (component_split ? best_cost * 1.001 : best_cost);
                const bool improves_concavity =
                    child_vol <= parent_vol * 1.005
                    && child_conc < parent.conc.max_depth * (component_split ? 0.9 : 0.75)
                    && (!found_split || child_vol < best_cost * 1.01);
                if (shrinks_volume || improves_concavity)
                {
                    best_cost = std::min(best_cost, child_vol);
                    best_left = std::move(left_node);
                    best_right = std::move(right_node);
                    found_split = true;
                }
            };

            const auto pca = compute_pca_axes(parent.tris);

            // Candidate 0: Component-preserving splits (never slice through intact disjoint primitives).
            const auto components = find_connected_components(parent.tris);
            if (components.size() >= 2)
            {
                std::vector<dvec3> comp_centroids(components.size());
                for (std::size_t ci = 0; ci < components.size(); ci++)
                {
                    dvec3 sum{};
                    double wsum = 0.0;
                    for (int ti : components[ci])
                    {
                        const work_tri &t = parent.tris[(std::size_t)ti];
                        const dvec3 c = (t.p[0] + t.p[1] + t.p[2]) * (1.0 / 3.0);
                        sum += c * t.area;
                        wsum += t.area;
                    }
                    comp_centroids[ci] = wsum > 1e-12 ? sum * (1.0 / wsum) : dvec3{};
                }

                auto eval_component_partition = [&](const std::vector<std::size_t> &left_comps) {
                    std::vector<uint8_t> in_left(parent.tris.size(), 0);
                    for (std::size_t ci : left_comps)
                        for (int ti : components[ci])
                            in_left[(std::size_t)ti] = 1;
                    std::vector<work_tri> lt;
                    std::vector<work_tri> rt;
                    for (std::size_t ti = 0; ti < parent.tris.size(); ti++)
                    {
                        if (in_left[ti]) lt.push_back(parent.tris[ti]);
                        else rt.push_back(parent.tris[ti]);
                    }
                    try_candidate_nodes(std::move(lt), std::move(rt), true);
                };

                // Try isolating each of the largest components individually.
                const std::size_t isolate_limit = std::min<std::size_t>(components.size(), 12);
                for (std::size_t ci = 0; ci < isolate_limit; ci++)
                    eval_component_partition({ci});

                // Try spatial centroid sweeps along X, Y, Z, and PCA0.
                const dvec3 sweep_axes[4] = {
                    {1.0, 0.0, 0.0},
                    {0.0, 1.0, 0.0},
                    {0.0, 0.0, 1.0},
                    pca[0]
                };
                for (const dvec3 &axis : sweep_axes)
                {
                    std::vector<std::size_t> order(components.size());
                    std::iota(order.begin(), order.end(), 0);
                    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
                        return dot(axis, comp_centroids[a]) < dot(axis, comp_centroids[b]);
                    });
                    const std::size_t step = order.size() > 24 ? (order.size() + 23) / 24 : 1;
                    for (std::size_t cut = step; cut < order.size(); cut += step)
                    {
                        std::vector<std::size_t> prefix(order.begin(), order.begin() + (std::ptrdiff_t)cut);
                        eval_component_partition(prefix);
                    }
                }
            }

            if (!found_split)
            {
                // Collect candidate split normals: PCA axes + distinct world axes.
                std::vector<dvec3> axes;
                auto add_axis = [&](dvec3 a) {
                    if (!normalize(a, 1e-12))
                        return;
                    for (const dvec3 &ex : axes)
                    {
                        if (std::fabs(dot(ex, a)) > 0.99)
                            return;
                    }
                    axes.push_back(a);
                };
                add_axis(pca[0]);
                add_axis(pca[1]);
                add_axis(pca[2]);
                add_axis({1.0, 0.0, 0.0});
                add_axis({0.0, 1.0, 0.0});
                add_axis({0.0, 0.0, 1.0});

                struct split_plane
                {
                    dvec3 n;
                    double d = 0.0;
                };
                std::vector<split_plane> candidates;
                auto add_plane = [&](dvec3 n, double d) {
                    if (!normalize(n, 1e-12))
                        return;
                    for (const split_plane &sp : candidates)
                    {
                        const double alignment = dot(sp.n, n);
                        if (alignment > 0.996 && std::fabs(sp.d - d) < 0.25)
                            return;
                        if (alignment < -0.996 && std::fabs(sp.d + d) < 0.25)
                            return;
                    }
                    candidates.push_back({n, d});
                };

                for (const dvec3 &axis : axes)
                {
                    double lo = std::numeric_limits<double>::max();
                    double hi = -std::numeric_limits<double>::max();
                    for (const work_tri &t : parent.tris)
                    {
                        for (int k = 0; k < 3; k++)
                        {
                            const double p = dot(axis, t.p[k]);
                            lo = std::min(lo, p);
                            hi = std::max(hi, p);
                        }
                    }
                    const double span = hi - lo;
                    if (span <= 0.25)
                        continue;
                    for (int s = 1; s <= plane_cuts; s++)
                    {
                        const double frac = (double)s / (double)(plane_cuts + 1);
                        add_plane(axis, lo + frac * span);
                    }
                    const double deep_proj = dot(axis, parent.conc.deepest_point);
                    if (deep_proj > lo + 0.1 && deep_proj < hi - 0.1)
                        add_plane(axis, deep_proj);
                }

                struct tri_score
                {
                    dvec3 normal;
                    double dist;
                    double weight;
                };
                std::vector<tri_score> reentrant_tris;
                for (const work_tri &t : parent.tris)
                {
                    const dvec3 centroid = (t.p[0] + t.p[1] + t.p[2]) * (1.0 / 3.0);
                    const double clr = point_clearance_in_hull(parent.hull, centroid);
                    if (clr > concavity_limit * 0.25)
                        reentrant_tris.push_back({t.normal, dot(t.normal, t.p[0]), t.area * (1.0 + clr)});
                }
                std::sort(reentrant_tris.begin(), reentrant_tris.end(), [](const tri_score &a, const tri_score &b) {
                    return a.weight > b.weight;
                });
                const std::size_t prev_cands = candidates.size();
                for (const tri_score &ts : reentrant_tris)
                {
                    if (candidates.size() - prev_cands >= 10)
                        break;
                    add_plane(ts.normal, ts.dist);
                }

                std::vector<work_tri> lt;
                std::vector<work_tri> rt;
                for (const split_plane &sp : candidates)
                {
                    split_triangles_by_plane(parent.tris, sp.n, sp.d, lt, rt);
                    try_candidate_nodes(std::move(lt), std::move(rt), false);
                }
            }

            if (!found_split)
                continue;

            const std::size_t new_idx = nodes.size();
            nodes[idx] = std::move(best_left);
            nodes.push_back(std::move(best_right));

            if (nodes[idx].conc.max_depth > concavity_limit)
                pq.push({idx, nodes[idx].split_priority});
            if (nodes[new_idx].conc.max_depth > concavity_limit)
                pq.push({new_idx, nodes[new_idx].split_priority});
        }

        std::vector<convex_piece> result;
        result.reserve(nodes.size());
        for (decomp_node &n : nodes)
        {
            if (options.max_hull_vertices > 0)
                simplify_convex_piece(n.hull, options.max_hull_vertices, min_thickness);
            if (n.hull.vertices.size() >= 4 && n.hull.planes.size() >= 4)
                result.push_back(std::move(n.hull));
        }
        return result;
    }
}
