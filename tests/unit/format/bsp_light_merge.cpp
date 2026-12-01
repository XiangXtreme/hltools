#include "test.h"

#include "common/binary.h"
#include "format/bsp/light_merge.h"

#include <algorithm>
#include <utility>

namespace
{
    format::map_data fixture()
    {
        format::map_data map;
        map.models.push_back({});
        map.models[0].numfaces = 1;
        map.planes.push_back({{0, 0, 1}, 0, 2});
        map.vertexes = {{{0, 0, 0}}, {{16, 0, 0}}, {{16, 16, 0}}, {{0, 16, 0}}};
        map.edges = {{{0, 1}}, {{1, 2}}, {{2, 3}}, {{3, 0}}};
        map.surfedges = {0, 1, 2, 3};
        map.texinfo.push_back({{{1, 0, 0, 0}, {0, 1, 0, 0}}, 0, 0});
        map.faces.push_back({0, 0, 0, 4, 0, {255, 255, 255, 255}, -1});
        binary::writer textures(map.textures);
        textures.i32(1);
        textures.i32(8);
        map.textures.resize(8 + sizeof(format::miptex_t));
        map.textures[8] = 'a';
        return map;
    }

    format::map_data split_fixture()
    {
        auto map = fixture();
        map.models[0].numfaces = 2;
        map.edges.push_back({{2, 0}});
        map.surfedges = {0, 1, 4, -4, 2, 3};
        map.faces[0].numedges = 3;
        map.faces.push_back(map.faces[0]);
        map.faces[1].firstedge = 3;
        return map;
    }

    void bake(format::map_data &map, byte style = 1)
    {
        map.faces[0].lightofs = 0;
        map.faces[0].styles[0] = 0;
        map.faces[0].styles[1] = style;
        map.lighting.resize(24);
        for (byte i = 0; i < 24; ++i)
            map.lighting[i] = i;
    }
}

suite("unit.format.bsp_light_merge")
{
    test("canonical winding reuses the whole multistyle sample range")
    {
        auto current = fixture();
        auto baseline = current;
        bake(baseline);
        current.surfedges = {2, 3, 0, 1};
        format::light_merge_report report;
        std::string error;
        require(format::merge_lighting(current, baseline, {80, 81, 82}, report, error));
        expect(report.reused == 1);
        expect(current.lighting == baseline.lighting);
        expect(current.faces[0].styles[1] == 1);
        expect(format::validate_lighting(current, error));
        require(format::merge_lighting(current, baseline, {80, 81, 82}, report, error));
        expect(current.lighting == baseline.lighting);
    }

    test("changed geometry UV and switched style use ambient samples")
    {
        auto baseline = fixture();
        bake(baseline, 32);
        baseline.entities = "{ \"classname\" \"light\" \"style\" \"32\" \"targetname\" \"a\" }";
        const auto check = [&](auto current) {
            std::string error;
            format::light_merge_report report;
            require(format::merge_lighting(current, baseline, {80, 81, 82}, report, error));
            expect(report.ambient == 1);
            expect(current.faces[0].styles[1] == 255);
            expect(current.lighting[0] == 80);
            expect(current.lighting[1] == 81);
            expect(current.lighting[2] == 82);
        };
        check(fixture());
        auto changed = baseline;
        changed.vertexes[1].point[0] = 15;
        check(changed);
        changed = baseline;
        changed.texinfo[0].vecs[0][0] = 0.99f;
        check(changed);
        changed = baseline;
        changed.textures[8] = 'b';
        check(changed);
    }

    test("face reordering preserves each face's own baked samples")
    {
        auto current = split_fixture();
        auto baseline = current;
        bake(baseline);
        baseline.faces[0].styles[1] = 255;
        baseline.faces[1].styles[0] = 0;
        baseline.faces[1].lightofs = 12;
        std::swap(current.faces[0], current.faces[1]);
        std::string error;
        format::light_merge_report report;
        require(format::merge_lighting(current, baseline, {80, 81, 82}, report, error));
        expect(report.reused == 2);
        expect(report.ambient == 0);
        auto expected = baseline.lighting;
        std::rotate(expected.begin(), expected.begin() + 12, expected.end());
        expect(current.lighting == expected);
    }

    test("split and merged polygons receive ambient samples")
    {
        auto merged = fixture();
        auto split = split_fixture();
        auto merged_baseline = merged;
        auto split_baseline = split;
        bake(merged_baseline);
        bake(split_baseline);
        split_baseline.faces[0].styles[1] = 255;
        split_baseline.faces[1].styles[0] = 0;
        split_baseline.faces[1].lightofs = 12;
        std::string error;
        format::light_merge_report report;
        require(format::merge_lighting(split, merged_baseline, {80, 80, 80}, report, error));
        expect(report.reused == 0);
        expect(report.ambient == 2);
        require(format::merge_lighting(merged, split_baseline, {80, 80, 80}, report, error));
        expect(report.reused == 0);
        expect(report.ambient == 1);
    }

    test("duplicates on either side cannot reuse and special faces remain unlit")
    {
        auto current = fixture();
        auto baseline = current;
        bake(baseline);
        current.faces.push_back(current.faces[0]);
        current.models[0].numfaces = 2;
        std::string error;
        format::light_merge_report report;
        require(format::merge_lighting(current, baseline, {80, 80, 80}, report, error));
        expect(report.ambient == 2);
        baseline.faces.push_back(baseline.faces[0]);
        baseline.models[0].numfaces = 2;
        current = fixture();
        current.texinfo.push_back(current.texinfo[0]);
        current.texinfo.back().flags = 1;
        current.faces.push_back(current.faces[0]);
        current.faces.back().texinfo = 1;
        current.models[0].numfaces = 2;
        require(format::merge_lighting(current, baseline, {80, 80, 80}, report, error));
        expect(report.ambient == 1);
        expect(report.skipped == 1);
        expect(current.faces.back().lightofs == -1);
    }

    test("rejects malformed ranges references and styles before mutating")
    {
        auto current = fixture();
        auto baseline = current;
        bake(baseline);
        std::string error;
        format::light_merge_report report;
        baseline.lighting.pop_back();
        expect(!format::merge_lighting(current, baseline, {80, 80, 80}, report, error));
        expect(current.lighting.empty());
        expect(current.faces[0].lightofs == -1);
        bake(baseline);
        baseline.faces[0].styles[3] = 2;
        expect(!format::validate_baked_lighting(baseline, error));
        bake(baseline);
        baseline.faces[0].styles[3] = 255;
        baseline.faces[0].lightofs = -2;
        expect(!format::validate_lighting(baseline, error));
        baseline.vertexes[1].point[0] = 1e30f;
        expect(!format::validate_lighting(baseline, error));
    }

    test("a dark RAD face can have a bounded zero-length range")
    {
        auto current = fixture();
        auto baseline = current;
        baseline.faces[0].lightofs = 3;
        baseline.lighting.resize(3);
        std::string error;
        format::light_merge_report report;
        expect(format::validate_lighting(baseline, error));
        require(format::merge_lighting(current, baseline, {80, 80, 80}, report, error));
        expect(report.ambient == 1);
        baseline.faces[0].lightofs = 4;
        expect(!format::validate_lighting(baseline, error));
    }

    test("reads known metadata version and rejects unknown or truncated schemas")
    {
        format::lighting_preview_info info;
        info.baseline[7] = 6;
        info.faces.reused = 42;
        info.ambient = {8, 9, 10};
        info.unix_seconds = 123456789012ULL;
        auto lump = format::encode_lighting_preview(info);
        format::lighting_preview_info result;
        require(format::decode_lighting_preview(lump, result));
        expect(result.baseline == info.baseline);
        expect(result.faces.reused == 42);
        expect(result.ambient == info.ambient);
        expect(result.unix_seconds == info.unix_seconds);
        lump.data[0] = 2;
        expect(!format::decode_lighting_preview(lump, result));
        lump.data.pop_back();
        expect(!format::decode_lighting_preview(lump, result));
    }
}
