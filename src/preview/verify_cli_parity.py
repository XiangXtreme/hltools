"""Compare the bundled lightmap worker with the full hltools CLI."""

import argparse
import hashlib
import json
import os
import re
from pathlib import Path
import sqlite3
import struct
import subprocess
import tempfile


def box(x0, y0, z0, x1, y1, z1, texture="WALL"):
    faces = [((x0,y0,z0),(x0,y1,z0),(x0,y0,z1)),
             ((x1,y0,z0),(x1,y0,z1),(x1,y1,z0)),
             ((x0,y0,z0),(x0,y0,z1),(x1,y0,z0)),
             ((x0,y1,z0),(x1,y1,z0),(x0,y1,z1)),
             ((x0,y0,z0),(x1,y0,z0),(x0,y1,z0)),
             ((x0,y0,z1),(x0,y1,z1),(x1,y0,z1))]
    return "{\n" + "".join(" ".join("( %s )" % " ".join(map(str,p)) for p in f)
                                  + f" {texture} 0 0 0 1 1\n" for f in faces) + "}\n"


def fixture(directory):
    payload = struct.pack("<16s6I", b"WALL",16,16,40,296,360,376)
    payload += bytes(340) + struct.pack("<H",256) + bytes([160,120,80])*256
    wad = struct.pack("<4sii",b"WAD3",1,12+len(payload)) + payload
    wad += struct.pack("<iiiBBH16s",12,len(payload),len(payload),0x43,0,0,b"WALL")
    wad_path = directory / "wall.wad"
    wad_path.write_bytes(wad)
    brushes = box(-144,-144,-16,144,144,0) + box(-144,-144,128,144,144,144)
    brushes += box(-144,-144,0,-128,144,128) + box(128,-144,0,144,144,128)
    brushes += box(-128,-144,0,128,-128,128) + box(-128,128,0,128,144,128)
    text = '{\n"classname" "worldspawn"\n"wad" "' + wad_path.as_posix() + '"\n' + brushes + '}\n'
    text += '{\n"classname" "info_player_start"\n"origin" "0 0 40"\n}\n'
    text += '{\n"classname" "light"\n"origin" "0 0 80"\n"_light" "255 210 150 300"\n}\n'
    text += '{\n"classname" "info_texlights"\n"WALL" "30 45 60 30"\n}\n'
    map_path = directory / "room.map"
    map_path.write_text(text, encoding="utf-8")
    project = directory / "room.tbproj"
    with sqlite3.connect(project) as db:
        db.executescript("""PRAGMA application_id=1413632074; PRAGMA user_version=1;
        CREATE TABLE content(id TEXT PRIMARY KEY,data BLOB);
        CREATE TABLE revisions(asset_id TEXT,revision INTEGER,type TEXT,virtual_path TEXT,display_name TEXT,compatible TEXT);
        CREATE TABLE heads(asset_id TEXT,revision INTEGER);""")
        for i, kind, name, data in [("m","map","room",text.encode()),("w","texture","wall",wad)]:
            db.execute("INSERT INTO content VALUES(?,?)",(i,data))
            db.execute("INSERT INTO revisions VALUES(?,1,?,?,?,?)",(i,kind,name,name,i))
            db.execute("INSERT INTO heads VALUES(?,1)",(i,))
    db.close()
    return map_path, project


def invoke(command, directory, *, env=None):
    result = subprocess.run(list(map(str, command)), cwd=directory, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, timeout=120, env=env)
    if result.returncode:
        raise RuntimeError(result.stdout.decode(errors="replace"))
    return result.stdout


def verify_lighting_merge(cli, worker, directory):
    source, _ = fixture(directory)
    bsp = source.with_suffix(".bsp")
    flags = ["-fast", "-threads", "1"]
    env = dict(os.environ, SOURCE_DATE_EPOCH="0")
    full_log = invoke([cli, "compile", *flags, "-require-baked-lighting", source], directory, env=env)
    stage_pattern = rb"compile stages \(ms\): CSG ([\d.]+) BSP ([\d.]+) VIS ([\d.]+) RAD ([\d.]+)"
    full_timing = re.search(stage_pattern, full_log)
    assert full_timing and float(full_timing[4]) > 0
    baseline = directory / "baseline.bsp"
    bsp.rename(baseline)
    with source.open("a", encoding="utf-8") as out:
        out.write('{\n"classname" "func_wall"\n' + box(40, 40, 0, 64, 64, 32) + "}\n")
    invoke([cli, "compile", *flags, "-norad", "-previewfastvis", source], directory, env=env)
    raw_unlit = bsp.read_bytes()
    options = ["-norad", "-previewfastvis", "-lighting-baseline", baseline,
               "-lighting-profile", "ab" * 32, "-lighting-ambient", "96,96,96"]

    def unpack(data):
        assert struct.unpack_from("<i", data)[0] == 30
        entries = list(struct.iter_unpack("<ii", data[4:124]))
        assert all(0 <= start <= start + size <= len(data) for start, size in entries)
        end = (max(start + size for start, size in entries) + 3) & ~3
        return [data[start:start+size] for start, size in entries], data[end:]

    results = []
    for tool in (cli, worker):
        log = invoke([tool, "compile", *flags, *options, source], directory, env=env)
        assert b"preview lighting:" in log
        assert b"Building direct lighting" not in log
        quick_timing = re.search(stage_pattern, log)
        assert quick_timing and float(quick_timing[4]) == 0
        vanilla, bspx = unpack(bsp.read_bytes())
        unlit, _ = unpack(raw_unlit)
        differing_lumps = [i for i, (a, b) in enumerate(zip(vanilla, unlit))
                           if i not in (7, 8) and a != b]
        assert not differing_lumps, f"Unexpected changes to vanilla BSP lumps {differing_lumps}"
        faces = struct.iter_unpack("<Hhihh4Bi", vanilla[7])
        for face, old in zip(faces, struct.iter_unpack("<Hhihh4Bi", unlit[7]), strict=True):
            assert face[:5] == old[:5]
            assert face[-1] == -1 or 0 <= face[-1] < len(vanilla[8])
        assert vanilla[8] and bspx[:8] == b"BSPX\x01\x00\x00\x00"
        assert bspx[8:32].rstrip(b"\x00") == b"GF_LIGHTING_PREVIEW"
        meta = bspx[40:]
        assert meta[4:36] == hashlib.sha256(baseline.read_bytes()).digest()
        assert meta[68:100] == hashlib.sha256(source.read_bytes()).digest()
        reused, ambient, _ = struct.unpack_from("<III", meta, 100)
        assert reused > 0 and ambient > 0
        results.append((vanilla, meta[:115]))
    assert results[0] == results[1]


def verify_project_leak_diagnostics(executable, directory):
    source, project = fixture(directory)
    leaky = source.read_text(encoding="utf-8").replace(
        box(-128,128,0,128,144,128), "", 1)
    assert leaky != source.read_text(encoding="utf-8")
    with sqlite3.connect(project) as db:
        db.execute("UPDATE content SET data=? WHERE id='m'", (leaky.encode(),))
    db.close()
    output = directory / "diagnostic output" / "漏空.bsp"
    output.parent.mkdir()
    output.write_bytes(b"previous BSP")
    result = subprocess.run(
        [str(executable), "compile", "--project", str(project), "--map", "room",
         "--output", str(output), "-fast", "-noclip", "-threads", "2"],
        cwd=directory, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=30)
    assert result.returncode != 0, result.stdout.decode(errors="replace")
    assert b"!!! LEAK" in result.stdout, result.stdout.decode(errors="replace")
    assert output.read_bytes() == b"previous BSP"
    assert output.with_suffix(".pts").stat().st_size > 0
    assert output.with_suffix(".lin").is_file()
    metadata = output.with_suffix(".leak").read_text().splitlines()
    assert metadata[0] == "hltools-leak 1"
    assert len(metadata) == 2 and metadata[1].startswith("hole ")
    hole = tuple(map(float, metadata[1].split()[1:]))
    points = output.with_suffix(".pts").read_text().splitlines()
    # The center of the first ray in the legacy marker is the actual hole.
    marker_center = tuple(map(float, points[-13 * 49 + 24].split()))
    assert len(hole) == 3 and all(abs(a - b) < 0.001 for a, b in zip(hole, marker_center))
    assert not list(directory.glob("hltools-tbproj-*")), "project scratch must be cleaned"


def verify_leakonly_metadata(executable, directory):
    source, project = fixture(directory)
    original = source.read_text(encoding="utf-8")
    source.write_text(original.replace(box(-128,128,0,128,144,128), "", 1), encoding="utf-8")
    result = subprocess.run(
        [str(executable), "compile", str(source), "-leakonly", "-fast", "-noclip", "-threads", "2"],
        cwd=directory, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=30)
    assert result.returncode != 0 and b"!!! LEAK" in result.stdout
    assert source.with_suffix(".leak").read_text().startswith("hltools-leak 1\nhole ")
    source.write_text(original, encoding="utf-8")
    invoke([executable, "compile", str(source), "-fast", "-noclip", "-threads", "2"], directory)
    assert not source.with_suffix(".leak").exists(), "sealed compile must remove stale metadata"


def verify_all_leak_markers(executable, directory):
    source, project = fixture(directory)
    brushes = ""
    for center_x in (-512, 512):
        for x0, y0, z0, x1, y1, z1 in [
            (-144,-144,-16,144,144,0), (-144,-144,128,144,144,144),
            (-144,-144,0,-128,144,128), (128,-144,0,144,144,128),
            (-128,-144,0,128,-128,128), (-128,128,0,-16,144,128),
            (16,128,0,128,144,128),
        ]:
            brushes += box(x0 + center_x, y0, z0, x1 + center_x, y1, z1)
    text = '{\n"classname" "worldspawn"\n"wad" "' + (directory / "wall.wad").as_posix() + '"\n'
    text += brushes + '}\n'
    for center_x in (-512, 512):
        text += '{\n"classname" "light"\n"origin" "%s 0 40"\n}\n' % center_x
    source.write_text(text, encoding="utf-8")
    with sqlite3.connect(project) as db:
        db.execute("UPDATE content SET data=? WHERE id='m'", (text.encode(),))
    db.close()
    output = directory / "project result.bsp"
    for arguments, result_base in [([source], source),
                                   (["--project", project, "--map", "room", "--output", output], output)]:
        result = subprocess.run(
            [str(executable), "compile", *map(str, arguments), "-allleaks", "-fast", "-noclip", "-threads", "2"],
            cwd=directory, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=30)
        assert result.returncode != 0 and b"!!! LEAK" in result.stdout
        lines = result_base.with_suffix(".leak").read_text().splitlines()
        assert lines[0] == "hltools-leak 1" and len(lines) == 3
        holes = [tuple(map(float, line.split()[1:])) for line in lines[1:]]
        assert all(len(hole) == 3 for hole in holes)
        assert sorted(round(hole[0]) for hole in holes) == [-512, 512]
        segments = result_base.with_suffix(".lin").read_text().splitlines()
        assert len(segments) == 2


def verify_preview_cache(worker, directory, gpu=False):
    source, project = fixture(directory)
    original = source.read_text(encoding="utf-8")
    cache = directory / "geometry-cache"

    def bake(cached, project_mode=False):
        destination = directory / "cache-result.bsp"
        inputs = (["--project", project, "--map", "room", "--output", destination]
                  if project_mode else [source])
        output = invoke([worker, "compile", *inputs, "-fast", "-noclip", "-threads", "1",
                         "-minlight", "1", *(["-gpu"] if gpu else []),
                         *(["-previewcache", cache] if cached else [])], directory)
        data = (destination if project_mode else source.with_suffix(".bsp")).read_bytes()
        lumps = [data[o:o+n] for o,n in
                 [struct.unpack_from("<ii", data, 4+8*j) for j in range(15)]]
        lumps[0] = re.sub(rb'"compiled_at" "[^"]*"', b'"compiled_at" "TIME"', lumps[0])
        assert not lumps[9], "preview does not build collision hulls"
        return output, lumps

    def check_edit(text, should_reuse):
        source.write_text(text, encoding="utf-8")
        output, cached = bake(True)
        assert (b"preview: reusing geometry" in output) == should_reuse, output.decode(errors="replace")
        _, full = bake(False)
        assert cached == full, f"relighting must equal a complete bake: {[i for i in range(15) if cached[i] != full[i]]}"

    check_edit(original, False)
    key = Path(str(cache) + ".key")
    assert hashlib.sha256((directory / "wall.wad").read_bytes()).hexdigest().encode() in key.read_bytes()
    check_edit(original.replace("255 210 150 300", "120 180 255 500"), True)
    with (directory / "wall.wad").open("ab") as wad_file:
        wad_file.write(bytes(2 * 1024 * 1024))
    check_edit(original, False)
    assert key.stat().st_size < 8192, "WAD contents must not be copied into the cache key"
    check_edit(original.replace("255 210 150 300", "120 180 255 500"), True)
    check_edit(original.replace('"0 0 80"', '"24 0 70"'), True)
    # A raw origin can be empty while the BSP origin+1 occupant probe is solid.
    check_edit(original.replace('"0 0 80"', '"0 0 127.5"'), False)
    check_edit(original.replace('"0 0 40"', '"10 0 40"'), False)
    check_edit(original.replace("WALL 0 0 0 1 1", "WALL 8 0 0 1 1", 1), False)
    check_edit(original, False)
    wad = directory / "wall.wad"
    changed = bytearray(wad.read_bytes())
    changed[12+40+340+2] = 90
    wad.write_bytes(changed)
    check_edit(original.replace("255 210 150 300", "250 100 100 300"), False)
    # Moving into solid must invalidate geometry reuse; full BSP retains its
    # existing leak/occupant validation rather than accepting a cached tree.
    source.write_text(original.replace('"0 0 80"', '"0 0 -8"'), encoding="utf-8")
    output, _ = bake(True)
    assert b"preview: reusing geometry" not in output

    # Brush entities take the standard only-entities model-number path too.
    modeled = original + '{\n"classname" "func_wall"\n' + box(-32,-32,0,32,32,16) + '}\n'
    check_edit(modeled, False)
    check_edit(modeled.replace("255 210 150 300", "80 160 255 400"), True)
    check_edit(modeled.replace('"_light" "255 210 150 300"', '"_light" "255 210 150 300"\n"style" "2"'), False)

    # Extracted project resources have fresh temporary paths on every run.
    # Identical bytes must still reuse geometry, changed bytes must not.
    Path(str(cache) + ".key").unlink(missing_ok=True)
    output, _ = bake(True, True)
    assert b"preview: reusing geometry" not in output
    output, cached = bake(True, True)
    assert b"preview: reusing geometry" in output
    _, full = bake(False, True)
    assert cached[1:] == full[1:]
    with sqlite3.connect(project) as db:
        db.execute("UPDATE content SET data=? WHERE id='w'", (bytes(changed),))
    db.close()
    output, _ = bake(True, True)
    assert b"preview: reusing geometry" not in output
    print("Verified exact cached relighting, geometry/material invalidation and project resources")


def verify_disconnected_light_occupants(worker, directory):
    source, _ = fixture(directory)
    brushes = ""
    for center_x in (-512, 512):
        for x0, y0, z0, x1, y1, z1 in [
            (-144,-144,-16,144,144,0), (-144,-144,128,144,144,144),
            (-144,-144,0,-128,144,128), (128,-144,0,144,144,128),
            (-128,-144,0,128,-128,128), (-128,128,0,128,144,128),
        ]:
            brushes += box(x0 + center_x, y0, z0, x1 + center_x, y1, z1)
    text = '{\n"classname" "worldspawn"\n"wad" "' + (directory / "wall.wad").as_posix() + '"\n'
    text += brushes + '}\n'
    text += '{\n"classname" "info_player_start"\n"origin" "512 0 40"\n}\n'
    text += '{\n"classname" "light"\n"origin" "-512 0 80"\n"_light" "255 210 150 300"\n}\n'
    cache = directory / "geometry"

    def bake(use_cache):
        output = invoke([worker, "compile", source, "-fast", "-noclip", "-threads", "1",
                         *(["-previewcache", cache] if use_cache else [])], directory)
        data = source.with_suffix(".bsp").read_bytes()
        return output, [data[o:o+n] for o,n in
                        [struct.unpack_from("<ii", data, 4+8*j) for j in range(15)]]

    source.write_text(text, encoding="utf-8")
    output, _ = bake(True)
    assert b"preview: reusing geometry" not in output
    source.write_text(text.replace('"-512 0 80"', '"512 0 80"'), encoding="utf-8")
    output, cached = bake(True)
    assert b"preview: reusing geometry" not in output, "a vacated room cannot reuse its old geometry"
    _, full = bake(False)
    assert cached[1:] == full[1:], "moving the sole occupant changed BSP geometry"
    print("Verified a light leaving a disconnected room invalidates geometry")


def verify_large_wad_cache(worker, directory):
    source, _ = fixture(directory)
    wad = directory / "wall.wad"
    with wad.open("ab") as file:
        file.truncate(129 * 1024 * 1024)
    cache = directory / "geometry"
    arguments = [worker, "compile", source, "-fast", "-noclip", "-threads", "1",
                 "-previewcache", cache]
    assert b"preview: reusing geometry" not in invoke(arguments, directory)
    assert b"preview: reusing geometry" in invoke(arguments, directory)
    assert Path(str(cache) + ".key").stat().st_size < 8192
    print("Verified bounded cache keys and reuse with a WAD larger than 128 MiB")


def verify_unicode_worker_paths(worker, directory):
    source, project = fixture(directory)
    source = source.rename(directory / "\u5730\u56fe.map")
    project = project.rename(directory / "\u9879\u76ee.tbproj")
    cache = directory / "\u7f13\u5b58"
    invoke([worker, "compile", source, "-fast", "-noclip", "-threads", "1",
            "-previewcache", cache], directory)
    assert source.with_suffix(".bsp").is_file()
    seeded = directory / "\u590d\u5236\u7f13\u5b58"
    output = invoke([worker, "--seed-preview-cache", cache, seeded, "compile", source,
                     "-fast", "-noclip", "-threads", "1", "-previewcache", seeded], directory)
    assert b"preview: reusing geometry" in output
    destination = directory / "\u8f93\u51fa.bsp"
    invoke([worker, "compile", "--project", project, "--map", "room", "--output", destination,
            "-fast", "-noclip", "-threads", "1"], directory)
    assert destination.is_file()
    atlas = directory / "\u5149\u7167.bmp"
    invoke([worker, "lightmap", destination, atlas, "-force"], directory)
    assert atlas.is_file()
    print("Verified Unicode MAP, WAD, cache, project and output paths")


def verify_lighting_features(cli, worker, directory):
    source, _ = fixture(directory)
    original = source.read_text(encoding="utf-8").replace(
        '}\n{\n"classname" "info_player_start"',
        box(32, -32, 0, 48, 32, 64) + '}\n{\n"classname" "info_player_start"', 1)
    text = original.replace('{\n"classname" "info_texlights"\n"WALL" "30 45 60 30"\n}\n', '')
    source.write_text(text, encoding="utf-8")

    def bake(executable, options):
        output = invoke([executable, "compile", source, "-previewfastvis", "-bounce", "0",
                         "-noclip", "-threads", "2", *options], directory)
        data = source.with_suffix(".bsp").read_bytes()
        start, length = struct.unpack_from("<ii", data, 4 + 8 * 8)
        lighting = data[start:start + length]
        assert lighting and max(lighting) > 1
        return lighting, output

    configurations = [[], ["-ao", "-aostats"], ["-ao", "-aocolor", "128", "0", "0"],
                      ["-pcf", "2"], ["-blurclamp", "0.75"],
                      ["-ao", "-pcf", "2", "-blurclamp", "0.75"]]
    results = []
    for options in configurations:
        expected, log = bake(cli, options)
        actual, _ = bake(worker, options)
        assert actual == expected, f"worker/CLI mismatch for {options}"
        if "-aostats" in options:
            assert b"ambient occlusion:" in log and b" rays, " in log
        results.append(expected)
    for index, options in enumerate(configurations[1:], 1):
        assert results[index] != results[0], f"{options} did not change lighting"
    assert results[1] != results[2], "AO tint did not change lighting"
    for options in (["-ao"], ["-pcf", "2"], ["-lightcull"]):
        expected, _ = bake(worker, options)
        actual, log = bake(worker, ["-gpu", *options])
        assert actual == expected, f"GPU fallback changed lighting for {options}"
        assert b"cpu path" in log.lower(), log.decode(errors="replace")

    # With texlights as the only light source, AO must not dim their emission.
    source.write_text(original.replace(
        '{\n"classname" "light"\n"origin" "0 0 80"\n"_light" "255 210 150 300"\n}\n', ''),
        encoding="utf-8")
    baseline, _ = bake(worker, [])
    occluded, _ = bake(worker, ["-ao"])
    assert baseline == occluded, "AO changed a scene lit only by emissive surfaces"
    print("Verified AO, texlights, PCF, blur clamp, CLI/worker parity and GPU fallback")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--worker", required=True, type=Path)
    parser.add_argument("--cli", type=Path)
    parser.add_argument("--gpu", action="store_true", help="request GPU lighting")
    parser.add_argument("--require-gpu", action="store_true", help="fail unless a GPU was used")
    args = parser.parse_args()
    worker = args.worker.resolve()
    cli = args.cli.resolve() if args.cli else worker
    with tempfile.TemporaryDirectory(prefix="hltools-lightmap-") as path:
        directory = Path(path) / "lightmap with spaces"
        directory.mkdir()
        merge_directory = directory / "preview merge"
        merge_directory.mkdir()
        verify_lighting_merge(cli, worker, merge_directory)
        map_path, project = fixture(directory)
        for project_mode in [False, True]:
            for quality in [[], ["-fast"], ["-previewfastvis"], ["-extra"]]:
                outputs = []
                for i, executable in enumerate([cli, worker]):
                    output = directory / f"result{i}"
                    output.mkdir(exist_ok=True)
                    if project_mode:
                        source = ["--project",project,"--map","room","--output",output/"room.bsp"]
                        bsp = output/"room.bsp"
                    else:
                        source = [map_path]
                        bsp = map_path.with_suffix(".bsp")
                    compile_output = invoke([
                        executable,"compile",*source,"-threads","2","-minlight","1",
                        *( ["-gpu"] if args.gpu else [] ),*quality],directory)
                    text = compile_output.decode(errors="replace")
                    if quality in (["-fast"], ["-previewfastvis"]):
                        assert re.search(r"fast vis\s+on\b", text), text
                    if quality == ["-fast"]:
                        assert "bouncing light" not in text, text
                    if quality == ["-previewfastvis"]:
                        assert re.search(r"bouncing light\s+\(8 passes\)", text), text
                    if args.require_gpu:
                        assert "gpu device" in text.lower() and "none found" not in text.lower(), text
                        assert "-gpu:" not in text, text
                    invoke([executable,"lightmap",bsp,output/"atlas.bmp","-manifest",output/"atlas.json","-force"],directory)
                    data = bsp.read_bytes()
                    lumps = [struct.unpack_from("<ii",data,4+8*j) for j in range(15)]
                    lighting = data[lumps[8][0]:sum(lumps[8])]
                    assert lighting and max(lighting) > 1, "fixture must receive real light"
                    record = json.loads((output/"atlas.json").read_text())
                    assert record["faces"], "fixture must have lit faces"
                    outputs.append((lighting,(output/"atlas.bmp").read_bytes(),record))
                assert outputs[0] == outputs[1], f"Lighting mismatch: project={project_mode}, quality={quality}"
                print(f"MATCH project={project_mode}, quality={quality or ['normal']}")
        # A failed invocation must not poison the next worker process.
        bad = directory/"bad.map"
        bad.write_text("not a map")
        run = subprocess.run([str(worker),"compile",str(bad)],cwd=directory,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=30)
        assert run.returncode != 0
        invoke([worker,"compile",map_path,"-fast","-threads","2","-minlight","1"],directory)
        assert not list(directory.glob("hltools-tbproj-*")), "project scratch must be cleaned"
        print("Verified eight lightmap pairs, project cleanup and failure recovery")
        leak_directory = directory / "leak checks"
        leak_directory.mkdir()
        verify_project_leak_diagnostics(worker, leak_directory)
        print("Verified project leak diagnostics survive scratch cleanup")
        leakonly_directory = directory / "leak-only checks"
        leakonly_directory.mkdir()
        verify_leakonly_metadata(worker, leakonly_directory)
        print("Verified leak-only metadata and sealed compile cleanup")
        all_leaks_directory = directory / "all leaks checks"
        all_leaks_directory.mkdir()
        verify_all_leak_markers(worker, all_leaks_directory)
        print("Verified multiple leak markers for map and project compilation")
        quality_directory = directory / "lighting features"
        quality_directory.mkdir()
        verify_lighting_features(cli, worker, quality_directory)
        cache_directory = directory / "cache checks"
        cache_directory.mkdir()
        verify_preview_cache(worker, cache_directory)
        disconnected_directory = directory / "disconnected rooms"
        disconnected_directory.mkdir()
        verify_disconnected_light_occupants(worker, disconnected_directory)
        unicode_directory = directory / "\u4e2d\u6587_\u00e9_\U0001f98a"
        unicode_directory.mkdir()
        verify_unicode_worker_paths(worker, unicode_directory)
        if not args.gpu:
            large_wad_directory = directory / "large WAD"
            large_wad_directory.mkdir()
            verify_large_wad_cache(worker, large_wad_directory)
        if args.gpu:
            gpu_directory = directory / "GPU cache checks"
            gpu_directory.mkdir()
            verify_preview_cache(worker, gpu_directory, True)


if __name__ == "__main__":
    main()
