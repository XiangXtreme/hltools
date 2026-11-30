#include "compile.h"

#include <algorithm>
#include <chrono>
#include <charconv>
#include <ctime>
#include <cstdio>
#include <filesystem>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "../../common/cmdline.h"
#include "../../common/error.h"
#include "../../common/filesystem.h"
#include "../../common/log.h"
#include "../../common/threads.h"
#include "format/bsp/file.h"
#include "format/bsp/light_merge.h"
#include "format/bsp/usage_chart.h"
#include "format/map/document.h"
#include "format/rad/texlights.h"
#ifndef HLTOOLS_PREVIEW_ONLY
#include "format/zip/archive.h"
#endif
#include "../../csg/bsp_output.h"
#include "../../csg/map_parser.h"
#include "../tools/csg_tool.h"
#include "../tools/bsp_tool.h"
#include "../tools/compile_parameters.h"
#include "../tools/vis_tool.h"
#include "../tools/rad_tool.h"
#include "project_input.h"
#include "preview_cache.h"

namespace tools
{
    namespace
    {
        std::filesystem::path utf8_path(const std::string &path)
        {
#if defined(__cpp_char8_t)
            const auto text = std::u8string_view{
                reinterpret_cast<const char8_t *>(path.data()), path.size()};
            return std::filesystem::path(text);
#else
            return std::filesystem::u8path(path);
#endif
        }

        std::string source_number(float value)
        {
            char buffer[64];
            std::snprintf(buffer, sizeof(buffer), "%.9g", value);
            return buffer;
        }

        std::string enriched_map_source(
            const std::string &source,
            const std::vector<format::entity::pair> &compile_parameters,
            const std::vector<format::texlight> &used_texlights)
        {
            std::string enriched = source;
            format::erase_map_entities(
                enriched, {"info_compile_parameters", "info_texlights"});

            if (!compile_parameters.empty())
            {
                format::entity parameters;
                parameters.append("classname", "info_compile_parameters");
                for (const format::entity::pair &pair : compile_parameters)
                    parameters.append(pair.first, pair.second);
                format::append_map_entity(enriched, parameters);
            }

            if (!used_texlights.empty())
            {
                format::entity texlights;
                texlights.append("classname", "info_texlights");
                for (const format::texlight &light : used_texlights)
                {
                    texlights.append(
                        light.name,
                        source_number(light.value[0]) + " "
                            + source_number(light.value[1]) + " "
                            + source_number(light.value[2]));
                }
                format::append_map_entity(enriched, texlights);
            }
            return enriched;
        }

        void attach_embedded_source(
            format::map_data &map, const std::vector<unsigned char> &source,
            const std::vector<format::entity::pair> &compile_parameters,
            const std::vector<format::texlight> &used_texlights)
        {
#ifdef HLTOOLS_PREVIEW_ONLY
            err::fatal("source archive embedding is unavailable in the preview worker");
#else
            const std::string source_text(source.begin(), source.end());
            const std::string enriched = enriched_map_source(
                source_text, compile_parameters, used_texlights);
            std::vector<unsigned char> enriched_bytes(enriched.begin(),
                                                      enriched.end());
            std::string zip_error;
            if (!format::create_zip({
                    {format::embedded_map_name, enriched_bytes}
                }, map.embedded_zip, &zip_error))
            {
                err::fatal("could not create embedded source ZIP: %s",
                           zip_error.c_str());
            }
#endif
        }

        void print_compile_help()
        {
            logging::console(
                "usage\n"
                "  hltools compile [options] <map>\n"
                "\n"
                "  runs csg, bsp, vis and rad in one pass with in-memory handoff and a\n"
                "  single combined log. accepts every stage option - see\n"
                "  'hltools csg -h', 'bsp -h', 'vis -h', 'rad -h' - plus:\n"
                "\n"
                "  -dumpintermediates    write the csg intermediate files to disk\n"
                "  -embedsource          embed the map source in the BSP (default: off)\n"
                "  -noembedsource        disable source embedding, overriding -embedsource\n"
                "  -nochart              skip the bsp usage chart\n"
                "  -norad                write the BSP after VIS, without baked lighting\n"
                "  -lighting-baseline <bsp> -lighting-profile <sha256> -lighting-ambient <r,g,b>\n"
                "                        merge preview lighting into a sealed -norad BSP\n"
                "  -require-baked-lighting  reject invalid lighting after RAD\n"
                "  -open-preview         write an unlit editor BSP without world fill or VIS\n"
                "  -threads <n>          worker threads             (default: all cores)\n"
                "\n"
                "common picks: -fast for iteration builds, -extra -gpu for\n"
                "quality compiles, -wadtextures (csg) to keep textures in the wads.\n");
        }

        void merge_preview_lighting(format::map_data &map, const cli::args &args,
                                    const std::vector<unsigned char> &source)
        {
            const auto start = std::chrono::steady_clock::now();
            const std::string path = args.value("-lighting-baseline", "");
            const std::string_view profile = args.value("-lighting-profile", "");
            format::lighting_preview_info info;
            if (path.empty() || profile.size() != info.profile.size() * 2)
                err::fatal("preview lighting requires a baseline BSP and a SHA-256 profile");
            for (std::size_t i = 0; i < info.profile.size(); ++i)
            {
                unsigned value;
                const auto *first = profile.data() + i * 2;
                const auto parsed = std::from_chars(first, first + 2, value, 16);
                if (parsed.ec != std::errc{} || parsed.ptr != first + 2)
                    err::fatal("invalid preview lighting profile SHA-256");
                info.profile[i] = static_cast<byte>(value);
            }
            const std::string_view ambient = args.value("-lighting-ambient", "");
            const char *channel = ambient.data();
            const char *end = channel + ambient.size();
            for (int i = 0; i < 3; ++i)
            {
                unsigned value;
                const auto parsed = std::from_chars(channel, end, value);
                if (parsed.ec != std::errc{} || value > 255
                    || (i == 2 ? parsed.ptr != end : parsed.ptr == end || *parsed.ptr != ','))
                    err::fatal("preview lighting requires three ambient channels in the range 0-255");
                info.ambient[i] = static_cast<byte>(value);
                channel = i == 2 ? end : parsed.ptr + 1;
            }
            format::map_data baseline;
            std::string error;
            if (!hashing::sha256_file(path, info.baseline) || !format::bsp_file::load(path, baseline))
                err::fatal("could not read preview lighting baseline '%s'", path.c_str());
            if (!map.lighting.empty())
                err::fatal("preview lighting expected the post-VIS map before RAD");
            // BSP initializes the face records to zero. RAD normally assigns
            // light offsets and replaces those placeholder style slots.
            for (auto &face : map.faces)
            {
                face.lightofs = -1;
                std::fill(std::begin(face.styles), std::end(face.styles), byte{255});
            }
            if (!format::validate_baked_lighting(baseline, error)
                || !format::merge_lighting(map, baseline, info.ambient, info.faces, error))
                err::fatal("could not merge preview lighting: %s", error.c_str());
            hashing::sha256 hash;
            hash.update(source.data(), source.size());
            info.snapshot = hash.finish();
            info.unix_seconds = static_cast<std::uint64_t>(std::time(nullptr));
            map.bspx.push_back(format::encode_lighting_preview(info));
            const std::chrono::duration<double, std::milli> elapsed = std::chrono::steady_clock::now() - start;
            logging::console("preview lighting: reused %u, ambient %u, skipped %u (%.2f ms)\n",
                             info.faces.reused, info.faces.ambient, info.faces.skipped, elapsed.count());
        }
    }

    int run_compile(int argc, char **argv)
    {
        // a project compile first materializes the map and texture wads the
        // project owns, then runs the normal compile on that extracted map
        if (project_compile_requested(argc, argv))
        {
            project_input input;
            std::string error;
            if (!expand_project_compile(argc, argv, input, &error))
                err::fatal("%s", error.c_str());

            std::vector<char *> arguments;
            arguments.reserve(input.arguments.size());
            for (std::string &argument : input.arguments)
                arguments.push_back(argument.data());

            const int result = run_compile((int)arguments.size(), arguments.data());
            if (result != 0 && logging::had_leak())
            {
                // Project inputs are temporary. Preserve leak diagnostics alongside
                // the requested output before deleting the extracted map.
                for (const char *extension : {".pts", ".lin", ".leak"})
                {
                    auto source_path = utf8_path(input.bsp_path);
                    source_path.replace_extension(extension);
                    auto output_path = utf8_path(input.output_path);
                    output_path.replace_extension(extension);
                    std::error_code copy_error;
                    if (!std::filesystem::exists(source_path, copy_error))
                        continue;
                    if (!output_path.parent_path().empty())
                        std::filesystem::create_directories(output_path.parent_path(),
                                                            copy_error);
                    if (!copy_error)
                        std::filesystem::copy_file(
                            source_path, output_path,
                            std::filesystem::copy_options::overwrite_existing, copy_error);
                    if (copy_error)
                        std::fprintf(stderr, "could not preserve leak diagnostic %s: %s\n",
                                     extension, copy_error.message().c_str());
                }
            }
            if (result == 0)
            {
                std::error_code copy_error;
                const std::filesystem::path output_path(input.output_path);
                std::filesystem::create_directories(output_path.parent_path(),
                                                    copy_error);
                std::filesystem::copy_file(
                    input.bsp_path, output_path,
                    std::filesystem::copy_options::overwrite_existing, copy_error);
                if (copy_error)
                {
                    discard_project_input(input);
                    err::fatal("could not write '%s': %s",
                               input.output_path.c_str(),
                               copy_error.message().c_str());
                }
                logging::console("wrote %s\n", input.output_path.c_str());
            }
            discard_project_input(input);
            return result;
        }

        cli::args args(argc, argv);
        const bool want_help = args.has("-h") || args.has("-help") || args.has("--help");
        if (args.empty() || args.map_name().empty() || want_help)
        {
            print_compile_help();
            return want_help ? 0 : 1;
        }
        const bool open_preview = args.has("-open-preview");
        const bool bake_lighting = !open_preview && !args.has("-norad");
        const bool merge_lighting = args.has("-lighting-baseline");
        const bool require_baked = args.has("-require-baked-lighting");
        if ((merge_lighting && (bake_lighting || open_preview))
            || (require_baked && !bake_lighting))
            err::fatal("incompatible compile lighting modes");

        std::string map_path = fs::with_extension(args.map_name(), ".map");
        std::string base = fs::strip_extension(map_path);
        std::string bsp_path = base + ".bsp";

        // one log for the whole compile: logs/<map>log
        {
            std::string dir = fs::directory(base);
            std::string logdir = dir.empty() ? "logs" : dir + "/logs";
            fs::make_directory(logdir);
            std::string log_path = logdir + "/" + fs::filename(base) + ".log";
            logging::open(log_path.c_str());
        }
        logging::banner("compile");

        if (args.has("-onlyents"))
            err::fatal("-onlyents is a csg-only mode; run 'hltools csg -onlyents <map>'");

        bool dump_intermediates = args.has("-dumpintermediates")
            || args.has("--dump-intermediates");
        bool embed_source = (args.has("-embedsource") || args.has("--embed-source"))
            && !args.has("-noembedsource")
            && !args.has("--no-embed-source");

        std::vector<unsigned char> source_bytes;
        if (!fs::read_all(map_path, source_bytes))
            err::fatal("could not read map source '%s'",
                       map_path.c_str());
        const std::string source_text(
            source_bytes.begin(), source_bytes.end());
        const tools::compile_parameters source_parameters =
            compile_parameters_from_map(source_text);

        // the map entity supplies defaults and is prepended to each stage's
        // argument stream, so the real command line remains the final
        // authority for duplicate value options
        csg::map_source source = csg::load_map_file(map_path);
        staged_arguments csg_arguments(
            argc, argv, source_parameters, cli::compiler_stage::csg);
        staged_arguments bsp_arguments(
            argc, argv, source_parameters, cli::compiler_stage::bsp);
        staged_arguments vis_arguments(
            argc, argv, source_parameters, cli::compiler_stage::vis);
        staged_arguments rad_arguments(
            argc, argv, source_parameters, cli::compiler_stage::rad);
        cli::args csg_args(csg_arguments.argc(), csg_arguments.argv.data());
        cli::args bsp_args(bsp_arguments.argc(), bsp_arguments.argv.data());
        cli::args vis_args(vis_arguments.argc(), vis_arguments.argv.data());
        cli::args rad_args(rad_arguments.argc(), rad_arguments.argv.data());
        threads::set_count(csg_args.int_value("-threads", 0));
        std::vector<format::entity::pair> compile_parameters =
            canonical_compile_parameters(argc, argv, source_parameters);

        // one combined settings table for all four stages
        logging::setting("threads", std::to_string(threads::count()).c_str(), "varies",
                         args.has("-threads"));
        csg::csg_options csg_options = parse_csg_options(csg_args, map_path);
        csg_options.compile_parameters_consumed = true;
        if (csg_options.brush.only_entities)
            err::fatal("-onlyents cannot be enabled by info_compile_parameters "
                       "in a unified compile");
        bool optimize_lights = !csg_args.has("-nolightopt");
        bsp::bsp_options bsp_options = parse_bsp_options(bsp_args);
        if (open_preview)
            bsp_options.nofill = true;
        vis::vis_options vis_options = parse_vis_options(vis_args, base + ".prt");
        rad::rad_options rad_options = parse_rad_options(
            rad_args, rad_arguments.argc(), rad_arguments.argv.data(), base);
        logging::flush_settings();

        using clock = std::chrono::steady_clock;
        const auto start = clock::now();
        const auto elapsed_ms = [](clock::time_point since) {
            return std::chrono::duration<double, std::milli>(clock::now() - since).count();
        };
        double csg_ms = 0, bsp_ms = 0, vis_ms = 0, rad_ms = 0;
        const auto report_stages = [&] {
            logging::console("compile stages (ms): CSG %.2f BSP %.2f VIS %.2f RAD %.2f\n",
                             csg_ms, bsp_ms, vis_ms, rad_ms);
        };

        preview_cache cache(open_preview || merge_lighting ? "" : args.value("-previewcache", ""), source_text, source,
                            csg_options, argc, argv);
        format::map_data map;
        if (cache.restore(map, base))
        {
            const auto stage_start = clock::now();
            csg_options.brush.only_entities = true;
            auto entities = csg::run_csg(std::move(source), csg_options);
            csg::replace_entities(entities, map, optimize_lights);
            csg_ms = elapsed_ms(stage_start);
        }
        else
        {
            // ---- csg ----------------------------------------------------------
            const auto csg_start = clock::now();
            csg::csg_result result = csg::run_csg(std::move(source), csg_options);

            // build the intermediates before build_bsp_data mutates the entities,
            // exactly like the file based flow
            csg::intermediate_data inter = csg::build_intermediate_data(result, csg_options.brush);
            if (dump_intermediates && !csg::write_intermediate_files(base, inter, result))
                err::fatal("could not write csg intermediate files");

            // rad still reads the textures from the temp wad on disk (phase 2
            // hands them over in memory)
            if (bake_lighting && !fs::write_all(base + ".wa_", result.temp_wad.data(), result.temp_wad.size()))
                err::fatal("could not write '%s'", (base + ".wa_").c_str());

            map = csg::build_bsp_data(result, optimize_lights);
            csg_ms = elapsed_ms(csg_start);

            // ---- bsp (csg handed over in memory) ------------------------------
            const auto bsp_start = clock::now();
            bsp::bsp_input input;
            for (int hull = 0; hull < bsp::num_hulls; hull++)
            {
                input.surfaces[hull] = std::move(inter.surfaces[hull]);
                input.brushes[hull] = std::move(inter.brushes[hull]);
            }
            input.hull_sizes = std::move(inter.hull_sizes);
            input.planes = std::move(inter.planes);
            input.surface_clips = std::move(inter.surface_clips);
            bsp::run_bsp(map, base, bsp_options, std::move(input));
            bsp_ms = elapsed_ms(bsp_start);

            if (logging::had_leak() || logging::had_error())
            {
                // keep the tree and the pts pointfile on disk for leak debugging,
                // and stop before vis and rad like the file based pipeline
                if (embed_source)
                    attach_embedded_source(map, source_bytes,
                                           compile_parameters, {});
                format::bsp_file::write(bsp_path, map);
                auto leak_end = std::chrono::steady_clock::now();
                std::chrono::duration<double> leak_elapsed = leak_end - start;
                logging::done(leak_elapsed.count());
                logging::close();
                return 1;
            }

            // An open world has no portal file. Keep visibility empty so the preview
            // runtime uses conservative visibility for the BSP.
            if (!open_preview)
            {
                const auto vis_start = clock::now();
                vis::run_vis(map, vis_options);
                vis_ms = elapsed_ms(vis_start);
                cache.save(map, base);
            }
        }

        if (!bake_lighting)
        {
            if (merge_lighting)
                merge_preview_lighting(map, args, source_bytes);
            if (embed_source)
                attach_embedded_source(map, source_bytes, compile_parameters, {});
            if (!format::bsp_file::write(bsp_path, map))
                err::fatal("could not write bsp '%s'", bsp_path.c_str());
            report_stages();
            const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start;
            logging::done(elapsed.count());
            logging::close();
            return logging::had_error() ? 1 : 0;
        }

        // ---- rad -----------------------------------------------------------
        // if the lightmap atlas overflows, rad skips lighting; keep the post vis
        // state for the on disk bsp then, like the file based pipeline does
        format::map_data unlit = map;
        int alloc_block_pages = -1;
        std::vector<format::texlight> used_texlights;
        const auto rad_start = clock::now();
        bool lit = rad::run_rad(map, base, rad_options, &alloc_block_pages,
                                &used_texlights);
        rad_ms = elapsed_ms(rad_start);
        std::remove((base + ".wa_").c_str());

        if (embed_source)
        {
            attach_embedded_source(map, source_bytes,
                                   compile_parameters, used_texlights);
            unlit.embedded_zip = map.embedded_zip;
        }

        if (lit)
        {
            std::string lighting_error;
            if (require_baked && !format::validate_baked_lighting(map, lighting_error))
                err::fatal("invalid RAD lighting: %s", lighting_error.c_str());
            if (!args.has("-nochart"))
                format::print_usage_chart(map, false, alloc_block_pages);
            if (!format::bsp_file::write(bsp_path, map))
                err::fatal("could not write bsp '%s'", bsp_path.c_str());
        }
        else if (!format::bsp_file::write(bsp_path, unlit))
        {
            err::fatal("could not write bsp '%s'", bsp_path.c_str());
        }

        report_stages();
        auto end = clock::now();
        std::chrono::duration<double> elapsed = end - start;
        logging::done(elapsed.count());
        logging::close();
        return (lit && !logging::had_error()) ? 0 : 1;
    }
}
