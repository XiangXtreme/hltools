#include "log.h"

#include "build_info.h"
#include "filesystem.h"

#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <mutex>
#include <string>
#include <vector>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

namespace logging
{
    namespace
    {
        constexpr int max_warning_len = 512;
        constexpr int max_collected_warnings = 128;
        constexpr unsigned max_console_warnings_per_group = 5;

        struct warning_group
        {
            std::string key;
            std::string first_message;
            bool has_prefix = false;
            unsigned count = 0;
            bool console_suppressed = false;
        };

        std::mutex g_mutex;
        std::mutex g_warning_mutex;
        std::ofstream g_file;

        std::vector<warning_group> g_warning_groups;
        unsigned g_num_warnings = 0;
        unsigned g_overflow_warning_groups = 0;
        bool g_inline_progress_active = false;
        bool g_leaked = false;
        bool g_error = false;

        struct setting_row
        {
            std::string label;
            std::string value;
            std::string def;
            bool changed;
        };
        std::vector<setting_row> g_settings;

        // write to the console, the logfile, or both, from one formatted buffer
        void emit(bool to_console, bool to_file, const char *msg)
        {
            std::lock_guard<std::mutex> lock(g_mutex);
            if (to_console && msg && msg[0] != '\0')
            {
                const std::size_t len = std::strlen(msg);
                const bool starts_cr = (msg[0] == '\r');
                const bool ends_nl = (msg[len - 1] == '\n');
                // A warning or status line emitted mid-progress must break away from
                // the active inline \r progress bar instead of appending onto it.
                if (g_inline_progress_active && !starts_cr && msg[0] != '\n')
                    std::cout << '\n';
                std::cout << msg << std::flush;
                g_inline_progress_active = (starts_cr && !ends_nl);
            }
            if (to_file && g_file.is_open())
            {
                g_file << msg;
                g_file.flush();
            }
        }

        void vformat(char *buf, size_t cap, const char *fmt, va_list ap)
        {
            std::vsnprintf(buf, cap, fmt, ap);
        }
    }

    // ============================================================================
    // file
    // ============================================================================

    void open(const char *log_path)
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        if (g_file.is_open())
            g_file.close();
        g_file.open(log_path, std::ios::out | std::ios::trunc);
    }

    void close()
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        if (g_file.is_open())
            g_file.close();
        g_inline_progress_active = false;
    }

    void open_stage_log(const std::string &base, const char *stage)
    {
        std::string dir = fs::directory(base);
        std::string logdir = dir.empty() ? "logs" : dir + "/logs";
        fs::make_directory(logdir);
        std::string path = logdir + "/" + fs::filename(base) + "." + stage + ".log";
        open(path.c_str());
    }

    // ============================================================================
    // channels
    // ============================================================================

    void info(const char *fmt, ...)
    {
        char buf[2048];
        va_list ap;
        va_start(ap, fmt);
        vformat(buf, sizeof(buf), fmt, ap);
        va_end(ap);
        emit(true, true, buf);
    }

    void file(const char *fmt, ...)
    {
        char buf[2048];
        va_list ap;
        va_start(ap, fmt);
        vformat(buf, sizeof(buf), fmt, ap);
        va_end(ap);
        emit(false, true, buf);
    }

    void console(const char *fmt, ...)
    {
        // tool help is intentionally detailed and can be several kilobytes
        // keep this larger than the file/info scratch buffers so a single
        // help page is not silently truncated halfway through
        char buf[16384];
        va_list ap;
        va_start(ap, fmt);
        vformat(buf, sizeof(buf), fmt, ap);
        va_end(ap);
        emit(true, false, buf);
    }

    // ============================================================================
    // warnings
    // ============================================================================

    namespace
    {
        struct warning_record_result
        {
            bool emit_console = true;
            bool emit_throttle_note = false;
        };

        std::string strip_trailing_line_endings(const char *message)
        {
            std::string clean = message ? message : "";
            while (!clean.empty() && (clean.back() == '\n' || clean.back() == '\r'))
                clean.pop_back();
            return clean;
        }

        warning_record_result record_warning_internal(const std::string &clean, bool from_warn)
        {
            const std::size_t sep = clean.find(": ");
            const bool has_prefix = (sep != std::string::npos && sep >= 8);
            const std::string key = has_prefix ? clean.substr(0, sep) : clean;

            std::lock_guard<std::mutex> lock(g_warning_mutex);
            g_num_warnings++;

            for (auto &group : g_warning_groups)
            {
                if (group.has_prefix == has_prefix && group.key == key)
                {
                    group.count++;
                    if (!from_warn || group.count <= max_console_warnings_per_group)
                        return {true, false};
                    if (!group.console_suppressed)
                    {
                        group.console_suppressed = true;
                        return {true, true};
                    }
                    return {false, false};
                }
            }

            if (g_warning_groups.size() < max_collected_warnings)
            {
                warning_group group;
                group.key = key;
                group.first_message = clean;
                group.has_prefix = has_prefix;
                group.count = 1;
                g_warning_groups.push_back(std::move(group));
            }
            else
            {
                g_overflow_warning_groups++;
            }

            return {true, false};
        }
    } // namespace

    void add_warning_summary(const char *message)
    {
        record_warning_internal(strip_trailing_line_endings(message), false);
    }

    void warn(const char *fmt, ...)
    {
        char buf[max_warning_len];
        va_list ap;
        va_start(ap, fmt);
        vformat(buf, sizeof(buf), fmt, ap);
        va_end(ap);

        const std::string clean = strip_trailing_line_endings(buf);
        const warning_record_result res = record_warning_internal(clean, true);

        char file_line[max_warning_len + 16];
        std::snprintf(file_line, sizeof(file_line), "warning: %s\n", clean.c_str());

        if (!res.emit_console)
        {
            emit(false, true, file_line);
            return;
        }

        if (res.emit_throttle_note)
        {
            emit(false, true, file_line);
            char console_line[max_warning_len + 80];
            std::snprintf(console_line, sizeof(console_line),
                          "warning: %s (suppressing further console repeats; see logfile)\n",
                          clean.c_str());
            emit(true, false, console_line);
            return;
        }

        emit(true, true, file_line);
    }

    unsigned warning_count()
    {
        std::lock_guard<std::mutex> lock(g_warning_mutex);
        return g_num_warnings;
    }

    void print_warnings_summary()
    {
        unsigned total_warnings = 0;
        unsigned overflow_groups = 0;
        std::vector<warning_group> groups;
        {
            std::lock_guard<std::mutex> lock(g_warning_mutex);
            total_warnings = g_num_warnings;
            overflow_groups = g_overflow_warning_groups;
            groups = g_warning_groups;
        }

        if (total_warnings == 0)
            return;

        info("\nwarnings (%u):\n", total_warnings);
        for (const auto &group : groups)
        {
            if (group.count == 1)
            {
                info("  ! %s\n", group.first_message.c_str());
            }
            else if (group.has_prefix && group.first_message.size() > group.key.size() + 2)
            {
                const char *sample_detail = group.first_message.c_str() + group.key.size() + 2;
                info("  ! %s (%ux, e.g. %s; see logfile)\n",
                     group.key.c_str(), group.count, sample_detail);
            }
            else
            {
                info("  ! %s (%ux)\n", group.first_message.c_str(), group.count);
            }
        }
        if (overflow_groups > 0)
            info("  ... and %u more warning entries (see logfile)\n", overflow_groups);
    }

    // ============================================================================
    // footer state
    // ============================================================================

    void set_leaked() {
        g_leaked = true;
    }
    void set_error() {
        g_error = true;
    }
    bool had_error() {
        return g_error;
    }
    bool had_leak() {
        return g_leaked;
    }

    // ============================================================================
    // banner and footer
    // ============================================================================

    void init_console()
    {
#ifdef _WIN32
        // render any utf 8 output (map paths etc) correctly regardless of
        // the console's default code page
        SetConsoleOutputCP(CP_UTF8);
#endif
    }

    void banner(const char *scope)
    {
        const std::string compiler = build_info::compiler(scope);
        info("\n");
        info("================================================================\n");
        info(" %s\n", compiler.c_str());
        info(" https://github.com/speedrun-16/hltools\n");
        info("================================================================\n\n");
    }

    void done(double elapsed_seconds)
    {
        print_warnings_summary();
        unsigned nwarn = g_num_warnings;
        const char *status = g_error ? " (with error)"
                           : g_leaked ? " (with leak)"
                           : nwarn ? " (with warnings)"
                           : "";
        char human[32];
        if (elapsed_seconds < 60.0)
            std::snprintf(human, sizeof(human), "%.2fs", elapsed_seconds);
        else
            std::snprintf(human, sizeof(human), "%dm %02ds", (int)elapsed_seconds / 60,
                          (int)elapsed_seconds % 60);
        if (nwarn)
            info("\ndone%s in %.1fs (%s) -- %u warning%s\n", status, elapsed_seconds, human,
                 nwarn, nwarn == 1 ? "" : "s");
        else
            info("\ndone%s in %.1fs (%s)\n", status, elapsed_seconds, human);
    }

    // ============================================================================
    // settings table
    // ============================================================================

    void setting(const char *label, const char *value, const char *default_desc, bool changed)
    {
        g_settings.push_back({label, value, default_desc ? default_desc : "", changed});
    }

    void flush_settings()
    {
        bool any_changed = false;
        for (const auto &row : g_settings)
            any_changed |= row.changed;

        // logfile always gets the full table; console gets it only if something
        // actually changed from the defaults
        file("\nsettings (changed from default):\n");
        if (any_changed)
            console("\nsettings (changed from default):\n");

        for (const auto &row : g_settings)
        {
            char line[256];
            if (row.def.empty())
                std::snprintf(line, sizeof(line), "  %-22s %s\n",
                              row.label.c_str(), row.value.c_str());
            else
                std::snprintf(line, sizeof(line), "  %-22s %-18s (default: %s)\n",
                              row.label.c_str(), row.value.c_str(), row.def.c_str());
            file("%s", line);
            if (row.changed)
                console("%s", line);
        }
        g_settings.clear();
    }
}
