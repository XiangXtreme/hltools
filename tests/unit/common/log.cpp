#include "common/log.h"
#include "support/test.h"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

namespace
{
    struct cout_capture
    {
        std::ostringstream stream;
        std::streambuf *previous = nullptr;

        cout_capture() : previous(std::cout.rdbuf(stream.rdbuf())) {}
        ~cout_capture() { std::cout.rdbuf(previous); }
    };

    std::string read_text_file(const std::filesystem::path &path)
    {
        std::ifstream in(path);
        std::ostringstream ss;
        ss << in.rdbuf();
        return ss.str();
    }
} // namespace

suite("unit.common.log")
{
    test("log.separates warnings from active inline progress bars and summarizes repeats")
    {
        const std::filesystem::path log_path =
            std::filesystem::path(HLTOOLS_TEST_SCRATCH_DIRECTORY) / "unit_common_log.txt";
        std::filesystem::remove(log_path);

        const unsigned initial_warnings = logging::warning_count();
        std::string console_text;
        {
            cout_capture capture_out;
            logging::open(log_path.string().c_str());

            logging::console("\r  building brushes          [                    ]   0%%      0.00s ");
            logging::warn("illegal brush (edge without opposite face): entity 777, brush 0");
            logging::console("\r  building brushes          [####################] 100%%      1.00s ");
            logging::console("\n");

            for (int i = 1; i < 8; i++)
                logging::warn("illegal brush (edge without opposite face): entity 777, brush %d", i);
            logging::warn("unique standalone warning");

            logging::print_warnings_summary();
            logging::close();
            console_text = capture_out.stream.str();
        }

        const std::string file_text = read_text_file(log_path);
        std::filesystem::remove(log_path);

        expect(logging::warning_count() == initial_warnings + 9);

        // Mid-progress warning must break onto a fresh line instead of gluing onto 0.00s.
        expect(console_text.find("0.00s \nwarning: illegal brush (edge without opposite face): entity 777, brush 0\n") != std::string::npos);
        // Normal progress end must not emit a double newline.
        expect(console_text.find("1.00s \n\n") == std::string::npos);

        // Console throttling: 1..5 printed verbatim, 6th carries suppression notice, 7..8 omitted from live console.
        expect(console_text.find("warning: illegal brush (edge without opposite face): entity 777, brush 4\n") != std::string::npos);
        expect(console_text.find("warning: illegal brush (edge without opposite face): entity 777, brush 5 (suppressing further console repeats; see logfile)\n") != std::string::npos);
        expect(console_text.find("warning: illegal brush (edge without opposite face): entity 777, brush 6") == std::string::npos);
        expect(console_text.find("warning: illegal brush (edge without opposite face): entity 777, brush 7") == std::string::npos);

        // Logfile keeps every individual warning uncompressed.
        expect(file_text.find("warning: illegal brush (edge without opposite face): entity 777, brush 6\n") != std::string::npos);
        expect(file_text.find("warning: illegal brush (edge without opposite face): entity 777, brush 7\n") != std::string::npos);

        // Summary aggregates repeated prefix warnings while keeping unique warnings verbatim.
        expect(console_text.find("  ! illegal brush (edge without opposite face) (8x, e.g. entity 777, brush 0; see logfile)\n") != std::string::npos);
        expect(console_text.find("  ! unique standalone warning\n") != std::string::npos);
    }
}
