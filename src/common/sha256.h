#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace hashing
{
    using sha256_digest = std::array<std::uint8_t, 32>;

    class sha256
    {
    public:
        void update(const void *data, std::size_t size);
        sha256_digest finish();

    private:
        void transform(const std::uint8_t *block);
        std::array<std::uint32_t, 8> state_ = {
            0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
            0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
        std::array<std::uint8_t, 64> block_{};
        std::uint64_t total_ = 0;
        std::size_t used_ = 0;
    };

    // Hash in bounded memory using the compiler's current path encoding.
    bool sha256_file(const std::string &path, sha256_digest &digest);
    std::string to_hex(const sha256_digest &digest);
}
