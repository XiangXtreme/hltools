#include "sha256.h"

#include <algorithm>
#include <cstring>
#include <fstream>

namespace hashing
{
    namespace
    {
        constexpr std::uint32_t constants[64] = {
            0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5,
            0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
            0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
            0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
            0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc,
            0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
            0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
            0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
            0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
            0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
            0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3,
            0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
            0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5,
            0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
            0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
            0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};

        std::uint32_t rotate(std::uint32_t value, unsigned count)
        {
            return (value >> count) | (value << (32 - count));
        }
    }

    void sha256::transform(const std::uint8_t *block)
    {
        std::uint32_t words[64];
        for (int i = 0; i < 16; ++i)
            words[i] = (std::uint32_t(block[4*i]) << 24)
                | (std::uint32_t(block[4*i+1]) << 16)
                | (std::uint32_t(block[4*i+2]) << 8) | block[4*i+3];
        for (int i = 16; i < 64; ++i)
        {
            const auto a = words[i-15], b = words[i-2];
            const auto s0 = rotate(a, 7) ^ rotate(a, 18) ^ (a >> 3);
            const auto s1 = rotate(b, 17) ^ rotate(b, 19) ^ (b >> 10);
            words[i] = words[i-16] + s0 + words[i-7] + s1;
        }
        auto a = state_[0], b = state_[1], c = state_[2], d = state_[3];
        auto e = state_[4], f = state_[5], g = state_[6], h = state_[7];
        for (int i = 0; i < 64; ++i)
        {
            const auto s1 = rotate(e, 6) ^ rotate(e, 11) ^ rotate(e, 25);
            const auto choice = (e & f) ^ (~e & g);
            const auto t1 = h + s1 + choice + constants[i] + words[i];
            const auto s0 = rotate(a, 2) ^ rotate(a, 13) ^ rotate(a, 22);
            const auto majority = (a & b) ^ (a & c) ^ (b & c);
            const auto t2 = s0 + majority;
            h = g; g = f; f = e; e = d + t1;
            d = c; c = b; b = a; a = t1 + t2;
        }
        state_[0] += a; state_[1] += b; state_[2] += c; state_[3] += d;
        state_[4] += e; state_[5] += f; state_[6] += g; state_[7] += h;
    }

    void sha256::update(const void *data, std::size_t size)
    {
        const auto *input = static_cast<const std::uint8_t *>(data);
        total_ += size;
        while (size)
        {
            const auto count = std::min(size, block_.size() - used_);
            std::memcpy(block_.data() + used_, input, count);
            used_ += count;
            input += count;
            size -= count;
            if (used_ == block_.size())
            {
                transform(block_.data());
                used_ = 0;
            }
        }
    }

    sha256_digest sha256::finish()
    {
        const auto bits = total_ * 8;
        const std::uint8_t marker = 0x80;
        update(&marker, 1);
        const std::uint8_t zero = 0;
        while (used_ != 56) update(&zero, 1);
        std::uint8_t length[8];
        for (int i = 0; i < 8; ++i)
            length[i] = static_cast<std::uint8_t>(bits >> (56 - 8*i));
        update(length, sizeof(length));
        sha256_digest result;
        for (std::size_t i = 0; i < state_.size(); ++i)
            for (int j = 0; j < 4; ++j)
                result[4*i+static_cast<std::size_t>(j)] =
                    static_cast<std::uint8_t>(state_[i] >> (24 - 8*j));
        return result;
    }

    bool sha256_file(const std::string &path, sha256_digest &digest)
    {
        std::ifstream input(path, std::ios::binary);
        if (!input) return false;
        sha256 hash;
        std::array<char, 64 * 1024> buffer;
        while (input.read(buffer.data(), static_cast<std::streamsize>(buffer.size()))
               || input.gcount() > 0)
            hash.update(buffer.data(), static_cast<std::size_t>(input.gcount()));
        if (!input.eof()) return false;
        digest = hash.finish();
        return true;
    }

    std::string to_hex(const sha256_digest &digest)
    {
        constexpr char digits[] = "0123456789abcdef";
        std::string result;
        result.reserve(digest.size() * 2);
        for (const auto byte : digest)
        {
            result.push_back(digits[byte >> 4]);
            result.push_back(digits[byte & 15]);
        }
        return result;
    }
}
