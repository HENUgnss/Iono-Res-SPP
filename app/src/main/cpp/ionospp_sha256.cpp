#include "ionospp_sha256.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cstdio>
#include <memory>
#include <sstream>

namespace ionospp {
namespace {
using Word = uint32_t;

// FIPS 180-4 SHA-256 round constants and initial hash state.
constexpr Word constants[] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
};

Word rotated(Word value, unsigned bits)
{
    return (value >> bits) | (value << (32 - bits));
}

class Sha256 {
public:
    void block(const unsigned char *bytes)
    {
        Word words[64];
        for (int i = 0; i < 16; ++i, bytes += 4)
            words[i] = Word(bytes[0]) << 24 | Word(bytes[1]) << 16 | Word(bytes[2]) << 8 | bytes[3];
        for (int i = 16; i < 64; ++i) {
            const Word a = words[i-15], b = words[i-2];
            words[i] = words[i-16] + (rotated(a, 7) ^ rotated(a, 18) ^ (a >> 3)) +
                       words[i-7] + (rotated(b, 17) ^ rotated(b, 19) ^ (b >> 10));
        }
        auto [a, b, c, d, e, f, g, h] = state;
        for (int i = 0; i < 64; ++i) {
            const Word t1 = h + (rotated(e, 6) ^ rotated(e, 11) ^ rotated(e, 25)) +
                            ((e & f) ^ (~e & g)) + constants[i] + words[i];
            const Word t2 = (rotated(a, 2) ^ rotated(a, 13) ^ rotated(a, 22)) +
                            ((a & b) ^ (a & c) ^ (b & c));
            h = g; g = f; f = e; e = d + t1;
            d = c; c = b; b = a; a = t1 + t2;
        }
        const Word working[] = {a, b, c, d, e, f, g, h};
        for (size_t i = 0; i < state.size(); ++i) state[i] += working[i];
    }

    std::string finish(unsigned char *tail, size_t remaining, uint64_t bytes)
    {
        tail[remaining++] = 0x80;
        std::fill(tail + remaining, tail + 128, 0);
        if (remaining > 56) {
            block(tail);
            tail += 64;
        }
        const uint64_t bits = bytes * 8;
        for (int i = 0; i < 8; ++i) tail[63 - i] = static_cast<unsigned char>(bits >> (8*i));
        block(tail);
        constexpr char digits[] = "0123456789abcdef";
        std::string hex;
        hex.reserve(64);
        for (Word word : state)
            for (int shift = 28; shift >= 0; shift -= 4) hex += digits[(word >> shift) & 15];
        return hex;
    }

private:
    std::array<Word, 8> state{0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                              0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
};

using File = std::unique_ptr<FILE, decltype(&fclose)>;
}

std::string sha256_bytes(std::string_view bytes)
{
    Sha256 hash;
    const auto *data = reinterpret_cast<const unsigned char *>(bytes.data());
    size_t i = 0;
    for (; bytes.size() - i >= 64; i += 64) hash.block(data + i);
    unsigned char tail[128];
    const auto remaining = bytes.size() - i;
    if (remaining) std::copy_n(data + i, remaining, tail);
    return hash.finish(tail, remaining, bytes.size());
}

bool sha256_file(const std::string &path, std::string &hex, int64_t length)
{
    File file(fopen(path.c_str(), "rb"), fclose);
    if (!file) return false;
    return sha256_stream(file.get(), hex, length);
}

bool sha256_stream(FILE *file, std::string &hex, int64_t length)
{
    Sha256 hash;
    unsigned char buffer[16384];
    uint64_t total = 0;
    size_t tail = 0;
    while (length != 0) {
        const auto request = length < 0 ? sizeof(buffer) :
            static_cast<size_t>(std::min<int64_t>(length, sizeof(buffer)));
        const auto count = fread(buffer, 1, request, file);
        if (ferror(file)) return false;
        if (length >= 0) {
            if (count != request) return false;
            length -= static_cast<int64_t>(count);
        }
        total += count;
        for (size_t i = 0; i + 64 <= count; i += 64) hash.block(buffer + i);
        tail = count % 64;
        if (tail) std::copy_n(buffer + count - tail, tail, buffer);
        if (count < sizeof(buffer)) break;
    }
    hex = hash.finish(buffer, tail, total);
    return true;
}

const char *verify_observation_seal(const std::string &observation, const std::string &metadata)
{
    File file(fopen(metadata.c_str(), "rb"), fclose);
    if (!file || fseeko(file.get(), 0, SEEK_END)) return "Cannot read metadata seal";
    const auto end = ftello(file.get());
    if (end < 0) return "Cannot read metadata seal";
    const auto start = std::max<decltype(end)>(0, end - 256);
    if (fseeko(file.get(), start, SEEK_SET)) return "Cannot read metadata seal";
    std::string tail(static_cast<size_t>(end - start), '\0');
    if (fread(tail.data(), 1, tail.size(), file.get()) != tail.size()) return "Cannot read metadata seal";
    const auto marker = tail.rfind("#SHA256 ");
    if (marker == std::string::npos) return "Unsealed companion";
    std::istringstream fields(tail.substr(marker));
    std::string label, length, obs_hash, meta_hash, extra;
    if (!(fields >> label >> length >> obs_hash >> meta_hash) || (fields >> extra))
        return "Invalid seal";
    int64_t length_bytes = 0;
    const auto last = length.data() + length.size();
    const auto parsed = std::from_chars(length.data() + (length.front() == '+'), last, length_bytes);
    if (parsed.ec != std::errc() || parsed.ptr != last || length_bytes < 0) return "Invalid seal length";
    std::string actual;
    if (length_bytes != start + static_cast<int64_t>(marker) ||
        !sha256_file(observation, actual) || actual != obs_hash ||
        !sha256_file(metadata, actual, length_bytes) || actual != meta_hash)
        return "OBS or metadata SHA-256 mismatch";
    return nullptr;
}
}
