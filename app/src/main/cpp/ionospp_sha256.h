#ifndef IONOSPP_SHA256_H
#define IONOSPP_SHA256_H

#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>

namespace ionospp {
// Hash the complete file, or exactly the first length bytes.
bool sha256_file(const std::string &path, std::string &hex, int64_t length = -1);
// Hash from the stream's current position, leaving it open.
bool sha256_stream(FILE *file, std::string &hex, int64_t length = -1);
std::string sha256_bytes(std::string_view bytes);
// A version-1 sidecar binds the original OBS bytes and the metadata prefix.
const char *verify_observation_seal(const std::string &observation, const std::string &metadata);
}

#endif
