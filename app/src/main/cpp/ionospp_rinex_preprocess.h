#ifndef IONOSPP_RINEX_PREPROCESS_H
#define IONOSPP_RINEX_PREPROCESS_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IONOSPP_RINEX_PREPROCESS_MAX_PATH 2048
#define IONOSPP_RINEX_PREPROCESS_MAX_CLEANUP 3

enum ionospp_compression {
    IONOSPP_COMPRESSION_UNREADABLE = -1,
    IONOSPP_COMPRESSION_PLAIN,
    IONOSPP_COMPRESSION_GZIP,
    IONOSPP_COMPRESSION_Z
};

int ionospp_detect_compression(const char *path);
int ionospp_expand_compressed_file(const char *input, const char *output, int compression);
int ionospp_prepare_sbas_input(const char *input, char *prepared, size_t length);

int ionospp_prepare_rinex_input(
    const char *input_path,
    char *prepared_path,
    size_t prepared_path_len,
    char cleanup_paths[][IONOSPP_RINEX_PREPROCESS_MAX_PATH],
    int *cleanup_count);

void ionospp_cleanup_prepared_rinex(
    char cleanup_paths[][IONOSPP_RINEX_PREPROCESS_MAX_PATH],
    int cleanup_count);

#ifdef __cplusplus
}
#endif

#endif
