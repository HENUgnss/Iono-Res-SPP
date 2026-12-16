#include "ionospp_rinex_preprocess.h"

#include <ctype.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>

#include <zlib.h>

#include "ionospp_crx2rnx.h"

static unsigned int g_tmp_seq = 0;

static int copy_path(char *dst, size_t dst_len, const char *src)
{
    size_t n;
    if (!dst || dst_len == 0 || !src) return 0;
    n = strlen(src);
    if (n >= dst_len) return 0;
    memcpy(dst, src, n + 1);
    return 1;
}

static int ends_with_ignore_case(const char *s, const char *suffix)
{
    size_t n, m, i;
    if (!s || !suffix) return 0;
    n = strlen(s);
    m = strlen(suffix);
    if (m > n) return 0;
    s += n - m;
    for (i = 0; i < m; i++) {
        if (tolower((unsigned char)s[i]) !=
            tolower((unsigned char)suffix[i])) {
            return 0;
        }
    }
    return 1;
}

static int make_temp_path(const char *input_path, const char *suffix,
                          char *out_path, size_t out_len)
{
    int n;
    unsigned int seq = __atomic_add_fetch(&g_tmp_seq, 1u, __ATOMIC_RELAXED);
    long stamp = (long)time(NULL);

    if (!input_path || !suffix || !out_path || out_len == 0) return 0;
    n = snprintf(out_path, out_len, "%s.ionospp_%ld_%u%s",
                 input_path, stamp, seq, suffix);
    return n > 0 && (size_t)n < out_len;
}

static int add_cleanup_path(
    char cleanup_paths[][IONOSPP_RINEX_PREPROCESS_MAX_PATH],
    int *cleanup_count,
    const char *path)
{
    int idx;
    if (!cleanup_paths || !cleanup_count || !path) return 0;
    idx = *cleanup_count;
    if (idx < 0 || idx >= IONOSPP_RINEX_PREPROCESS_MAX_CLEANUP) return 0;
    if (!copy_path(cleanup_paths[idx], IONOSPP_RINEX_PREPROCESS_MAX_PATH, path)) {
        return 0;
    }
    *cleanup_count = idx + 1;
    return 1;
}

int ionospp_detect_compression(const char *path)
{
    FILE *fp;
    unsigned char magic[2];
    size_t n;

    fp = fopen(path, "rb");
    if (!fp) return IONOSPP_COMPRESSION_UNREADABLE;
    n = fread(magic, 1, sizeof(magic), fp);
    fclose(fp);
    if (n == sizeof(magic) && magic[0] == 0x1f) {
        if (magic[1] == 0x8b) return IONOSPP_COMPRESSION_GZIP;
        if (magic[1] == 0x9d) return IONOSPP_COMPRESSION_Z;
    }
    return IONOSPP_COMPRESSION_PLAIN;
}

static int is_crinex_file(const char *path)
{
    FILE *fp;
    char line[256];
    int ret = 0;

    fp = fopen(path, "r");
    if (!fp) return 0;
    if (fgets(line, sizeof(line), fp)) {
        ret = strstr(line, "COMPACT RINEX FORMAT") != NULL ||
              strstr(line, "CRINEX VERS   / TYPE") != NULL;
    }
    fclose(fp);
    return ret;
}

static int gzip_decompress_file(const char *input_path, const char *output_path)
{
    gzFile in;
    FILE *out;
    unsigned char buf[16384];
    int nread;
    int ok = 1;

    in = gzopen(input_path, "rb");
    if (!in) return 0;
    out = fopen(output_path, "wb");
    if (!out) {
        gzclose(in);
        return 0;
    }

    while ((nread = gzread(in, buf, sizeof(buf))) > 0) {
        if (fwrite(buf, 1, (size_t)nread, out) != (size_t)nread) {
            ok = 0;
            break;
        }
    }
    if (nread < 0) ok = 0;
    if (fclose(out) != 0) ok = 0;
    if (gzclose(in) != Z_OK) ok = 0;

    if (!ok) remove(output_path);
    return ok;
}

/* Unix compress groups eight LZW codes in width-byte blocks. A width
 * change or a CLEAR ends the old block, including its unused padding. */
typedef struct {
    unsigned char bytes[16];
    unsigned bits;
    unsigned position;
} compress_codes_t;

static int next_compress_code(FILE *input, compress_codes_t *block, unsigned width)
{
    if (block->position + width > block->bits) {
        if (block->bits && block->bits != width * 8) return EOF;
        const size_t bytes = fread(block->bytes, 1, width, input);
        if (bytes * 8 < width) return EOF;
        block->bits = (unsigned)bytes * 8;
        block->position = 0;
    }
    unsigned code = 0;
    for (unsigned bit = 0; bit < width; ++bit, ++block->position) {
        code |= ((block->bytes[block->position / 8] >> (block->position % 8)) & 1u) << bit;
    }
    return (int)code;
}

static int expand_unix_compress(FILE *input, FILE *output)
{
    if (fgetc(input) != 0x1f || fgetc(input) != 0x9d) return 0;
    const int flags = fgetc(input);
    if (flags == EOF || (flags & 0x60)) return 0;
    const unsigned maximum_width = flags & 0x1f;
    if (maximum_width < 9 || maximum_width > 16) return 0;
    const int block_mode = (flags & 0x80) != 0;
    const unsigned first_free = block_mode ? 257u : 256u;
    const unsigned capacity = 1u << maximum_width;
    uint16_t *prefix = (uint16_t *)malloc(capacity * sizeof(*prefix));
    unsigned char *suffix = (unsigned char *)malloc(capacity);
    unsigned char *stack = (unsigned char *)malloc(capacity + 1);
    int ok = 0;
    if (prefix && suffix && stack) {
        compress_codes_t codes = {{0}, 0, 0};
        unsigned width = 9, free_code = first_free;
        int previous = EOF, first = 0, code;
        int written = 0;
        while ((code = next_compress_code(input, &codes, width)) != EOF) {
            if (block_mode && code == 256) {
                free_code = first_free;
                width = 9;
                codes.bits = codes.position = 0;
                previous = EOF;
                continue;
            }
            int value = code;
            unsigned next = 0;
            if ((unsigned)value == free_code && previous != EOF && free_code < capacity) {
                stack[next++] = (unsigned char)first;
                value = previous;
            } else if ((unsigned)value >= free_code || (previous == EOF && value >= 256)) {
                goto done;
            }
            while (value >= 256) {
                if ((unsigned)value < first_free || (unsigned)value >= free_code || next >= capacity) goto done;
                stack[next++] = suffix[value];
                value = prefix[value];
            }
            first = value;
            stack[next++] = (unsigned char)first;
            while (next) {
                if (fputc(stack[--next], output) == EOF) goto done;
            }
            written = 1;
            if (previous != EOF && free_code < capacity) {
                prefix[free_code] = (uint16_t)previous;
                suffix[free_code++] = (unsigned char)first;
                if (free_code == (1u << width) && width < maximum_width) {
                    ++width;
                    codes.bits = codes.position = 0;
                }
            }
            previous = code;
        }
        ok = written && !ferror(input) && !ferror(output);
    }
done:
    free(prefix);
    free(suffix);
    free(stack);
    return ok;
}

int ionospp_expand_compressed_file(const char *input, const char *output, int compression)
{
    if (compression == IONOSPP_COMPRESSION_GZIP) return gzip_decompress_file(input, output);
    if (compression != IONOSPP_COMPRESSION_Z) return 0;
    FILE *source = fopen(input, "rb");
    if (!source) return 0;
    FILE *destination = fopen(output, "wb");
    if (!destination) {
        fclose(source);
        return 0;
    }
    int ok = expand_unix_compress(source, destination);
    if (fclose(destination) != 0) ok = 0;
    fclose(source);
    if (!ok) remove(output);
    return ok;
}

int ionospp_prepare_sbas_input(const char *input, char *prepared, size_t length)
{
    const int compression = ionospp_detect_compression(input);
    if (compression == IONOSPP_COMPRESSION_PLAIN) {
        if (ends_with_ignore_case(input, ".z") || ends_with_ignore_case(input, ".gz")) return -1;
        return copy_path(prepared, length, input) ? 0 : -1;
    }
    if (compression == IONOSPP_COMPRESSION_UNREADABLE) return -1;
    size_t uncompressed_length = strlen(input);
    if (ends_with_ignore_case(input, ".gz")) uncompressed_length -= 3;
    else if (ends_with_ignore_case(input, ".z")) uncompressed_length -= 2;
    const char *extension = ".rinexb";
    if (uncompressed_length >= 4) {
        const char *suffix = input + uncompressed_length - 4;
        if (!strncasecmp(suffix, ".ems", 4)) extension = ".ems";
        else if (!strncasecmp(suffix, ".sbs", 4)) extension = ".sbs";
    }
    if (!make_temp_path(input, extension, prepared, length) ||
        !ionospp_expand_compressed_file(input, prepared, compression)) return -1;
    return 1;
}

int ionospp_prepare_rinex_input(
    const char *input_path,
    char *prepared_path,
    size_t prepared_path_len,
    char cleanup_paths[][IONOSPP_RINEX_PREPROCESS_MAX_PATH],
    int *cleanup_count)
{
    char current[IONOSPP_RINEX_PREPROCESS_MAX_PATH];
    char tmp[IONOSPP_RINEX_PREPROCESS_MAX_PATH];

    if (!input_path || !prepared_path || !cleanup_count) return 0;
    *cleanup_count = 0;
    if (!copy_path(current, sizeof(current), input_path)) return 0;

    const int compression = ionospp_detect_compression(current);
    if (compression == IONOSPP_COMPRESSION_Z || compression == IONOSPP_COMPRESSION_GZIP ||
        ends_with_ignore_case(current, ".gz")) {
        if (!make_temp_path(current, ".ungz", tmp, sizeof(tmp))) return 0;
        if (!ionospp_expand_compressed_file(current, tmp,
                compression == IONOSPP_COMPRESSION_Z ? compression : IONOSPP_COMPRESSION_GZIP)) return 0;
        if (!add_cleanup_path(cleanup_paths, cleanup_count, tmp)) {
            remove(tmp);
            return 0;
        }
        if (!copy_path(current, sizeof(current), tmp)) return 0;
    }

    if (is_crinex_file(current) || ends_with_ignore_case(current, ".crx")) {
        if (!make_temp_path(current, ".rnx", tmp, sizeof(tmp))) return 0;
        if (!ionospp_crx2rnx_file(current, tmp, 0)) {
            remove(tmp);
            return 0;
        }
        if (!add_cleanup_path(cleanup_paths, cleanup_count, tmp)) {
            remove(tmp);
            return 0;
        }
        if (!copy_path(current, sizeof(current), tmp)) return 0;
    }

    return copy_path(prepared_path, prepared_path_len, current);
}

void ionospp_cleanup_prepared_rinex(
    char cleanup_paths[][IONOSPP_RINEX_PREPROCESS_MAX_PATH],
    int cleanup_count)
{
    int i;
    if (!cleanup_paths || cleanup_count <= 0) return;
    for (i = cleanup_count - 1; i >= 0; i--) {
        if (cleanup_paths[i][0]) remove(cleanup_paths[i]);
    }
}
