#include <cerrno>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cctype>
#include <dirent.h>
#include <filesystem>
#include <fstream>
#include <list>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <strings.h>
#include <vector>

#include "ionospp_gps_lnav.h"
#include "ionospp_navic_l5.h"
#include "ionospp_qzss.h"
#include "ionospp_gnss.h"
#include "common.h"
#include "cnav.h"
#include "bds_b1i.h"
#include "ionospp_ion_records.h"
#include "ionospp_observation_metadata.h"
#include "ionospp_sha256.h"
#include "ionospp_receiver_bias.h"
#include "ionospp_observation.h"
#include "ionospp_iflc.h"
#include "ionospp_roti.h"
#include "ionospp_spp_integrity.h"
#include "ionospp_spp_outcome.h"
#include "ionospp_rinex_preprocess.h"
#include "ionospp_android_nav.h"
#include "ionospp_bdgim_pool.h"
#include "ionospp_bds_cnav.h"
#include "ionospp_bds_d1d2.h"
#include "ionospp_gal_fnav.h"
#include "ionospp_gal_inav.h"
#include "ionospp_gim_cache.h"
#include "ionospp_glo_l1ca.h"
#include "ionospp_modern_nav.h"
#include "ionospp_rtcm_nav.h"
#include "ionospp_raw_epoch.h"
#include "ionospp_sbas_pool.h"

static void log_message(const char *format, ...)
{
    va_list arguments;
    va_start(arguments, format);
    vfprintf(stderr, format, arguments);
    va_end(arguments);
    fputc('\n', stderr);
}

#define LOGI(...) log_message(__VA_ARGS__)
#define LOGE(...) log_message(__VA_ARGS__)

int showmsg(char *format, ...)
{
    va_list arguments;
    va_start(arguments, format);
    vfprintf(stderr, format, arguments);
    va_end(arguments);
    return 0;
}
void settspan(gtime_t, gtime_t) {}
void settime(gtime_t) {}

static int spp_debug_dump_enabled() { return 0; }
static void spp_debug_append_line(const char *) {}

#include "ionospp_post_state.h"
#include "ionospp_post_support.h"
#include "ionospp_post_batch.h"
#include "ionospp_realtime_state.h"
#include "ionospp_realtime_solve.h"
#include "post_csv.h"
#include "ionospp_post_statistics.h"
#include "reference_input.h"
#include "post_statistics.h"
#include "post_plot.h"
#include "phone_replay.h"
#include "gnss_log.h"

struct Options {
    const char *obs = nullptr;
    const char *nav = nullptr;
    const char *cnav = "";
    const char *ionex = "";
    const char *dcb = "";
    int dcb_mode = -1;
    const char *sbas = "";
    const char *metadata = "";
    const char *output = nullptr;
    const char *summary = nullptr;
    const char *common_epochs = nullptr;
    const char *reference_path = nullptr;
    const char *reference_station = nullptr;
    const char *errors = nullptr;
    const char *plot = nullptr;
    const char *precise_config = nullptr;
    const char *roti_meteorology = nullptr;
    const char *roti_directory = nullptr;
    int roti_mode = ROTI_OFF;
    int roti_qc = ROTI_QC_ORI_MW_GF;
    int roti_weight = ROTI_WEIGHT_NONE;
    int model_mask = 0x1ff;
    int navsys = 0x7d;
    double elevation = 15.0;
    ionospp_if_policy_context_t if_policy{};
    ionospp::post::Reference reference{};
    bool has_reference = false;
    double reference_tolerance = 0.25;
    double reference_up = 0;
};

static void usage(FILE *stream)
{
    fputs("IonoRes-Spp Toolbox\n"
          "Usage: ionores-spp post --obs FILE --nav FILE --output CSV\n"
          "       [--cnav FILE] [--ionex FILE] [--dcb FILES] [--dcb-mode disabled|selected|auto] [--sbas FILE]\n"
          "       [--metadata FILE] [--model-mask MASK] [--navsys MASK] [--elevation DEG]\n"
          "       [--if12-pairs GPS,GLO,GAL,BDS,QZS] [--if12-policy unified|legacy]\n"
          "       [--if-covariance diagonal|upper-bound]\n"
          "       [--common-epochs CSV] [--summary CSV [--reference-xyz X,Y,Z]]\n"
          "       [--reference-file CSV_POS_OR_SINEX] [--reference-station CODE]\n"
          "       [--reference-tolerance SECONDS] [--reference-up METRES] [--errors CSV] [--plot SVG]\n"
          "       [--roti-mode monitor|augment] [--roti-weight 0|4|5|6] [--roti-qc 2..5]\n"
          "       [--roti-directory NEW_DIRECTORY] [--roti-config NATIVE_FILE] [--roti-meteorology CSV]\n"
          "Model bits 0-9: OFF, GPSK, IF12, IFLC-Auto, GIM, BDSK, BDGIM, NeQuick-G, NTCM-G, SBAS.\n"
          "Default model mask is 0x1ff (bits 0-8), system mask is 0x7d, elevation is 15 degrees.\n"
          "       ionores-spp replay INGRESS OUTPUT_CSV [LIMIT [REALTIME_MODEL_MASK]]\n"
          "       ionores-spp gps-lnav INGRESS OUTPUT_PRODUCTS\n"
          "       ionores-spp log-to-rinex GNSS_LOG NEW_OUTPUT_DIRECTORY\n"
          "       ionores-spp replay-rinex [same options as post]\n"
          "       ionores-spp raw-epochs INPUT_V1 OUTPUT_V1 [CN0_MASK]\n",
          stream);
}

static int raw_epochs(const char *input_path, const char *output_path, const char *mask)
{
    using namespace ionospp;
    const uint16_t endian = 1;
    if (*reinterpret_cast<const unsigned char *>(&endian) != 1) {
        fputs("raw-epochs requires a little-endian host\n", stderr);
        return 2;
    }
    double cn0_mask = 0;
    if (mask) {
        char *end;
        cn0_mask = strtod(mask, &end);
        if (end == mask || *end || !std::isfinite(cn0_mask) || cn0_mask < 0) return 2;
    }
    const auto close_file = [](FILE *file) { fclose(file); };
    using File = std::unique_ptr<FILE, decltype(close_file)>;
    File input(fopen(input_path, "rb"), close_file);
    if (!input) { perror(input_path); return 3; }
    File output(fopen(output_path, "wbx"), close_file);
    if (!output) { perror(output_path); return 3; }
    RawClock clock;
    size_t bytes, epochs = 0;
    std::vector<RawMeasurement> measurements;
    std::vector<EpochMeasurement> rows;
    while ((bytes = fread(&clock, 1, sizeof(clock), input.get())) != 0) {
        if (bytes != sizeof(clock) || clock.version != raw_epoch_version ||
            clock.count < 0 || clock.count > max_epoch_measurements) {
            fprintf(stderr, "Invalid raw-epoch header at epoch %zu\n", epochs + 1);
            return 4;
        }
        measurements.resize(clock.count);
        rows.resize(clock.count);
        EpochHeader result;
        if (fread(measurements.data(), sizeof(RawMeasurement), clock.count, input.get()) !=
                static_cast<size_t>(clock.count) ||
            !normalize_raw_epoch(clock, measurements.data(), result, rows.data())) {
            fprintf(stderr, "Invalid raw-epoch payload at epoch %zu\n", epochs + 1);
            return 4;
        }
        if (mask) select_realtime_signals(result, rows.data(), cn0_mask);
        if (fwrite(&result, sizeof(result), 1, output.get()) != 1 ||
            fwrite(rows.data(), sizeof(EpochMeasurement), result.count, output.get()) !=
                static_cast<size_t>(result.count)) return 5;
        ++epochs;
    }
    if (ferror(input.get()) || fclose(output.release()) != 0 || epochs == 0) return 5;
    printf("Normalized %zu raw epochs\n", epochs);
    return 0;
}

static bool parse_mask(const char *text, int allowed, int &value)
{
    char *end = nullptr;
    errno = 0;
    const long parsed = strtol(text, &end, 0);
    if (errno || end == text || *end || parsed <= 0 || parsed > allowed ||
        (parsed & ~allowed)) return false;
    value = static_cast<int>(parsed);
    return true;
}

static bool parse_if12_pairs(const char *text, int (&pairs)[5])
{
    std::istringstream input(text);
    for (size_t i = 0; i < 5; ++i) {
        if (!(input >> pairs[i])) return false;
        if (i < 4 && input.get() != ',') return false;
    }
    if (input.peek() != EOF) return false;
    const int invalid = ionospp_if12_invalid_pair(pairs);
    if (invalid < 0) return true;
    const char *systems[] = {"GPS", "GLONASS", "Galileo", "BeiDou", "QZSS"};
    log_message("Invalid IF12 pair ID for %s: %d", systems[invalid], pairs[invalid]);
    return false;
}

static bool parse_reference(const char *text, ionospp::post::Reference &reference)
{
    std::istringstream input(text);
    double xyz[3];
    for (size_t i = 0; i < 3; ++i) {
        if (!(input >> xyz[i]) || !std::isfinite(xyz[i])) return false;
        if (i < 2 && input.get() != ',') return false;
    }
    if (input.peek() != EOF) return false;
    const double distance = std::hypot(xyz[0], xyz[1], xyz[2]);
    if (!(distance > 0) || !std::isfinite(distance)) return false;
    double geodetic[3];
    ecef2pos(xyz, geodetic);
    reference = {xyz[0], xyz[1], xyz[2], geodetic[0] / ionospp::post::radians,
                 geodetic[1] / ionospp::post::radians};
    return true;
}

static bool parse_options(int argc, char **argv, Options &options)
{
    struct PathOption { const char *name; const char **value; };
    const PathOption paths[] = {
        {"--obs", &options.obs}, {"--nav", &options.nav},
        {"--cnav", &options.cnav}, {"--ionex", &options.ionex},
        {"--dcb", &options.dcb}, {"--sbas", &options.sbas},
        {"--metadata", &options.metadata}, {"--output", &options.output},
        {"--summary", &options.summary}, {"--common-epochs", &options.common_epochs},
        {"--reference-file", &options.reference_path}, {"--reference-station", &options.reference_station},
        {"--errors", &options.errors}, {"--plot", &options.plot},
        {"--roti-config", &options.precise_config}, {"--weng-config", &options.precise_config},
        {"--roti-directory", &options.roti_directory}, {"--roti-meteorology", &options.roti_meteorology}
    };
    for (int i = 2; i < argc; i += 2) {
        if (i + 1 == argc || !argv[i + 1][0]) return false;
        const char *name = argv[i];
        const char *value = argv[i + 1];
        bool is_path = false;
        for (const auto &path : paths) {
            if (strcmp(name, path.name)) continue;
            *path.value = value;
            is_path = true;
            break;
        }
        if (is_path) continue;
        if (!strcmp(name, "--model-mask")) {
            if (!parse_mask(value, (1 << BATCH_MODEL_COUNT) - 1, options.model_mask)) return false;
        } else if (!strcmp(name, "--navsys")) {
            if (!parse_mask(value, sanitize_batch_navsys_mask(0), options.navsys)) return false;
        } else if (!strcmp(name, "--if12-pairs")) {
            if (!parse_if12_pairs(value, options.if_policy.if12_pairs)) return false;
        } else if (!strcmp(name, "--if12-policy")) {
            if (strcmp(value, "unified") && strcmp(value, "legacy")) return false;
            options.if_policy.if12_legacy_compat = !strcmp(value, "legacy");
        } else if (!strcmp(name, "--if-covariance")) {
            if (strcmp(value, "diagonal") && strcmp(value, "upper-bound")) return false;
            options.if_policy.if_covariance_bound = !strcmp(value, "upper-bound");
        } else if (!strcmp(name, "--reference-xyz")) {
            if (!parse_reference(value, options.reference)) return false;
            options.has_reference = true;
        } else if (!strcmp(name, "--dcb-mode")) {
            if (!strcmp(value,"disabled")) options.dcb_mode = EXTERNAL_DCB_DISABLED;
            else if (!strcmp(value,"selected")) options.dcb_mode = EXTERNAL_DCB_SELECTED_ONLY;
            else if (!strcmp(value,"auto")) options.dcb_mode = EXTERNAL_DCB_AUTO;
            else return false;
        } else if (!strcmp(name, "--reference-tolerance") || !strcmp(name, "--reference-up")) {
            const double limit = input_real(value);
            if (!std::isfinite(limit) || (!strcmp(name,"--reference-tolerance") && (limit < 0 || limit > 60)))
                return false;
            if (!strcmp(name,"--reference-tolerance")) options.reference_tolerance = limit;
            else options.reference_up = limit;
        } else if (!strcmp(name, "--roti-mode")) {
            if (!strcmp(value,"monitor")) options.roti_mode = ROTI_MONITOR;
            else if (!strcmp(value,"augment")) options.roti_mode = ROTI_AUGMENT;
            else return false;
        } else if (!strcmp(name, "--roti-weight") || !strcmp(name, "--roti-qc")) {
            const int number = input_integer<int>(value);
            if (!strcmp(name,"--roti-weight")) {
                if (!ionospp_roti_weight_supported(number)) return false;
                options.roti_weight = number;
            } else {
                if (!ionospp_roti_qc_supported(number)) return false;
                options.roti_qc = number;
            }
        } else if (!strcmp(name, "--elevation")) {
            char *end = nullptr;
            errno = 0;
            const double degrees = strtod(value, &end);
            if (errno || end == value || *end || !std::isfinite(degrees) ||
                degrees < 0.0 || degrees > 90.0) return false;
            options.elevation = degrees;
        } else {
            return false;
        }
    }
    const bool reference = options.has_reference || options.reference_path;
    if (options.dcb_mode < 0)
        options.dcb_mode = options.dcb[0] ? EXTERNAL_DCB_SELECTED_ONLY : EXTERNAL_DCB_DISABLED;
    return options.obs && options.nav && options.output &&
           (options.dcb_mode != EXTERNAL_DCB_SELECTED_ONLY || options.dcb[0]) &&
           !(options.has_reference && options.reference_path) &&
           (!options.reference_station || options.reference_path) &&
           (!options.errors || reference) &&
           (!reference || options.summary || options.errors || options.plot);
}

struct BatchResults {
    SppResult **rows = nullptr;
    int epochs = 0;
    int models = 0;

    ~BatchResults() { free_result_rows(rows, models, epochs); }
};

// Keep each decompressed product in a private directory for this run.
struct CompressedProductInput {
    std::filesystem::path directory, expanded;
    ~CompressedProductInput() {
        std::error_code error;
        if (!expanded.empty()) std::filesystem::remove(expanded, error);
        if (!directory.empty()) std::filesystem::remove(directory, error);
    }

    const char *prepare(const char *path, const std::filesystem::path &filename) {
        if (!path[0]) return path;
        const int compression = ionospp_detect_compression(path);
        if (compression != IONOSPP_COMPRESSION_GZIP && compression != IONOSPP_COMPRESSION_Z)
            return path;
        std::error_code error;
        const auto temp = std::filesystem::temp_directory_path(error);
        if (error) return nullptr;
        std::string pattern = (temp / "ionospp-XXXXXX").string();
        if (!mkdtemp(pattern.data())) return nullptr;
        directory = pattern;
        expanded = directory / filename;
        return ionospp_expand_compressed_file(path, expanded.c_str(), compression)
            ? expanded.c_str() : nullptr;
    }
};

static std::string prepare_dcb_inputs(std::string_view paths,
                                      std::list<CompressedProductInput> &inputs)
{
    std::string prepared;
    for (;;) {
        const auto separator = paths.find('|');
        const std::string path(trim(paths.substr(0, separator)));
        if (!path.empty()) {
            // Auto mode uses the first member's filename to infer the product month.
            const char *expanded = inputs.emplace_back().prepare(
                path.c_str(), std::filesystem::path(path).filename());
            if (!expanded) log_message("Failed to decompress legacy DCB: %s", path.c_str());
            else if (expanded != path.c_str())
                log_message("Decompressed legacy DCB: %s", path.c_str());
            prepared += expanded ? expanded : path.c_str();
        }
        if (separator == paths.npos) return prepared;
        prepared += '|';
        paths.remove_prefix(separator + 1);
    }
}

struct PostOutput {
    const char *path;
    FILE *stream = nullptr;
    bool created = false;
    bool committed = false;

    bool open() {
        if (!path) return true;
        stream = fopen(path, "wx");
        if (stream) created = true;
        else perror(path);
        return stream != nullptr;
    }

    bool finish() {
        if (!stream) return true;
        const bool write_failed = ferror(stream) != 0;
        const int close_status = fclose(stream);
        stream = nullptr;
        if (write_failed || close_status) log_message("Failed to write CSV: %s", path);
        return !write_failed && close_status == 0;
    }

    ~PostOutput() {
        if (stream) fclose(stream);
        if (created && !committed) remove(path);
    }
};

static int write_prepared_input_hash(void *, const char *obs, const char *directory)
{
    std::string digest;
    if (!ionospp::sha256_file(obs,digest)) return 0;
    std::ofstream receipt(std::filesystem::path(directory)/"roti_prepared_input.sha256");
    receipt << digest << '\n';
    receipt.close();
    return receipt.good();
}

static void post_argument_error(void *, const char *message)
{
    log_message("%s",message);
}

class RotiMeteorology {
    struct Sample {
        double tow, pressure, temperature, humidity;
    };
    std::vector<Sample> samples;

public:
    bool load(const char *path)
    {
        std::ifstream input(path);
        std::string line;
        if (!std::getline(input, line)) return false;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line != "tow,pressure_hpa,temperature_k,humidity") return false;
        while (std::getline(input, line)) {
            Sample s{};
            char extra;
            if (sscanf(line.c_str(), "%lf,%lf,%lf,%lf %c", &s.tow, &s.pressure,
                       &s.temperature, &s.humidity, &extra) != 4 ||
                !std::isfinite(s.tow) || s.tow < 0 || s.tow >= 604800 ||
                !std::isfinite(s.pressure) || s.pressure < 100 || s.pressure > 1100 ||
                !std::isfinite(s.temperature) || s.temperature < 200 || s.temperature > 330 ||
                !std::isfinite(s.humidity) || s.humidity < 0 || s.humidity > 1 ||
                (!samples.empty() && s.tow <= samples.back().tow)) return false;
            samples.push_back(s);
        }
        return input.eof() && samples.size() >= 2;
    }

    static int apply(void *context, gtime_t time, ionospp_roti_precise_config_t *config)
    {
        const auto &series = static_cast<const RotiMeteorology *>(context)->samples;
        int week, start_week;
        const double tow = time2gpst(time, &week);
        time2gpst(config->valid_from, &start_week);
        // Allow at most one minute of endpoint hold for observed daily records.
        if (week != start_week || tow < series.front().tow - 60 || tow > series.back().tow + 60)
            return 0;
        auto next = std::lower_bound(series.begin(), series.end(), tow,
            [](const Sample &s, double t) { return s.tow < t; });
        const Sample &a = next == series.begin() ? *next : *(next - 1);
        const Sample &b = next == series.end() ? a : *next;
        const double t = a.tow == b.tow ? 0 : (tow - a.tow) / (b.tow - a.tow);
        config->pressure_hpa = a.pressure + t * (b.pressure - a.pressure);
        config->temperature_k = a.temperature + t * (b.temperature - a.temperature);
        config->humidity = a.humidity + t * (b.humidity - a.humidity);
        return 1;
    }
};

static bool prepare_roti(Options &options)
{
    if (options.roti_mode == ROTI_OFF)
        return !options.precise_config && !options.roti_directory && !options.roti_meteorology &&
            options.roti_weight == ROTI_WEIGHT_NONE;
    if (!options.roti_directory || options.navsys != SYS_GPS || options.model_mask != (1 << 2) ||
        std::abs(options.elevation - 15) > 1e-9 ||
        (options.roti_mode == ROTI_AUGMENT && (!options.precise_config ||
         !ionospp_roti_is_weighting_profile(options.roti_weight))) ||
        (options.roti_meteorology && !options.precise_config) ||
        (options.precise_config && !ionospp_precise_roti_dcb_mode_supported(options.dcb_mode))) {
        log_message("ROTI requires --model-mask 0x4 --navsys 0x1 --elevation 15 and --roti-directory. "
                    "AUGMENT additionally requires --roti-config and weight 4, 5 or 6. "
                    "Precise configurations allow disabled or explicitly selected DCB, without automatic search. "
                    "A meteorology CSV requires --roti-config.");
        return false;
    }
    std::error_code error;
    if (!std::filesystem::create_directory(options.roti_directory,error)) {
        log_message("A new ROTI output directory is required: %s", options.roti_directory);
        return false;
    }
    return true;
}

int main(int argc, char **argv)
{
    if (argc == 2 && !strcmp(argv[1], "--version")) {
        puts("IonoRes-Spp Toolbox C++17 (GNU " __VERSION__ ")");
        return 0;
    }
    if ((argc == 4 || argc == 5) && !strcmp(argv[1], "raw-epochs"))
        return raw_epochs(argv[2], argv[3], argc == 5 ? argv[4] : nullptr);
    if (argc == 4 && !strcmp(argv[1], "gps-lnav"))
        return gps_lnav_products(argv[2], argv[3]);
    if (argc == 4 && !strcmp(argv[1], "log-to-rinex"))
        return log_to_rinex(argv[2],argv[3]);
    if ((argc == 2 || (argc == 3 && (!strcmp(argv[1], "post") || !strcmp(argv[1], "replay") ||
                                    !strcmp(argv[1], "gps-lnav") || !strcmp(argv[1], "raw-epochs") ||
                                    !strcmp(argv[1], "log-to-rinex") || !strcmp(argv[1], "replay-rinex")))) &&
        !strcmp(argv[argc - 1], "--help")) {
        usage(stdout);
        return 0;
    }
    if (argc >= 2 && !strcmp(argv[1], "replay")) {
        int limit = 0;
        int mask = 65535;
        if (argc >= 4 && argc <= 6 &&
            (argc < 5 || !strcmp(argv[4], "0") || parse_mask(argv[4], 0x7fffffff, limit)) &&
            (argc < 6 || parse_mask(argv[5], 65535, mask))) {
            return replay_phone(argv[2], argv[3], limit, mask);
        }
        usage(stderr);
        return 2;
    }
    Options options;
    ionospp_if12_default_pairs(options.if_policy.if12_pairs);
    const bool rinex_replay = argc >= 2 && !strcmp(argv[1],"replay-rinex");
    bool valid = false;
    try {
        valid = argc >= 2 && (rinex_replay || !strcmp(argv[1],"post")) && parse_options(argc,argv,options);
    } catch (const std::exception &error) {
        log_message("%s",error.what());
    }
    if (!valid) {
        usage(stderr);
        return 2;
    }
    std::string automatic_metadata;
    if (rinex_replay && !options.metadata[0]) {
        automatic_metadata = std::string(options.obs) + ".if12meta";
        std::error_code error;
        if (std::filesystem::is_regular_file(automatic_metadata,error))
            options.metadata = automatic_metadata.c_str();
    }
    if (strlen(options.metadata) >= sizeof(if_metadata_path)) {
        log_message("Observation metadata path is too long");
        return 2;
    }
    if (options.metadata[0]) {
        if (const char *error = ionospp::verify_observation_seal(options.obs, options.metadata)) {
            log_message("Observation metadata: %s", error);
            return 2;
        }
    }
    strcpy(if_metadata_path, options.metadata);
    if_policy_context = options.if_policy;
    ReferenceInput reference;
    reference.tolerance = options.reference_tolerance;
    try {
        if (options.reference_path) reference.load(options.reference_path,options.reference_station,options.reference_up);
        if (options.has_reference) {
            const auto &p = options.reference;
            reference.samples.push_back({0,0,options.reference_up == 0 ? p :
                ReferenceInput::from_xyz(p[0],p[1],p[2],options.reference_up)});
        }
    } catch (const std::exception &error) {
        log_message("Reference: %s",error.what());
        return 2;
    }
    CompressedProductInput ionex;
    const char *ionex_path = ionex.prepare(options.ionex, "product.ionex");
    if (!ionex_path) {
        log_message("Failed to prepare IONEX: %s", options.ionex);
        return 3;
    }
    std::list<CompressedProductInput> dcb_inputs;
    const std::string dcb_paths = options.dcb_mode == EXTERNAL_DCB_DISABLED ? "" :
        prepare_dcb_inputs(options.dcb, dcb_inputs);
    RotiMeteorology meteorology;
    if (options.roti_meteorology && !meteorology.load(options.roti_meteorology)) {
        log_message("Invalid ROTI meteorology CSV: %s", options.roti_meteorology);
        return 2;
    }
    init_global();
    ionospp_iflc_reset_selector_domain(IONOSPP_SPP_DOMAIN_POSTPROCESSED);
    if (!prepare_roti(options)) return 2;
    const ionospp_post_hooks_t hooks{&meteorology,nullptr,post_argument_error,write_prepared_input_hash,
        nullptr,options.roti_meteorology ? RotiMeteorology::apply : nullptr,false};
    BatchResults result;
    const int ok = ionospp_run_post_batch(&hooks, options.obs, options.nav,
        options.cnav, ionex_path, options.sbas, dcb_paths.c_str(),
        options.dcb_mode,
        options.elevation, options.model_mask, options.navsys, BATCH_OUTPUT_SPP,
        options.roti_mode, options.roti_qc, options.roti_weight, ROTI_MONITOR_DELTA_TEC_5S_300S,
        options.roti_directory, options.precise_config, &result.rows, &result.epochs,
        &result.models);
    init_global();
    if (!ok) return 3;
    PostOutput output{options.output}, summary{options.summary}, common{options.common_epochs};
    PostOutput errors{options.errors}, plot{options.plot};
    if (!output.open() || !summary.open() || !common.open() || !errors.open() || !plot.open()) return 4;
    write_post_csv(output.stream, result.rows, result.epochs, result.models);
    if (summary.stream || common.stream || errors.stream) {
        const auto mask = common_post_epochs(result.rows, result.epochs, result.models);
        if (common.stream) write_common_epochs(common.stream, result.rows, result.epochs, mask);
        if (summary.stream) write_post_statistics(summary.stream, result.rows, result.epochs,
            result.models, mask, reference);
        if (errors.stream) write_post_errors(errors.stream,result.rows,result.epochs,result.models,mask,reference);
    }
    if (plot.stream) write_post_plot(plot.stream,result.rows,result.epochs,result.models,reference);
    if (!output.finish() || !summary.finish() || !common.finish() || !errors.finish() || !plot.finish()) return 4;
    output.committed = summary.committed = common.committed = errors.committed = plot.committed = true;
    return 0;
}
