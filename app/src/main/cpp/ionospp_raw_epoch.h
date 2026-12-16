#ifndef IONOSPP_RAW_EPOCH_H
#define IONOSPP_RAW_EPOCH_H

#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

namespace ionospp {
int android_code_attribute(std::u16string_view code_type);
// Returns RINEX observation code and support level for the capture log.
int recorded_signal_code(int system, double hz, int attribute, int device, int &level);
struct EpochMeasurement;
void align_epoch_measurement(EpochMeasurement &row, double common_offset_ns);

// Version 1. Little-endian fixed-width records shared by Android and the CLI.
constexpr int raw_epoch_version = 1;
constexpr int max_epoch_measurements = 4096;

struct RawClock {
    int32_t version, count, leap_seconds, device;
    int64_t time_ns, full_bias_ns;
    double bias_ns, reference_hz;
    int32_t reference_system, reference_attribute;
};

enum RawField {
    transmitter_present = 1, transmitter_sigma_present = 2, rate_present = 4,
    full_isb_present = 8, full_sigma_present = 16,
    satellite_isb_present = 32, satellite_sigma_present = 64
};
enum RawDevice { generic_device, mi8, k60_ultra };

struct RawMeasurement {
    int32_t system, svid, state, adr_state, attribute, fields;
    int64_t transmitter_ns, transmitter_sigma_ns;
    double offset_ns, carrier_hz, adr_m, rate_mps, rate_sigma_mps, cn0_dbhz;
    double full_ns, full_sigma_ns, satellite_ns, satellite_sigma_ns;
};

struct EpochHeader {
    int32_t count, b1i_fallback, b2a_fallback, unsupported_bds, reference_code, reserved;
    double common_offset_ns;
};

struct EpochMeasurement {
    int32_t system, svid, slot, code, pr_sigma_state, present, alignment, isb_valid;
    float cn0_dbhz, pr_sigma_m, doppler_hz, rate_sigma_mps, alignment_sigma_m, reserved;
    double pr_m, phase_cycles, carrier_hz, offset_ns, rate_mps;
    double full_s, full_sigma_s, satellite_s, satellite_sigma_s, isb_s, isb_sigma_s;
};

static_assert(sizeof(RawClock) == 56 && sizeof(RawMeasurement) == 120);
static_assert(sizeof(EpochHeader) == 32 && sizeof(EpochMeasurement) == 144);

// Returns false for an unsupported record version or count. A valid input
// without usable observations returns a zero count.
bool normalize_raw_epoch(const RawClock &clock, const RawMeasurement *input,
                         EpochHeader &epoch, EpochMeasurement *output);
struct RealtimeSignalSelection {
    std::vector<int32_t> indices;
    int32_t unique_input = 0, unique_selected = 0;
    int32_t bad_range = 0, low_cn0 = 0, duplicates = 0, quarantined = 0;
    int32_t by_system[7]{};
};

// Quarantine keys encode the Android constellation and SVID in the upper
// and lower 32 bits, respectively. Sort by constellation, SVID, slot and code.
RealtimeSignalSelection select_realtime_signal_indices(const EpochMeasurement *rows, int count,
    double cn0_mask, const uint64_t *quarantine = nullptr, size_t quarantine_count = 0);
void select_realtime_signals(EpochHeader &epoch, EpochMeasurement *rows, double cn0_mask);

}
#endif
