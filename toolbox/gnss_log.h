#ifndef IONOSPP_TOOLBOX_GNSS_LOG_H
#define IONOSPP_TOOLBOX_GNSS_LOG_H

#include <fstream>
#include <unordered_map>

#include "ionospp_rinex_writer.h"
#include "text_input.h"

namespace {
constexpr int64_t gps_week_ns = INT64_C(604800000000000);

struct CaptureLog {
    std::unordered_map<std::string, size_t> columns;
    ionospp::RawClock clock{};
    std::vector<ionospp::RawMeasurement> measurements;
    int segment = 0;
    int device = 0;
    int broadcast_leap = -1;
    int64_t epoch_utc_ms = 0, elapsed_ns = 0;
    int64_t anchor_ns = 0;
    bool anchor_is_monotonic = false;
    gtime_t anchor{};
    std::string profile;
    size_t epochs = 0, emitted_nav = 0, nav_records = 0;
    ionospp::GpsLnavDecoder gps, qzss{true};

    void header(std::string_view line)
    {
        auto fields = comma_fields(line);
        columns.clear();
        for (size_t i = 1; i < fields.size(); ++i)
            columns.emplace(trim(fields[i]), i);
        for (const char *name : {"TimeNanos", "FullBiasNanos", "Svid", "State",
                                 "ReceivedSvTimeNanos", "ConstellationType"})
            if (!columns.count(name)) throw std::runtime_error(std::string("missing Raw column ") + name);
    }

    void raw(std::string_view line)
    {
        if (columns.empty()) throw std::runtime_error("Raw record before the # Raw header");
        const auto row = comma_fields(line);
        const auto field = [&](const char *name) -> std::string_view {
            const auto it = columns.find(name);
            return it != columns.end() && it->second < row.size() ? trim(row[it->second]) : std::string_view{};
        };
        const auto integer = [&](const char *name) { return input_integer<int>(field(name)); };
        const auto real = [&](const char *name) { return input_real(field(name)); };
        const auto attribute = [&](const char *name) {
            const auto text = field(name);
            return ionospp::android_code_attribute(std::u16string(text.begin(), text.end()));
        };
        if (field("TimeNanos").empty() || field("FullBiasNanos").empty()) return;
        const auto time = input_integer<int64_t>(field("TimeNanos"));
        const auto full_bias = input_integer<int64_t>(field("FullBiasNanos"));
        const int discontinuity = integer("HardwareClockDiscontinuityCount");
        const auto utc = input_integer<int64_t>(field("utcTimeMillis"));
        if (clock.time_ns != time || clock.full_bias_ns != full_bias || segment != discontinuity ||
            (utc && epoch_utc_ms && epoch_utc_ms != utc)) flush();
        if (measurements.empty()) {
            int64_t gps_ns;
            if (__builtin_sub_overflow(time, full_bias, &gps_ns) || gps_ns < 0 ||
                gps_ns / gps_week_ns >= 65536) return;
            const int week = static_cast<int>(gps_ns / gps_week_ns);
            const auto tow = (gps_ns % gps_week_ns) * 1e-9;
            gps.set_clock(week, tow);
            qzss.set_clock(week, tow);
            const auto bias = input_real(field("BiasNanos"), 0);
            anchor = timeadd(gpst2time(week, 0), tow - bias * 1e-9);
            anchor_ns = elapsed_ns ? elapsed_ns :
                input_integer<int64_t>(field("ChipsetElapsedRealtimeNanos"));
            anchor_is_monotonic = anchor_ns > 0;
            if (anchor_ns <= 0 && utc > 0 && utc <= INT64_MAX/1000000)
                anchor_ns = utc*1000000;
            int leap = input_integer<int>(field("LeapSecond"), -1);
            if (leap < 0 || leap > 100) leap = broadcast_leap;
            if (leap < 0 || leap > 100)
                leap = static_cast<int>(std::lround(timediff(anchor, gpst2utc(anchor))));
            clock = {ionospp::raw_epoch_version, 0, leap, device, time, full_bias, bias,
                real("IsbReferenceCarrierFrequencyHz"), integer("IsbReferenceConstellationType"),
                attribute("IsbReferenceCodeType")};
            segment = discontinuity;
            epoch_utc_ms = utc;
        }
        if (measurements.size() >= ionospp::max_epoch_measurements)
            throw std::runtime_error("too many measurements in one Raw epoch");
        const char *names[] = {"ReceivedSvTimeNanos", "ReceivedSvTimeUncertaintyNanos",
            "PseudorangeRateMetersPerSecond", "FullInterSignalBiasNanos",
            "FullInterSignalBiasUncertaintyNanos", "SatelliteInterSignalBiasNanos",
            "SatelliteInterSignalBiasUncertaintyNanos"};
        int mask = 0;
        for (size_t i = 0; i < std::size(names); ++i)
            if (!field(names[i]).empty()) mask |= 1 << i;
        measurements.push_back({integer("ConstellationType"), integer("Svid"), integer("State"),
            integer("AccumulatedDeltaRangeState"), attribute("CodeType"), mask,
            input_integer<int64_t>(field(names[0])), input_integer<int64_t>(field(names[1])),
            input_real(field("TimeOffsetNanos"), 0), static_cast<float>(real("CarrierFrequencyHz")),
            real("AccumulatedDeltaRangeMeters"), real(names[2]),
            real("PseudorangeRateUncertaintyMetersPerSecond"), real("Cn0DbHz"),
            real(names[3]), real(names[4]), real(names[5]), real(names[6])});
    }

    void flush()
    {
        if (measurements.empty()) return;
        clock.count = static_cast<int>(measurements.size());
        ionospp::EpochHeader epoch{};
        std::vector<ionospp::EpochMeasurement> rows(measurements.size());
        if (!ionospp::normalize_raw_epoch(clock, measurements.data(), epoch, rows.data()))
            throw std::runtime_error("invalid raw measurement epoch");
        if (anchor.time && anchor_ns > 0) {
            std::vector<int> svids;
            std::vector<double> frequencies;
            for (const auto &measurement : measurements) {
                if (measurement.system != 3 || !std::isfinite(measurement.carrier_hz)) continue;
                svids.push_back(measurement.svid);
                frequencies.push_back(measurement.carrier_hz);
            }
            int week;
            const auto tow = time2gpst(anchor,&week);
            ionospp_glo_l1ca_update_context(week,tow,svids.data(),frequencies.data(),svids.size(),anchor_ns);
        }
        if (epoch.count) {
            std::vector<int> systems(epoch.count), ids(epoch.count), bands(epoch.count), codes(epoch.count);
            std::vector<double> ranges(epoch.count), phases(epoch.count);
            std::vector<float> doppler(epoch.count), cn0(epoch.count);
            std::vector<ionospp_raw_bias_t> biases(epoch.count);
            for (int i = 0; i < epoch.count; ++i) {
                const auto &row = rows[i];
                systems[i] = row.system; ids[i] = row.svid; bands[i] = row.slot; codes[i] = row.code;
                ranges[i] = row.pr_m; phases[i] = row.phase_cycles; doppler[i] = row.doppler_hz;
                cn0[i] = row.cn0_dbhz;
                auto &bias = biases[i];
                bias.metadata = 1;
                bias.ref_sys = ionospp_android_const_to_sys(clock.reference_system);
                bias.ref_code = epoch.reference_code;
                bias.ref_hz = clock.reference_hz;
                bias.segment = segment;
                bias.profile = ionospp_bias_profile(profile.c_str());
                bias.signal_hz = row.carrier_hz;
                bias.present = row.present;
                bias.full = row.full_s; bias.full_sigma = row.full_sigma_s;
                bias.satellite = row.satellite_s; bias.satellite_sigma = row.satellite_sigma_s;
                bias.pstd = row.pr_sigma_m; bias.pstd_state = row.pr_sigma_state;
                bias.alignment_std = row.alignment_sigma_m; bias.alignment_flags = row.alignment;
                bias.raw_time_offset_ns = row.offset_ns; bias.raw_rate_mps = row.rate_mps;
            }
            epochs += ionospp_android_obs_from_signals(clock.time_ns, clock.full_bias_ns,
                clock.bias_ns - epoch.common_offset_ns, systems.data(), ids.data(), bands.data(),
                codes.data(), ranges.data(), phases.data(), doppler.data(), cn0.data(), biases.data(),
                epoch.count, epoch.count, segment);
        }
        measurements.clear();
    }

    void navigation(const PhoneNav &frame, int64_t utc_ms, int64_t received_ns)
    {
        ++nav_records;
        const auto &[type, id, status, mid, sid, len, ns, sequence, data] = frame;
        gtime_t reception{};
        if (received_ns > 0 && anchor_is_monotonic &&
            std::abs(static_cast<long double>(received_ns) - anchor_ns) <= 10000000000.0L) {
            reception = timeadd(anchor, (received_ns - anchor_ns) * 1e-9);
        } else if (utc_ms > 315964800000LL) {
            reception = utc2gpst(gtime_t{static_cast<time_t>(utc_ms / 1000), (utc_ms % 1000)*0.001});
        }
        if (reception.time) timeset(gpst2utc(reception));
        const auto time_tag = received_ns > 0 ? received_ns :
            utc_ms > 0 && utc_ms <= INT64_MAX / 1000000 ? utc_ms * 1000000 : 0;
        const bool is_qzss = type == 1025;
        if (type == 257 || is_qzss) {
            auto &decoder = is_qzss ? qzss : gps;
            if (reception.time) {
                int week;
                const double tow = time2gpst(reception, &week);
                decoder.set_clock(week, tow);
            }
            auto publish_eph = [&](const ionospp::LnavEphemeris &e) {
                const auto &p = e.fields;
                if (is_qzss) {
                    eph_t eph{};
                    return ionospp_qzss_lnav_ephemeris(e.prn,e.week,e.iode,e.iodc,e.ura,e.health,
                        e.code,e.flag,p.data(),&eph) && ionospp_android_nav_add_qzs_eph(&eph);
                }
                return feed_gps_l1ca_ephemeris(e.prn,e.week,e.iode,e.iodc,e.ura,e.health,e.code,e.flag,
                    p[0],p[1],p[2],p[3],p[4],p[5],p[6],p[7],p[8],p[9],p[10],p[11],
                    p[12],p[13],p[14],p[15],p[16],p[17],p[18],p[19],p[20],p[21],p[22]) != 0;
            };
            auto publish_ion = [&](int prn, int week, double tow, const std::array<double, 8> &p) {
                return ionospp_ion_publish(is_qzss ? SYS_QZS : SYS_GPS, ION_RECORD_KLOB,
                    is_qzss ? ION_REGION_WIDE : 0, "LNAV", prn,gpst2time(week,tow),p.data(),8) != 0;
            };
            std::array<int, 4> leap{-1, 0, 0, 0};
            decoder.feed(id, status, data, len, publish_eph, publish_ion, sid, &leap);
            if (!is_qzss && leap[0] >= 0 && leap[0] <= 100) broadcast_leap = leap[0];
        } else if (type == 258 || type == 259) ionospp_gps_cnav_feed(id,type,status,data,len,time_tag);
        else if (type == 260) ionospp_gps_cnav2_feed(id,sid,data,len,time_tag);
        else if (type == 1537) ionospp_gal_inav_feed(id,status,mid,sid,data,len,time_tag);
        else if (type == 1538) ionospp_gal_fnav_feed(id,status,mid,sid,data,len,time_tag);
        else if (type == 769 && reception.time) {
            int week;
            const auto tow = time2gpst(reception, &week);
            ionospp_glo_l1ca_update_context(week,tow,nullptr,nullptr,0,time_tag);
            ionospp_glo_l1ca_feed(id,status,mid,sid,data,len,time_tag);
        } else if (type == 1281 || type == 1282)
            ionospp_bds_d1d2_feed_with_profile(id,type,status,mid,sid,data,len,time_tag,device == ionospp::k60_ultra);
        else if (type == 1283 || type == 1284)
            ionospp_bds_cnav_feed(id,type,status,mid,sid,data,len,time_tag);
        else if ((type == 1793 || type == 1794) && reception.time)
            ionospp::feed_navic_l5(id,status,sid,data,len,time_tag,reception);
    }
};

static PhoneNav log_nav_fields(std::string_view line)
{
    const auto fields = comma_fields(line);
    PhoneNav frame{};
    if (fields.size() < 7 || fields.size() - 6 > sizeof(frame.data))
        throw std::runtime_error("invalid Nav field count");
    frame.id = input_integer<int>(fields[1]);
    frame.type = input_integer<int>(fields[2]);
    frame.status = input_integer<int>(fields[3]);
    frame.mid = input_integer<int>(fields[4]);
    frame.sid = input_integer<int>(fields[5]);
    for (size_t i = 6; i < fields.size(); ++i) {
        if (trim(fields[i]).empty()) throw std::runtime_error("empty Nav byte");
        const auto byte = input_integer<int>(fields[i]);
        if (byte < -128 || byte > 255) throw std::runtime_error("Nav byte out of range");
        frame.data[frame.length++] = static_cast<unsigned char>(byte);
    }
    return frame;
}

static bool seal_log_metadata(const std::string &obs, const std::string &meta)
{
    namespace fs = std::filesystem;
    std::error_code error;
    const auto length = fs::file_size(meta,error);
    std::string obs_hash, meta_hash;
    if (error || !ionospp::sha256_file(obs,obs_hash) || !ionospp::sha256_file(meta,meta_hash))
        return false;
    std::ofstream output(meta, std::ios::binary | std::ios::app);
    output << "#SHA256 " << length << ' ' << obs_hash << ' ' << meta_hash << '\n';
    output.close();
    return output.good();
}

static int log_to_rinex(const char *input_path, const char *output_path)
{
    namespace fs = std::filesystem;
    std::ifstream input(input_path);
    if (!input) { perror(input_path); return 3; }
    std::error_code error;
    if (!fs::create_directory(output_path,error)) {
        log_message("A new output directory is required: %s", output_path);
        return 3;
    }
    const fs::path directory(output_path), obs = directory / "capture.obs.rnx",
        nav = directory / "capture.nav.rnx";
    const std::string metadata = obs.string() + ".if12meta";
    CaptureLog capture;
    std::optional<PhoneNav> pending;
    std::string line;
    size_t number = 0;
    const auto flush_nav = [&](int64_t utc, int64_t elapsed) {
        if (!pending) return;
        capture.navigation(*pending, utc, elapsed);
        pending.reset();
    };
    int status = 4;
    try {
        if (!ionospp_android_obs_start(obs.c_str()) || !ionospp_android_rinex_start(nav.c_str()))
            throw std::runtime_error("cannot open RINEX outputs");
        while (std::getline(input,line)) {
            ++number;
            const auto text = trim(line);
            const auto starts = [&](std::string_view prefix) { return text.substr(0,prefix.size()) == prefix; };
            if (starts("NavMeta,") && pending) {
                const auto fields = comma_fields(text);
                if (fields.size() < 4) throw std::runtime_error("incomplete NavMeta");
                flush_nav(input_integer<int64_t>(fields[2]),input_integer<int64_t>(fields[3]));
                continue;
            }
            flush_nav(capture.epoch_utc_ms,capture.anchor_is_monotonic ? capture.anchor_ns : 0);
            if (starts("# Raw,")) capture.header(text.substr(2));
            else if (starts("# BiasDeviceProfile:"))
                capture.profile = trim(text.substr(std::string_view("# BiasDeviceProfile:").size()));
            else if (starts("# Version:")) {
                if (text.find("Manufacturer: Xiaomi") != text.npos ||
                    text.find("Manufacturer: Redmi") != text.npos) {
                    if (text.find("Model: MI 8") != text.npos) capture.device = ionospp::mi8;
                    if (text.find("Model: 23078RKD5C") != text.npos ||
                        text.find("Model: Redmi K60 Ultra") != text.npos)
                        capture.device = ionospp::k60_ultra;
                }
            } else if (starts("RawIngress,")) {
                capture.flush();
                const auto fields = comma_fields(text);
                if (fields.size() < 4) throw std::runtime_error("incomplete RawIngress");
                capture.elapsed_ns = input_integer<int64_t>(fields[3]);
            } else if (starts("Raw,")) capture.raw(text);
            else if (starts("Nav,")) pending = log_nav_fields(text);
        }
        flush_nav(capture.epoch_utc_ms,capture.anchor_is_monotonic ? capture.anchor_ns : 0);
        capture.flush();
        if (input.bad() || !capture.epochs) throw std::runtime_error("no usable observation epochs");
        char report[512];
        ionospp_rinex_logger_summary(report,sizeof(report));
        if (strstr(report,"obs_error=none,nav_error=none") == nullptr)
            throw std::runtime_error(report);
        ionospp_android_obs_stop();
        ionospp_android_rinex_stop();
        if (!seal_log_metadata(obs.string(),metadata)) throw std::runtime_error("cannot seal OBS metadata");
        std::ifstream written_nav(nav);
        while (std::getline(written_nav,line))
            if (line.compare(0,2,"> ") == 0) ++capture.emitted_nav;
        if (written_nav.bad()) throw std::runtime_error("cannot verify NAV output");
        printf("OBS epochs=%zu, Nav records read=%zu, RINEX NAV records=%zu\n",
               capture.epochs,capture.nav_records,capture.emitted_nav);
        if (!capture.emitted_nav)
            fprintf(stderr,"NAV has a header only: the log did not yield complete navigation records. Supply external NAV for SPP.\n");
        status = 0;
    } catch (const std::exception &failure) {
        log_message("%s:%zu: %s",input_path,number,failure.what());
    }
    ionospp_android_obs_stop();
    ionospp_android_rinex_stop();
    if (status) {
        fs::remove(obs,error);
        fs::remove(nav,error);
        fs::remove(metadata,error);
        fs::remove(directory,error);
    }
    return status;
}
}
#endif
