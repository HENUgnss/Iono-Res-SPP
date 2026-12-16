#ifndef IONOSPP_MODERN_NAV_H
#define IONOSPP_MODERN_NAV_H
#include "ionospp_gnss.h"

#ifdef __cplusplus
extern "C" {
#endif
/* d[] contains RINEX numeric columns, including blank-column presence in valid[]. */
int ionospp_modern_rinex_eph(int sat,const char *family,gtime_t toc,
        const double *d,const unsigned char *valid,int count,eph_t *eph);
int ionospp_gps_signal_delay(const eph_t *eph,unsigned char code,double *seconds);
int ionospp_gps_signal_unhealthy(const eph_t *eph,unsigned char code);
int ionospp_gps_signal_unhealthy_in_pool(const eph_t *eph,const nav_t *nav,gtime_t time,unsigned char code);
int ionospp_bds_bias_ephemeris(const eph_t *eph,const nav_t *nav,eph_t *merged);
int ionospp_gal_signal_unhealthy(const eph_t *eph,const nav_t *nav,gtime_t time,unsigned char code);
int ionospp_bds_signal_unhealthy(const eph_t *eph,const nav_t *nav,gtime_t time,unsigned char code);
/* -1 unknown, 0 known healthy, 1 explicitly unusable. */
int ionospp_gal_signal_health(const eph_t*,const nav_t*,gtime_t,unsigned char);
int ionospp_bds_signal_health(const eph_t*,const nav_t*,gtime_t,unsigned char);
int ionospp_gps_signal_health(const eph_t*,const nav_t*,gtime_t,unsigned char);
/* Explicit post-FEC, MSB-first logical SF2; not a universal HAL layout. */
int ionospp_gps_cnav2_feed(int svid,int subframe,const unsigned char *data,
        int length,long long elapsed);
/* External receiver logical input only. No invented Android QZSS Type. */
int ionospp_qzss_modern_feed(int svid,int family,int subframe,const unsigned char *data,
        int length,long long elapsed);
int ionospp_gps_cnav_feed(int svid,int type,int status,const unsigned char *data,
        int length,long long elapsed);
#ifdef __cplusplus
}

#include <memory>

namespace ionospp {

/* The offline batch owns immutable broadcast ephemerides for the lifetime of
 * this index. A different navigation snapshot continues to use its own array. */
class ScopedSignalHealthIndex {
public:
    ScopedSignalHealthIndex() = default;
    ~ScopedSignalHealthIndex();
    ScopedSignalHealthIndex(const ScopedSignalHealthIndex &) = delete;
    ScopedSignalHealthIndex &operator=(const ScopedSignalHealthIndex &) = delete;

    void prepare(const nav_t *nav) noexcept;
    void clear() noexcept;

    struct Candidates {
        const eph_t *records;
        int count;
    };
    static Candidates candidates(const nav_t *nav, int sat) noexcept;

private:
    static thread_local const ScopedSignalHealthIndex *active_;
    const ScopedSignalHealthIndex *previous_ = nullptr;
    const nav_t *nav_ = nullptr;
    const eph_t *source_ = nullptr;
    int source_count_ = 0;
    int offsets_[MAXSAT + 2] = {};
    std::unique_ptr<eph_t[]> records_;
};

} // namespace ionospp
#endif
#endif
