#ifndef IONOSPP_ROTI_QC_H
#define IONOSPP_ROTI_QC_H
/* Portable numerical kernel, separate from the production RINEX/solver state. */
enum { ROTI_QC_ORI_MW_GF = 2, ROTI_QC_MW_GF = 3,
       ROTI_QC_ADAPTIVE_GF_DI = 4, ROTI_QC_ADAPTIVE_GF_ROTI = 5 };

static inline int ionospp_roti_qc_supported(int profile)
{
    return profile >= ROTI_QC_ORI_MW_GF && profile <= ROTI_QC_ADAPTIVE_GF_ROTI;
}
typedef struct {
    double t, l1, l2, p1, p2, mw, li, q, residual, j1, j2;
    int lli, invalid, candidate, arc, repaired;
    double d1, d2, elevation_deg, gf_clean, gf_threshold, mw_threshold, threshold_index;
    int break_before, detect_reason, gf_enabled;
} roti_qc_point_t;
#ifdef __cplusplus
extern "C" {
#endif
int roti_qc_detect_and_repair(roti_qc_point_t *p, int n, int profile,
                            const volatile int *cancel);
int roti_qc_process(roti_qc_point_t *p, int n, int profile,
                    const volatile int *cancel);
#ifdef __cplusplus
}
#endif
#endif
