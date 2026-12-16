#include "ionospp_signal_bias.h"
#include "ionospp_modern_nav.h"
#include "ionospp_observation.h"
#include "ionospp_receiver_bias.h"
#include "ionospp_nav_quality.h"

#include <math.h>

static int gps_p_code(unsigned char code, int slot)
{
    if (slot == 0) {
        return code == CODE_L1P || code == CODE_L1W || code == CODE_L1Y ||
               code == CODE_L1M || code == CODE_L1N;
    }
    return code == CODE_L2P || code == CODE_L2W || code == CODE_L2Y ||
           code == CODE_L2M || code == CODE_L2N;
}

int ionospp_post_code_bias(const obsd_t *obs, const nav_t *nav,
                          ionospp_iflc_plan_t *plan, int slot,
                          const eph_t *eph, double *add, double *variance)
{
    unsigned char code=obs->code[slot];
    int band=ionospp_signal_band(plan->sys,code),index=code==CODE_L1C?1:code==CODE_L2C?2:0;
    *add=*variance=0.0;
    if(index && nav->cbias_valid[obs->sat-1][index]) {
        *add=nav->cbias[obs->sat-1][index];
        if(!isfinite(*add))return 0;
        plan->bias_sources|=IONOSPP_BIAS_SRC_DCB;
        return 1; /* A valid zero is a measured zero, not missing data. */
    }
    if(plan->sys==SYS_GPS||plan->sys==SYS_QZS) {
        double delay,gamma=(FREQ1/FREQ2)*(FREQ1/FREQ2);
        if(gps_p_code(code,band))return 1;
        if(eph && ionospp_gps_signal_delay(eph,code,&delay)) {
            /* Remove the reference P-code's TGD from the full civil signal
             * correction, leaving only its code-to-P conversion. */
            *add=CLIGHT*(delay+(band==1?gamma:1.0)*eph->tgd[0]);
            plan->bias_sources|=IONOSPP_BIAS_SRC_BROADCAST;
            return isfinite(*add);
        }
        if(eph && (eph->nav_family==IONOSPP_NAV_CNAV||eph->nav_family==IONOSPP_NAV_CNAV2))return 0;
        if(!index)return 0; /* Legacy TGD cannot supply a modern civil ISC. */
    } else if(plan->sys!=SYS_GLO && plan->sys!=SYS_GAL)return 0;
    if(index && plan->sys!=SYS_GAL) {
        /* RTKLIB post-processing uses zero conversion when civil DCB is
         * unavailable, with its fixed 0.3 m code-bias term supplied by the
         * caller. Keep missing-data provenance without an extra variance. */
        plan->used_missing_dcb_fallback=1;
        plan->bias_sources|=IONOSPP_BIAS_SRC_POST_DCB_FALLBACK;
    }
    return 1;
}

static int apply_android_isb(const obsd_t *obs, int slot, double *add,
                             double *variance, unsigned int *source)
{
    double seconds,v;unsigned src;
    if(!ionospp_composite_bias(obs,slot,&seconds,&v,&src))return 0;
    *add += -CLIGHT*seconds;*variance=CLIGHT*CLIGHT*v;*source|=src;
    return 1;
}

int ionospp_signal_bias_resolve(const obsd_t *obs, const nav_t *nav,
                                ionospp_iflc_plan_t *plan, int slot,
                                double *add, double *variance)
{
    const eph_t *eph = plan->eph_index >= 0 ? nav->eph + plan->eph_index : NULL;
    eph_t bds_bias;
    unsigned char code = obs->code[slot];
    int band=ionospp_signal_band(plan->sys,code);
    *add = 0.0;
    *variance = 0.0;

    /*
     * Android Full ISB is the composite correction for the reported signal
     * relative to GPS time. Returning here prevents double application of
     * TGD/ISC/DCB terms already represented by that composite value.
     */
    if (plan->allow_android_isb) {
        int ok=apply_android_isb(obs, slot, add, variance, &plan->bias_sources);
        if(plan->bias_sources&IONOSPP_BIAS_SRC_SIGMA_PRIOR)plan->quality_flags|=NAVQ_ENGINEERING|NAVQ_APPROXIMATE_BIAS;
        return ok;
    }

    if (plan->sys == SYS_GPS || plan->sys == SYS_QZS) {
        double delay;
        if (plan->post_code_bias) {
            const bool reference_pair = plan->pair == IONOSPP_IFPAIR_GPS_L1_L2 ||
                                        plan->pair == IONOSPP_IFPAIR_QZS_L1_L2;
            if (reference_pair || !plan->broadcast_clock)
                return ionospp_post_code_bias(obs,nav,plan,slot,eph,add,variance);
            /* L1/L5 also needs its broadcast-clock reference transfer.
             * Apply external C1->P1 first, then the L1 P-code TGD once.
             * L5 retains its signal-specific broadcast ISC below. */
            if (band == 0) {
                if (!eph || !(eph->bias_valid & GPS_BIAS_TGD) || !isfinite(eph->tgd[0]) ||
                    !ionospp_post_code_bias(obs,nav,plan,slot,eph,add,variance)) return 0;
                *add -= CLIGHT * eph->tgd[0];
                plan->bias_sources |= IONOSPP_BIAS_SRC_BROADCAST;
                return isfinite(*add);
            }
        }
        if (eph && ionospp_gps_signal_delay(eph,code,&delay)) {
            *add=CLIGHT*delay;plan->bias_sources|=IONOSPP_BIAS_SRC_BROADCAST;return 1;
        }
        if (eph && (eph->nav_family==IONOSPP_NAV_CNAV||eph->nav_family==IONOSPP_NAV_CNAV2))return 0;
        if (plan->pair == IONOSPP_IFPAIR_GPS_L1_L5 ||
            plan->pair == IONOSPP_IFPAIR_QZS_L1_L5) return 0;
        if (band == 0 && code == CODE_L1C) {
            if (!nav->cbias_valid[obs->sat - 1][1]) {
                if (!plan->if12_legacy_compat &&
                    !plan->allow_missing_gps_civil_dcb) return 0;
                if (!plan->if12_legacy_compat) {
                    plan->used_missing_dcb_fallback = 1;
                    plan->bias_sources |= IONOSPP_BIAS_SRC_POST_DCB_FALLBACK;
                }
                /* The post-only compatibility route follows RTKLIB's
                 * fixed code-bias variance; retain the realtime policy. */
                if (!plan->post_code_bias && !plan->allow_missing_gps_civil_dcb) {
                    plan->quality_flags|=NAVQ_ENGINEERING|NAVQ_APPROXIMATE_BIAS;
                    *variance=10000.;
                }
                return 1; /* RTKLIB-compatible zero correction. */
            }
            *add = nav->cbias[obs->sat - 1][1];
            plan->bias_sources |= IONOSPP_BIAS_SRC_DCB;
            return 1;
        }
        if (band == 1 && code == CODE_L2C) {
            if (!nav->cbias_valid[obs->sat - 1][2]) {
                if (!plan->if12_legacy_compat &&
                    !plan->allow_missing_gps_civil_dcb) return 0;
                if (!plan->if12_legacy_compat) {
                    plan->used_missing_dcb_fallback = 1;
                    plan->bias_sources |= IONOSPP_BIAS_SRC_POST_DCB_FALLBACK;
                }
                if (!plan->post_code_bias && !plan->allow_missing_gps_civil_dcb) {
                    plan->quality_flags|=NAVQ_ENGINEERING|NAVQ_APPROXIMATE_BIAS;
                    *variance=10000.;
                }
                return 1; /* RTKLIB-compatible zero correction. */
            }
            *add = nav->cbias[obs->sat - 1][2];
            plan->bias_sources |= IONOSPP_BIAS_SRC_DCB;
            return 1;
        }
        if (plan->if12_legacy_compat) return 1;
        return gps_p_code(code, band);
    }
    if (plan->sys == SYS_GAL) {
        if(plan->post_code_bias &&
           !ionospp_post_code_bias(obs,nav,plan,slot,eph,add,variance))return 0;
        *add += plan->clock_transfer_m;
        if (plan->clock_transfer_m != 0.0) plan->bias_sources |= IONOSPP_BIAS_SRC_BROADCAST;
        return 1;
    }
    if (plan->sys == SYS_GLO) {
        if(plan->post_code_bias)
            return ionospp_post_code_bias(obs,nav,plan,slot,NULL,add,variance);
        return 1; /* selected broadcast clock is referenced to this pair */
    }
    if (plan->sys == SYS_CMP && eph) {
        double bias = 0.0;
        ionospp_bds_bias_ephemeris(eph,nav,&bds_bias);eph=&bds_bias;
        /* Broadcast BeiDou clocks refer to B3I, including for fixed IF12.
         * Preserve the established precise-product path: its clock datum is
         * supplied by the product rather than the broadcast polynomial. */
        if (!plan->broadcast_clock && plan->if12_legacy_compat) return 1;
        if (plan->pair == IONOSPP_IFPAIR_BDS_B1C_B2A) {
            if (code == CODE_L1D) bias = eph->tgd[0] + eph->isc[0];
            else if (code == CODE_L1P || (code==CODE_L1X&&eph->isc[0]==0.0)) bias = eph->tgd[0];
            else if (code == CODE_L5D) bias = eph->tgd[1] + eph->isc[1];
            else if (code == CODE_L5P || (code==CODE_L5X&&eph->isc[1]==0.0)) bias = eph->tgd[1];
            else return 0;
        }
        else {
            if (code == CODE_L2I || code == CODE_L2Q || code == CODE_L2X ||
                code == CODE_L1I || code == CODE_L1Q) bias = eph->tgd[0];
            else if (code == CODE_L7I || code == CODE_L7Q ||
                     code == CODE_L7X) bias = eph->tgd[1];
            else if (code == CODE_L6I || code == CODE_L6Q ||
                     code == CODE_L6X) bias = 0.0;
            else return 0;
        }
        if (!isfinite(bias) || fabs(bias) > 1E-5) return 0;
        *add = -CLIGHT * bias;
        plan->bias_sources |= IONOSPP_BIAS_SRC_BROADCAST;
        return 1;
    }
    return 0;
}
