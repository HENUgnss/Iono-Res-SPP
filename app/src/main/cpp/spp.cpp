/*------------------------------------------------------------------------------
 * spp.c : standard point positioning
 *-----------------------------------------------------------------------------*/
#include "ionospp_gnss.h"
#include "ionospp_language.h"
#include "common.h"
#include "cnav.h"
#include "bds_b1i.h"
#include "ionospp_bdgim_pool.h"
#include "ionospp_iflc.h"
#include "ionospp_qzss.h"
#include "ionospp_ion_records.h"
#include "ionospp_nav_quality.h"
#include "ionospp_observation.h"
#include "ionospp_roti.h"
#include "ionospp_spp_integrity.h"
#include "ionospp_spp_variance.h"
#include <math.h>
#include <time.h>
/* constants -----------------------------------------------------------------*/

// Function pointer to standard library time() to avoid name conflict with parameter 'time'
static time_t (*std_time_func)(time_t *) = time;
#define SQR(x) ((x) * (x))
#ifndef MIN
#define MIN(x, y) ((x) <= (y) ? (x) : (y))
#endif
#ifndef MAX
#define MAX(x, y) ((x) >= (y) ? (x) : (y))
#endif

#define NX_SPP (4 + 4) /* position, reference clock, GLO/GAL/BDS/QZSS receiver offsets */
#define NX_DOP 4       /* receiver velocity xyz + receiver clock drift (m/s) */

#define ESTPOS_FAILED 0
#define ESTPOS_OK 1
#define ESTPOS_RETRY_SINGLE_SYSTEM 2
#define ESTPOS_RETRY_ROBUST 3

#define MAXITR 10     /* max number of iteration for point pos */
static IONOSPP_THREAD_LOCAL ionospp_spp_context_t *g_equation_context;
/* WGS84 semi-major axis (m), used as a rough surface ECEF initial value when no prior is available. */
#ifndef WGS84_A
#define WGS84_A 6378137.0
#endif
#define ERR_ION 5.0   /* ionospheric delay std (m) */
#define ERR_TROP 3.0  /* tropspheric delay std (m) */
#define ERR_SAAS 0.3  /* saastamoinen model error std (m) */
#define ERR_BRDCI 0.5 /* broadcast iono model error factor */
#define ERR_CBIAS 0.3 /* code bias error std (m) */
#define REL_HUMI 0.7  /* relative humidity for saastamoinen model */
#define SPP_MAX_PSTD_M 100.0
#define SPP_ROBUST_MAX_ITER 5
/* Re-solve the full geometry after each exclusion; never publish a candidate
 * which still fails the global test. Two faults is a conservative mobile-GNSS
 * upper bound and matches the diagnostics' excluded-satellite capacity. */
#define SPP_ROBUST_MAX_EXCLUDE 2
#define SPP_ROBUST_K0 1.8
#define SPP_ROBUST_K1 4.0

#define PRANGE_FAIL_NONE 0
#define PRANGE_FAIL_GENERAL 1
#define PRANGE_FAIL_NO_IFLC_PAIR 2

static spp_diag_t g_spp_diag;

typedef struct
{
  int real_nv;
  int sys_count[5]; /* GPS, GLO, GAL, BDS, QZSS */
  int active_clocks;
  int effective_nx;
  int residual_dof;
  int max_sys_count;
  int dominant_group;
} spp_geometry_t;

static int spp_clock_group(int sys)
{
  if (sys == SYS_GLO) return 1;
  if (sys == SYS_GAL) return 2;
  if (sys == SYS_CMP) return 3;
  if (sys == SYS_QZS) return 4;
  return 0;
}

static int spp_strict_multi_clock_quality(const prcopt_t *opt)
{
  /* Every real-time SPP model must obey the same integrity contract. */
  return opt != NULL;
}

static void spp_diag_failure(spp_diag_t *diag, int stage, int code)
{
  if (!diag) return;
  diag->failure_stage = stage;
  diag->failure_code = code;
  diag->integrity_status = SPP_INTEGRITY_FAILED;
}

static void spp_geometry_reset(spp_geometry_t *geometry)
{
  if (geometry) {
    memset(geometry, 0, sizeof(*geometry));
    geometry->dominant_group = -1;
  }
}

static void spp_geometry_finalize(spp_geometry_t *geometry, int real_nv)
{
  int i;
  if (!geometry) return;
  geometry->real_nv = real_nv;
  geometry->active_clocks = 0;
  geometry->max_sys_count = 0;
  geometry->dominant_group = -1;
  for (i = 0; i < 5; i++) {
    if (geometry->sys_count[i] <= 0) continue;
    geometry->active_clocks++;
    if (geometry->sys_count[i] > geometry->max_sys_count) {
      geometry->max_sys_count = geometry->sys_count[i];
      geometry->dominant_group = i;
    }
  }
  geometry->effective_nx = 3 + geometry->active_clocks;
  geometry->residual_dof = geometry->real_nv - geometry->effective_nx;
}

static void spp_diag_set_geometry(spp_diag_t *diag,
                                  const spp_geometry_t *geometry)
{
  if (!diag || !geometry) return;
  diag->real_nv = geometry->real_nv;
  diag->active_clocks = geometry->active_clocks;
  diag->effective_nx = geometry->effective_nx;
  diag->residual_dof = geometry->residual_dof;
  diag->geometry_gps = geometry->sys_count[0];
  diag->geometry_glo = geometry->sys_count[1];
  diag->geometry_gal = geometry->sys_count[2];
  diag->geometry_bds = geometry->sys_count[3];
}
static int bds_code_is_c2(unsigned char code);
static int bds_code_is_c6(unsigned char code);
static int bds_code_is_c7(unsigned char code);
static int bds_code_is_b1c(unsigned char code);
static int bds_code_is_b2a(unsigned char code);

static void spp_diag_reset(gtime_t time, int ionoopt, int nobs)
{
  memset(&g_spp_diag, 0, sizeof(g_spp_diag));
  g_spp_diag.time = time;
  g_spp_diag.ionoopt = ionoopt;
  g_spp_diag.nobs = nobs;
  g_spp_diag.iter = -1;
  g_spp_diag.integrity_status = SPP_INTEGRITY_NOT_EVALUATED;
}

static void spp_diag_inc_sys(int sys, int *gps, int *glo, int *gal, int *bds, int *qzs)
{
  if (sys == SYS_GPS && gps) (*gps)++;
  else if (sys == SYS_GLO && glo) (*glo)++;
  else if (sys == SYS_GAL && gal) (*gal)++;
  else if (sys == SYS_CMP && bds) (*bds)++;
  else if (sys == SYS_QZS && qzs) (*qzs)++;
}

static void spp_diag_note_iflc_plan(const obsd_t *obs,
                                    const ionospp_iflc_plan_t *plan,
                                    spp_diag_t *diag)
{
  if (!obs || !plan || !diag) return;
  if (plan->sys == SYS_CMP) {
    int slot;
    diag->bds_obs++;
    if (obs->P[0] != 0.0) diag->bds_slot0_p++;
    if (obs->P[1] != 0.0) diag->bds_slot1_p++;
    if (obs->P[2] != 0.0) diag->bds_slot2_p++;
    for (slot = 0; slot < NFREQ; slot++) {
      if (obs->P[slot] == 0.0) continue;
      if (bds_code_is_c2(obs->code[slot])) diag->bds_code_c2++;
      if (bds_code_is_c6(obs->code[slot])) diag->bds_code_c6++;
      if (bds_code_is_c7(obs->code[slot])) diag->bds_code_c7++;
    }
    if (obs->P[1] != 0.0 && obs->P[3] != 0.0 &&
        bds_code_is_c2(obs->code[1]) && bds_code_is_c6(obs->code[3])) {
      diag->bds_pair_26++;
    }
    if (obs->P[1] != 0.0 && obs->P[4] != 0.0 &&
        bds_code_is_c2(obs->code[1]) && bds_code_is_c7(obs->code[4])) {
      diag->bds_pair_27++;
    }
  }
  if (plan->geometry_free_suspect) {
    diag->iflc_geometry_free_suspect++;
    if (isfinite(plan->geometry_free_delta) &&
        plan->geometry_free_delta > diag->iflc_geometry_free_max_delta) {
      diag->iflc_geometry_free_max_delta = plan->geometry_free_delta;
    }
  }
  if (!plan->valid) {
    switch (plan->reject) {
    case IONOSPP_IFLC_REJECT_NO_EPHEMERIS:
      diag->iflc_reject_no_eph++;
      if (plan->sys == SYS_QZS) diag->iflc_qzs_reject_no_eph++;
      break;
    case IONOSPP_IFLC_REJECT_CLOCK_REFERENCE:
      diag->iflc_reject_clock_ref++;
      if (plan->sys == SYS_QZS) diag->iflc_qzs_reject_clock_ref++;
      break;
    case IONOSPP_IFLC_REJECT_MISSING_BIAS:
      diag->iflc_reject_missing_bias++;
      if (plan->sys == SYS_QZS) diag->iflc_qzs_reject_missing_bias++;
      break;
    case IONOSPP_IFLC_REJECT_SIGNAL_HEALTH_UNKNOWN:
      diag->iflc_reject_health_unknown++;
      /* Aggregate health count retained for older consumers. */
      /* fall through */
    case IONOSPP_IFLC_REJECT_SIGNAL_HEALTH:
      diag->iflc_reject_signal_health++;
      if (plan->sys == SYS_QZS) diag->iflc_qzs_reject_signal_health++;
      break;
    case IONOSPP_IFLC_REJECT_INVALID_VARIANCE:
    case IONOSPP_IFLC_REJECT_NAV_ACCURACY:
    case IONOSPP_IFLC_REJECT_GEOMETRY_FREE:
      diag->iflc_reject_variance++;
      if (plan->sys == SYS_QZS) diag->iflc_qzs_reject_variance++;
      break;
    default:
      diag->iflc_reject_no_pair++;
      if (plan->sys == SYS_QZS) diag->iflc_qzs_reject_no_pair++;
      break;
    }
    return;
  }
  diag->iflc_plan_valid++;
  if (plan->used_missing_dcb_fallback) diag->iflc_post_dcb_fallback++;
  if (plan->sys == SYS_QZS) diag->iflc_qzs_plan_valid++;
  switch (plan->pair) {
  case IONOSPP_IFPAIR_GAL_E1_E5A:
    diag->iflc_gal_fnav++;
    break;
  case IONOSPP_IFPAIR_GAL_E1_E5B:
    diag->iflc_gal_inav++;
    break;
  case IONOSPP_IFPAIR_BDS_B1C_B2A:
    diag->iflc_bds_modern++;
    diag->iflc_bds_b1c_b2a++;
    break;
  case IONOSPP_IFPAIR_BDS_B1I_B2A:
    /* B2a-capable mixed pair; kept in the modern diagnostic bucket. */
    diag->iflc_bds_modern++;
    diag->iflc_bds_b1i_b2a++;
    break;
  case IONOSPP_IFPAIR_BDS_B1I_B3I:
    diag->iflc_bds_b1i_b3i++;
    diag->iflc_bds_legacy++;
    if (obs->P[0] != 0.0 && obs->P[2] != 0.0 &&
        bds_code_is_b1c(obs->code[0]) && bds_code_is_b2a(obs->code[2])) {
      diag->iflc_bds_legacy_fallback++;
    }
    break;
  case IONOSPP_IFPAIR_BDS_B1I_B2I:
    diag->iflc_bds_b1i_b2i++;
    diag->iflc_bds_legacy++;
    if (obs->P[0] != 0.0 && obs->P[2] != 0.0 &&
        bds_code_is_b1c(obs->code[0]) && bds_code_is_b2a(obs->code[2])) {
      diag->iflc_bds_legacy_fallback++;
    }
    break;
  default:
    break;
  }
}

extern void spp_get_last_diag(spp_diag_t *diag)
{
  if (diag) *diag = g_spp_diag;
}

/* pseudorange measurement error variance ------------------------------------*/
static double varerr(const prcopt_t *opt,const obsd_t *obs,int slot,double el,int sys)
{
  return ionospp_spp_slot_variance(opt,obs,slot,el,sys);
}
/* get tgd parameter (m) -----------------------------------------------------*/
static double gettgd(gtime_t time, int sat, const nav_t *nav, double *tgd1, double *tgd2)
{
  const eph_t *best = NULL;
  double best_age = 1E99;
  int i, sys = satsys(sat, NULL);
  for (i = 0; i < nav->n; i++)
  {
    double age;
    if (nav->eph[i].sat != sat)
      continue;
    age = fabs(timediff(time, nav->eph[i].toe));
    if (age < best_age) {
      best = &nav->eph[i];
      best_age = age;
    }
  }
  if (!best) return 0.0;
  if (sys == SYS_CMP) {
    if (tgd1) *tgd1 = CLIGHT * best->tgd[0];
    if (tgd2) *tgd2 = CLIGHT * best->tgd[1];
  }
  return CLIGHT * best->tgd[0];
}

static int if12_second_freq_index(const obsd_t *obs, const double *lam, int sys,
                                  const prcopt_t *opt)
{
  if (NFREQ >= 3 && (sys & (SYS_GAL | SYS_SBS))) {
    return 2; /* E5a/L5 slot, same as RTKLIB RINEX indexing */
  }
  if (opt->ionoopt == IONOOPT_IF12 && NFREQ >= 3 &&
      obs->P[1] == 0.0 && obs->P[2] != 0.0 && lam[2] != 0.0) {
    if (sys & (SYS_GPS | SYS_QZS | SYS_CMP)) {
      return 2; /* phones often provide L5/B3 instead of L2/B2 */
    }
  }
  return 1;
}

static int iflc_slot_usable(const obsd_t *obs, const double *lam, int slot,
                            const double *azel, int iter, const prcopt_t *opt)
{
  if (slot < 0 || slot >= NFREQ) return 0;
  if (obs->P[slot] == 0.0 || lam[slot] == 0.0) return 0;
  if (iter > 0 &&
      testsnr(0, slot, azel[1], obs->SNR[slot] * 0.25, &opt->snrmask)) {
    return 0;
  }
  return 1;
}

static int iflc_code_matches(unsigned char code, const unsigned char *codes, int ncode)
{
  int k;
  if (!codes || ncode <= 0) return 1;
  for (k = 0; k < ncode; k++) {
    if (code == codes[k]) return 1;
  }
  return 0;
}

static int bds_code_is_c2(unsigned char code)
{
  return code == CODE_L2I || code == CODE_L2Q || code == CODE_L2X ||
         code == CODE_L1I || code == CODE_L1Q;
}

static int bds_code_is_c6(unsigned char code)
{
  return code == CODE_L6I || code == CODE_L6Q || code == CODE_L6X;
}

static int bds_code_is_c7(unsigned char code)
{
  return code == CODE_L7I || code == CODE_L7Q || code == CODE_L7X;
}

static int bds_code_is_b1c(unsigned char code)
{
  return code == CODE_L1D || code == CODE_L1P || code == CODE_L1X;
}

static int bds_code_is_b2a(unsigned char code)
{
  return code == CODE_L5D || code == CODE_L5P || code == CODE_L5X;
}

static int bds_eph_score(const eph_t *eph, unsigned char code)
{
  int type = eph->flag;
  if (code == CODE_L1D) return type == BDS_NAV_TYPE_CNAV1 ? 0 : 1000;
  if (code == CODE_L5D) return type == BDS_NAV_TYPE_CNAV2 ? 0 : 1000;
  if (code == CODE_L1P || code == CODE_L1X) {
    if (type == BDS_NAV_TYPE_CNAV1) return 0;
    if (type == BDS_NAV_TYPE_CNAV2) return 1;
    return 1000;
  }
  if (code == CODE_L5P || code == CODE_L5X) {
    if (type == BDS_NAV_TYPE_CNAV2) return 0;
    if (type == BDS_NAV_TYPE_CNAV1) return 1;
    return 1000;
  }
  return (type == BDS_NAV_TYPE_D1 || type == BDS_NAV_TYPE_D2 || type == 0) ? 0 : 1000;
}

static const eph_t *select_bds_bias_eph(gtime_t time, int sat,
                                        unsigned char code, const nav_t *nav)
{
  const eph_t *best = NULL;
  int i, best_score = 1000;
  double best_age = 1E99;
  unsigned int signal = bds_code_is_b1c(code) ? BDS_SIGNAL_B1C :
                        (bds_code_is_b2a(code) ? BDS_SIGNAL_B2A : 0U);
  for (i = 0; i < nav->n; i++) {
    int score;
    double age;
    if (nav->eph[i].sat != sat) continue;
    score = bds_eph_score(nav->eph + i, code);
    if (score >= 1000 || nav->eph[i].svh) continue;
    if (signal && (nav->eph[i].signal_bad_known & signal) &&
        (nav->eph[i].signal_bad & signal)) continue;
    age = fabs(timediff(time, nav->eph[i].toe));
    if (age > MAXDTOE_CMP + 1.0) continue;
    if (score < best_score || (score == best_score && age < best_age)) {
      best = nav->eph + i;
      best_score = score;
      best_age = age;
    }
  }
  return best;
}

static int bds_code_bias(gtime_t time, int sat, unsigned char code,
                         const nav_t *nav, double *bias_m, int *ambiguous)
{
  const eph_t *eph = select_bds_bias_eph(time, sat, code, nav);
  double bias = 0.0;
  if (bias_m) *bias_m = 0.0;
  if (ambiguous) *ambiguous = 0;
  if (!eph) return 0;
  if (bds_code_is_c2(code)) bias = eph->tgd[0];
  else if (bds_code_is_c7(code)) bias = eph->tgd[1];
  else if (bds_code_is_c6(code)) bias = 0.0;
  else if (code == CODE_L1D) {
    if ((eph->bias_valid & (BDS_BIAS_TGD_B1CP | BDS_BIAS_ISC_B1CD)) !=
        (BDS_BIAS_TGD_B1CP | BDS_BIAS_ISC_B1CD)) return 0;
    bias = eph->tgd[0] + eph->isc[0];
  }
  else if (code == CODE_L1P || code == CODE_L1X) {
    if (!(eph->bias_valid & BDS_BIAS_TGD_B1CP)) return 0;
    bias = eph->tgd[0];
    if (code == CODE_L1X && ambiguous) *ambiguous = 1;
  }
  else if (code == CODE_L5D) {
    if ((eph->bias_valid & (BDS_BIAS_TGD_B2AP | BDS_BIAS_ISC_B2AD)) !=
        (BDS_BIAS_TGD_B2AP | BDS_BIAS_ISC_B2AD)) return 0;
    bias = eph->tgd[1] + eph->isc[1];
  }
  else if (code == CODE_L5P || code == CODE_L5X) {
    if (!(eph->bias_valid & BDS_BIAS_TGD_B2AP)) return 0;
    bias = eph->tgd[1];
    if (code == CODE_L5X && ambiguous) *ambiguous = 1;
  }
  else return 0;
  if (bias_m) *bias_m = CLIGHT * bias;
  return 1;
}

static int iflc_pair_usable(const obsd_t *obs, const double *lam,
                            const double *azel, int iter, const prcopt_t *opt,
                            int slot1, int slot2,
                            const unsigned char *codes1, int ncode1,
                            const unsigned char *codes2, int ncode2,
                            int *i, int *j);

static void spp_diag_note_bds_iflc_probe(const obsd_t *obs, const double *lam,
                                         const double *azel, int iter, const prcopt_t *opt)
{
  static const unsigned char bds_b1_codes[] = {CODE_L2I, CODE_L2Q, CODE_L2X};
  static const unsigned char bds_b2_codes[] = {CODE_L7I, CODE_L7Q, CODE_L7X};
  static const unsigned char bds_b3_codes[] = {CODE_L6I, CODE_L6Q, CODE_L6X};
  int slot;
  int i = 0, j = 0;

  if (!obs || !lam || !opt) return;
  g_spp_diag.bds_obs++;
  if (NFREQ > 0 && obs->P[0] != 0.0) g_spp_diag.bds_slot0_p++;
  if (NFREQ > 1 && obs->P[1] != 0.0) g_spp_diag.bds_slot1_p++;
  if (NFREQ > 2 && obs->P[2] != 0.0) g_spp_diag.bds_slot2_p++;
  for (slot = 0; slot < NFREQ; slot++) {
    if (obs->P[slot] == 0.0) continue;
    if (bds_code_is_c2(obs->code[slot])) g_spp_diag.bds_code_c2++;
    if (bds_code_is_c6(obs->code[slot])) g_spp_diag.bds_code_c6++;
    if (bds_code_is_c7(obs->code[slot])) g_spp_diag.bds_code_c7++;
  }
  if (iflc_pair_usable(obs, lam, azel, iter, opt, 1, 3,
                       bds_b1_codes, (int)(sizeof(bds_b1_codes) / sizeof(bds_b1_codes[0])),
                       bds_b3_codes, (int)(sizeof(bds_b3_codes) / sizeof(bds_b3_codes[0])),
                       &i, &j)) {
    g_spp_diag.bds_pair_26++;
  }
  if (iflc_pair_usable(obs, lam, azel, iter, opt, 1, 4,
                       bds_b1_codes, (int)(sizeof(bds_b1_codes) / sizeof(bds_b1_codes[0])),
                       bds_b2_codes, (int)(sizeof(bds_b2_codes) / sizeof(bds_b2_codes[0])),
                       &i, &j)) {
    g_spp_diag.bds_pair_27++;
  }
}

static int iflc_pair_usable(const obsd_t *obs, const double *lam,
                            const double *azel, int iter, const prcopt_t *opt,
                            int slot1, int slot2,
                            const unsigned char *codes1, int ncode1,
                            const unsigned char *codes2, int ncode2,
                            int *i, int *j)
{
  if (!iflc_slot_usable(obs, lam, slot1, azel, iter, opt) ||
      !iflc_slot_usable(obs, lam, slot2, azel, iter, opt)) {
    return 0;
  }
  if (!iflc_code_matches(obs->code[slot1], codes1, ncode1) ||
      !iflc_code_matches(obs->code[slot2], codes2, ncode2)) {
    return 0;
  }
  *i = slot1;
  *j = slot2;
  return 1;
}

static int select_iflc_auto_pair(const obsd_t *obs, const double *lam, int sys,
                                 const double *azel, int iter, const prcopt_t *opt,
                                 int *i, int *j)
{
  static const int pref_gps[][2] = {{0, 1}, {0, 2}};
  static const int pref_glo[][2] = {{0, 1}, {0, 2}, {1, 2}};
  static const int pref_gal[][2] = {{0, 2}};
  static const int pref_qzs[][2] = {{0, 1}, {0, 2}};
  static const unsigned char bds_b1_codes[] = {CODE_L2I, CODE_L2Q, CODE_L2X};
  static const unsigned char bds_b2_codes[] = {CODE_L7I, CODE_L7Q, CODE_L7X};
  static const unsigned char bds_b3_codes[] = {CODE_L6I, CODE_L6Q, CODE_L6X};
  static const unsigned char bds_b1c_codes[] = {CODE_L1D, CODE_L1P, CODE_L1X};
  static const unsigned char bds_b2a_codes[] = {CODE_L5D, CODE_L5P, CODE_L5X};
  const int (*pref)[2] = NULL;
  int n = 0, k;

  if (sys & SYS_CMP) {
    spp_diag_note_bds_iflc_probe(obs, lam, azel, iter, opt);
    /* Prefer modern B1C+B2a, then B1I+B3I and B1I+B2I. */
    if (iflc_pair_usable(obs, lam, azel, iter, opt, 0, 2,
                         bds_b1c_codes, (int)(sizeof(bds_b1c_codes) / sizeof(bds_b1c_codes[0])),
                         bds_b2a_codes, (int)(sizeof(bds_b2a_codes) / sizeof(bds_b2a_codes[0])),
                         i, j)) {
      return 1;
    }
    if (iflc_pair_usable(obs, lam, azel, iter, opt, 1, 3,
                         bds_b1_codes, (int)(sizeof(bds_b1_codes) / sizeof(bds_b1_codes[0])),
                         bds_b3_codes, (int)(sizeof(bds_b3_codes) / sizeof(bds_b3_codes[0])),
                         i, j)) {
      return 1;
    }
    if (iflc_pair_usable(obs, lam, azel, iter, opt, 1, 4,
                         bds_b1_codes, (int)(sizeof(bds_b1_codes) / sizeof(bds_b1_codes[0])),
                         bds_b2_codes, (int)(sizeof(bds_b2_codes) / sizeof(bds_b2_codes[0])),
                         i, j)) {
      return 1;
    }
    return 0;
  }

  if (sys & SYS_GPS) {
    pref = pref_gps; n = (int)(sizeof(pref_gps) / sizeof(pref_gps[0]));
  } else if (sys & SYS_GLO) {
    pref = pref_glo; n = (int)(sizeof(pref_glo) / sizeof(pref_glo[0]));
  } else if (sys & SYS_GAL) {
    pref = pref_gal; n = (int)(sizeof(pref_gal) / sizeof(pref_gal[0]));
  } else if (sys & SYS_QZS) {
    pref = pref_qzs; n = (int)(sizeof(pref_qzs) / sizeof(pref_qzs[0]));
  }
  if (!pref) return 0;

  for (k = 0; k < n; k++) {
    if (iflc_slot_usable(obs, lam, pref[k][0], azel, iter, opt) &&
        iflc_slot_usable(obs, lam, pref[k][1], azel, iter, opt)) {
      *i = pref[k][0];
      *j = pref[k][1];
      return 1;
    }
  }
  return 0;
}

/* psendorange with code bias correction -------------------------------------*/
/* IF12 keeps the legacy slot pair; IFLC-Auto chooses a system-specific pair. */
static double prange(const obsd_t *obs, const nav_t *nav, const double *azel, int iter,
                     const prcopt_t *opt, const ionospp_iflc_plan_t *plan,
                     double *var, int *fail_reason,
                     int *primary_slot)
{
  const double *lam = nav->lam[obs->sat - 1];
  double PC, P1, P2, P1_P2, P1_C1, P2_C2, gamma;
  int i = 0, j = 1, sys, ambiguous1 = 0, ambiguous2 = 0;
  double bds_bias1 = 0.0, bds_bias2 = 0.0;

  *var = 0.0;
  if (fail_reason) *fail_reason = PRANGE_FAIL_NONE;
  if (primary_slot) *primary_slot = 0;

  if (!(sys = satsys(obs->sat, NULL))) {
    if (fail_reason) *fail_reason = PRANGE_FAIL_GENERAL;
    return 0.0;
  }

  if (plan && plan->single_frequency) {
    if(!plan->valid||plan->sat!=obs->sat)return 0.0;
    i=plan->slot1;
    j=ionospp_signal_band(sys,obs->code[i]);
    if(j<0||iter>0&&testsnr(0,j,azel[1],obs->SNR[i]*0.25,&opt->snrmask))return 0.0;
    if(primary_slot)*primary_slot=i;
    *var=plan->bias_variance+plan->raw_variance;
    return plan->pseudorange;
  }

  /*
   * IFLC pairs are selected once per epoch, before satellite position
   * computation.  Never reselect a different pair inside an LSQ pass.
   */
  if (opt->ionoopt == IONOOPT_IF12 || opt->ionoopt == IONOOPT_IFLC_AUTO) {
    if (!plan || !plan->valid || plan->sat != obs->sat) {
      if (fail_reason) *fail_reason = PRANGE_FAIL_NO_IFLC_PAIR;
      return 0.0;
    }
    i = plan->slot1;
    j = plan->slot2;
    if (primary_slot) *primary_slot = i;
    int mask1=ionospp_signal_band(sys,plan->code1);
    int mask2=ionospp_signal_band(sys,plan->code2);
    if (iter > 0 &&
        (testsnr(0, mask1, azel[1], obs->SNR[i] * 0.25, &opt->snrmask) ||
         testsnr(0, mask2, azel[1], obs->SNR[j] * 0.25, &opt->snrmask))) {
      if (fail_reason) *fail_reason = PRANGE_FAIL_GENERAL;
      return 0.0;
    }
    *var = plan->bias_variance +
           (plan->has_raw_variance ? plan->raw_variance : 0.0);
    return plan->pseudorange;
  }

  if (opt->ionoopt == IONOOPT_IFLC_AUTO ||
      ((sys & SYS_CMP) && opt->ionoopt == IONOOPT_IF12)) {
    if (!select_iflc_auto_pair(obs, lam, sys, azel, iter, opt, &i, &j)) {
      if (fail_reason) *fail_reason = PRANGE_FAIL_NO_IFLC_PAIR;
      return 0.0;
    }
  } else {
    if (opt->ionoopt == IONOOPT_IF12) j = if12_second_freq_index(obs, lam, sys, opt);
    else {
      for (i = 0; i < NFREQ; i++) if (obs->P[i] != 0.0 && lam[i] != 0.0) break;
      if (i >= NFREQ) {
        if (fail_reason) *fail_reason = PRANGE_FAIL_GENERAL;
        return 0.0;
      }
    }
  }

  if (primary_slot) *primary_slot = i;

  if (i < 0 || i >= NFREQ || lam[i] == 0.0 ||
      ((opt->ionoopt == IONOOPT_IF12 || opt->ionoopt == IONOOPT_IFLC_AUTO) &&
       (j < 0 || j >= NFREQ || lam[j] == 0.0))) {
    if (fail_reason) *fail_reason = PRANGE_FAIL_GENERAL;
    return 0.0;
  }

  /* test snr mask (same strategy as RTKLIB pntpos) */
  if (iter > 0) {
    if (testsnr(0, i, azel[1], obs->SNR[i] * 0.25, &opt->snrmask)) {
      if (fail_reason) *fail_reason = PRANGE_FAIL_GENERAL;
      return 0.0;
    }
    if (opt->ionoopt == IONOOPT_IF12 || opt->ionoopt == IONOOPT_IFLC_AUTO) {
      if (testsnr(0, j, azel[1], obs->SNR[j] * 0.25, &opt->snrmask)) {
        if (fail_reason) *fail_reason = PRANGE_FAIL_GENERAL;
        return 0.0;
      }
    }
  }

  gamma = (j >= 0 && j < NFREQ && lam[j] != 0.0) ?
          SQR(lam[j]) / SQR(lam[i]) : 0.0; /* f1^2/f2^2 */
  P1 = obs->P[i];
  P2 = obs->P[j];
  if (sys & SYS_CMP) {
    if (!bds_code_bias(obs->time, obs->sat, obs->code[i], nav,
                       &bds_bias1, &ambiguous1)) {
      if (fail_reason) *fail_reason = PRANGE_FAIL_GENERAL;
      return 0.0;
    }
    P1 -= bds_bias1;
    if (opt->ionoopt == IONOOPT_IF12 || opt->ionoopt == IONOOPT_IFLC_AUTO) {
      if (!bds_code_bias(obs->time, obs->sat, obs->code[j], nav,
                         &bds_bias2, &ambiguous2)) {
        if (fail_reason) *fail_reason = PRANGE_FAIL_GENERAL;
        return 0.0;
      }
      P2 -= bds_bias2;
    }
  }
  /* nav->cbias: 0=p1-p2, 1=p1-c1, 2=p2-c2, 3=p1-p3, 4=p2-p3 (m) */
  P1_P2 = nav->cbias[obs->sat - 1][0];
  P1_C1 = nav->cbias[obs->sat - 1][1];
  P2_C2 = nav->cbias[obs->sat - 1][2];

  /* RTKLIB pntpos: if no P1-P2 DCB, fallback to TGD for GPS/GAL/QZS only. */
  if (P1_P2 == 0.0 && (sys & (SYS_GPS | SYS_GAL | SYS_QZS))) {
    P1_P2 = (1.0 - gamma) * gettgd(obs->time, obs->sat, nav, NULL, NULL);
  }

  if (opt->ionoopt == IONOOPT_IF12 || opt->ionoopt == IONOOPT_IFLC_AUTO) {
    /* dual-frequency iono-free */
    if (P1 == 0.0 || P2 == 0.0) {
      if (fail_reason) *fail_reason = PRANGE_FAIL_GENERAL;
      return 0.0;
    }
    /* RTKLIB pntpos: C1->P1 only for CODE_L1C */
    if (obs->code[i] == CODE_L1C) P1 += P1_C1;
    if (obs->code[j] == CODE_L2C)
      P2 += P2_C2; /* C2->P2 */

    PC = (gamma * P1 - P2) / (gamma - 1.0);

  } else {
    /* single-frequency */
    if (P1 == 0.0) {
      if (fail_reason) *fail_reason = PRANGE_FAIL_GENERAL;
      return 0.0;
    }
    if (obs->code[i] == CODE_L1C) P1 += P1_C1;
    PC = (sys & SYS_CMP) ? P1 : P1 - P1_P2 / (1.0 - gamma);
  }

  /* RTKLIB behavior: SBAS clock products are referenced to C1. */
  if (opt->sateph == EPHOPT_SBAS)
    PC -= P1_C1;

  *var = SQR(ERR_CBIAS) + ((ambiguous1 || ambiguous2) ? SQR(1.0) : 0.0);
  /* Android reports ReceivedSvTimeUncertainty as a code 1-sigma. */
  if (obs->Pstd[i] > 0.0f && isfinite((double)obs->Pstd[i])) {
    if (obs->Pstd[i] > SPP_MAX_PSTD_M) {
      if (fail_reason) *fail_reason = PRANGE_FAIL_GENERAL;
      return 0.0;
    }
    *var += SQR((double)obs->Pstd[i]);
  }
  return PC;
}

/* ionospheric correction ----------------------------------------------------*/
static int ionocorr(gtime_t time, const int sys, const nav_t *nav, const double *sat_pv,
                    const double *pos, const double *azel, const prcopt_t *opt, double *ion,
                    double *var, double *rr, double *reference_frequency)
{

  double mjd = 0.0;
  double ct[6];
  double brdPara[9];
  double dated_ion[9];
  NonBrdIonData nonBrdData; // non-broadcast parameter structure
  BrdIonData brdData;       // broadcast parameter structure
  MjdData mjdData;
  if (reference_frequency) *reference_frequency = FREQ1;
  /* Klobuchar (broadcast) model */
  if (opt->ionoopt == IONOOPT_KLOBUCHAR)
  {
    //*ion=ionmodel(time,nav->ion_gps,pos,azel);

    if(!ionospp_klobuchar_parameters(nav,sys,time,pos,dated_ion))return 0;
    *ion = ionmodel_known(time, dated_ion, pos, azel);

    if (!isfinite(*ion) || *ion<0.0) {
      *ion=0.0;*var=SQR(ERR_ION);return 0;
    }
    *var = SQR(*ion * ERR_BRDCI);

    // printf("=================ion[%lf]var[%lf]\n", *ion, *var);

    return 1;
  }
  /* ionex tec model */
  else if (opt->ionoopt == IONOOPT_TEC || opt->ionoopt == IONOOPT_RT_GIM)
  {
    /* RTKLIB pntpos uses sun-fixed mapping option for IONEX TEC */
    int tecopt = opt->ionoopt == IONOOPT_RT_GIM ? (1 | IONTEC_OPT_HOLD_LAST) : 1;
    int i = iontec(time, nav, pos, azel, tecopt, ion, var);
    // printf("=================ion[%lf]var[%lf]\n", *ion, *var);
    return i;
  }
  else if (opt->ionoopt == IONOOPT_IF12 || opt->ionoopt == IONOOPT_IFLC_AUTO)
  {
    *ion = 0.0;
    *var = 0.0;
    return 1;
  }
  else if (opt->ionoopt == IONOOPT_BDS_B1I)
  {
    bds_b1i_selection_t selection;
    if (!bds_b1i_select(nav,time,pos,NULL,&selection) ||
        !bds_b1i_broadcast_model(time, selection.p, pos, azel, ion)) {
      *ion = 0.0;
      *var = SQR(ERR_ION);
      return 0;
    }
    if (reference_frequency) *reference_frequency = FREQ1_CMP;
    *var = SQR(MAX(*ion * ERR_BRDCI, 0.5));
    return 1;
  }
  else if (opt->ionoopt == IONOOPT_BDGIM)
  {
    memset(&nonBrdData, 0, sizeof(NonBrdIonData));
    memset(&brdData, 0, sizeof(BrdIonData));
    memset(&mjdData, 0, sizeof(MjdData));

    time2epoch(gpst2utc(time), ct);
    UTC2MJD((int)ct[0], (int)ct[1], (int)ct[2], (int)ct[3], (int)ct[4], ct[5], &mjdData);
    mjd = mjdData.mjd;
    // mjd = opt->mjddata.mjd;
    /* the BDGIM module interface */
    {
      int bdt_week;
      double bdt_sow = time2bdt(gpst2bdt(time), &bdt_week);
      double bdt_daysec = fmod(bdt_sow, 86400.0);
      ionospp_bdgim_meta_t meta;
      if(g_equation_context&&g_equation_context->selector_domain==IONOSPP_SPP_DOMAIN_REALTIME){
        if(!nav->realtime_bdgim.valid){*ion=0;*var=SQR(ERR_ION);return 0;}
        memcpy(brdPara,nav->realtime_bdgim.p,sizeof(brdPara));
      }
      else if (ionospp_ion_parameters(nav,SYS_CMP,ION_RECORD_BDGIM,0,time,brdPara)) {
        /* Dated RINEX/Android history selected at this measurement epoch. */
      }
      else if ((ionospp_ion_find(nav,SYS_CMP,ION_RECORD_BDGIM,0,time,NULL)!=0 ||
                !ionospp_bdgim_pool_get(time, 7200.0, brdPara, &meta)) &&
          !GetCrspParas(bdt_daysec, brdPara)) {
        *ion = 0.0;
        *var = SQR(ERR_ION);
        return 0;
      }
    }
    if (!IonBdsBrdModel(&nonBrdData, &brdData, mjd, rr, (double*)sat_pv, brdPara, ion) ||
        !isfinite(*ion) || *ion <= 0.0) {
      *ion = 0.0;
      *var = SQR(ERR_ION);
      return 0;
    }

    *var = SQR(*ion * ERR_BRDCI);
    if (reference_frequency) *reference_frequency = FREQ1;

    // printf("=================ion[%lf]var[%lf]\n", *ion, *var);

    return 1;
  }
  else if (opt->ionoopt == IONOOPT_NEQUICK)
  {
    double rs[3] = {0}, pos_sat[3] = {0};
    for (int i = 0; i < 3; i++)
    {
      rs[i] = sat_pv[i];
    }
    ecef2pos(rs, pos_sat);
    double ep[6] = {0};
    time2epoch(gpst2utc(time), ep);

    /* If NeQuick inputs are not ready, skip this satellite to avoid 0-variance. */
    if (PPP_Glo.neqData == NULL || !ionospp_ion_parameters(nav,SYS_GAL,ION_RECORD_GAL,0,time,dated_ion)) {
      *ion = 0.0;
      *var = SQR(ERR_ION);
      return 0;
    }

    *ion = ionodelatnequick(ep, PPP_Glo.neqData, dated_ion, pos_sat, pos);
    if (!isfinite(*ion) || *ion <= 0.0) {
      *ion = 0.0;
      *var = SQR(ERR_ION);
      return 0;
    }
    *var = SQR(MAX(*ion * ERR_BRDCI, 0.5)); /* keep a reasonable floor */
    return 1;
  }
  else if (opt->ionoopt == IONOOPT_NTCMG)
  {
    double rs[3] = { 0 }, pos_sat[3] = { 0 };
    for (int i = 0; i < 3; i++)
    {
      rs[i] = sat_pv[i];
    }
    ecef2pos(rs, pos_sat);
    double ep[6] = {0};
    gtime_t utc = gpst2utc(time);
    time2epoch(utc, ep);
	double ion_gal[3] = { 0 };
	if (!ionospp_ion_parameters(nav,SYS_GAL,ION_RECORD_GAL,0,time,dated_ion)) {
	  *ion = 0.0;
	  *var = SQR(ERR_ION);
	  return 0;
	}
	for (int i = 0;i < 3;i++) {
		ion_gal[i] = dated_ion[i];
	}
    *ion = ntcmtec(ion_gal, floor(time2doy(utc)),
                  ep[3] + ep[4] / 60.0 + ep[5] / 3600.0, pos_sat, pos);
    if (!isfinite(*ion) || *ion <= 0.0) {
      *ion = 0.0;
      *var = SQR(ERR_ION);
      return 0;
    }
    *var = SQR(*ion * ERR_BRDCI);
    return 1;
  }
  else if (opt->ionoopt == IONOOPT_SBAS)
  {
    if(!g_equation_context ||
       g_equation_context->selector_domain!=IONOSPP_SPP_DOMAIN_REALTIME)
      return sbsioncorr_post(time,nav,pos,azel,ion,var);
    return sbsioncorr(time,nav,pos,azel,ion,var);
  }

  *ion = 0.0;
  *var = opt->ionoopt == IONOOPT_OFF ? SQR(ERR_ION) : 0.0;
  return 1;
}
/* tropospheric correction ---------------------------------------------------*/
static int tropcorr(gtime_t time,const nav_t *nav,const double *pos,const double *azel,int option,double *delay,double *variance)
{return ionospp_spp_tropcorr(time,nav,pos,azel,option,delay,variance);}

static int getHVR_s(int bMulGnss, const int iter, int *sat, int *ix, double *v, double *var, int nv,
                    int *ibadsn, double std_ex, double ave_ex, int bElevCVG)
{
  double dValue, factor = 1.0, dt;
  int i, j, ind, nbad = 2, nBadRes, ibadsum = 0, sn[MAXOBS];
  int b, b1, b2, b3, id[100];
  double dtmp, dFactor[100];

  if (!bElevCVG)
  {
    factor = 3.0;
    factor = 2.25;
  }

  if (nv >= 14)
    nbad = 5;
  else if (nv >= 11)
    nbad = 4;
  else if (nv >= 8)
    nbad = 3;
  else
    nbad = 2;

  nBadRes = findGross(1, bMulGnss, v, nv, nbad, &std_ex, &ave_ex, sn, 5.0, 1.0, 2.5);

  dValue = factor * std_ex;
  if (std_ex < 5000.0)
  {
    for (i = ibadsum = 0; i < nBadRes; i++)
    {
      b = 0;
      j = sn[i];
      ind = j;
      dt = fabs(v[ind] - ave_ex);
      if (fabs(dt) < 1.0)
        continue;

      if (!bElevCVG)
      {
        if (fabs(dt) < 10.0)
          continue;
      }

      if (dt > 800.0)
      {
        if (dt > 10 * dValue)
          b = 1;
      }
      else if (dt > 20.0)
      {
        if (dt > 5.0 * dValue)
          b = 1;
      }
      else if (dt > 10.0)
      {
        if (dt > 6.0 * dValue)
          b = 1;
      }
      else if (dt > 3.0)
      {
        if (dt > 7.0 * dValue)
          b = 1;
      }

      if (b == 0)
        continue;

      ibadsn[ibadsum] = ix[ind];
      ibadsum++;
    }
  }
  else
  {
    if (iter >= 0)
    {
      for (i = 0; i < 100; i++)
      {
        id[i] = -1;
        dFactor[i] = 0.0;
      }

      dtmp = 1.0 / std_ex;
      for (i = 0; i < nBadRes; i++)
      {
        j = sn[i];
        ind = j;
        id[i] = ix[ind];
        dFactor[i] = (v[ind] - ave_ex) * dtmp;
      }

      for (i = 0; i < nBadRes; i++)
      {
        for (j = i + 1; j < nBadRes; j++)
        {
          if (fabs(dFactor[i]) >= fabs(dFactor[j]))
            continue;

          dtmp = dFactor[i];
          dFactor[i] = dFactor[j];
          dFactor[j] = dtmp;
          ind = id[i];
          id[i] = id[j];
          id[j] = ind;
        }
      }

      for (j = 0; j < nBadRes; j++)
      {
        if (fabs(dFactor[j]) <= 3.0)
          break;
      }

      if (nBadRes > 1)
      {
        if (j == 0)
        {
          return 0;
        }

        b1 = fabs(dFactor[j - 1]) > 15.0;
        b2 = fabs(dFactor[j - 1]) > fabs(2.0 * dFactor[j]);
        b3 = fabs(dFactor[j - 1]) - fabs(dFactor[j]) > 2.0;

        if (b1 && b2 && b3)
        {
          for (i = ibadsum = 0; i <= j - 1; i++)
          {
            ibadsn[ibadsum] = id[i];
            ibadsum++;
          }
        }
      }
      else if (nBadRes == 1)
      {
        b1 = fabs(dFactor[0]) > 25.0;
        if (b1)
        {
          ibadsn[0] = id[0];
          ibadsum = 1;
        }
      }
    }
  }

  return ibadsum;
}

static int getHVR_spp(int bMulGnss, const int iter, const int sys, int bElevCVG, int bDeleted[MAXSAT],
                      int *sat, double *H, double *v, double *var, double *elev, int nv, int nx)
{
  int bbad;
  double *dv, *dvar, std_ex[NSYS_USED], ave_ex[NSYS_USED];
  int ibadsum[NSYS_USED], ibadsn[NSYS_USED][MAXOBS], navsys[8] = {SYS_GPS, SYS_GLO, SYS_CMP, SYS_GAL, SYS_QZS, 0};
  int i, j, k, newnv = 0, ibadsum_, *ix;
  int nv_nx;

  if (nv <= 4)
    return nv;

  bbad = 0;
  dv = mat(nv, 1);
  dvar = mat(nv, 1);
  ix = imat(nv, 1);

  //////////////////////////////////////////////////////////////////////////
  for (i = 0; i < NSYS_USED; i++)
  {
    ibadsum[i] = 0;
    std_ex[i] = ave_ex[i] = 0.0;

    for (j = 0; j < MAXOBS; j++)
      ibadsn[i][j] = -1;

    if (!(sys & navsys[i]))
      continue;

    for (k = j = 0; k < nv; k++)
    {
      if (navsys[i] == PPP_Glo.sFlag[sat[k] - 1].sys)
      {
        ix[j] = k;
        dv[j] = v[k];
        dvar[j] = var[k];
        j++;
      }
    }
    ibadsum[i] = getHVR_s(bMulGnss, iter, sat, ix, dv, dvar, j, ibadsn[i], std_ex[i], ave_ex[i], bElevCVG);
  }
  //////////////////////////////////////////////////////////////////////////

  free(dv);
  free(dvar);
  free(ix);

  //////////////////////////////////////////////////////////////////////////
  ibadsum_ = 0;
  k = ibadsum[0];
  for (i = 0; i < NSYS_USED; i++)
  {
    ibadsum_ += ibadsum[i];

    if (i == 0)
      continue;

    for (j = 0; j < ibadsum[i]; j++)
      ibadsn[0][k++] = ibadsn[i][j];
  }
  //////////////////////////////////////////////////////////////////////////
  if (ibadsum_ > 0)
  {
    if (ibadsum_ >= 3 && nv - ibadsum_ >= 6)
      bbad = 1;
    if (ibadsum_ <= 2)
    {
      if (nv <= 6)
      {
        if (nv - ibadsum_ > 4)
        {
          bbad = 1;
        }
      }
      else if (nv - ibadsum_ >= 5)
      {
        bbad = 1;
      }
    }
  }

  if (bbad == 0)
    return nv;

  for (i = j = 0; i < nv; i++)
  {
    v[newnv] = v[i];
    var[newnv] = var[i];

    nv_nx = newnv * nx;
    for (k = 0; k < nx; k++)
      H[nv_nx + k] = H[i * nx + k];

    if (j < ibadsum_)
    {
      if (ibadsn[0][j] == i)
      {
        j++;

        continue;
      }
    }
    newnv++;
  }

  nv = newnv;

  return nv;
}

/* pseudorange residuals -----------------------------------------------------*/
static int rescode(const int iter, int bElevCVG, const obsd_t *obs, int n, const double *rs, const double *dts,
                   const double *vare, const int *svh, const nav_t *nav, const double *x, const prcopt_t *opt,
                   double *v, double *H, double *var, double *azel, int *vsat, double *resp, int *nx, int *bDeleted,
                   spp_diag_t *diag, const ionospp_iflc_plan_t *plans,
                   spp_geometry_t *geometry, const double *robust_scale,
                   int *obs_map, const ionospp_roti_input_t *roti,
                   ionospp_roti_trace_t *roti_trace)
{
  int bObserved[5];
  int i, j, nv = 0, sys, sat, prange_reason, obs_slot;
  double r, dion, dtrp, vion, vtrp, rr[3], pos[3], dtr, e[3], P, vmeas, lam_L1;
  double ion_reference_frequency, ion_scale;

  /*
   * IMPORTANT: keep state dimension fixed to NX_SPP.
   *
   * This function fills H with a fixed stride NX_SPP (H[col + row*NX_SPP]).
   * If *nx is reduced later without physically compressing columns, the caller
   * will interpret H with stride nx and the LSQ will read a corrupted matrix.
   */
  *nx = NX_SPP;
  if(g_equation_context)memset(g_equation_context->equations,0,sizeof(g_equation_context->equations));
  spp_geometry_reset(geometry);
  if (roti_trace) {
    memset(roti_trace->obs, 0, sizeof(roti_trace->obs));
    roti_trace->n=n; roti_trace->equation_calls++;
    roti_trace->last_iteration=iter;
    roti_trace->solver_called=0; roti_trace->solver_nv=0;
    memcpy(roti_trace->linearization,x,3*sizeof(double));
    for (i=0;i<n && i<MAXOBS;i++) {
      roti_trace->obs[i].g=1; roti_trace->obs[i].row=-1;
      roti_trace->obs[i].weight_profile=roti?roti->weight_profile:ROTI_WEIGHT_NONE;
      roti_trace->obs[i].effective_roti=NAN;

    }
  }
  if (diag) {
    /* rescode() is called once per nonlinear/robust iteration. Candidate
     * counts describe the current equation set, not cumulative solver work. */
    diag->candidate_gps = diag->candidate_glo = diag->candidate_gal = 0;
    diag->candidate_bds = diag->candidate_qzs = 0;
  }

  for (i = 0; i < 5; i++)
  {
    bObserved[i] = 0;
  }
  for (i = 0; i < n; i++)
    v[i] = var[i] = 0.0;
  for (i = 0; i < NX_SPP * (n + 5); i++)
    H[i] = 0.0;
  for (i = 0; i < 3; i++)
    rr[i] = x[i];
  dtr = x[3];

  ecef2pos(rr, pos);

  for (i = 0; i < n && i < MAXOBS; i++)
  {
    sat = obs[i].sat;

    vsat[i] = 0;
    azel[i * 2] = azel[1 + i * 2] = resp[i] = 0.0;

    if (!(sys = satsys(obs[i].sat, NULL))) {
      continue;
    }

    if (roti) {
      double g;
      int decision=ionospp_roti_policy(roti,i,plans?plans+i:NULL,0,&g);
      if (roti_trace) roti_trace->obs[i].decision=decision;
      /* Gate before candidate, clock, geometry and real-equation counts. */
      if (decision==ROTI_EXCLUDE) {
        if (roti_trace) roti_trace->obs[i].reason=
            "WEIGHTING_UNAVAILABLE_ROTI_OR_PAIR";
        continue;
      }
    }
    if (bDeleted[sat - 1] == 0) {
      if (roti_trace) roti_trace->obs[i].reason="LEGACY_ROBUST_EXCLUSION";

      continue;
    }
    if (!(sys & opt->navsys)) {
      if (roti_trace) roti_trace->obs[i].reason="NAVSYS_DISABLED";

      continue;
    }

    /* reject duplicated observation data */
    if (i < n - 1 && i < MAXOBS - 1 && obs[i].sat == obs[i + 1].sat)
    {
      if (roti_trace) roti_trace->obs[i].reason=roti_trace->obs[i+1].reason="DUPLICATE";
      sprintf(PPP_Glo.chMsg, "*** WARNING: duplicated observation data %s sat=%2d\n",
              time_str(obs[i].time, 3), obs[i].sat);
      outDebug(OUTWIN, OUTFIL, 0);
      i++;
      continue;
    }
    /* geometric distance/azimuth/elevation angle (RTKLIB pntpos style) */
    if ((r = geodist(rs + i * 6, rr, e)) <= 0.0) {
      if (roti_trace) roti_trace->obs[i].reason="INVALID_GEOMETRY";
      continue;
    }
    satazel(pos, e, azel + i * 2);
    /* A strict elevation cut is meaningful only after a real coarse position
     * or one successful LSQ update is available. The earth-surface fallback
     * must not discard otherwise usable ranges in the first iteration. */
    if (bElevCVG && azel[1 + i * 2] < opt->elmin) {
      if (roti_trace) roti_trace->obs[i].reason="BELOW_SOLVER_ELEVATION";
      continue;
    }

    if (diag) {
      spp_diag_inc_sys(sys,
                       &diag->candidate_gps, &diag->candidate_glo, &diag->candidate_gal,
                       &diag->candidate_bds, &diag->candidate_qzs);
    }

    /* psudorange with code bias correction */
    prange_reason = PRANGE_FAIL_NONE;
    if ((P = prange(obs + i, nav, azel + i * 2, iter, opt,
                    plans ? plans + i : NULL, &vmeas,
                    &prange_reason, &obs_slot)) == 0.0) {
      if (roti_trace) roti_trace->obs[i].reason="LEGACY_PRANGE_FAILURE";
      if (diag) {
        diag->prange_fail++;
        if (prange_reason == PRANGE_FAIL_NO_IFLC_PAIR) {
          diag->no_iflc_pair++;
          spp_diag_inc_sys(sys,
                           &diag->no_iflc_pair_gps, &diag->no_iflc_pair_glo, &diag->no_iflc_pair_gal,
                           &diag->no_iflc_pair_bds, &diag->no_iflc_pair_qzs);
        }
      }

      continue;
    }

    /* excluded satellite */
    if (satexclude(obs[i].sat, svh[i], opt)) {
      if (roti_trace) roti_trace->obs[i].reason="LEGACY_SATELLITE_EXCLUSION";

      continue;
    }

    /* ionospheric corrections */
    {
      ion_reference_frequency = FREQ1;
      if(iter<=0 && opt->ionoopt==IONOOPT_SBAS &&
         (!g_equation_context || g_equation_context->selector_domain!=IONOSPP_SPP_DOMAIN_REALTIME)) {
        /* Original pntpos uses GPS BRDC for every system on iteration zero,
         * including ionmodel()'s historical default if all eight are absent. */
        dion=ionmodel(obs[i].time,nav->ion_gps,pos,azel+i*2);
        vion=SQR(dion*ERR_BRDCI);
      }
      else if (!ionocorr(obs[i].time, sys, nav, rs + i * 6, pos, azel + i * 2,
                    opt, &dion, &vion, rr, &ion_reference_frequency)) {
        if (roti_trace) roti_trace->obs[i].reason="IONOCORR_FAILURE";
        if (diag) diag->ionocorr_fail++;

        continue;
      }
    }
    /* Scale reference-frequency delay and variance to the observation. */
    lam_L1=0.0;
    if(plans&&plans[i].valid&&plans[i].single_frequency){
      int band=ionospp_signal_band(sys,plans[i].code1);
      if(sys==SYS_GLO&&plans[i].geph_index>=0){
        int channel=nav->geph[plans[i].geph_index].frq;
        lam_L1=CLIGHT/((band==0?FREQ1_GLO:FREQ2_GLO)+channel*(band==0?DFRQ1_GLO:DFRQ2_GLO));
      }else if(band>=0&&band<NFREQ)lam_L1=nav->lam[obs[i].sat-1][band];
    }else if(obs_slot>=0&&obs_slot<NFREQ)lam_L1=nav->lam[obs[i].sat-1][obs_slot];
    if (lam_L1 > 0.0)
    {
      ion_scale = SQR(lam_L1 / (CLIGHT / ion_reference_frequency));
      dion *= ion_scale;
      /* The supplied RTKLIB scales the delay alone, including on its
       * bootstrap BRDC iteration. Scope that convention to post SBAS. */
      if(opt->ionoopt!=IONOOPT_SBAS ||
         (g_equation_context && g_equation_context->selector_domain==IONOSPP_SPP_DOMAIN_REALTIME))
        vion *= SQR(ion_scale);
    }

    /* tropospheric corrections */
    {
      /* keep the first iteration consistent with RTKLIB pntpos */
      int tropopt = iter <= 0 ? TROPOPT_SAAS : opt->tropopt;
      if(roti && roti->precise_config && !roti->precise_config->solver_broadcast_corrections) {
        dtrp=ionospp_roti_hopfield_delay(azel[1+i*2],roti->precise_config);vtrp=0;
        if(!isfinite(dtrp))continue;
      }
      else if (!tropcorr(obs[i].time, nav, pos, azel + i * 2, tropopt, &dtrp, &vtrp)) {
        if (roti_trace) roti_trace->obs[i].reason="TROPCORR_FAILURE";

        continue;
      }
    }

    /* pseudorange residual */
    v[nv] = resp[i] = P - (r + dtr - CLIGHT * dts[i * 2] + dion + dtrp);

    /* design matrix */
    for (j = 0; j < 4; j++)
      H[j + nv * NX_SPP] = j < 3 ? -e[j] : 1.0;

    /* time system and receiver bias offset */
    if (sys == SYS_GLO)
    {
      v[nv] -= x[4];
      H[4 + nv * NX_SPP] = 1.0;
      bObserved[1] = 1;
    }
    else if (sys == SYS_GAL)
    {
      v[nv] -= x[5];
      H[5 + nv * NX_SPP] = 1.0;
      bObserved[2] = 1;
    }
    else if (sys == SYS_CMP)
    {
      v[nv] -= x[6];
      H[6 + nv * NX_SPP] = 1.0;
      bObserved[3] = 1;
    }
    else if (sys == SYS_QZS) {
      v[nv] -= x[7];
      H[7 + nv * NX_SPP] = 1.0;
      bObserved[4] = 1;
    }
    else
    {
      /* GPS reference receiver clock. */
      bObserved[0] = 1;
    }

    vsat[i] = 1;
    resp[i] = v[nv];
    if (geometry) geometry->sys_count[spp_clock_group(sys)]++;

    /* error variance */
    var[nv] = varerr(opt, obs + i, obs_slot, azel[1 + i * 2], sys) *
              ((plans && plans[i].valid &&
                (opt->ionoopt == IONOOPT_IF12 ||
                 opt->ionoopt == IONOOPT_IFLC_AUTO)) ?
               (plans[i].has_raw_variance ? 1.0 :
                plans[i].noise_factor) : 1.0) +
               vare[i] + vmeas + vion + vtrp;
    if(!roti&&plans&&plans[i].valid&&
       (opt->ionoopt==IONOOPT_IF12||opt->ionoopt==IONOOPT_IFLC_AUTO))
      var[nv]=ionospp_spp_variance_total(opt,obs+i,plans+i,azel[1+i*2],sys,vare[i],vmeas,vion,vtrp);
    if(g_equation_context&&i<MAXOBS){
      ionospp_spp_equation_t *q=g_equation_context->equations+i;
      memset(q,0,sizeof(*q));q->admitted=1;q->elevation=azel[1+i*2];q->prefit=v[nv];
      q->code_floor=var[nv]-vare[i]-vmeas-vion-vtrp;
      q->raw_variance=plans&&plans[i].valid&&plans[i].has_raw_variance?plans[i].raw_variance:0;
      q->bias=vmeas-q->raw_variance;q->orbit=vare[i];q->ionosphere=vion;q->troposphere=vtrp;
      q->robust_scale=robust_scale?robust_scale[i]:1;
      q->startup_scale=azel[1+i*2]<opt->elmin?100:1;
    }
    if (roti) {
      double g=1, base=varerr(opt,obs+i,obs_slot,azel[1+i*2],sys);
      const ionospp_iflc_plan_t *plan=plans?plans+i:NULL;
      int ready=bElevCVG && isfinite(azel[1+i*2]) && isfinite(r);
      int decision=ionospp_roti_policy(roti,i,plan,ready,&g);
      double code=ionospp_roti_code_block(base,plan);
      double bias=vmeas;
      if (plan && plan->valid) {
        bias=plan->bias_variance;
      }
      if (roti_trace) {
        ionospp_roti_equation_t *q=roti_trace->obs+i;
        q->decision=decision;q->g=g;q->equation=1;q->row=nv;
        q->roti_weight_terms_valid=0;
        q->reason="EQUATION";
        q->solver_geometry_ready=ready;q->code_old=code;q->bias=bias;
        q->eph=vare[i];q->iono=vion;q->trop=vtrp;q->total_old=var[nv];
        q->code_new=g*code;
        q->robust_scale=robust_scale && robust_scale[i]>1 && isfinite(robust_scale[i])?robust_scale[i]:1;
        q->startup_scale=azel[1+i*2]<opt->elmin?100:1;
        q->weight_profile=roti->weight_profile;
        q->solver_elevation=azel[1+i*2];
        q->solver_azimuth=azel[i*2];
        q->cn0_used=obs_slot>=0 && obs_slot<NFREQ+NEXOBS?obs[i].SNR[obs_slot]*0.25:0;
        q->cn0_l1=obs[i].SNR[0]*0.25; q->cn0_l2=obs[i].SNR[1]*0.25;
        q->effective_roti=!roti->samples[i].valid?NAN:
            roti->samples[i].roti;
      }
      /* Only code noise changes. OFF/MONITOR/fallback/legacy g=1 retain the exact
       * expression above, including its floating-point evaluation order. */
      if (decision==ROTI_REPLACE_CODE_WEIGHTS) {
        ionospp_roti_weight_terms_t terms;
        if(!ionospp_roti_evaluate_weight_model(azel[1+i*2],roti->samples[i].roti,roti->weight_profile,roti->precise_config,&terms)) {
          vsat[i]=0;
          if(geometry)geometry->sys_count[spp_clock_group(sys)]--;
          if(roti_trace){roti_trace->obs[i].equation=0;roti_trace->obs[i].decision=ROTI_EXCLUDE;roti_trace->obs[i].reason="ROTI_WEIGHT_MODEL_DOMAIN";}
          continue;
        }
        /* Table2 already describes IF code noise: replace that block only.
         * Use the independent bias block, not vmeas (which can include Pstd).
         * Keep orbit/clock, bias, ionosphere and trop uncertainties once, in
         * the same covariance used for both WLS and the postfit global test.
         * Profile6 remains the explicitly labelled strict equal-row control. */
        var[nv]=terms.weight_variance+
            (roti->weight_profile==ROTI_WEIGHT_EQUAL_ROWS?0.0:
             vare[i]+bias+vion+vtrp);
        if(roti_trace) {
          ionospp_roti_equation_t *q=roti_trace->obs+i;
          q->roti_weight_terms_valid=1;q->weight_terms=terms;q->code_new=terms.weight_variance;
          q->g=terms.weight_variance/code;q->robust_scale=q->startup_scale=1;
          q->effective_roti=roti->weight_profile==ROTI_WEIGHT_QUIET_WLS?0:roti->samples[i].roti;
          q->reason=roti->weight_profile==ROTI_WEIGHT_EQUAL_ROWS?
              "EQUAL_ROW_WEIGHT_CONTROL":"ROTI_IF_CODE_PLUS_OTHER_VARIANCE";
        }
      }
      if (roti_trace) roti_trace->obs[i].before_scale=var[nv];
    }
    if (!(roti && ionospp_roti_is_weighting_profile(roti->weight_profile) && roti->mode==ROTI_AUGMENT) &&
        robust_scale && robust_scale[i] > 1.0 && isfinite(robust_scale[i])) {
      var[nv] *= robust_scale[i];
    }
    if (obs_map) obs_map[nv] = i;

    if (!(roti && ionospp_roti_is_weighting_profile(roti->weight_profile) && roti->mode==ROTI_AUGMENT) &&
        azel[1 + i * 2] < opt->elmin)
      var[nv] *= 100.0;
    if (roti_trace) roti_trace->obs[i].after_scale=var[nv];
    if(g_equation_context&&i<MAXOBS)g_equation_context->equations[i].total_variance=var[nv];

    nv++;
  }

  /* RTKLIB pntpos does not run extra HVR outlier elimination in rescode(). */

  /* Keep real observations separate from artificial clock constraints. */
  spp_geometry_finalize(geometry, nv);
  spp_diag_set_geometry(diag, geometry);

  /* RTKLIB pntpos: constraints to avoid rank-deficient normal equations. */
  for (i = 0; i < 5; i++) {
    if (bObserved[i]) continue;
    v[nv] = 0.0;
    for (j = 0; j < NX_SPP; j++) H[j + nv * NX_SPP] = (j == i + 3) ? 1.0 : 0.0;
    var[nv++] = 0.01;
    if (obs_map) obs_map[nv - 1] = -1;
  }

  if (diag) {
    diag->nv = nv;
    diag->nx = *nx;
    diag->iter = iter;
  }

  return nv;
}
/* Position DOP with one independent clock column for every active time system. */
static int spp_multi_clock_pdop(const obsd_t *obs, const double *azel,
                                const int *vsat, int n,
                                const spp_geometry_t *geometry,
                                double *pdop)
{
  double *G = NULL, *Q = NULL, tr;
  int group_col[5] = {-1, -1, -1, -1, -1};
  int i, j, group, row = 0, nxg = 3;

  if (pdop) *pdop = 0.0;
  if (!obs || !azel || !vsat || !geometry || !pdop ||
      geometry->real_nv < geometry->effective_nx ||
      geometry->active_clocks <= 0) return 0;

  for (group = 0; group < 5; group++) {
    if (geometry->sys_count[group] > 0) group_col[group] = nxg++;
  }
  if (nxg != geometry->effective_nx) return 0;

  G = zeros(nxg, geometry->real_nv);
  Q = mat(nxg, nxg);
  if (!G || !Q) {
    free(G);
    free(Q);
    return 0;
  }

  for (i = 0; i < n && row < geometry->real_nv; i++) {
    double az, el, cosel;
    if (!vsat[i]) continue;
    az = azel[i * 2];
    el = azel[i * 2 + 1];
    if (!isfinite(az) || !isfinite(el)) break;
    group = spp_clock_group(satsys(obs[i].sat, NULL));
    if (group < 0 || group >= 5 || group_col[group] < 0) break;
    cosel = cos(el);
    G[0 + row * nxg] = cosel * sin(az);
    G[1 + row * nxg] = cosel * cos(az);
    G[2 + row * nxg] = sin(el);
    G[group_col[group] + row * nxg] = 1.0;
    row++;
  }
  if (row != geometry->real_nv) {
    free(G);
    free(Q);
    return 0;
  }

  matmul("NT", nxg, nxg, row, 1.0, G, G, 0.0, Q);
  if (matinv(Q, nxg)) {
    free(G);
    free(Q);
    return 0;
  }
  tr = Q[0] + Q[1 + nxg] + Q[2 + 2 * nxg];
  if (tr > 0.0 && isfinite(tr)) *pdop = sqrt(tr);

  for (j = 0; j < nxg * nxg; j++) {
    if (!isfinite(Q[j])) {
      *pdop = 0.0;
      break;
    }
  }
  free(G);
  free(Q);
  return *pdop > 0.0 && isfinite(*pdop);
}

/* validate solution ---------------------------------------------------------*/
static int valsol(const obsd_t *obs, const double *azel, const int *vsat, int n,
                  const prcopt_t *opt, const double *legacy_v,
                  const double *real_postfit, int nv, int nx,
                  const spp_geometry_t *geometry, spp_diag_t *diag,
                  char *msg, double dop[4])
{
  double azels[MAXOBS * 2], vv, multi_pdop = 0.0;
  int i, ns, dof;
  double elmin;

  if (spp_strict_multi_clock_quality(opt)) {
    if (!geometry || !real_postfit || geometry->real_nv <= 0) {
      sprintf(msg, "quality metadata unavailable");
      spp_diag_failure(diag, SPP_STAGE_INTEGRITY, SPP_FAILURE_UNDERDETERMINED);
      return 0;
    }
    dof = geometry->residual_dof;
    vv = dot(real_postfit, real_postfit, geometry->real_nv);
    if (diag) diag->postfit_chisq = vv;
    if (dof > 0) {
      double threshold = ionospp_chisq_threshold_001(dof);
      if (diag) diag->global_test_threshold = threshold;
      if (!isfinite(vv) || vv > threshold) {
        spp_diag_failure(diag, SPP_STAGE_INTEGRITY,
                         SPP_FAILURE_GLOBAL_TEST_FAILED);
        sprintf(msg, "postfit chi-square error dof=%d vv=%.1f cs=%.1f",
                dof, vv, threshold);
        return 0;
      }
    }
    if (!spp_multi_clock_pdop(obs, azel, vsat, n, geometry, &multi_pdop) ||
        (opt->maxgdop > 0.0 && multi_pdop > opt->maxgdop)) {
      if (diag) {
        diag->multi_pdop = multi_pdop;
        diag->reject_multi_pdop++;
      }
      spp_diag_failure(diag, SPP_STAGE_INTEGRITY,
                       SPP_FAILURE_PDOP_EXCEEDED);
      sprintf(msg, "multi-clock pdop error pdop=%.1f max=%.1f",
              multi_pdop, opt->maxgdop);
      return 0;
    }
    if (diag) diag->multi_pdop = multi_pdop;
  }

  /* Keep the traditional four-state DOP as the public compatibility output. */
  for (i = ns = 0; i < n; i++) {
    if (!vsat[i]) continue;
    azels[ns * 2] = azel[i * 2];
    azels[1 + ns * 2] = azel[1 + i * 2];
    ns++;
  }
  elmin = PPP_Glo.prcOpt_Ex.bElevCheckEx ? 0.0 : opt->elmin;
  dops(ns, azels, elmin, dop);
  if (diag) {
    diag->failure_stage = SPP_STAGE_NONE;
    diag->failure_code = SPP_FAILURE_NONE;
    diag->integrity_status = diag->robust_iterations > 0 ?
        SPP_INTEGRITY_ROBUST :
        (geometry->residual_dof > 0 ? SPP_INTEGRITY_MONITORED :
         SPP_INTEGRITY_UNMONITORED);
  }
  (void)legacy_v;
  (void)nv;
  (void)nx;
  return 1;
}

static int doppler_freq_index(const obsd_t *obs, const nav_t *nav, double *freq)
{
  int f, sat;

  if (!obs || !nav) return -1;
  sat = obs->sat;
  if (sat <= 0 || sat > MAXSAT) return -1;

  for (f = 0; f < NFREQ; f++) {
    double lam = nav->lam[sat - 1][f];
    if (lam <= 0.0 || !isfinite(lam)) continue;
    if (obs->D[f] == 0.0f || !isfinite((double)obs->D[f])) continue;
    if (freq) *freq = CLIGHT / lam;
    return f;
  }
  return -1;
}

static int count_doppler_candidates(const obsd_t *obs, int n, const double *rs,
                                    const nav_t *nav, const int *vsat,
                                    int *missing)
{
  int i, nvalid = 0, nmissing = 0;

  if (missing) *missing = 0;
  for (i = 0; i < n && i < MAXOBS; i++) {
    if (!vsat || !vsat[i]) continue;
    if (norm(rs + i * 6 + 3, 3) <= 0.0) continue;
    if (doppler_freq_index(obs + i, nav, NULL) >= 0) {
      nvalid++;
    }
    else {
      nmissing++;
    }
  }
  if (missing) *missing = nmissing;
  return nvalid;
}

static int resdop(const obsd_t *obs, int n, const double *rs, const double *dts,
                  const nav_t *nav, const double *rr, const double *x,
                  const double *azel, const int *vsat, double err_hz,
                  double *v, double *H, int *obs_index,
                  double *raw_rms, double *raw_max)
{
  double pos[3], E[9], a[3], e[3], vs[3], freq, sig, rate, prr, raw;
  double sum2 = 0.0, maxabs = 0.0;
  int i, j, f, nv = 0;

  if (raw_rms) *raw_rms = 0.0;
  if (raw_max) *raw_max = 0.0;
  if (!obs || !rs || !dts || !nav || !rr || !x || !azel || !vsat || !v || !H) {
    return 0;
  }

  ecef2pos(rr, pos);
  xyz2enu(pos, E);

  for (i = 0; i < n && i < MAXOBS; i++) {
    if (!vsat[i]) continue;
    if (norm(rs + i * 6 + 3, 3) <= 0.0) continue;
    if ((f = doppler_freq_index(obs + i, nav, &freq)) < 0) continue;

    a[0] = sin(azel[i * 2]) * cos(azel[1 + i * 2]);
    a[1] = cos(azel[i * 2]) * cos(azel[1 + i * 2]);
    a[2] = sin(azel[1 + i * 2]);
    matmul("TN", 3, 1, 3, 1.0, E, a, 0.0, e);

    for (j = 0; j < 3; j++) {
      vs[j] = rs[j + 3 + i * 6] - x[j];
    }

    rate = dot(vs, e, 3) +
           OMGE / CLIGHT * (rs[4 + i * 6] * rr[0] + rs[1 + i * 6] * x[0] -
                            rs[3 + i * 6] * rr[1] - rs[i * 6] * x[1]);

    prr = -(double)obs[i].D[f] * CLIGHT / freq;
    raw = prr - (rate + x[3] - CLIGHT * dts[1 + i * 2]);

    sig = (err_hz > 0.0 ? err_hz : 1.0) * CLIGHT / freq;
    sig /= MAX(sin(azel[1 + i * 2]), sin(10.0 * D2R));
    if (obs[i].SNR[f] > 0) {
      double cn0 = obs[i].SNR[f] * 0.25;
      sig *= pow(10.0, (45.0 - cn0) / 40.0);
    }
    sig = MAX(0.08, MIN(10.0, sig));
    if (sig <= 0.0 || !isfinite(sig)) sig = 1.0;

    v[nv] = raw / sig;
    for (j = 0; j < NX_DOP; j++) {
      H[j + nv * NX_DOP] = (j < 3 ? -e[j] : 1.0) / sig;
    }
    if (obs_index) obs_index[nv] = i;

    sum2 += raw * raw;
    if (fabs(raw) > maxabs) maxabs = fabs(raw);
    nv++;
  }

  if (nv > 0) {
    if (raw_rms) *raw_rms = sqrt(sum2 / nv);
    if (raw_max) *raw_max = maxabs;
  }
  return nv;
}

static int estvel(const obsd_t *obs, int n, const double *rs, const double *dts,
                  const nav_t *nav, const prcopt_t *opt, sol_t *sol,
                  const double *azel, const int *vsat, spp_diag_t *diag)
{
  double x[NX_DOP] = {0.0}, dx[NX_DOP], Q[NX_DOP * NX_DOP];
  double *v = NULL, *H = NULL, rms = 0.0, maxres = 0.0;
  int i, j, info, nv, missing = 0, avail, stat = 0;
  int obs_index[MAXOBS] = {0}, doppler_vsat[MAXOBS] = {0};
  int rejected = 0;

  if (!obs || n <= 0 || !rs || !dts || !nav || !opt || !sol || !azel || !vsat) {
    return 0;
  }

  avail = count_doppler_candidates(obs, n, rs, nav, vsat, &missing);
  if (diag) {
    diag->doppler_avail = avail;
    diag->doppler_used = 0;
    diag->doppler_missing = missing;
    diag->doppler_lsq_fail = 0;
    diag->doppler_status = avail > 0 ? SPP_DOPPLER_INSUFFICIENT : SPP_DOPPLER_UNAVAILABLE;
    diag->doppler_rms = 0.0;
    diag->doppler_max = 0.0;
  }

  if (avail < NX_DOP) {
    return 0;
  }
  for (i = 0; i < n && i < MAXOBS; i++) doppler_vsat[i] = vsat[i];

  v = mat(n, 1);
  H = mat(NX_DOP, n);
  if (!v || !H) {
    if (diag) diag->doppler_status = SPP_DOPPLER_LSQ_ERROR;
    free(v);
    free(H);
    return 0;
  }

  for (i = 0; i < MAXITR; i++) {
    nv = resdop(obs, n, rs, dts, nav, sol->rr, x, azel, doppler_vsat,
                opt->err[4], v, H, obs_index, &rms, &maxres);
    if (diag) {
      diag->doppler_used = nv;
      diag->doppler_rms = rms;
      diag->doppler_max = maxres;
    }
    if (nv < NX_DOP) {
      if (diag) diag->doppler_status = SPP_DOPPLER_INSUFFICIENT;
      break;
    }

    info = lsq(H, v, NX_DOP, nv, dx, Q);
    if (!info) {
      double qmin = 1E99, qmax = 0.0;
      for (j = 0; j < NX_DOP; j++) {
        double qjj = Q[j + j * NX_DOP];
        if (!isfinite(qjj) || qjj <= 0.0) {
          info = -1;
          break;
        }
        qmin = MIN(qmin, qjj);
        qmax = MAX(qmax, qjj);
      }
      if (!info && (qmin <= 0.0 || qmax / qmin > 1E12)) info = -1;
    }
    if (info) {
      if (diag) {
        diag->doppler_lsq_fail++;
        diag->doppler_status = SPP_DOPPLER_LSQ_ERROR;
      }
      break;
    }

    for (j = 0; j < NX_DOP; j++) x[j] += dx[j];
    if (norm(dx, NX_DOP) < 1E-6) {
      int worst = -1;
      double worst_normalized = 0.0;
      nv = resdop(obs, n, rs, dts, nav, sol->rr, x, azel, doppler_vsat,
                  opt->err[4], v, H, obs_index, &rms, &maxres);
      for (j = 0; j < nv; j++) {
        if (fabs(v[j]) > worst_normalized) {
          worst_normalized = fabs(v[j]);
          worst = j;
        }
      }
      if (worst >= 0 && worst_normalized > 4.5 && nv > NX_DOP &&
          rejected < 8) {
        doppler_vsat[obs_index[worst]] = 0;
        memset(x, 0, sizeof(x));
        rejected++;
        i = -1;
        continue;
      }
      if (nv >= NX_DOP) {
        sol->rr[3] = x[0];
        sol->rr[4] = x[1];
        sol->rr[5] = x[2];
        sol->dtr[5] = x[3] / CLIGHT;
        sol->qv[0] = (float)Q[0];
        sol->qv[1] = (float)Q[1 + NX_DOP];
        sol->qv[2] = (float)Q[2 + 2 * NX_DOP];
        sol->qv[3] = (float)Q[1];
        sol->qv[4] = (float)Q[2 + NX_DOP];
        sol->qv[5] = (float)Q[2];
        sol->qc[4] = (float)Q[3 + 3 * NX_DOP];
        if (diag) {
          diag->doppler_used = nv;
          diag->doppler_status =
              (rms <= 5.0 && maxres <= 15.0) ?
              SPP_DOPPLER_OK : SPP_DOPPLER_NO_CONVERGE;
          diag->doppler_rms = rms;
          diag->doppler_max = maxres;
        }
        stat = rms <= 5.0 && maxres <= 15.0;
      }
      break;
    }
  }

  if (!stat && i >= MAXITR && diag) {
    diag->doppler_status = SPP_DOPPLER_NO_CONVERGE;
  }

  free(v);
  free(H);
  return stat;
}

static int estpos_(int *bDeleted, double *x, int have_initial_position,
                   const obsd_t *obs, int n, const double *rs, const double *dts, const double *vare,
                   const int *svh, const nav_t *nav, const prcopt_t *opt, sol_t *sol, double *azel, int *vsat, double *resp, char *msg,
                   spp_diag_t *diag, const ionospp_iflc_plan_t *plans,
                   spp_geometry_t *last_geometry,
                   const double *robust_scale,
                   const ionospp_roti_input_t *roti,
                   ionospp_roti_trace_t *roti_trace)
{

  int i, j, k, info, stat = 0, nx, nv, bElevCVG, stalled = 0;
  double previous_cost[3]={0}, previous_step[3]={0};
  unsigned long long previous_mask[3]={0};
  double dx[NX_SPP], Q[NX_SPP * NX_SPP], dop[4] = {0}, *v, *H, *var, *postfit, sig, d0;
  int *obs_map = NULL;
  spp_geometry_t geometry;

  bElevCVG = have_initial_position;

  v = mat(n + 5, 1);
  H = mat(NX_SPP, n + 5);
  var = mat(n + 5, 1);
  postfit = mat(n + 5, 1);
  obs_map = (int *)malloc((size_t)(n + 5) * sizeof(*obs_map));
  if (!v || !H || !var || !postfit || !obs_map) {
    sprintf(msg, "position allocation error");
    free(v);
    free(H);
    free(var);
    free(postfit);
    free(obs_map);
    spp_diag_failure(diag, SPP_STAGE_ESTIMATION, SPP_FAILURE_LSQ_SINGULAR);
    return ESTPOS_FAILED;
  }
  if (diag) {
    diag->failure_stage = SPP_STAGE_NONE;
    diag->failure_code = SPP_FAILURE_NONE;
    diag->integrity_status = SPP_INTEGRITY_NOT_EVALUATED;
    diag->worst_sat = 0;
    diag->worst_standardized_residual = 0.0;
  }
  spp_geometry_reset(&geometry);

  for (i = 0; i < NX_SPP; i++)
    dx[i] = 0.0;

  for (i = 0; i < MAXITR; i++)
  {
    /* pseudorange residuals */

    nv = rescode(i, bElevCVG, obs, n, rs, dts, vare, svh, nav, x, opt,
                 v, H, var, azel, vsat, resp, &nx, bDeleted, diag, plans,
                 &geometry, robust_scale, obs_map, roti, roti_trace);
    if (roti_trace && nx==NX_SPP && nv>=0 && nv<=MAXOBS+5) {
      roti_trace->solver_nx=nx; roti_trace->solver_nv=nv;
      roti_trace->solver_real_nv=geometry.real_nv;
      memcpy(roti_trace->solver_x,x,nx*sizeof(double));
      memcpy(roti_trace->solver_h,H,nx*nv*sizeof(double));
      memcpy(roti_trace->solver_v,v,nv*sizeof(double));
      memcpy(roti_trace->solver_var,var,nv*sizeof(double));
      memcpy(roti_trace->solver_obs_map,obs_map,nv*sizeof(int));
    }
    if (last_geometry) *last_geometry = geometry;
    if(roti && roti->diagnostic && roti_trace)
      roti->diagnostic(roti->diagnostic_context,"EQUATION_ATTEMPT",roti_trace);

    if (spp_strict_multi_clock_quality(opt)) {
      if (geometry.real_nv < geometry.effective_nx) {
        if (diag && diag->iflc_plan_valid == 0 && diag->no_iflc_pair > 0 &&
            (opt->ionoopt == IONOOPT_IF12 ||
             opt->ionoopt == IONOOPT_IFLC_AUTO)) {
          spp_diag_failure(diag, SPP_STAGE_MEASUREMENT_MODEL,
                           SPP_FAILURE_IF_NO_PAIR);
          sprintf(msg,
                  "no usable IF pair plan=0 rejected=%d eph=%d bias=%d clock=%d var=%d",
                  diag->no_iflc_pair, diag->iflc_reject_no_eph,
                  diag->iflc_reject_missing_bias,
                  diag->iflc_reject_clock_ref,
                  diag->iflc_reject_variance);
          break;
        }
        if (diag) diag->reject_underdetermined++;
        spp_diag_failure(diag, SPP_STAGE_ESTIMATION,
                         SPP_FAILURE_UNDERDETERMINED);
        sprintf(msg, "underdetermined real=%d effective_nx=%d clocks=%d",
                geometry.real_nv, geometry.effective_nx,
                geometry.active_clocks);
        break;
      }
      if (geometry.active_clocks > 1 && geometry.residual_dof == 0) {
        if (geometry.max_sys_count >= 4 && geometry.dominant_group >= 0) {
          stat = ESTPOS_RETRY_SINGLE_SYSTEM;
          sprintf(msg, "single-system fallback group=%d count=%d",
                  geometry.dominant_group, geometry.max_sys_count);
        }
        else {
          if (diag) diag->reject_no_redundancy++;
          spp_diag_failure(diag, SPP_STAGE_INTEGRITY,
                           SPP_FAILURE_NO_REDUNDANCY);
          sprintf(msg,
                  "multi-system no redundancy real=%d effective_nx=%d G=%d R=%d E=%d C=%d",
                  geometry.real_nv, geometry.effective_nx,
                  geometry.sys_count[0], geometry.sys_count[1],
                  geometry.sys_count[2], geometry.sys_count[3]);
        }
        break;
      }
      if ((opt->ionoopt == IONOOPT_IF12 ||
           opt->ionoopt == IONOOPT_IFLC_AUTO) &&
          geometry.residual_dof < 1) {
        if (diag) diag->reject_no_redundancy++;
        spp_diag_failure(diag, SPP_STAGE_INTEGRITY,
                         SPP_FAILURE_NO_REDUNDANCY);
        sprintf(msg, "IF solution has no residual redundancy real=%d effective_nx=%d",
                geometry.real_nv, geometry.effective_nx);
        break;
      }
    }

    if (nv < nx)
    {
      sprintf(msg, "lack of valid sats ns=%d", nv);
      if (diag && diag->iflc_plan_valid == 0 && diag->no_iflc_pair > 0 &&
          (opt->ionoopt == IONOOPT_IF12 ||
           opt->ionoopt == IONOOPT_IFLC_AUTO)) {
        spp_diag_failure(diag, SPP_STAGE_MEASUREMENT_MODEL,
                         SPP_FAILURE_IF_NO_PAIR);
        sprintf(msg,
                "no usable IF pair plan=0 rejected=%d eph=%d bias=%d clock=%d var=%d",
                diag->no_iflc_pair, diag->iflc_reject_no_eph,
                diag->iflc_reject_missing_bias,
                diag->iflc_reject_clock_ref,
                diag->iflc_reject_variance);
      }
      else if (diag && diag->no_eph > 0) {
        spp_diag_failure(diag, SPP_STAGE_EPHEMERIS, SPP_FAILURE_NO_EPHEMERIS);
      }
      else if (diag && diag->no_iflc_pair > 0 &&
               (opt->ionoopt == IONOOPT_IF12 ||
                opt->ionoopt == IONOOPT_IFLC_AUTO)) {
        spp_diag_failure(diag, SPP_STAGE_MEASUREMENT_MODEL,
                         SPP_FAILURE_IF_NO_PAIR);
      }
      else {
        spp_diag_failure(diag, SPP_STAGE_ESTIMATION,
                         SPP_FAILURE_INSUFFICIENT_OBSERVATIONS);
      }

      break;
    }

    /* weight by variance */
    for (j = 0; j < nv; j++)
    {
      sig = sqrt(var[j]);
      v[j] /= sig;
      for (k = 0; k < nx; k++)
        H[k + j * nx] /= sig;
    }

    /* least square estimation */

    info = ionospp_qr_lsq(H, v, nx, nv, dx, Q);
    if(!info){
      double cost=0,step=norm(dx,nx);unsigned long long mask=1469598103934665603ULL;
      for(j=0;j<geometry.real_nv;j++){cost+=v[j]*v[j];mask=(mask^(unsigned)obs[obs_map[j]].sat)*1099511628211ULL;}
      stalled=i>=4&&mask==previous_mask[(i-2)%3]&&
          fabs(cost-previous_cost[(i-2)%3])<=1E-5*MAX(1.,cost)&&
          fabs(step-previous_step[(i-2)%3])<=1E-5*MAX(1.,step);
      previous_cost[i%3]=cost;previous_step[i%3]=step;previous_mask[i%3]=mask;
    }
    if(g_equation_context){
      if(g_equation_context->iteration_count<IONOSPP_SPP_TRACE_ITERATIONS){
        ionospp_spp_iteration_t *t=g_equation_context->iterations+g_equation_context->iteration_count++;
        memset(t,0,sizeof(*t));t->iteration=i;t->observations=geometry.real_nv;t->parameters=geometry.effective_nx;t->qr_status=info;
        for(j=0;j<geometry.real_nv;j++){
          t->weighted_cost+=v[j]*v[j];
          t->observation_mask=(t->observation_mask^((unsigned)obs[obs_map[j]].sat))*1099511628211ULL;
        }
        if(!info){t->position_step=norm(dx,3);for(j=3;j<nx;j++)t->clock_step=MAX(t->clock_step,fabs(dx[j]));}
      }else g_equation_context->iteration_truncated=1;
    }
    if (roti_trace) {
      roti_trace->solver_called=1; roti_trace->solver_info=info;
      if (!info && nx==NX_SPP) {
        memcpy(roti_trace->solver_dx,dx,nx*sizeof(double));
        memcpy(roti_trace->solver_q,Q,nx*nx*sizeof(double));
      }
    }

    if(roti && roti->diagnostic && roti_trace)
      roti->diagnostic(roti->diagnostic_context,"QR_OUTCOME",roti_trace);
    if (info)
    {
      sprintf(msg, "lsq error info=%d", info);
      spp_diag_failure(diag, SPP_STAGE_ESTIMATION,
                       SPP_FAILURE_LSQ_SINGULAR);
      sprintf(PPP_Glo.chMsg, "%s\n", msg);
      outDebug(OUTWIN, OUTFIL, OUTTIM);

      break;
    }

    d0 = norm(dx, nx);

    /* Apply position update */
    for (j = 0; j < nx; j++)
      x[j] += dx[j];
    bElevCVG = 1;

    /* Convergence (RTKLIB-style): stop only when the state update is sufficiently small. */
    if (d0 < 1E-4)
    {
      sol->type = 0;
      sol->time = timeadd(obs[0].time, -x[3] / CLIGHT);
      sol->dtr[0] = x[3] / CLIGHT; /* receiver clock bias (s) */
      sol->dtr[1] = x[4] / CLIGHT; /* glo-gps time offset (s) */
      sol->dtr[2] = x[5] / CLIGHT; /* gal-gps time offset (s) */
      sol->dtr[3] = x[6] / CLIGHT; /* bds-gps time offset (s) */
      sol->dtr[4] = x[7] / CLIGHT; /* QZSS-GPS receiver time/bias offset */
      sol->dtr[5] = 0.0;           /* receiver clock drift (s/s), set by Doppler */
      for (j = 0; j < 6; j++)
        sol->rr[j] = j < 3 ? x[j] : 0.0;
      for (j = 0; j < 6; j++)
        sol->qv[j] = 0.0f;
      for (j = 0; j < 3; j++)
        sol->qr[j] = (float)Q[j + j * NX_SPP];
      sol->qr[3] = (float)Q[1];          /* cov xy */
      sol->qr[4] = (float)Q[2 + NX_SPP]; /* cov yz */
      sol->qr[5] = (float)Q[2];          /* cov zx */
      for (j = 0; j < 4; j++) {
        int state_index = 3 + j;
        sol->qc[j] = state_index < nx ?
                     (float)Q[state_index + state_index * NX_SPP] : 0.0f;
      }
      sol->qc[4] = 0.0f;                 /* populated by Doppler WLS */
      sol->ns[0] = (unsigned char)nv;
      sol->rms = sol->dop[0] = sol->dop[1] = sol->dop[2] = sol->dop[3] = 0.0;

      /* Exact normalized post-fit residuals for real observations only. */
      for (j = 0; j < geometry.real_nv; j++) {
        postfit[j] = v[j];
        for (k = 0; k < nx; k++) {
          postfit[j] -= H[k + j * nx] * dx[k];
        }
        if (obs_map[j] >= 0 && obs_map[j] < n) {
          resp[obs_map[j]] = postfit[j] * sqrt(var[j]);
          if(g_equation_context){g_equation_context->equations[obs_map[j]].postfit_valid=1;
            g_equation_context->equations[obs_map[j]].postfit=resp[obs_map[j]];}
        }
      }

      /* validate solution */
      if ((stat = valsol(obs, azel, vsat, n, opt, v, postfit, nv, nx,
                         &geometry, diag, msg, dop)))
        sol->stat = SOLQ_SINGLE;
      else if (diag) {
        diag->valsol_fail++;
        if (diag->failure_code == SPP_FAILURE_GLOBAL_TEST_FAILED && geometry.residual_dof<2) {
          /* Rank-one residuals can detect a fault but cannot identify its
           * satellite from studentized magnitudes. Never manufacture FDE. */
          diag->worst_sat=0;diag->worst_standardized_residual=0;
          spp_diag_failure(diag,SPP_STAGE_INTEGRITY,SPP_FAILURE_DETECTED_NOT_IDENTIFIABLE);
          snprintf(msg,256,"global residual anomaly, not identifiable: real=%d parameters=%d dof=%d",
                   geometry.real_nv,geometry.effective_nx,geometry.residual_dof);
        }
        else if (diag->failure_code == SPP_FAILURE_GLOBAL_TEST_FAILED) {
          int worst_row = -1;
          double worst = 0.0;
          for (j = 0; j < geometry.real_nv; j++) {
            double leverage = 0.0, studentized;
            if (obs_map[j] < 0 || obs_map[j] >= n) continue;
            for (k = 0; k < nx; k++) {
              int q;
              double hq = 0.0;
              for (q = 0; q < nx; q++) {
                hq += Q[k + q * nx] * H[q + j * nx];
              }
              leverage += H[k + j * nx] * hq;
            }
            studentized = fabs(postfit[j]) /
                sqrt(MAX(1.0 - MIN(MAX(leverage, 0.0), 0.95), 0.05));
            if (studentized > worst) {
              worst = studentized;
              worst_row = j;
            }
          }
          if (worst_row >= 0) {
            diag->worst_standardized_residual = worst;
            diag->worst_sat = obs[obs_map[worst_row]].sat;
            stat = ESTPOS_RETRY_ROBUST;
          }
        }
      }

      sol->dop[0] = dop[0];
      sol->dop[1] = dop[1];
      sol->dop[2] = dop[2];
      sol->dop[3] = dop[3];

      break;
    }
  }
  if (i >= MAXITR)
  {
    sprintf(msg, "iteration divergent i=%d", i);
    spp_diag_failure(diag, SPP_STAGE_ESTIMATION,
                     SPP_FAILURE_ITERATION_DIVERGED);

    /* A two-cycle caused by a gross range may never reach valsol(), so the
     * usual bounded IGG3 retry was previously unreachable. A failed nonlinear
     * solve is NOT accepted here. Only a stable/two-cycle last equation set,
     * sufficient residual redundancy and a gross studentized postfit residual
     * may enter the SAME robust retry; the final solve must still converge and
     * pass all original tests. Scientific replacement-weight paths are intact. */
    if(stalled&&have_initial_position&&!roti&&diag&&geometry.residual_dof>=2){
      double cost=0,worst=0;int row=-1;
      for(j=0;j<geometry.real_nv;j++){
        double leverage=0,hq,t;
        postfit[j]=v[j];
        for(k=0;k<nx;k++)postfit[j]-=H[k+j*nx]*dx[k];
        cost+=postfit[j]*postfit[j];
        for(k=0;k<nx;k++){
          int q;hq=0;for(q=0;q<nx;q++)hq+=Q[k+q*nx]*H[q+j*nx];
          leverage+=H[k+j*nx]*hq;
        }
        t=fabs(postfit[j])/sqrt(MAX(1.-MIN(MAX(leverage,0.),.95),.05));
        if(isfinite(t)&&t>worst){worst=t;row=j;}
      }
      if(isfinite(cost)&&cost>ionospp_chisq_threshold_001(geometry.residual_dof)&&
         row>=0&&worst>SPP_ROBUST_K1){
        diag->worst_sat=obs[obs_map[row]].sat;diag->worst_standardized_residual=worst;
        diag->postfit_chisq=cost;diag->global_test_threshold=ionospp_chisq_threshold_001(geometry.residual_dof);
        spp_diag_failure(diag,SPP_STAGE_INTEGRITY,SPP_FAILURE_GLOBAL_TEST_FAILED);
        snprintf(msg,256,"stalled nonlinear solve: bounded robust retry sat=%d t=%.2f",diag->worst_sat,worst);
        if(g_equation_context&&g_equation_context->iteration_count>0)
          g_equation_context->iterations[g_equation_context->iteration_count-1].stalled_recovery=1;
        stat=ESTPOS_RETRY_ROBUST;
      }
    }

  }

  free(v);
  free(H);
  free(var);
  free(postfit);
  free(obs_map);
  return stat;
}

/* estimate receiver position ------------------------------------------------*/
static int estpos(const obsd_t *obs, int nobs, const double *rs, const double *dts, const double *vare, const int *svh,
                  const nav_t *nav, const prcopt_t *opt, sol_t *sol, double *azel, int *vsat, double *resp, char *msg,
                  spp_diag_t *diag, const ionospp_iflc_plan_t *plans,
                  const ionospp_roti_input_t *roti,
                  ionospp_roti_trace_t *roti_trace)
{
  int bDeleted[MAXSAT];
  int i, sat, stat, have_initial_position = 0, robust_iter = 0;
  int hard_excluded = 0;
  double x[NX_SPP] = {0}, x_seed[NX_SPP];
  double robust_scale[MAXOBS];
  sol_t sol_seed;
  spp_geometry_t geometry;

  /* Initialize bDeleted array - all satellites are available by default */
  for (i = 0; i < MAXSAT; i++) bDeleted[i] = 1;
  for (i = 0; i < MAXOBS; i++) robust_scale[i] = 1.0;

  /* RTKLIB-like initialization: use approximate receiver position if available */
  if (norm(sol->rr, 3) > 100.0) {
    for (i = 0; i < 3; i++) x[i] = sol->rr[i];
    have_initial_position = 1;
  }
  else if (PPP_Glo.crdTrue[0] != 0.0) {
    for (i = 0; i < 3; i++) x[i] = PPP_Glo.crdTrue[i];
    have_initial_position = 1;
  }
  else {
    /* Use earth-surface-scale ECEF initial value to avoid near-origin divergence */
    x[0] = 0.0;
    x[1] = 0.0;
    x[2] = WGS84_A;
  }

  sol->time = obs[0].time;
  memcpy(x_seed, x, sizeof(x_seed));
  sol_seed = *sol;
  spp_geometry_reset(&geometry);

  stat = estpos_(bDeleted, x, have_initial_position,
                 obs, nobs, rs, dts, vare, svh, nav, opt,
                 sol, azel, vsat, resp, msg, diag, plans, &geometry,
                 robust_scale, roti, roti_trace);

  for (;;) {
    if (stat == ESTPOS_OK) return 1;

    if (stat == ESTPOS_RETRY_SINGLE_SYSTEM) {
      /* 4 GPS + one singleton-clock constellation is not an integrity gain. */
      if (geometry.dominant_group < 0 || geometry.max_sys_count < 4) return 0;
      for (i = 0; i < MAXSAT; i++) bDeleted[i] = 0;
      for (i = 0; i < nobs; i++) {
        sat = obs[i].sat;
        if (sat <= 0 || sat > MAXSAT) continue;
        if (spp_clock_group(satsys(sat, NULL)) == geometry.dominant_group) {
          bDeleted[sat - 1] = 1;
        }
      }
      if (diag) diag->single_system_fallback++;
    }
    else if (stat == ESTPOS_RETRY_ROBUST) {
      if(roti && ionospp_roti_is_weighting_profile(roti->weight_profile) && roti->mode==ROTI_AUGMENT)return 0;
      int obs_index = -1;
      double t, scale = 1.0;
      ionospp_igg3_action_t robust_action;
      if (!diag || robust_iter >= SPP_ROBUST_MAX_ITER || diag->worst_sat <= 0) {
        spp_diag_failure(diag, SPP_STAGE_INTEGRITY,
                         SPP_FAILURE_ROBUST_EXHAUSTED);
        sprintf(msg, "robust integrity exhausted iterations=%d", robust_iter);
        return 0;
      }
      for (i = 0; i < nobs && i < MAXOBS; i++) {
        if (obs[i].sat == diag->worst_sat) { obs_index = i; break; }
      }
      if (obs_index < 0) {
        spp_diag_failure(diag, SPP_STAGE_INTEGRITY,
                         SPP_FAILURE_ROBUST_EXHAUSTED);
        return 0;
      }
      t = diag->worst_standardized_residual;
      robust_action = ionospp_igg3_action(t, SPP_ROBUST_K0, SPP_ROBUST_K1);
      if (robust_action == IONOSPP_IGG3_KEEP) {
        /*
         * The global statistic can fail because several small residuals or an
         * optimistic stochastic model accumulate. IGG3 does not identify an
         * outlier in that case, so do not manufacture one by deleting the
         * largest still-nominal row.
         */
        spp_diag_failure(diag, SPP_STAGE_INTEGRITY,
                         SPP_FAILURE_GLOBAL_TEST_FAILED);
        sprintf(msg, "global test failed without IGG3 outlier worst_sat=%d t=%.2f",
                diag->worst_sat, t);
        return 0;
      }
      robust_iter++;
      diag->robust_iterations = robust_iter;
      if (robust_action == IONOSPP_IGG3_EXCLUDE ||
          robust_scale[obs_index] >= 100.0) {
        if (hard_excluded >= SPP_ROBUST_MAX_EXCLUDE) {
          spp_diag_failure(diag, SPP_STAGE_INTEGRITY,
                           SPP_FAILURE_ROBUST_EXHAUSTED);
          sprintf(msg, "robust exclusion limit reached worst_sat=%d t=%.2f",
                  diag->worst_sat, t);
          return 0;
        }
        bDeleted[diag->worst_sat - 1] = 0;
        if (hard_excluded < 4) diag->excluded_sats[hard_excluded] = diag->worst_sat;
        hard_excluded++;
        diag->robust_excluded = hard_excluded;
      }
      else {
        /* IGG3 equivalent-weight inflation in the transition region. */
        scale = ionospp_igg3_variance_scale(t, SPP_ROBUST_K0,
                                            SPP_ROBUST_K1);
        robust_scale[obs_index] *= MIN(MAX(scale, 1.0), 1000.0);
        diag->robust_downweighted++;
      }
    }
    else {
      return 0;
    }

    *sol = sol_seed;
    memcpy(x, x_seed, sizeof(x));
    memset(azel, 0, (size_t)nobs * 2U * sizeof(*azel));
    memset(vsat, 0, (size_t)nobs * sizeof(*vsat));
    memset(resp, 0, (size_t)nobs * sizeof(*resp));
    spp_geometry_reset(&geometry);
    stat = estpos_(bDeleted, x, have_initial_position,
                   obs, nobs, rs, dts, vare, svh, nav, opt,
                   sol, azel, vsat, resp, msg, diag, plans, &geometry,
                   robust_scale, roti, roti_trace);
  }
}
static int estpos(const obsd_t *obs, int nobs, const double *rs, const double *dts,
                  const double *vare, const int *svh, const nav_t *nav,
                  const prcopt_t *opt, sol_t *sol, double *azel, int *vsat,
                  double *resp, char *msg, spp_diag_t *diag,
                  const ionospp_iflc_plan_t *plans,
                  const ionospp_roti_input_t *roti,
                  ionospp_roti_trace_t *roti_trace);
// static int estpos(const obsd_t *obs, int n, const double *rs, const double *dts, const double *vare, const nav_t *nav, const prcopt_t *opt, sol_t *sol, double *azel, int *vsat, double *resp, char *msg);

/* single-point positioning ----------------------------------------------------
 * compute receiver position, velocity, clock bias by single-point positioning
 * with pseudorange and doppler observables
 * args   : obsd_t *obs      I   observation data
 *          int    n         I   number of observation data
 *          nav_t  *nav      I   navigation data
 *          prcopt_t *opt    I   processing options
 *          sol_t  *sol      IO  solution
 *          double *azel     IO  azimuth/elevation angle (rad) (NULL: no output)
 *          ssat_t *ssat     IO  satellite status              (NULL: no output)
 *          char   *msg      O   error message for error exit
 * return : status(1:ok,0:error)
 * notes  : assuming sbas-gps, galileo-gps, qzss-gps, compass-gps time offset and
 *          receiver bias are negligible (only involving glonass-gps time offset
 *          and receiver bias)
 *-----------------------------------------------------------------------------*/
static int spp_core(const obsd_t *obs, int n, const nav_t *nav,
                    const prcopt_t *opt, sol_t *sol, double *azel,
                    ssat_t *ssat, char *msg,
                    ionospp_spp_context_t *context,
                    const ionospp_roti_input_t *roti,
                    ionospp_roti_trace_t *roti_trace)
{
  prcopt_t *opt_ = NULL;
  double *rs = NULL, *dts = NULL, *var = NULL, *azel_ = NULL, *resp = NULL;
  int *vsat = NULL, *svh = NULL;
  ionospp_iflc_plan_t *plans = NULL;
  int i, sat, sys, stat = 0;
  const ionospp_iflc_plan_t *active_plans = NULL;
  int selector_domain = context ? context->selector_domain :
                        IONOSPP_SPP_DOMAIN_POSTPROCESSED;

  if (roti_trace) {
    memset(roti_trace,0,sizeof(*roti_trace));
    memcpy(roti_trace->seed,sol->rr,3*sizeof(double));
    roti_trace->n=n;
    for(i=0;i<n && i<MAXOBS;i++) {
      roti_trace->obs[i].g=1;roti_trace->obs[i].row=-1;
    }
  }
  sol->stat = SOLQ_NONE;

  if (n <= 0 || n > MAXOBS)
  {
    snprintf(msg, 256, "invalid observation count: %d (max=%d)", n, MAXOBS);
    spp_diag_reset((gtime_t){0}, opt ? opt->ionoopt : IONOOPT_OFF, n);
    strncpy(g_spp_diag.msg, msg, sizeof(g_spp_diag.msg) - 1);
    return 0;
  }

  opt_ = (prcopt_t *)malloc(sizeof(*opt_));
  if (!opt_) {
    snprintf(msg, 256, "SPP option allocation failed");
    spp_diag_reset(obs[0].time, opt ? opt->ionoopt : IONOOPT_OFF, n);
    g_spp_diag.failure_stage = SPP_STAGE_ESTIMATION;
    g_spp_diag.failure_code = SPP_FAILURE_LSQ_SINGULAR;
    g_spp_diag.integrity_status = SPP_INTEGRITY_FAILED;
    strncpy(g_spp_diag.msg, msg, sizeof(g_spp_diag.msg) - 1);
    goto cleanup;
  }
  *opt_ = opt ? *opt : prcopt_default;

  spp_diag_reset(obs[0].time, opt_->ionoopt, n);
  if(opt_->ionoopt==IONOOPT_KLOBUCHAR&&
     !ionospp_klobuchar_input_ready(nav,obs,n,opt_->navsys,sol->rr)) {
    char availability[256];
    ionospp_ion_describe(nav,SYS_GPS,ION_RECORD_KLOB,0,obs[0].time,availability,sizeof(availability));
    snprintf(msg,256,"GPS broadcast ionosphere parameters unavailable: %.180s",availability);
    g_spp_diag.failure_stage=SPP_STAGE_IONOSPHERE;
    g_spp_diag.failure_code=SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
    g_spp_diag.integrity_status=SPP_INTEGRITY_FAILED;
    strncpy(g_spp_diag.msg,msg,sizeof(g_spp_diag.msg)-1);
    if(context){memset(context,0,sizeof(*context));context->selector_domain=selector_domain;}
    if(ssat)memset(ssat,0,MAXSAT*sizeof(*ssat));
    goto cleanup;
  }
  if (context) {
    memset(context, 0, sizeof(*context));
    context->selector_domain = selector_domain;
  }

  rs = mat(6, n);
  dts = mat(2, n);
  var = mat(1, n);
  azel_ = zeros(2, n);
  resp = mat(1, n);
  vsat = (int *)calloc((size_t)n, sizeof(*vsat));
  svh = (int *)calloc((size_t)n, sizeof(*svh));
  plans = (ionospp_iflc_plan_t *)calloc((size_t)n, sizeof(*plans));
  if (!rs || !dts || !var || !azel_ || !resp || !vsat || !svh || !plans) {
    snprintf(msg, 256, "SPP workspace allocation failed for %d observations", n);
    g_spp_diag.failure_stage = SPP_STAGE_ESTIMATION;
    g_spp_diag.failure_code = SPP_FAILURE_LSQ_SINGULAR;
    g_spp_diag.integrity_status = SPP_INTEGRITY_FAILED;
    strncpy(g_spp_diag.msg, msg, sizeof(g_spp_diag.msg) - 1);
    goto cleanup;
  }

  /*
   * Align with RTKLIB pntpos behavior:
   * only force broadcast-iono / saas-trop when called from non-single modes.
   */
  if (opt_->mode != PMODE_SINGLE) {
    opt_->tropopt = TROPOPT_SAAS;
  }

  /* Freeze pair/navigation/bias selection before computing satellite states. */
  if (opt_->ionoopt == IONOOPT_IF12 || opt_->ionoopt == IONOOPT_IFLC_AUTO) {
    ionospp_iflc_build_epoch(obs,n,nav,opt_,selector_domain,plans);
    for (i = 0; i < n && i < MAXOBS; i++) {
      spp_diag_note_iflc_plan(obs + i, plans + i, &g_spp_diag);
    }
    active_plans = plans;
    ionospp_satposs_with_plans(obs[0].time, obs, n, nav, opt_->sateph,
                               plans, rs, dts, var, svh);
  }
  else if (opt_->sateph == EPHOPT_BRDC) {
    if(selector_domain==IONOSPP_SPP_DOMAIN_REALTIME)
      ionospp_single_build_epoch_geometry(obs,n,nav,opt_,sol->rr,plans);
    else ionospp_single_build_epoch_domain(obs,n,nav,opt_,selector_domain,plans);
    active_plans=plans;
    ionospp_satposs_with_plans(obs[0].time,obs,n,nav,opt_->sateph,
                               plans,rs,dts,var,svh);
  }
  else {
    ionospp_sat_states_from_pseudorange(obs[0].time, obs, n, nav, opt_->sateph,
                   rs, dts, var, svh);
  }
  for (i = 0; i < n; i++) {
    if (active_plans && i < MAXOBS && !active_plans[i].valid) {
      int pair_sys = satsys(obs[i].sat, NULL);
      g_spp_diag.no_iflc_pair++;
      spp_diag_inc_sys(pair_sys,
                       &g_spp_diag.no_iflc_pair_gps, &g_spp_diag.no_iflc_pair_glo,
                       &g_spp_diag.no_iflc_pair_gal, &g_spp_diag.no_iflc_pair_bds,
                       &g_spp_diag.no_iflc_pair_qzs);
      if (active_plans[i].reject == IONOSPP_IFLC_REJECT_NO_EPHEMERIS) {
        g_spp_diag.no_eph++;
        spp_diag_inc_sys(pair_sys,
                         &g_spp_diag.no_eph_gps, &g_spp_diag.no_eph_glo,
                         &g_spp_diag.no_eph_gal, &g_spp_diag.no_eph_bds,
                         &g_spp_diag.no_eph_qzs);
      }
      continue;
    }
    if (norm(rs + i * 6, 3) <= 0.0) {
      int eph_sys = satsys(obs[i].sat, NULL);
      g_spp_diag.no_eph++;
      spp_diag_inc_sys(eph_sys,
                       &g_spp_diag.no_eph_gps, &g_spp_diag.no_eph_glo, &g_spp_diag.no_eph_gal,
                       &g_spp_diag.no_eph_bds, &g_spp_diag.no_eph_qzs);
    }
  }

  

  /* estimate receiver position with pseudorange */

  stat = estpos(obs, n, rs, dts, var, svh, nav, opt_, sol, azel_,
                vsat, resp, msg, &g_spp_diag, active_plans, roti, roti_trace);
  if (stat) {
    estvel(obs, n, rs, dts, nav, opt_, sol, azel_, vsat, &g_spp_diag);
  }
  g_spp_diag.stat = stat;
  strncpy(g_spp_diag.msg, msg, sizeof(g_spp_diag.msg) - 1);

  if (azel)
  {
    for (i = 0; i < n * 2; i++)
      azel[i] = azel_[i];
  }
  for (i = 0; i < NSYS_USED; i++)
    sol->ns[i] = 0;

  if (ssat)
  {
    for (i = 0; i < MAXSAT; i++)
    {
      ssat[i].vs = 0;
      ssat[i].azel[0] = ssat[i].azel[1] = 0.0;
      ssat[i].resp_pos[0] = ssat[i].resc_pos[0] = 0.0;
      ssat[i].snr[0] = 0;
    }
  }

  for (i = 0; i < n; i++)
  {
    if (!vsat[i])
      continue;
    sat = obs[i].sat;
    if (sat <= 0 || sat > MAXSAT)
      continue;
    sys = PPP_Glo.sFlag[sat - 1].sys;
    if (ssat) {
      ssat[sat - 1].vs = 1;
      ssat[sat - 1].azel[0] = azel_[i * 2];
      ssat[sat - 1].azel[1] = azel_[1 + i * 2];
      ssat[sat - 1].resp_pos[0] = resp[i];
      ssat[sat - 1].snr[0] = obs[i].SNR[0];
    }
    if(active_plans){
      if(active_plans[i].quality_flags&NAVQ_ENGINEERING){
        g_spp_diag.engineering_nav_used++;
        g_spp_diag.integrity_status=SPP_INTEGRITY_UNMONITORED;
      }
      if(active_plans[i].bias_sources&IONOSPP_BIAS_SRC_RECEIVER_MODEL)g_spp_diag.receiver_bias_used++;
      if(active_plans[i].bias_sources&IONOSPP_BIAS_SRC_REFERENCE_BRIDGE)g_spp_diag.reference_bridge_used++;
    }

    if (sys == SYS_GPS) {
      sol->ns[0]++;
      g_spp_diag.used_gps++;
    }
    else if (sys == SYS_GLO) {
      sol->ns[1]++;
      g_spp_diag.used_glo++;
    }
    else if (sys == SYS_CMP) {
      sol->ns[2]++;
      g_spp_diag.used_bds++;
    }
    else if (sys == SYS_GAL) {
      sol->ns[3]++;
      g_spp_diag.used_gal++;
    }
    else if (sys == SYS_QZS) {
      sol->ns[4]++;
      g_spp_diag.used_qzs++;
    }
    else
    {
      sprintf(PPP_Glo.chMsg, "*** WARNING: unsupported satellite system %d %d!\n", sys, sat);
      outDebug(OUTWIN, OUTFIL, OUTTIM);
    }
  }

  if (context) {
    int count = MIN(n, MAXOBS);
    context->n = count;
    memcpy(context->plans, plans, (size_t)count * sizeof(plans[0]));
    memcpy(context->rs, rs, (size_t)count * 6U * sizeof(double));
    memcpy(context->dts, dts, (size_t)count * 2U * sizeof(double));
    memcpy(context->vare, var, (size_t)count * sizeof(double));
    memcpy(context->svh, svh, (size_t)count * sizeof(int));
  }

cleanup:
  free(rs);
  free(dts);
  free(var);
  free(azel_);
  free(resp);
  free(vsat);
  free(svh);
  free(plans);
  free(opt_);
  return stat;
}

extern int spp(const obsd_t *obs, int n, const nav_t *nav, const prcopt_t *opt,
               sol_t *sol, double *azel, ssat_t *ssat, char *msg)
{
  return spp_core(obs, n, nav, opt, sol, azel, ssat, msg, NULL, NULL, NULL);
}

extern int spp_with_context(const obsd_t *obs, int n, const nav_t *nav,
                            const prcopt_t *opt, sol_t *sol, double *azel,
                            ssat_t *ssat, char *msg,
                            ionospp_spp_context_t *context)
{
  ionospp_spp_context_t *previous=g_equation_context;
  int status;
  g_equation_context=context;
  status=spp_core(obs, n, nav, opt, sol, azel, ssat, msg, context, NULL, NULL);
  g_equation_context=previous;
  return status;
}

/* Explicit post-processing entry; realtime and old batch calls pass NULL. */
int spp_with_roti(const obsd_t *obs,int n,const nav_t *nav,
                  const prcopt_t *opt,sol_t *sol,double *azel,ssat_t *ssat,
                  char *msg,ionospp_spp_context_t *context,
                  const ionospp_roti_input_t *input,ionospp_roti_trace_t *trace)
{
  if(input && !ionospp_roti_weight_supported(input->weight_profile)){snprintf(msg,256,"Unsupported ROTI weight profile");return 0;}
  if (!input || input->mode==ROTI_OFF)
    return spp_with_context(obs,n,nav,opt,sol,azel,ssat,msg,context);
  if (opt->ionoopt!=IONOOPT_IF12 || input->n!=n || !input->samples ||
      (input->mode!=ROTI_MONITOR && input->mode!=ROTI_AUGMENT) ||
      (input->weight_profile==ROTI_WEIGHT_NONE && input->mode!=ROTI_MONITOR)) {
    snprintf(msg,256,"ROTI requires IF12 and a matching frozen epoch");return 0;
  }
  return spp_core(obs,n,nav,opt,sol,azel,ssat,msg,context,input,trace);
}
