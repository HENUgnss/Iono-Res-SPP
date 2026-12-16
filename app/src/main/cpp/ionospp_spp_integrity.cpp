#include "ionospp_spp_integrity.h"
#include "ionospp_spp_outcome.h"
#include "ionospp_gnss.h"
#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

ionospp_spp_outcome_t *ionospp_spp_outcome_save(const sol_t *sol,const spp_diag_t *diag,
        const ionospp_spp_context_t *context,const ssat_t *ssat,const double *azel,int n,const char *msg) {
    ionospp_spp_outcome_t *s;
    if(!sol||!diag||!context||!ssat||!azel||n<0||n>MAXOBS)return NULL;
    s=(ionospp_spp_outcome_t*)calloc(1,sizeof(*s));if(!s)return NULL;
    s->sol=*sol;s->diag=*diag;s->context=*context;
    memcpy(s->ssat,ssat,sizeof(s->ssat));memcpy(s->azel,azel,n*2*sizeof(double));
    if(msg)snprintf(s->msg,sizeof(s->msg),"%s",msg);return s;
}
void ionospp_spp_outcome_restore(const ionospp_spp_outcome_t *s,sol_t *sol,spp_diag_t *diag,
        ionospp_spp_context_t *context,ssat_t *ssat,double *azel,int n,char *msg) {
    if(!s||n<0||n>MAXOBS)return;
    *sol=s->sol;*diag=s->diag;*context=s->context;
    memcpy(ssat,s->ssat,sizeof(s->ssat));memcpy(azel,s->azel,n*2*sizeof(double));
    if(msg)memcpy(msg,s->msg,sizeof(s->msg));
}
int ionospp_spp_used_satellites(const ssat_t *ssat,char *out,int size) {
    int sat,used=0,count=0;if(!out||size<=0)return -1;out[0]=0;if(!ssat)return 0;
    for(sat=1;sat<=MAXSAT;sat++)if(ssat[sat-1].vs){
        char id[8];int written;satno2id(sat,id);
        written=snprintf(out+used,size-used,"%s%s",count?",":"",id);
        if(written<0||written>=size-used){out[0]=0;return -1;}used+=written;count++;
    }return count;
}

double ionospp_chisq_threshold_001(int dof)
{
    if (dof <= 0) return 0.0;
    if (dof <= 100) return chisqr[dof - 1];
    /* Wilson-Hilferty approximation for the 0.999 quantile. */
    return dof * pow(1.0 - 2.0 / (9.0 * dof) +
                     3.0902323061678132 * sqrt(2.0 / (9.0 * dof)), 3.0);
}

ionospp_igg3_action_t ionospp_igg3_action(double normalized_residual,
                                          double k0, double k1)
{
    double t = fabs(normalized_residual);
    if (!isfinite(t) || !isfinite(k0) || !isfinite(k1) ||
        k0 <= 0.0 || k1 <= k0) {
        return IONOSPP_IGG3_EXCLUDE;
    }
    if (t <= k0) return IONOSPP_IGG3_KEEP;
    if (t < k1) return IONOSPP_IGG3_DOWNWEIGHT;
    return IONOSPP_IGG3_EXCLUDE;
}

double ionospp_igg3_variance_scale(double normalized_residual,
                                   double k0, double k1)
{
    double t = fabs(normalized_residual);
    double scale;
    if (ionospp_igg3_action(t, k0, k1) != IONOSPP_IGG3_DOWNWEIGHT) {
        return 1.0;
    }
    scale = (t / k0) * pow((k1 - k0) / (k1 - t), 2.0);
    return isfinite(scale) && scale > 1.0 ? scale : 1.0;
}

ionospp_if_guard_class_t ionospp_if_solution_separation_classify(
        const double *if_ecef, const double *guard_ecef,
        ionospp_if_separation_t *separation)
{
    double pos[3], delta[3];
    double sin_lat, cos_lat, sin_lon, cos_lon;
    ionospp_if_separation_t local;
    int i;

    if (!if_ecef || !guard_ecef || !separation) {
        return IONOSPP_IF_GUARD_HARD;
    }
    memset(&local, 0, sizeof(local));
    for (i = 0; i < 3; i++) {
        if (!isfinite(if_ecef[i]) || !isfinite(guard_ecef[i])) {
            *separation = local;
            return IONOSPP_IF_GUARD_HARD;
        }
        delta[i] = if_ecef[i] - guard_ecef[i];
    }
    ecef2pos(guard_ecef, pos);
    if (!isfinite(pos[0]) || !isfinite(pos[1])) {
        *separation = local;
        return IONOSPP_IF_GUARD_HARD;
    }
    sin_lat = sin(pos[0]);
    cos_lat = cos(pos[0]);
    sin_lon = sin(pos[1]);
    cos_lon = cos(pos[1]);
    local.east_m = -sin_lon * delta[0] + cos_lon * delta[1];
    local.north_m = -sin_lat * cos_lon * delta[0]
                  - sin_lat * sin_lon * delta[1] + cos_lat * delta[2];
    local.up_m = cos_lat * cos_lon * delta[0]
               + cos_lat * sin_lon * delta[1] + sin_lat * delta[2];
    local.horizontal_m = hypot(local.east_m, local.north_m);
    local.distance_3d_m = hypot(local.horizontal_m, local.up_m);
    *separation = local;
    if (!isfinite(local.horizontal_m) || !isfinite(local.up_m) ||
        !isfinite(local.distance_3d_m)) return IONOSPP_IF_GUARD_HARD;
    if (local.horizontal_m > IONOSPP_IF_GUARD_HORIZONTAL_HARD_M ||
        fabs(local.up_m) > IONOSPP_IF_GUARD_VERTICAL_HARD_M ||
        local.distance_3d_m > IONOSPP_IF_GUARD_3D_HARD_M) {
        return IONOSPP_IF_GUARD_HARD;
    }
    if (local.horizontal_m > IONOSPP_IF_GUARD_HORIZONTAL_SOFT_M ||
        fabs(local.up_m) > IONOSPP_IF_GUARD_VERTICAL_SOFT_M ||
        local.distance_3d_m > IONOSPP_IF_GUARD_3D_SOFT_M) {
        return IONOSPP_IF_GUARD_SOFT;
    }
    return IONOSPP_IF_GUARD_PASS;
}

int ionospp_if_solution_separation(const double *if_ecef,
                                   const double *guard_ecef,
                                   ionospp_if_separation_t *separation)
{
    ionospp_if_guard_class_t classification =
            ionospp_if_solution_separation_classify(if_ecef, guard_ecef,
                                                     separation);
    return classification == IONOSPP_IF_GUARD_PASS ||
           classification == IONOSPP_IF_GUARD_SOFT;
}

int ionospp_qr_lsq(const double *A, const double *y, int n, int m,
                   double *x, double *Q)
{
    double *B = NULL, *rhs = NULL, *norms = NULL, *invR = NULL;
    double leading = 0.0, rank_tol;
    int *perm = NULL;
    int i, j, k, p;
    int status = -1;

    if (!A || !y || !x || !Q || n <= 0 || m < n) return -1;
    B = (double *)calloc((size_t)m * (size_t)n, sizeof(*B));
    rhs = (double *)malloc((size_t)m * sizeof(*rhs));
    norms = (double *)malloc((size_t)n * sizeof(*norms));
    invR = (double *)calloc((size_t)n * (size_t)n, sizeof(*invR));
    perm = (int *)malloc((size_t)n * sizeof(*perm));
    if (!B || !rhs || !norms || !invR || !perm) goto cleanup;

    for (i = 0; i < m; i++) {
        rhs[i] = y[i];
        for (j = 0; j < n; j++) B[i * n + j] = A[j + i * n];
    }
    for (j = 0; j < n; j++) {
        double ss = 0.0;
        perm[j] = j;
        for (i = 0; i < m; i++) ss += B[i * n + j] * B[i * n + j];
        norms[j] = ss;
    }

    for (k = 0; k < n; k++) {
        double column_norm = 0.0, alpha, v0, beta;
        p = k;
        for (j = k + 1; j < n; j++) if (norms[j] > norms[p]) p = j;
        if (p != k) {
            double tmp;
            int itmp = perm[k];
            perm[k] = perm[p]; perm[p] = itmp;
            tmp = norms[k]; norms[k] = norms[p]; norms[p] = tmp;
            for (i = 0; i < m; i++) {
                tmp = B[i * n + k]; B[i * n + k] = B[i * n + p]; B[i * n + p] = tmp;
            }
        }
        for (i = k; i < m; i++) column_norm = hypot(column_norm, B[i * n + k]);
        if (k == 0) leading = column_norm;
        rank_tol = DBL_EPSILON * (double)(m > n ? m : n) * (leading > 1.0 ? leading : 1.0);
        if (!isfinite(column_norm) || column_norm <= rank_tol) goto cleanup;

        alpha = B[k * n + k] >= 0.0 ? -column_norm : column_norm;
        v0 = B[k * n + k] - alpha;
        B[k * n + k] = alpha;
        if (fabs(v0) <= rank_tol) goto cleanup;
        for (i = k + 1; i < m; i++) B[i * n + k] /= v0;
        beta = -v0 / alpha;

        for (j = k + 1; j < n; j++) {
            double dotv = B[k * n + j];
            for (i = k + 1; i < m; i++) dotv += B[i * n + k] * B[i * n + j];
            dotv *= beta;
            B[k * n + j] -= dotv;
            for (i = k + 1; i < m; i++) B[i * n + j] -= B[i * n + k] * dotv;
        }
        {
            double dotv = rhs[k];
            for (i = k + 1; i < m; i++) dotv += B[i * n + k] * rhs[i];
            dotv *= beta;
            rhs[k] -= dotv;
            for (i = k + 1; i < m; i++) rhs[i] -= B[i * n + k] * dotv;
        }
        for (j = k + 1; j < n; j++) {
            double ss = 0.0;
            for (i = k + 1; i < m; i++) ss += B[i * n + j] * B[i * n + j];
            norms[j] = ss;
        }
    }

    memset(x, 0, (size_t)n * sizeof(*x));
    for (i = n - 1; i >= 0; i--) {
        double sum = rhs[i];
        for (j = i + 1; j < n; j++) sum -= B[i * n + j] * x[perm[j]];
        x[perm[i]] = sum / B[i * n + i];
        if (!isfinite(x[perm[i]])) goto cleanup;
    }

    /* Invert the triangular R, one right-hand side at a time. */
    for (j = 0; j < n; j++) {
        for (i = n - 1; i >= 0; i--) {
            double sum = i == j ? 1.0 : 0.0;
            int t;
            for (t = i + 1; t < n; t++) sum -= B[i * n + t] * invR[t * n + j];
            invR[i * n + j] = sum / B[i * n + i];
        }
    }
    memset(Q, 0, (size_t)n * (size_t)n * sizeof(*Q));
    for (i = 0; i < n; i++) {
        for (j = 0; j < n; j++) {
            double sum = 0.0;
            int t;
            for (t = 0; t < n; t++) sum += invR[i * n + t] * invR[j * n + t];
            Q[perm[i] + perm[j] * n] = sum;
        }
    }
    for (i = 0; i < n * n; i++) if (!isfinite(Q[i])) goto cleanup;
    status = 0;

cleanup:
    free(B); free(rhs); free(norms); free(invR); free(perm);
    return status;
}
