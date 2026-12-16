/* BeiDou B1I broadcast ionosphere model (BDS-SIS-ICD-B1I-3.0). */
#include <math.h>
#include <pthread.h>
#include <string.h>
#include "bds_b1i.h"

#define BDS_IONO_EARTH_RADIUS 6378000.0
#define BDS_IONO_SHELL_HEIGHT 375000.0

static pthread_mutex_t policy_mutex=PTHREAD_MUTEX_INITIALIZER;
static bds_b1i_policy_t session_policy={7200.0,0,0,0};
static const double bds_lsb[8]={0x1p-30,0x1p-27,0x1p-24,0x1p-24,2048,16384,65536,65536};
int bds_b1i_orbit_from_eph(const eph_t *e)
{
    if(!e||satsys(e->sat,NULL)!=SYS_CMP)return BDS_ORBIT_UNKNOWN;
    if(e->orbit_type>=BDS_ORBIT_GEO&&e->orbit_type<=BDS_ORBIT_MEO)return e->orbit_type;
    /* Match the legacy GEO geometry convention in brdceph.c, not a permanent
       PRN list: MGEX documents PRN reassignment between orbit classes. */
    if(!isfinite(e->A)||!isfinite(e->i0)||fabs(e->i0)>PI)return BDS_ORBIT_UNKNOWN;
    if(e->A>4E7&&e->A<5E7)return fabs(e->i0)<0.3?BDS_ORBIT_GEO:BDS_ORBIT_IGSO;
    if(e->A>2E7&&e->A<3.5E7)return BDS_ORBIT_MEO;
    return BDS_ORBIT_UNKNOWN;
}
int bds_b1i_source_orbit(const nav_t *nav,int sat,gtime_t epoch,int detail)
{
    int i,type=BDS_ORBIT_UNKNOWN;double nearest=1E100;
    if(detail==BDS_IONO_SOURCE_ANDROID_D2)return BDS_ORBIT_GEO;
    if(!nav||!sat)return type;
    for(i=0;i<nav->n;i++)if(nav->eph[i].sat==sat){
        int value=bds_b1i_orbit_from_eph(nav->eph+i);
        if(!value)continue;
        if(!epoch.time){
            if(type&&type!=value)return BDS_ORBIT_UNKNOWN;
            type=value;
        }else{
            double age=fabs(timediff(epoch,nav->eph[i].toe));
            if(age<nearest){nearest=age;type=value;}
        }
    }
    return type;
}
const char *bds_b1i_orbit_name(int type)
{
    return type==BDS_ORBIT_GEO?"GEO":type==BDS_ORBIT_IGSO?"IGSO":
           type==BDS_ORBIT_MEO?"MEO":"UNKNOWN";
}
int bds_b1i_set_policy(const bds_b1i_policy_t *p)
{
    if(!p||!isfinite(p->max_hold_s)||p->max_hold_s<=0||p->max_hold_s>86400||
       (p->require_time!=0&&p->require_time!=1)||
       (p->require_service!=0&&p->require_service!=1)||
       (p->trace_detail!=0&&p->trace_detail!=1))return 0;
    pthread_mutex_lock(&policy_mutex);session_policy=*p;pthread_mutex_unlock(&policy_mutex);return 1;
}
void bds_b1i_get_policy(bds_b1i_policy_t *p)
{
    if(!p)return;
    pthread_mutex_lock(&policy_mutex);*p=session_policy;pthread_mutex_unlock(&policy_mutex);
}
int bds_b1i_in_service(const double pos[3])
{
    double lon;
    if(!pos||!isfinite(pos[0])||!isfinite(pos[1])||fabs(pos[1])>2*PI)return 0;
    lon=fmod(pos[1],2*PI);if(lon>PI)lon-=2*PI;if(lon< -PI)lon+=2*PI;
    return fabs(pos[0])<=55*D2R+1e-12&&lon>=70*D2R-1e-12&&lon<=150*D2R+1e-12;
}
const char *bds_b1i_status_name(int status)
{
    static const char *names[]={"MISSING","INVALID","FUTURE","POLICY_EXPIRED",
        "SELECTED","TIME_REQUIRED","OUTSIDE_SERVICE","BAD_GEOMETRY"};
    return status>=0&&status<8?names[status]:"INVALID";
}
unsigned bds_b1i_parameter_quality(const double ion[8])
{
    int i,first;
    if(!bds_b1i_parameters_valid(ion))return 0;
    first=(int)lround(ion[0]/bds_lsb[0]);if(!first)return 0;
    for(i=1;i<8;i++)if(lround(ion[i]/bds_lsb[i])!=first)return 0;
    return BDSK_Q_SUSPICIOUS_PATTERN;
}

int bds_b1i_parameters_valid(const double ion[8])
{
    int i;

    if (!ion) return 0;
    for (i = 0; i < 8; i++) {
        double encoded;
        long nearest;
        if (!isfinite(ion[i])) return 0;
        encoded = ion[i] / bds_lsb[i];
        if (!isfinite(encoded) || encoded < -128.05 || encoded > 127.05) return 0;
        nearest = lround(encoded);
        if (nearest < -128 || nearest > 127 ||
            fabs(encoded - (double)nearest) > 0.05) return 0;
    }

    /* Receipt/validity is tracked by the source, not inferred from byte patterns.
       In particular, zero coefficients retain the ICD's 5 ns baseline. */
    return 1;
}

static double clamp_unit(double x)
{
    if (x < -1.0) return -1.0;
    if (x > 1.0) return 1.0;
    return x;
}

static double positive_mod(double x, double period)
{
    x = fmod(x, period);
    return x < 0.0 ? x + period : x;
}

int bds_b1i_broadcast_terms(gtime_t time,const double ion[8],
                          const double pos[3],const double azel[2],bds_b1i_terms_t *terms)
{
    const double ratio = BDS_IONO_EARTH_RADIUS /
                         (BDS_IONO_EARTH_RADIUS + BDS_IONO_SHELL_HEIGHT);
    double psi, ipp_lat, ipp_lon, semi_lat, amp, period;
    double sow_bdt, sod_bdt, local_time, phase, vertical, mapping;
    if(terms)memset(terms,0,sizeof(*terms));
    if (!ion || !pos || !azel || !terms || !time.time || !isfinite(time.sec) ||
        !isfinite(pos[0]) || !isfinite(pos[1]) ||
        !isfinite(azel[0]) || !isfinite(azel[1]) || fabs(pos[0])>PI/2 ||
        fabs(pos[1])>2.0*PI ||
        azel[1] <= 0.0 || azel[1]>PI/2) return 0;
    if (!bds_b1i_parameters_valid(ion)) return 0;

    psi = PI / 2.0 - azel[1] - asin(clamp_unit(ratio * cos(azel[1])));
    ipp_lat = asin(clamp_unit(sin(pos[0]) * cos(psi) +
                              cos(pos[0]) * sin(psi) * cos(azel[0])));
    /* atan2 retains the longitude quadrant for explicitly labelled extrapolation.
       Within the regional service area this equals the ICD asin expression. */
    ipp_lon = pos[1]+atan2(sin(psi)*sin(azel[0])*cos(pos[0]),
                          cos(psi)-sin(pos[0])*sin(ipp_lat));
    ipp_lon=positive_mod(ipp_lon+PI,2.0*PI)-PI;

    semi_lat = fabs(ipp_lat / PI); /* B1I ICD 3.0, 5.2.4.7: |phi_M/pi|^n */
    amp = ion[0] + semi_lat * (ion[1] + semi_lat * (ion[2] + semi_lat * ion[3]));
    period = ion[4] + semi_lat * (ion[5] + semi_lat * (ion[6] + semi_lat * ion[7]));
    terms->amplitude_raw=amp;terms->period_raw=period;
    if (amp < 0.0) amp = 0.0;
    if (period < 72000.0) period = 72000.0;
    else if (period > 172800.0) period = 172800.0;

    sow_bdt = time2bdt(gpst2bdt(time), NULL);
    sod_bdt = positive_mod(sow_bdt, 86400.0);
    local_time = positive_mod(sod_bdt + ipp_lon * 43200.0 / PI, 86400.0);
    phase = 2.0 * PI * (local_time - 50400.0) / period;
    vertical = 5E-9;
    if (fabs(phase) <= PI / 2.0) vertical += amp * cos(phase);

    mapping = 1.0 / sqrt(1.0 - pow(ratio * cos(azel[1]), 2.0));
    terms->ipp_lat=ipp_lat;terms->ipp_lon=ipp_lon;terms->bdt_sod=sod_bdt;
    terms->local_time=local_time;terms->amplitude=amp;terms->period=period;
    terms->mapping=mapping;terms->delay_b1i_m=CLIGHT*mapping*vertical;
    return isfinite(terms->delay_b1i_m)&&terms->delay_b1i_m>0;
}
int bds_b1i_broadcast_model(gtime_t time,const double ion[8],
                          const double pos[3],const double azel[2],double *delay_m)
{
    bds_b1i_terms_t terms;
    if(!delay_m)return 0;*delay_m=0;
    if(!bds_b1i_broadcast_terms(time,ion,pos,azel,&terms))return 0;
    *delay_m=terms.delay_b1i_m;return 1;
}
