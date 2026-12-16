#include "ionospp_qzss.h"

int ionospp_qzss_iono_in_area(const double pos[3])
{
    double lon;
    if (!pos || !isfinite(pos[0]) || !isfinite(pos[1]) ||
        fabs(pos[0]) > 60.0*D2R) return 0;
    lon=fmod(pos[1],2.0*PI);
    if (lon < 0.0) lon+=2.0*PI;
    return lon >= 90.0*D2R && lon <= PI;
}

int ionospp_qzss_iono_in_japan(const double pos[3])
{
    double lon;if(!pos||!isfinite(pos[0])||!isfinite(pos[1])||pos[0]<22*D2R||pos[0]>50*D2R)return 0;
    lon=fmod(pos[1],2*PI);if(lon<0)lon+=2*PI;return lon>=110*D2R&&lon<=160*D2R;
}
unsigned int ionospp_qzss_signal_mask(unsigned char code)
{
    if (code == CODE_L1C || code == CODE_NONE) return QZS_SIGNAL_L1CA;
    if (code == CODE_L1E) return QZS_SIGNAL_L1CB;
    if (code == CODE_L2C || code == CODE_L2S || code == CODE_L2L || code == CODE_L2X)
        return QZS_SIGNAL_L2;
    if (code == CODE_L5I || code == CODE_L5Q || code == CODE_L5X)
        return QZS_SIGNAL_L5;
    if (code == CODE_L1S || code == CODE_L1L || code == CODE_L1X)
        return QZS_SIGNAL_L1C;
    return QZS_SIGNAL_L1CA;
}

void ionospp_qzss_decode_health(eph_t *eph)
{
    unsigned int raw, bad = 0U;
    if (!eph) return;
    raw = (unsigned int)eph->svh & 0x3FU;
    if (raw & (0x20U | 0x10U)) bad |= QZS_SIGNAL_L1CA;
    if (raw & 0x08U) bad |= QZS_SIGNAL_L2;
    if (raw & 0x04U) bad |= QZS_SIGNAL_L5;
    if (raw & 0x02U) bad |= QZS_SIGNAL_L1C;
    if (raw & (0x20U | 0x01U)) bad |= QZS_SIGNAL_L1CB;
    eph->signal_bad = bad;
    eph->signal_bad_known = QZS_SIGNAL_L1CA | QZS_SIGNAL_L2 | QZS_SIGNAL_L5 |
                            QZS_SIGNAL_L1C | QZS_SIGNAL_L1CB;
}

static gtime_t lnav_time_near_transmission(int week, double seconds, double transmission)
{
    if (seconds < transmission - 302400.0) ++week;
    else if (seconds > transmission + 302400.0) --week;
    return gpst2time(week, seconds);
}

int ionospp_qzss_lnav_ephemeris(int svid, int week, int iode, int iodc, int ura,
                              int health, int code, int flag, const double p[23], eph_t *eph)
{
    const int sat = satno(SYS_QZS, svid);
    if (sat <= 0 || week <= 0 || p[2] < 3.5E7 || p[2] > 4.5E7 ||
        p[0] < 0.0 || p[0] >= 604800.0 || p[1] < 0.0 || p[1] >= 604800.0 ||
        p[22] < 0.0 || p[22] >= 604800.0) return 0;
    memset(eph, 0, sizeof(*eph));
    eph->sat = sat;
    eph->week = week;
    eph->iode = iode;
    eph->iodc = iodc;
    eph->sva = ura;
    eph->svh = health & 0x3F;
    eph->code = code;
    eph->flag = flag;
    eph->toes = p[0];
    eph->toe = lnav_time_near_transmission(week, p[0], p[22]);
    eph->toc = lnav_time_near_transmission(week, p[1], p[22]);
    eph->ttr = gpst2time(week, p[22]);
    eph->A = p[2];
    eph->e = p[3];
    eph->i0 = p[4];
    eph->OMG0 = p[5];
    eph->omg = p[6];
    eph->M0 = p[7];
    eph->deln = p[8];
    eph->OMGd = p[9];
    eph->idot = p[10];
    eph->crc = p[11];
    eph->crs = p[12];
    eph->cuc = p[13];
    eph->cus = p[14];
    eph->cic = p[15];
    eph->cis = p[16];
    eph->f0 = p[17];
    eph->f1 = p[18];
    eph->f2 = p[19];
    eph->tgd[0] = p[20];
    eph->bias_valid |= GPS_BIAS_TGD;
    eph->fit = p[21] > 0.0 ? p[21] : 2.0;
    ionospp_qzss_decode_health(eph);
    return 1;
}

int ionospp_qzss_signal_unhealthy(const eph_t *eph, unsigned char code)
{
    unsigned int signal;
    if (!eph) return 1;
    signal = ionospp_qzss_signal_mask(code);
    if (eph->signal_bad_known & signal) return (eph->signal_bad & signal) != 0U;
    return eph->svh != 0;
}
