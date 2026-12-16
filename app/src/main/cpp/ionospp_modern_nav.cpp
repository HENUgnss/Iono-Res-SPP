/* IS-GPS-200N/705J and RINEX 4.02, Tables A10/A11/A20/A21/A24/A25.
 * No absent parameter is promoted to a valid zero correction. */
#include <math.h>
#include <string.h>
#include <stdint.h>
#include <pthread.h>
#include <new>
#include "ionospp_modern_nav.h"
#include "ionospp_android_nav.h"
#include "ionospp_ion_records.h"

namespace ionospp {

thread_local const ScopedSignalHealthIndex *ScopedSignalHealthIndex::active_ = nullptr;

ScopedSignalHealthIndex::~ScopedSignalHealthIndex() { clear(); }

void ScopedSignalHealthIndex::prepare(const nav_t *nav) noexcept {
    clear();
    if (!nav || !nav->eph || nav->n <= 0) return;

    memset(offsets_, 0, sizeof(offsets_));
    for (int i = 0; i < nav->n; ++i) {
        const int sat = nav->eph[i].sat;
        if (sat >= 1 && sat <= MAXSAT) ++offsets_[sat + 1];
    }
    for (int sat = 1; sat <= MAXSAT; ++sat) offsets_[sat + 1] += offsets_[sat];

    const int count = offsets_[MAXSAT + 1];
    if (count == 0) return;
    records_.reset(new (std::nothrow) eph_t[count]);
    if (!records_) return;

    // Preserve order within each satellite, including equal-age tie breaks.
    int next[MAXSAT + 1];
    memcpy(next, offsets_, sizeof(next));
    for (int i = 0; i < nav->n; ++i) {
        const eph_t &record = nav->eph[i];
        if (record.sat >= 1 && record.sat <= MAXSAT) records_[next[record.sat]++] = record;
    }
    nav_ = nav;
    source_ = nav->eph;
    source_count_ = nav->n;
    previous_ = active_;
    active_ = this;
}

void ScopedSignalHealthIndex::clear() noexcept {
    if (active_ == this) active_ = previous_;
    records_.reset();
    nav_ = nullptr;
}

ScopedSignalHealthIndex::Candidates ScopedSignalHealthIndex::candidates(const nav_t *nav, int sat) noexcept {
    if (!nav || !nav->eph) return {nullptr, 0};
    const auto *index = active_;
    if (index && index->nav_ == nav && index->source_ == nav->eph && index->source_count_ == nav->n &&
        sat >= 1 && sat <= MAXSAT) {
        const int first = index->offsets_[sat];
        return {index->records_.get() + first, index->offsets_[sat + 1] - first};
    }
    return {nav->eph, nav->n};
}

} // namespace ionospp

int ionospp_bds_signal_health(const eph_t *e,const nav_t *nav,gtime_t time,unsigned char code) {
    unsigned mask=0;double best=MAXDTOE_CMP+1.;const eph_t *health=NULL;
    if(!e||e->svh)return 1;
    if(code==CODE_L1D||code==CODE_L1P||code==CODE_L1X)mask=BDS_SIGNAL_B1C;
    if(code==CODE_L5D||code==CODE_L5P||code==CODE_L5X)mask=BDS_SIGNAL_B2A;
    if(!mask)return 0;
    if(e->signal_bad_known&mask)health=e;
    else {
        const auto candidates = ionospp::ScopedSignalHealthIndex::candidates(nav, e->sat);
        for(int i=0; i<candidates.count; ++i) {
            const eph_t *p=candidates.records+i;double age=fabs(timediff(time,p->toe));
            if(p->sat!=e->sat||!(p->signal_bad_known&mask)||age>MAXDTOE_CMP||age>=best)continue;
            best=age;health=p;
        }
    }
    return !health?-1:health->svh||(health->signal_bad&mask)!=0;
}

static unsigned gal_health_known(const eph_t *e) {
    if(e->signal_bad_known)return e->signal_bad_known;
    if(e->nav_family==IONOSPP_NAV_REDCED)return 5;
    return e->nav_family==IONOSPP_NAV_FNAV||e->code==2||(e->code&0x100)?2:5;
}
int ionospp_gal_signal_health(const eph_t *e,const nav_t *nav,gtime_t time,unsigned char code) {
    const char *name=code2obs(code,NULL);unsigned mask;int shift;double best=MAXDTOE_GAL+1.;const eph_t *health=NULL;
    if(!e||!name[0])return 1;
    if(name[0]=='1'){mask=1;shift=0;}else if(name[0]=='5'){mask=2;shift=3;}
    else if(name[0]=='7'){mask=4;shift=6;}else return 1;
    if((gal_health_known(e)&mask)&&fabs(timediff(time,e->toe))<=MAXDTOE_GAL){health=e;best=fabs(timediff(time,e->toe));}
    const auto candidates = ionospp::ScopedSignalHealthIndex::candidates(nav, e->sat);
    for(int i=0; i<candidates.count; ++i) {
        const eph_t *p=candidates.records+i;double age=fabs(timediff(time,p->toe));
        if(p->sat!=e->sat||!(gal_health_known(p)&mask)||age>MAXDTOE_GAL||age>best)continue;
        if(health&&age==best&&timediff(p->ttr,health->ttr)<=0)continue;
        health=p;best=age;
    }
    return !health?-1:((health->svh>>shift)&7)!=0;
}

int ionospp_bds_bias_ephemeris(const eph_t *e,const nav_t *nav,eph_t *out) {
    int i,k;if(!e||!out)return 0;*out=*e;
    if(e->flag!=BDS_NAV_TYPE_CNAV1&&e->flag!=BDS_NAV_TYPE_CNAV2)return 1;
    for(i=0;nav&&i<nav->n;i++) {
        const eph_t *other=nav->eph+i;unsigned missing;
        if(other->sat!=e->sat||other->flag==e->flag||
           (other->flag!=BDS_NAV_TYPE_CNAV1&&other->flag!=BDS_NAV_TYPE_CNAV2)||
           other->iode!=e->iode||other->iodc!=e->iodc||other->svh||
           fabs(timediff(other->toe,e->toe))>.5||fabs(timediff(other->toc,e->toc))>.5||
           fabs(other->f0-e->f0)>1e-15||fabs(other->f1-e->f1)>1e-20||fabs(other->f2-e->f2)>1e-25)continue;
        if(((other->bias_valid&e->bias_valid&BDS_BIAS_TGD_B1CP)&&fabs(other->tgd[0]-e->tgd[0])>1e-15)||
           ((other->bias_valid&e->bias_valid&BDS_BIAS_TGD_B2AP)&&fabs(other->tgd[1]-e->tgd[1])>1e-15))continue;
        missing=other->bias_valid&~out->bias_valid;
        if(missing&BDS_BIAS_TGD_B1CP)out->tgd[0]=other->tgd[0];
        if(missing&BDS_BIAS_TGD_B2AP)out->tgd[1]=other->tgd[1];
        for(k=0;k<2;k++)if(missing&(k?BDS_BIAS_ISC_B2AD:BDS_BIAS_ISC_B1CD))out->isc[k]=other->isc[k];
        out->bias_valid|=missing;
    }
    return 1;
}

int ionospp_gps_signal_unhealthy(const eph_t *e,unsigned char code) {
    unsigned bit;
    if(!e)return 1;
    if(e->nav_family==IONOSPP_NAV_CNAV2) {
        /* SF2 supplies L1C health only. Other signals require another source. */
        return (code!=CODE_L1S&&code!=CODE_L1L&&code!=CODE_L1X)||e->svh!=0;
    }
    if(e->nav_family!=IONOSPP_NAV_CNAV)return e->svh!=0;
    switch(code) {
    case CODE_L1E:if(satsys(e->sat,NULL)!=SYS_QZS)return 1; /* L1 C/B */
    case CODE_L1C:case CODE_L1P:case CODE_L1W:bit=4;break;
    case CODE_L2S:case CODE_L2L:case CODE_L2X:case CODE_L2P:case CODE_L2W:bit=2;break;
    case CODE_L5I:case CODE_L5Q:case CODE_L5X:bit=1;break;
    default:return 1;
    }
    return (e->svh&bit)!=0;
}
static int health_known(const eph_t *e,unsigned char c) {
    if(e->nav_family==IONOSPP_NAV_CNAV2)return c==CODE_L1S||c==CODE_L1L||c==CODE_L1X;
    if(e->nav_family==IONOSPP_NAV_CNAV)return (c==CODE_L1E&&satsys(e->sat,NULL)==SYS_QZS)||c==CODE_L1C||c==CODE_L1P||c==CODE_L1W||
        c==CODE_L2S||c==CODE_L2L||c==CODE_L2X||c==CODE_L2P||c==CODE_L2W||
        c==CODE_L5I||c==CODE_L5Q||c==CODE_L5X;
    return 1;
}
int ionospp_gps_signal_health(const eph_t *e,const nav_t *nav,gtime_t time,unsigned char code) {
    double best=MAXDTOE+1.;const eph_t *selected=NULL;int i;
    if(!e)return 1;
    if(health_known(e,code))return ionospp_gps_signal_unhealthy(e,code);
    for(i=0;nav&&i<nav->n;i++){
        const eph_t *candidate=nav->eph+i;double age=fabs(timediff(time,candidate->toe));
        if(candidate->sat!=e->sat||candidate->nav_family<2||candidate->nav_family>3||
           !health_known(candidate,code)||age>MAXDTOE||age>=best)continue;
        selected=candidate;best=age;
    }
    return selected?ionospp_gps_signal_unhealthy(selected,code):-1;
}

int ionospp_gps_signal_delay(const eph_t *e,unsigned char c,double *delay) {
    double isc=0.0;int k=-1,k2=-1;
    if(!e||!delay||!(e->gps_isc_valid&0x40U))return 0;
    if(satsys(e->sat,NULL)==SYS_QZS&&(c==CODE_L1C||c==CODE_L1E)) {
        /* PNT-006 5.8.1: ISC L1C/A (or C/B) is identically zero. */
        *delay=-e->tgd[0];return isfinite(*delay)&&fabs(*delay)<1E-5;
    }
    switch(c) {
    case CODE_L1C:k=0;break;
    case CODE_L2S:case CODE_L2L:case CODE_L2X:k=1;break;
    case CODE_L5I:k=2;break;
    case CODE_L5Q:k=3;break;
    case CODE_L1S:k=4;break;case CODE_L1L:k=5;break;
    case CODE_L5X:k=2;k2=3;break;
    case CODE_L1X:k=4;k2=5;break;
    case CODE_L1P:case CODE_L1W:return *delay=-e->tgd[0],1;
    case CODE_L2P:case CODE_L2W:return *delay=-(FREQ1/FREQ2)*(FREQ1/FREQ2)*e->tgd[0],1;
    default:return 0;
    }
    if(!(e->gps_isc_valid&(1U<<k)))return 0;
    if(k2>=0&&(!(e->gps_isc_valid&(1U<<k2))||fabs(e->gps_isc[k]-e->gps_isc[k2])>1E-15))return 0;
    isc=e->gps_isc[k];
    /* IS-200N 30.3.3.3.1.1.1; IS-705J 20.3.3.3.1.2.1; IS-800J
     * 3.5.3.9.1: each civil ISC already relates to the common L1 P(Y)
     * datum. The ionosphere gamma must NOT multiply TGD again here. */
    *delay=-e->tgd[0]+isc;
    return isfinite(*delay)&&fabs(*delay)<1E-5;
}

static int integral_range(double value,int lo,int hi){return isfinite(value)&&value>=lo&&value<=hi&&floor(value)==value;}
int ionospp_modern_rinex_eph(int sat,const char *family,gtime_t toc,
        const double *d,const unsigned char *v,int n,eph_t *e) {
    int sys=satsys(sat,NULL),i,week,modern2;double tow;
    if(!e||!d||!v||!family||n<35||n>76||!toc.time||!sat)return 0;
    modern2=!strcmp(family,"CNV2");
    {int column=sys==SYS_CMP?35:modern2?35:31;
     if(v[column]&&(!isfinite(d[column])||d[column]<0||d[column]>=604800))return 0;}
    for(i=0;i<n;i++)if(v[i]&&!isfinite(d[i]))return 0;
    if(!((sys==SYS_GPS||sys==SYS_QZS)&&(!strcmp(family,"CNAV")||modern2))&&
       !(sys==SYS_CMP&&(!strcmp(family,"CNV1")||modern2)))return 0;
    for(i=0;i<=20;i++)if(!v[i]||!isfinite(d[i]))return 0;
    memset(e,0,sizeof(*e));e->sat=sat;e->toc=toc;
    e->f0=d[0];e->f1=d[1];e->f2=d[2];e->Adot=d[3];e->crs=d[4];e->deln=d[5];e->M0=d[6];
    e->cuc=d[7];e->e=d[8];e->cus=d[9];e->A=d[10]*d[10];e->cic=d[12];e->OMG0=d[13];e->cis=d[14];
    e->i0=d[15];e->crc=d[16];e->omg=d[17];e->OMGd=d[18];e->idot=d[19];e->ndot=d[20];
    if(!isfinite(e->A)||e->A<2.0E7||e->A>5.0E7||e->e<0||e->e>=1)return 0;
    if(sys==SYS_CMP) {
        if(n<39||!v[21]||!v[32]||!v[34]||!v[38])return 0;
        if(!integral_range(d[21],1,3)||!integral_range(d[32],0,3)||
           !integral_range(d[34],0,1023)||!integral_range(d[38],0,255)||
           (v[33]&&!integral_range(d[33],0,modern2?63:7)))return 0;
        tow=time2bdt(toc,&week);e->toc=bdt2gpst(toc);e->week=week;e->toes=d[11];e->top=d[22];
        e->toe=bdt2gpst(bdt2time(week,e->toes));if(v[35])e->ttr=bdt2gpst(bdt2time(week,d[35]));
        e->orbit_type=(int)d[21];if(e->orbit_type<1||e->orbit_type>3)return 0;
        e->flag=e->code=modern2?BDS_NAV_TYPE_CNAV2:BDS_NAV_TYPE_CNAV1;
        e->iode=(int)d[38];e->iodc=(int)d[34];if(e->iode!=(e->iodc&255))return 0;
        e->svh=(int)d[32];e->sva=15;
        e->modern_flags_valid=v[33];e->modern_flags=(unsigned)d[33];
        if(v[33]) {
            e->signal_bad_known=modern2?BDS_SIGNAL_B1C|BDS_SIGNAL_B2A:BDS_SIGNAL_B1C;
            if(e->modern_flags&6U)e->signal_bad|=BDS_SIGNAL_B1C;
            if(modern2&&(e->modern_flags&48U))e->signal_bad|=BDS_SIGNAL_B2A;
        }
        for(i=0;i<5;i++){int column=i<4?23+i:31;if(v[column]){e->bds_accuracy[i]=d[column];e->bds_accuracy_valid|=1U<<i;}}
        if(v[29]){e->tgd[0]=d[29];e->bias_valid|=BDS_BIAS_TGD_B1CP;}
        if(v[30]){e->tgd[1]=d[30];e->bias_valid|=BDS_BIAS_TGD_B2AP;}
        if(!modern2&&v[27]){e->isc[0]=d[27];e->bias_valid|=BDS_BIAS_ISC_B1CD;}
        if(modern2&&v[28]){e->isc[1]=d[28];e->bias_valid|=BDS_BIAS_ISC_B2AD;}
    } else {
        if((modern2&&n<38)||!v[24])return 0;
        if(!integral_range(d[24],0,modern2?1:7)||(v[23]&&!integral_range(d[23],-16,15))||
           (v[21]&&!integral_range(d[21],-16,15))||(v[22]&&!integral_range(d[22],0,7))||
           (v[26]&&!integral_range(d[26],0,7))||
           (v[modern2?36:32]&&!integral_range(d[modern2?36:32],0,65535))||
           (v[modern2?37:33]&&!integral_range(d[modern2?37:33],0,7)))return 0;
        tow=time2gpst(toc,&week);e->week=week;e->toe=toc;e->toes=tow;e->top=d[11];
        e->nav_family=modern2?IONOSPP_NAV_CNAV2:IONOSPP_NAV_CNAV;
        e->sva=v[23]?(int)d[23]:15;e->svh=(int)d[24];e->tgd[0]=d[25];e->gps_isc_valid=v[25]?0x40U:0;
        if(!v[23])e->accuracy_flags|=4U;
        e->gps_isc_present=0x7f;
        e->modern_ura[0]=d[21];e->modern_ura[1]=d[22];e->modern_ura[2]=d[26];
        e->modern_ura_valid=v[21]&&v[22]&&v[23]&&v[26]&&v[modern2?36:32];e->wnop=(int)d[modern2?36:32];
        e->modern_ura_present=(v[21]?1U:0)|(v[22]?2U:0)|(v[26]?4U:0)|(v[modern2?36:32]?8U:0);
        e->modern_flags=(unsigned)d[modern2?37:33];e->modern_flags_valid=v[modern2?37:33];
        if(e->modern_flags_valid&&(e->modern_flags&4U))return 0;
        for(i=0;i<4;i++)if(v[27+i]){e->gps_isc[i]=d[27+i];e->gps_isc_valid|=1U<<i;}
        if(modern2)for(i=0;i<2;i++)if(v[31+i]){e->gps_isc[4+i]=d[31+i];e->gps_isc_valid|=1U<<(4+i);}
        if(v[modern2?35:31])e->ttr=gpst2time(week,d[modern2?35:31]);
    }
    if(e->toes<0||e->toes>=604800||e->top<0||e->top>=604800)return 0;
    if(timediff(e->toe,e->toc)>302400)e->toe=timeadd(e->toe,-604800);
    if(timediff(e->toe,e->toc)<-302400)e->toe=timeadd(e->toe,604800);
    if(e->ttr.time&&timediff(e->ttr,e->toc)>302400)e->ttr=timeadd(e->ttr,-604800);
    if(e->ttr.time&&timediff(e->ttr,e->toc)<-302400)e->ttr=timeadd(e->ttr,604800);
    return 1;
}

/* GPS L2/L5 logical CNAV: exactly 300 bits, MSB-first in 38 bytes with four
 * trailing padding bits. An unrecognized HAL layout is rejected, never guessed. */
typedef struct {unsigned char part[3][38];unsigned mask;long long seen[3];} cnav_issue_t;
static cnav_issue_t cnav[MAXSAT+1][2];
static eph_t cnav2_last[MAXSAT+1];
static long long cnav2_seen[MAXSAT+1];
static pthread_mutex_t cnav_mutex=PTHREAD_MUTEX_INITIALIZER;
static uint64_t u64(const unsigned char *b,int pos,int n){uint64_t x=0;int i;for(i=0;i<n;i++)x=(x<<1)|getbitu(b,pos+i,1);return x;}
static int64_t s64(const unsigned char *b,int p,int n){uint64_t x=u64(b,p,n);return (x&(1ULL<<(n-1)))?(int64_t)(x-(1ULL<<n)):(int64_t)x;}
static double scaled(const unsigned char *b,int p,int n,int power){return ldexp((double)s64(b,p,n),power);}
static int crc_ok(const unsigned char *b){unsigned c=0;int i;for(i=0;i<300;i++){c=(c<<1)|getbitu(b,i,1);if(c&0x1000000U)c^=0x1864cfbU;}return c==0;}

/* IS-GPS-800J Fig 3.5-1. SF1 TOI is absent: ttr denotes the two-hour ITOW
 * interval start, never a fabricated precise receive time. */
static int cnav2_feed(int sys,int svid,int sf,const unsigned char *b,int len,long long elapsed) {
    eph_t e;unsigned crc=0;int i,week;double toe;
    if(b&&sf==3&&len==35&&elapsed>0&&satno(sys,svid)) {
        double ion[8];int powers[8]={-30,-27,-24,-24,11,14,16,16},result=1,sat=satno(sys,svid);
        for(i=0;i<274;i++){crc=(crc<<1)|getbitu(b,i,1);if(crc&0x1000000U)crc^=0x1864cfbU;}
        if(crc||(b[34]&63)||getbitu(b,0,8)!=(unsigned)svid)return 0;
        if(getbitu(b,8,6)!=1)return 1;
        for(i=0;i<8;i++)ion[i]=ldexp(getbits(b,112+8*i,8),powers[i]);
        /* SF3 alone lacks SF1 TOI, so its exact transmit epoch is unknown.
         * Keep bytes in raw; do not promote a two-hour SF2 anchor to ION TTM. */
        pthread_mutex_lock(&cnav_mutex);
        if(cnav2_seen[sat]>0&&elapsed>=cnav2_seen[sat]&&elapsed-cnav2_seen[sat]<=120000000000LL) {
            e=cnav2_last[sat];for(i=0;i<4;i++)e.gps_isc[i]=scaled(b,176+13*i,13,-35);
            e.gps_isc_valid|=15;e.gps_isc_present|=15;
            if(sys==SYS_QZS) {
                /* PNT-006 4.2.2.4.2, same bit positions but QZSST/UTC(NICT)
                 * and wide-area coefficients. -4096 means do not use. */
                for(i=0;i<4;i++)if(s64(b,176+13*i,13)==-4096)e.gps_isc_valid&=~(1U<<i);
                e.gps_isc[0]=0;e.gps_isc_valid|=1;
                if(ionospp_android_nav_set_qzs_wide_ion(ion,(gtime_t){0},svid))result|=4;
            }
            cnav2_last[sat]=e;
            if(ionospp_android_nav_add_eph(&e))result|=2;
        }
        pthread_mutex_unlock(&cnav_mutex);return result;
    }
    if(!b||!satno(sys,svid)||sf!=2||len!=75||elapsed<=0)return 0;
    for(i=0;i<600;i++){crc=(crc<<1)|getbitu(b,i,1);if(crc&0x1000000U)crc^=0x1864cfbU;}
    if(crc||getbitu(b,13,8)>83||getbitu(b,574,2))return 0;
    week=getbitu(b,0,13);toe=getbitu(b,38,11)*300.0;
    if(week<=0||toe>=604800||getbitu(b,21,11)*300.0>=604800)return 0;
    memset(&e,0,sizeof(e));e.sat=satno(sys,svid);e.nav_family=IONOSPP_NAV_CNAV2;
    e.week=week;e.toes=toe;e.top=getbitu(b,21,11)*300.0;e.toe=e.toc=gpst2time(week,toe);
    e.ttr=gpst2time(week,getbitu(b,13,8)*7200.0);e.svh=getbitu(b,32,1);e.sva=(int)s64(b,33,5);
    e.A=(sys==SYS_QZS?42164200.0:26559710.0)+scaled(b,49,26,-9);e.Adot=scaled(b,75,25,-21);
    e.deln=scaled(b,100,17,-44)*PI;e.ndot=scaled(b,117,23,-57)*PI;
    e.M0=scaled(b,140,33,-32)*PI;e.e=ldexp((double)u64(b,173,33),-34);e.omg=scaled(b,206,33,-32)*PI;
    e.OMG0=scaled(b,239,33,-32)*PI;e.i0=scaled(b,272,33,-32)*PI;
    e.OMGd=(-2.6E-9+scaled(b,305,17,-44))*PI;e.idot=scaled(b,322,15,-44)*PI;
    e.cis=scaled(b,337,16,-30);e.cic=scaled(b,353,16,-30);e.crs=scaled(b,369,24,-8);
    e.crc=scaled(b,393,24,-8);e.cus=scaled(b,417,21,-30);e.cuc=scaled(b,438,21,-30);
    e.f0=scaled(b,470,26,-35);e.f1=scaled(b,496,20,-48);e.f2=scaled(b,516,10,-60);
    e.tgd[0]=scaled(b,526,13,-35);e.gps_isc[5]=scaled(b,539,13,-35);e.gps_isc[4]=scaled(b,552,13,-35);
    e.gps_isc_valid=0x70;
    e.gps_isc_present=0x70;e.modern_ura_valid=1;
    if(timediff(e.toe,e.ttr)>302400.)e.toe=e.toc=timeadd(e.toe,-604800.);
    else if(timediff(e.toe,e.ttr)<-302400.)e.toe=e.toc=timeadd(e.toe,604800.);
    e.modern_ura[0]=s64(b,459,5);e.modern_ura[1]=getbitu(b,464,3);e.modern_ura[2]=getbitu(b,467,3);
    e.wnop=week+((int)getbitu(b,565,8)-(week&255)+128+256)%256-128;
    e.ttr=(gtime_t){0}; /* ITOW alone is a 2-hour anchor, not an exact TTM. */
    if(e.A<2E7||e.A>5E7||e.e<0||e.e>(sys==SYS_QZS?0.25:0.03))return 0;
    if(sys==SYS_QZS){
        if(s64(b,526,13)==-4096)e.gps_isc_valid&=~0x40U;
        if(s64(b,539,13)==-4096)e.gps_isc_valid&=~0x20U;
        if(s64(b,552,13)==-4096)e.gps_isc_valid&=~0x10U;
    }
    pthread_mutex_lock(&cnav_mutex);cnav2_last[e.sat]=e;cnav2_seen[e.sat]=elapsed;
    pthread_mutex_unlock(&cnav_mutex);
    return ionospp_android_nav_add_eph(&e)?3:1;
}

static int cnav_feed(int sys,int svid,int type,int status,const unsigned char *b,int len,long long elapsed){
    int mt,index,slot=0,k,week,result=1,sat=satno(sys,svid),prn=sys==SYS_QZS?svid-192:svid;double toe,toc,tow;long long lo,hi;
    const unsigned char *a,*c,*d;cnav_issue_t *set;eph_t e;
    (void)status;
    if(!b||len!=38||!sat||(b[37]&15)||(type!=258&&type!=259)||elapsed<=0||
       getbitu(b,0,8)!=0x8b||(int)getbitu(b,8,6)!=prn||getbitu(b,37,1)||!crc_ok(b))return 0;
    mt=getbitu(b,14,6);if(mt!=10&&mt!=11&&(mt<30||mt>37))return 1;
    index=mt==10?0:(mt==11?1:2);
    toe=getbitu(b,mt==10?70:(mt==11?38:60),11)*300.0;
    if(toe>=604800)return 0;
    pthread_mutex_lock(&cnav_mutex);
    if(cnav[sat][0].mask) {
        const unsigned char *first=cnav[sat][0].part[0];
        int first_index=(cnav[sat][0].mask&1)?0:((cnav[sat][0].mask&2)?1:2);
        first=cnav[sat][0].part[first_index];
        if(getbitu(first,first_index==0?70:(first_index==1?38:60),11)*300.0!=toe)slot=1;
    }
    set=&cnav[sat][slot];
    if(set->mask) {
        int f=(set->mask&1)?0:((set->mask&2)?1:2);
        if(getbitu(set->part[f],f==0?70:(f==1?38:60),11)*300.0!=toe)memset(set,0,sizeof(*set));
    }
    memcpy(set->part[index],b,38);set->mask|=1U<<index;set->seen[index]=elapsed;
    if(set->mask!=7)goto done;
    lo=hi=set->seen[0];for(k=1;k<3;k++){if(set->seen[k]<lo)lo=set->seen[k];if(set->seen[k]>hi)hi=set->seen[k];}
    if(hi-lo>120000000000LL||elapsed-lo>120000000000LL)goto done;
    a=set->part[0];c=set->part[1];d=set->part[2];memset(&e,0,sizeof(e));
    week=getbitu(a,38,13);tow=getbitu(d,20,17)*6.0;toc=getbitu(d,60,11)*300.0;
    if(week<=0||tow>604800||getbitu(a,54,11)!=getbitu(d,38,11))goto done;
    e.sat=sat;e.nav_family=IONOSPP_NAV_CNAV;e.week=week;e.toes=toe;e.top=getbitu(a,54,11)*300.0;
    e.A=(sys==SYS_QZS?42164200.0:26559710.0)+scaled(a,81,26,-9);e.Adot=scaled(a,107,25,-21);e.deln=scaled(a,132,17,-44)*PI;
    e.ndot=scaled(a,149,23,-57)*PI;e.M0=scaled(a,172,33,-32)*PI;e.e=ldexp((double)u64(a,205,33),-34);e.omg=scaled(a,238,33,-32)*PI;
    e.OMG0=scaled(c,49,33,-32)*PI;e.i0=scaled(c,82,33,-32)*PI;e.OMGd=(-2.6E-9+scaled(c,115,17,-44))*PI;
    e.idot=scaled(c,132,15,-44)*PI;e.cis=scaled(c,147,16,-30);e.cic=scaled(c,163,16,-30);
    e.crs=scaled(c,179,24,-8);e.crc=scaled(c,203,24,-8);e.cus=scaled(c,227,21,-30);e.cuc=scaled(c,248,21,-30);
    e.f0=scaled(d,71,26,-35);e.f1=scaled(d,97,20,-48);e.f2=scaled(d,117,10,-60);
    e.modern_ura[0]=s64(d,49,5);e.modern_ura[1]=getbitu(d,54,3);e.modern_ura[2]=getbitu(d,57,3);
    e.modern_ura_valid=1;e.wnop=week;
    if(getbitu(d,14,6)==30) {
        double ion[8];int powers[8]={-30,-27,-24,-24,11,14,16,16};
        e.tgd[0]=scaled(d,127,13,-35);e.gps_isc_valid=e.gps_isc_present=0x4f;
        for(k=0;k<4;k++)e.gps_isc[k]=scaled(d,140+13*k,13,-35);
        for(k=0;k<8;k++)ion[k]=ldexp(getbits(d,192+8*k,8),powers[k]);
        if(sys==SYS_GPS&&ionospp_android_nav_set_gps_ion(ion))result|=4;
        {
            gtime_t transmit=gpst2time(week,tow),anchor=gpst2time(week,getbitu(a,20,17)*6.0);
            if(timediff(transmit,anchor)>302400.)transmit=timeadd(transmit,-604800.);
            if(timediff(transmit,anchor)<-302400.)transmit=timeadd(transmit,604800.);
            transmit=timeadd(transmit,type==258?-12.:-6.);
            if(sys==SYS_GPS)ionospp_ion_publish(sys,ION_RECORD_KLOB,0,"CNVX",svid,transmit,ion,8);
            if(sys==SYS_QZS&&ionospp_android_nav_set_qzs_wide_ion(ion,transmit,svid))result|=4;
        }
        e.wnop=week+((int)getbitu(d,256,8)-(week&255)+128+256)%256-128;
    }
    e.svh=getbitu(a,51,3);e.sva=(int)s64(a,65,5);e.toe=gpst2time(week,toe);e.toc=gpst2time(week,toc);
    e.ttr=gpst2time(week,tow); /* HOW TOW is the NEXT message start. */
    {gtime_t anchor=gpst2time(week,getbitu(a,20,17)*6.0);
     if(timediff(e.ttr,anchor)>302400.)e.ttr=timeadd(e.ttr,-604800.);
     if(timediff(e.ttr,anchor)<-302400.)e.ttr=timeadd(e.ttr,604800.);
     e.ttr=timeadd(e.ttr,type==258?-12.:-6.);}
    if(timediff(e.toe,e.ttr)>302400.)e.toe=timeadd(e.toe,-604800.);
    else if(timediff(e.toe,e.ttr)<-302400.)e.toe=timeadd(e.toe,604800.);
    if(timediff(e.toc,e.ttr)>302400.)e.toc=timeadd(e.toc,-604800.);
    else if(timediff(e.toc,e.ttr)<-302400.)e.toc=timeadd(e.toc,604800.);
    if(sys==SYS_QZS&&getbitu(d,14,6)==30){
        if(s64(d,127,13)==-4096)e.gps_isc_valid&=~0x40U;
        for(k=0;k<4;k++)if(s64(d,140+13*k,13)==-4096)e.gps_isc_valid&=~(1U<<k);
    }
    if(e.A>2.0E7&&e.A<5.0E7&&e.e>=0&&e.e<1&&ionospp_android_nav_add_eph(&e))result|=2;
done:pthread_mutex_unlock(&cnav_mutex);return result;
}

int ionospp_gps_cnav_feed(int svid,int type,int status,const unsigned char *b,int n,long long elapsed){
    return cnav_feed(SYS_GPS,svid,type,status,b,n,elapsed);
}
int ionospp_gps_cnav2_feed(int svid,int sf,const unsigned char *b,int n,long long elapsed){
    return cnav2_feed(SYS_GPS,svid,sf,b,n,elapsed);
}
int ionospp_qzss_modern_feed(int svid,int family,int sf,const unsigned char *b,int n,long long elapsed){
    if(svid<193||svid>202)return 0;
    if(family==IONOSPP_NAV_CNAV)return cnav_feed(SYS_QZS,svid,258,0,b,n,elapsed);
    if(family==IONOSPP_NAV_CNAV2)return cnav2_feed(SYS_QZS,svid,sf,b,n,elapsed);
    return 0;
}

int ionospp_bds_signal_unhealthy(const eph_t *e,const nav_t *nav,gtime_t t,unsigned char c){return ionospp_bds_signal_health(e,nav,t,c)!=0;}
int ionospp_gal_signal_unhealthy(const eph_t *e,const nav_t *nav,gtime_t t,unsigned char c){return ionospp_gal_signal_health(e,nav,t,c)!=0;}
int ionospp_gps_signal_unhealthy_in_pool(const eph_t *e,const nav_t *nav,gtime_t t,unsigned char c){return ionospp_gps_signal_health(e,nav,t,c)!=0;}
