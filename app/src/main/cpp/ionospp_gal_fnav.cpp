/* F/NAV parameter decoder adapted from RTKLIB rcvraw.c.
 * Copyright (C) 2009-2020 T.TAKASU; Copyright (C) 2014 T.SUZUKI.
 * BSD redistribution terms: third_party/RTKLIB-license.txt.
 * Android framing, CRC, freshness and publication are IonoSpp additions.
 */
#include <math.h>
#include <string.h>
#include <pthread.h>
#include "ionospp_gnss.h"
#include "ionospp_android_nav.h"
#include "ionospp_gal_fnav.h"

typedef struct { unsigned char page[4][31]; int iod; unsigned mask;
    long long seen[4]; } fnav_set_t;
static fnav_set_t sets[37][2];
static pthread_mutex_t mutex=PTHREAD_MUTEX_INITIALIZER;

static int decode_gal_fnav_eph(const unsigned char *buff, eph_t *eph)
{
    eph_t eph_gal={0};
    double tow[4],toc,tt,sqrtA;
    int i,week[3],svid,e5a_hs,e5a_dvs,type[4],iod_nav[4];
    
    trace(4,"decode_gal_fnav_eph:\n");
    
    i=0; /* page type 1 */
    type[0]     =getbitu(buff,i, 6);              i+= 6;
    svid        =getbitu(buff,i, 6);              i+= 6;
    iod_nav[0]  =getbitu(buff,i,10);              i+=10;
    toc         =getbitu(buff,i,14)*60.0;         i+=14;
    eph_gal.f0  =getbits(buff,i,31)*ldexp(1.0,-34);        i+=31;
    eph_gal.f1  =getbits(buff,i,21)*ldexp(1.0,-46);        i+=21;
    eph_gal.f2  =getbits(buff,i, 6)*ldexp(1.0,-59);        i+= 6;
    eph_gal.sva =getbitu(buff,i, 8);              i+= 8+11+11+14+5;
    eph_gal.tgd[0]=getbits(buff,i,10)*ldexp(1.0,-32);      i+=10; /* BGD E5a/E1 */
    e5a_hs      =getbitu(buff,i, 2);              i+= 2;
    week[0]     =getbitu(buff,i,12);              i+=12; /* gst-week */
    tow[0]      =getbitu(buff,i,20);              i+=20;
    e5a_dvs     =getbitu(buff,i, 1);
    
    i=31*8; /* page type 2 */
    type[1]     =getbitu(buff,i, 6);              i+= 6;
    iod_nav[1]  =getbitu(buff,i,10);              i+=10;
    eph_gal.M0  =getbits(buff,i,32)*ldexp(1.0,-31)*PI; i+=32;
    eph_gal.OMGd=getbits(buff,i,24)*ldexp(1.0,-43)*PI; i+=24;
    eph_gal.e   =getbitu(buff,i,32)*ldexp(1.0,-33);        i+=32;
    sqrtA       =getbitu(buff,i,32)*ldexp(1.0,-19);        i+=32;
    eph_gal.OMG0=getbits(buff,i,32)*ldexp(1.0,-31)*PI; i+=32;
    eph_gal.idot=getbits(buff,i,14)*ldexp(1.0,-43)*PI; i+=14;
    week[1]     =getbitu(buff,i,12);              i+=12;
    tow[1]      =getbitu(buff,i,20);
    
    i=62*8; /* page type 3 */
    type[2]     =getbitu(buff,i, 6);              i+= 6;
    iod_nav[2]  =getbitu(buff,i,10);              i+=10;
    eph_gal.i0  =getbits(buff,i,32)*ldexp(1.0,-31)*PI; i+=32;
    eph_gal.omg =getbits(buff,i,32)*ldexp(1.0,-31)*PI; i+=32;
    eph_gal.deln=getbits(buff,i,16)*ldexp(1.0,-43)*PI; i+=16;
    eph_gal.cuc =getbits(buff,i,16)*ldexp(1.0,-29);        i+=16;
    eph_gal.cus =getbits(buff,i,16)*ldexp(1.0,-29);        i+=16;
    eph_gal.crc =getbits(buff,i,16)*ldexp(1.0,-5);         i+=16;
    eph_gal.crs =getbits(buff,i,16)*ldexp(1.0,-5);         i+=16;
    eph_gal.toes=getbitu(buff,i,14)*60.0;         i+=14;
    week[2]     =getbitu(buff,i,12);              i+=12;
    tow[2]      =getbitu(buff,i,20);
    
    i=93*8; /* page type 4 */
    type[3]     =getbitu(buff,i, 6);              i+= 6;
    iod_nav[3]  =getbitu(buff,i,10);              i+=10;
    eph_gal.cic =getbits(buff,i,16)*ldexp(1.0,-29);        i+=16;
    eph_gal.cis =getbits(buff,i,16)*ldexp(1.0,-29);

    /* test page types */
    if (type[0]!=1||type[1]!=2||type[2]!=3||type[3]!=4) {
        trace(3,"decode_gal_fnav error: svid=%d type=%d %d %d %d\n",svid,
              type[0],type[1],type[2],type[3]);
        return 0;
    }
    /* test consistency of iod_nav */
    if (iod_nav[0]!=iod_nav[1]||iod_nav[0]!=iod_nav[2]||iod_nav[0]!=iod_nav[3]) {
        trace(3,"decode_gal_fnav error: svid=%d iod_nav=%d %d %d %d\n",svid,
              iod_nav[0],iod_nav[1],iod_nav[2],iod_nav[3]);
        return 0;
    }
    for(i=0;i<3;i++)if(week[i]<0||tow[i]<0||tow[i]>=604800||
        fabs(timediff(gst2time(week[i],tow[i]),gst2time(week[0],tow[0])))>120.)return 0;
    if (!(eph_gal.sat=satno(SYS_GAL,svid))) {
        trace(2,"decode_gal_fnav svid error: svid=%d\n",svid);
        return 0;
    }
    eph_gal.A=sqrtA*sqrtA;
    eph_gal.tgd[1]=0.0; /* BGD E5b/E1 */
    eph_gal.iode=eph_gal.iodc=iod_nav[0];
    eph_gal.svh=(e5a_hs<<4)|(e5a_dvs<<3);
    eph_gal.ttr=gst2time(week[0],tow[0]);
    tt=timediff(gst2time(week[0],eph_gal.toes),eph_gal.ttr);
    if      (tt> 302400.0) week[0]--; /* week consistent with toe */
    else if (tt<-302400.0) week[0]++;
    eph_gal.toe=gst2time(week[0],eph_gal.toes);
    eph_gal.toc=gst2time(week[0],toc);
    eph_gal.week=week[0]+1024; /* gal-week = gst-week + 1024 */
    eph_gal.code=0x0102; /* F/NAV: af0-af2,Toc,SISA for E5a,E1 */
    *eph=eph_gal;
    return 1;
}

/* CRC-24Q over the first 214 data bits, followed by 24 CRC bits. */
static int page_crc(const unsigned char *data) {
    unsigned int crc=0;
    int i;
    for(i=0;i<238;i++) {
        crc=(crc<<1)|getbitu(data,i,1);
        if(crc&0x1000000U) crc^=0x1864CFBU;
    }
    return crc==0;
}
int ionospp_gal_fnav_feed(int svid,int status,int mid,int sid,
        const unsigned char *data,int len,long long elapsed) {
    int type,iod,k,slot=0,result=0; long long lo,hi; eph_t eph;
    fnav_set_t *set;
    (void)mid;(void)sid;(void)status;
    if(!data||len!=30||svid<1||svid>36||elapsed<=0||(data[29]&3)||!page_crc(data)) return 0;
    type=getbitu(data,0,6);
    if(type<1||type>6) return 0;
    if(type>4) return 1;
    if(type==1&&(int)getbitu(data,6,6)!=svid) return 0;
    iod=getbitu(data,type==1?12:6,10);
    pthread_mutex_lock(&mutex);
    if(sets[svid][0].mask&&sets[svid][0].iod!=iod) {
        slot=1;
        if(sets[svid][1].mask&&sets[svid][1].iod!=iod) {
            slot=sets[svid][0].seen[0]<=sets[svid][1].seen[0]?0:1;
            memset(&sets[svid][slot],0,sizeof(fnav_set_t));
        }
    }
    set=&sets[svid][slot];set->iod=iod;
    memcpy(set->page[type-1],data,30);set->seen[type-1]=elapsed;set->mask|=1U<<(type-1);
    result=1;
    if(type==1) {
        double ion[4];int p=102;
        int week=(int)getbitu(data,155,12);double tow=getbitu(data,167,20);
        ion[0]=getbitu(data,p,11)*0.25;p+=11;
        ion[1]=getbits(data,p,11)*ldexp(1.0,-8);p+=11;
        ion[2]=getbits(data,p,14)*ldexp(1.0,-15);p+=14;
        ion[3]=getbitu(data,p,5);
        if(week>0&&tow<604800&&ionospp_android_nav_set_gal_ion(ion,gst2time(week,tow),svid))result|=4;
    }
    if(set->mask==15) {
        lo=hi=set->seen[0];
        for(k=1;k<4;k++){if(set->seen[k]<lo)lo=set->seen[k];if(set->seen[k]>hi)hi=set->seen[k];}
        if(hi-lo<=120000000000LL&&elapsed>=lo&&elapsed-lo<=120000000000LL&&
           decode_gal_fnav_eph(&set->page[0][0],&eph)&&eph.sat==satno(SYS_GAL,svid)&&
           eph.A>2.5E7&&eph.A<3.5E7&&eph.e>=0&&eph.e<1&&eph.toes<604800) {
            eph.bias_valid=GAL_BIAS_BGD_E1E5A;
            eph.nav_family=IONOSPP_NAV_FNAV;
            eph.signal_bad_known=2;
            if(ionospp_android_nav_add_eph(&eph))result|=2;
        }
    }
    pthread_mutex_unlock(&mutex);
    return result;
}
