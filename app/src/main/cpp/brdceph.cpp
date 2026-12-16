/*------------------------------------------------------------------------------
* brdceph.c : satellite broadcast ephemeris and clock functions
*-----------------------------------------------------------------------------*/
#include "ionospp_gnss.h"
#include "ionospp_qzss.h"
#include "ionospp_iflc.h"
#include "ionospp_nav_quality.h"

/* constants and macros ------------------------------------------------------*/

#define SQR(x)   ((x)*(x))

#define RE_GLO   6378136.0        /* radius of earth (m)            ref [2] */
#define MU_GPS   3.9860050E14     /* gravitational constant         ref [1] */
#define MU_GLO   3.9860044E14     /* gravitational constant         ref [2] */
#define MU_GAL   3.986004418E14   /* earth gravitational constant   ref [7] */
#define MU_CMP   3.986004418E14   /* earth gravitational constant   ref [9] */
#define J2_GLO   1.0826257E-3     /* 2nd zonal harmonic of geopot   ref [2] */

#define OMGE_GLO 7.292115E-5      /* earth angular velocity (rad/s) ref [2] */
#define OMGE_GAL 7.2921151467E-5  /* earth angular velocity (rad/s) ref [7] */
#define OMGE_CMP 7.292115E-5      /* earth angular velocity (rad/s) ref [9] */

#define SIN_5 -0.0871557427476582 /* sin(-5.0 deg) */
#define COS_5  0.9961946980917456 /* cos(-5.0 deg) */

#define ERREPH_GLO 5.0            /* error of glonass ephemeris (m) */
#define TSTEP    60.0             /* integration step glonass ephemeris (s) */
#define RTOL_KEPLER 1E-13         /* relative tolerance for Kepler equation */

#define DEFURASSR 0.15            /* default accurary of ssr corr (m) */
#define MAXECORSSR 10.0           /* max orbit correction of ssr (m) */
#define MAXCCORSSR (1E-6*CLIGHT)  /* max clock correction of ssr (m) */
#define MAXAGESSR 90.0            /* max age of ssr orbit and clock (s) */
#define MAXAGESSR_HRCLK 10.0      /* max age of ssr high-rate clock (s) */
#define STD_BRDCCLK 30.0          /* error of broadcast clock (m) */

#define MAX_ITER_KEPLER 30        /* max number of iteration of Kelpler */
#define BDS_GEO_MIN_A   4.0E7     /* GEO/IGSO semi-major axis threshold (m) */
#define BDS_GEO_MAX_I0  0.3       /* separates low-inclination GEO from IGSO */

/* variance by ura ephemeris (ref [1] 20.3.3.3.1.1) --------------------------*/
static double var_uraeph(int ura)
{
    const double ura_value[]={   
        2.4,3.4,4.85,6.85,9.65,13.65,24.0,48.0,96.0,192.0,384.0,768.0,1536.0,
        3072.0,6144.0
    };
    return ura<0||15<ura?SQR(6144.0):SQR(ura_value[ura]);
}
static double var_gal_sisa(const eph_t *e) {
    double sigma;
    if(e->sisa_valid)sigma=e->sisa_m;
    else if(e->sva<0||e->sva>125)sigma=-1;
    else if(e->sva<50)sigma=e->sva*.01;
    else if(e->sva<75)sigma=.5+(e->sva-50)*.02;
    else if(e->sva<100)sigma=1.+(e->sva-75)*.04;
    else sigma=2.+(e->sva-100)*.16;
    return sigma<0?SQR(6144.):SQR(fmax(.01,sigma));
}
static double cnav_nominal_ura(int n) {
    if(n<=-16||n>=15)return 6144.;
    if(n==1)return 2.8;if(n==3)return 5.7;if(n==5)return 11.3;
    return n<=6?pow(2.,1.+n/2.):ldexp(1.,n-2);
}
static double var_gps_cnav(gtime_t time,const eph_t *e) {
    int week;double dt,ed,ned;
    if(!e->modern_ura_valid)return SQR(6144.);
    if(e->modern_ura[1]<0||e->modern_ura[1]>7||e->modern_ura[2]<0||e->modern_ura[2]>7)return SQR(6144.);
    dt=time2gpst(time,&week);
    dt=fabs(dt-e->top+604800.*(week-e->wnop));
    ed=cnav_nominal_ura(e->sva);ned=cnav_nominal_ura((int)e->modern_ura[0]);
    ned+=ldexp(dt,-14-(int)e->modern_ura[1]);
    if(dt>93600.)ned+=ldexp(SQR(dt-93600.),-28-(int)e->modern_ura[2]);
    /* Conservative correlated upper envelope; no elevation-dependent
     * down-weighting is applied without the user elevation at this layer. */
    return SQR(ed+ned);
}

/* Legacy RTKLIB only recognizes BDS-2 GEO PRNs C01-C05. BDS-3 GEO PRNs
 * have changed over time, so use their broadcast orbital elements instead
 * of extending a brittle PRN list. IGSO has a similar semi-major axis but a
 * much larger inclination, which keeps the orbit classes separable. */
static int bds_geo_orbit(const eph_t *eph, int cnav, int prn)
{
    if (cnav) return eph->orbit_type==BDS_ORBIT_GEO;
    if (eph->orbit_type==BDS_ORBIT_GEO) return 1;
    return eph->A>BDS_GEO_MIN_A&&fabs(eph->i0)<BDS_GEO_MAX_I0;
}
/* broadcast ephemeris to satellite clock bias ---------------------------------
* compute satellite clock bias with broadcast ephemeris (gps, galileo, qzss)
* args   : gtime_t time     I   time by satellite clock (gpst)
*          eph_t *eph       I   broadcast ephemeris
* return : satellite clock bias (s) without relativeity correction
* notes  : see ref [1],[7],[8]
*          satellite clock does not include relativity correction and tdg
*-----------------------------------------------------------------------------*/
extern double eph2clk(gtime_t time, const eph_t *eph)
{
    double t;
    int i;
    
    t=timediff(time,eph->toc);
    
    for (i=0;i<2;i++) {
        t-=eph->f0+eph->f1*t+eph->f2*t*t;
    }
    return eph->f0+eph->f1*t+eph->f2*t*t;
}
/* broadcast ephemeris to satellite position and clock bias --------------------
* compute satellite position and clock bias with broadcast ephemeris (gps,
* galileo, qzss)
* args   : gtime_t time     I   time (gpst)
*          eph_t *eph       I   broadcast ephemeris
*          double *rs       O   satellite position (ecef) {x,y,z} (m)
*          double *dts      O   satellite clock bias (s)
*          double *var      O   satellite position and clock variance (m^2)
* return : none
* notes  : see ref [1],[7],[8]
*          satellite clock includes relativity correction without code bias
*          (tgd or bgd)
*-----------------------------------------------------------------------------*/
extern void eph2pos(gtime_t time, const eph_t *eph, double *rs, double *dts,
                    double *var)
{
    double tk,M,E,Ek,sinE,cosE,u,r,i,O,sin2u,cos2u,x,y,sinO,cosO,cosi,mu,omge;
    double A;
    int cnav;
    double xg,yg,zg,sino,coso;
    int n,sys,prn;
       
    if (eph->A<=0.0) {
        rs[0]=rs[1]=rs[2]=*dts=*var=0.0;
        return;
    }
    tk=timediff(time,eph->toe);
    
    switch ((sys=satsys(eph->sat,&prn))) {
        case SYS_GAL: mu=MU_GAL; omge=OMGE_GAL; break;
        case SYS_CMP: mu=MU_CMP; omge=OMGE_CMP; break;
        default:      mu=MU_GPS; omge=OMGE;     break;
    }
    cnav=(sys==SYS_CMP&&(eph->flag==BDS_NAV_TYPE_CNAV1||
                       eph->flag==BDS_NAV_TYPE_CNAV2))||
         ((sys==SYS_GPS||sys==SYS_QZS)&&(eph->nav_family==IONOSPP_NAV_CNAV||
                                      eph->nav_family==IONOSPP_NAV_CNAV2));
    A=cnav?eph->A+eph->Adot*tk:eph->A;
    if (A<=0.0) {
        rs[0]=rs[1]=rs[2]=*dts=*var=0.0;
        return;
    }
    M=eph->M0+(sqrt(mu/(eph->A*eph->A*eph->A))+eph->deln+
               (cnav?0.5*eph->ndot*tk:0.0))*tk;
    
    for (n=0,E=M,Ek=0.0;fabs(E-Ek)>RTOL_KEPLER&&n<MAX_ITER_KEPLER;n++) {
        Ek=E; E-=(E-eph->e*sin(E)-M)/(1.0-eph->e*cos(E));
    }
    if (n>=MAX_ITER_KEPLER) {
        sprintf(PPP_Glo.chMsg,"*** ERROR: eph2pos: kepler iteration overflow sat=%2d\n",eph->sat);
		outDebug(OUTWIN,OUTFIL,0);
        return;
    }
    sinE=sin(E); cosE=cos(E);
    
    u=atan2(sqrt(1.0-eph->e*eph->e)*sinE,cosE-eph->e)+eph->omg;
    r=A*(1.0-eph->e*cosE);
    i=eph->i0+eph->idot*tk;
    sin2u=sin(2.0*u); cos2u=cos(2.0*u);
    u+=eph->cus*sin2u+eph->cuc*cos2u;
    r+=eph->crs*sin2u+eph->crc*cos2u;
    i+=eph->cis*sin2u+eph->cic*cos2u;
    x=r*cos(u); y=r*sin(u); cosi=cos(i);
    
    /* beidou geo satellite (ref [9]) */
    if (sys==SYS_CMP&&bds_geo_orbit(eph,cnav,prn)) {
        O=eph->OMG0+eph->OMGd*tk-omge*eph->toes;
        sinO=sin(O); cosO=cos(O);
        xg=x*cosO-y*cosi*sinO;
        yg=x*sinO+y*cosi*cosO;
        zg=y*sin(i);
        sino=sin(omge*tk); coso=cos(omge*tk);
        rs[0]= xg*coso+yg*sino*COS_5+zg*sino*SIN_5;
        rs[1]=-xg*sino+yg*coso*COS_5+zg*coso*SIN_5;
        rs[2]=-yg*SIN_5+zg*COS_5;
    }
    else {
        O=eph->OMG0+(eph->OMGd-omge)*tk-omge*eph->toes;
        sinO=sin(O); cosO=cos(O);
        rs[0]=x*cosO-y*cosi*sinO;
        rs[1]=x*sinO+y*cosi*cosO;
        rs[2]=y*sin(i);
    }
    tk=timediff(time,eph->toc);
    *dts=eph->f0+eph->f1*tk+eph->f2*tk*tk;
    
    /* relativity correction */
    *dts-=2.0*sqrt(mu*A)*eph->e*sinE/SQR(CLIGHT);
    
    /* position and clock error variance */
    {unsigned quality=0;
    if(!ionospp_nav_quality(eph,&quality))*var=SQR(1e6);
    else if(quality&NAVQ_ENGINEERING)*var=SQR(100.0);
    else *var=eph->nav_family==IONOSPP_NAV_REDCED?SQR(100.0):
        (sys==SYS_GAL?var_gal_sisa(eph):
         (cnav?(sys==SYS_GPS||sys==SYS_QZS?var_gps_cnav(time,eph):SQR(10.0)):var_uraeph(eph->sva)));
    }
}
/* glonass orbit differential equations --------------------------------------*/
static void deq(const double *x, double *xdot, const double *acc)
{
    double a,b,c,r2=dot(x,x,3),r3=r2*sqrt(r2),omg2=SQR(OMGE_GLO);
    
    if (r2<=0.0) {
        xdot[0]=xdot[1]=xdot[2]=xdot[3]=xdot[4]=xdot[5]=0.0;
        return;
    }
    /* ref [2] A.3.1.2 with bug fix for xdot[4],xdot[5] */
    a=1.5*J2_GLO*MU_GLO*SQR(RE_GLO)/r2/r3; /* 3/2*J2*mu*Ae^2/r^5 */
    b=5.0*x[2]*x[2]/r2;                    /* 5*z^2/r^2 */
    c=-MU_GLO/r3-a*(1.0-b);                /* -mu/r^3-a(1-b) */
    xdot[0]=x[3]; xdot[1]=x[4]; xdot[2]=x[5];
    xdot[3]=(c+omg2)*x[0]+2.0*OMGE_GLO*x[4]+acc[0];
    xdot[4]=(c+omg2)*x[1]-2.0*OMGE_GLO*x[3]+acc[1];
    xdot[5]=(c-2.0*a)*x[2]+acc[2];
}
/* glonass position and velocity by numerical integration --------------------*/
static void glorbit(double t, double *x, const double *acc)
{
    double k1[6],k2[6],k3[6],k4[6],w[6];
    int i;
    
    deq(x,k1,acc); for (i=0;i<6;i++) w[i]=x[i]+k1[i]*t/2.0;
    deq(w,k2,acc); for (i=0;i<6;i++) w[i]=x[i]+k2[i]*t/2.0;
    deq(w,k3,acc); for (i=0;i<6;i++) w[i]=x[i]+k3[i]*t;
    deq(w,k4,acc);
    for (i=0;i<6;i++) x[i]+=(k1[i]+2.0*k2[i]+2.0*k3[i]+k4[i])*t/6.0;
}
/* glonass ephemeris to satellite clock bias -----------------------------------
* compute satellite clock bias with glonass ephemeris
* args   : gtime_t time     I   time by satellite clock (gpst)
*          geph_t *geph     I   glonass ephemeris
* return : satellite clock bias (s)
* notes  : see ref [2]
*-----------------------------------------------------------------------------*/
extern double geph2clk(gtime_t time, const geph_t *geph)
{
    double t;
    int i;
    
    t=timediff(time,geph->toe);
    
    for (i=0;i<2;i++) {
        t-=-geph->taun+geph->gamn*t;
    }
    return -geph->taun+geph->gamn*t;
}
/* glonass ephemeris to satellite position and clock bias ----------------------
* compute satellite position and clock bias with glonass ephemeris
* args   : gtime_t time     I   time (gpst)
*          geph_t *geph     I   glonass ephemeris
*          double *rs       O   satellite position {x,y,z} (ecef) (m)
*          double *dts      O   satellite clock bias (s)
*          double *var      O   satellite position and clock variance (m^2)
* return : none
* notes  : see ref [2]
*-----------------------------------------------------------------------------*/
extern void geph2pos(gtime_t time, const geph_t *geph, double *rs, double *dts,
                     double *var)
{
    double t,tt,x[6];
    int i;
      
    t=timediff(time,geph->toe);
    
    *dts=-geph->taun+geph->gamn*t;
    
    for (i=0;i<3;i++) {
        x[i  ]=geph->pos[i];
        x[i+3]=geph->vel[i];
    }
    for (tt=t<0.0?-TSTEP:TSTEP;fabs(t)>1E-9;t-=tt) {
        if (fabs(t)<TSTEP) tt=t;
        glorbit(tt,x,geph->acc);
    }
    for (i=0;i<3;i++) rs[i]=x[i];
    
    if(!ionospp_glo_quality(geph,NULL,var))*var=SQR(1e6);
}
/* select ephememeris --------------------------------------------------------*/
static unsigned int bds_signal_mask(unsigned char code)
{
    if (code==CODE_L1D||code==CODE_L1P||code==CODE_L1X) return BDS_SIGNAL_B1C;
    if (code==CODE_L5D||code==CODE_L5P||code==CODE_L5X) return BDS_SIGNAL_B2A;
    return 0U;
}

static int bds_nav_score(const eph_t *eph, unsigned char code)
{
    int type=eph->flag;
    if (code==CODE_L1D) return type==BDS_NAV_TYPE_CNAV1?0:1000;
    if (code==CODE_L5D) return type==BDS_NAV_TYPE_CNAV2?0:1000;
    if (code==CODE_L1P||code==CODE_L1X) {
        if (type==BDS_NAV_TYPE_CNAV1) return 0;
        if (type==BDS_NAV_TYPE_CNAV2) return 1;
        return 1000;
    }
    if (code==CODE_L5P||code==CODE_L5X) {
        if (type==BDS_NAV_TYPE_CNAV2) return 0;
        if (type==BDS_NAV_TYPE_CNAV1) return 1;
        return 1000;
    }
    if (type==BDS_NAV_TYPE_D1||type==BDS_NAV_TYPE_D2||type==0) return 0;
    return 1000;
}

static eph_t *seleph(gtime_t time, int sat, int iode, unsigned char obs_code,
                     const nav_t *nav)
{
    double t,tmax,tmin;
    int i,j=-1,best_score=100000;
    int sys=satsys(sat,NULL);
    
    switch (satsys(sat,NULL)) {
        case SYS_QZS: tmax=MAXDTOE_QZS+1.0; break;
        case SYS_GAL: tmax=MAXDTOE_GAL+1.0; break;
        case SYS_CMP: tmax=MAXDTOE_CMP+1.0; break;
        default: tmax=MAXDTOE+1.0; break;
    }
    tmin=tmax+1.0;
    
    for (i=0;i<nav->n;i++) {
        if (nav->eph[i].sat!=sat) continue;
        if (iode>=0&&nav->eph[i].iode!=iode) continue;
        if ((t=fabs(timediff(nav->eph[i].toe,time)))>tmax) continue;
        if (sys==SYS_CMP) {
            unsigned int signal=bds_signal_mask(obs_code);
            int score=bds_nav_score(nav->eph+i,obs_code);
            if (score>=1000) continue;
            if (signal&&(nav->eph[i].signal_bad_known&signal)&&
                (nav->eph[i].signal_bad&signal)) continue;
            if (nav->eph[i].svh) score+=100;
            if (score>best_score) continue;
            if (score<best_score) {j=-1; tmin=tmax+1.0; best_score=score;}
        }
        else if (sys==SYS_QZS) {
            if (ionospp_qzss_signal_unhealthy(nav->eph+i,obs_code)) continue;
        }
        if (iode>=0) return nav->eph+i;
        if (t<=tmin) {j=i; tmin=t;} /* toe closest to time */
    }
    if (iode>=0||j<0) {
        sprintf(PPP_Glo.chMsg,"*** ERROR: no broadcast ephemeris: %s sat=%2d iode=%3d\n",time_str(time,0),
              sat,iode);
		outDebug(0,OUTFIL,0);
        return NULL;
    }
    return nav->eph+j;
}
/* select glonass ephememeris ------------------------------------------------*/
static geph_t *selgeph(gtime_t time, int sat, int iode, const nav_t *nav)
{
    double t,tmax=MAXDTOE_GLO,tmin=tmax+1.0;
    int i,j=-1;
    
    for (i=0;i<nav->ng;i++) {
        if (nav->geph[i].sat!=sat) continue;
        if (iode>=0&&nav->geph[i].iode!=iode) continue;
        if ((t=fabs(timediff(nav->geph[i].toe,time)))>tmax) continue;
        if (iode>=0) return nav->geph+i;
        if (t<=tmin) {j=i; tmin=t;} /* toe closest to time */
    }
    if (iode>=0||j<0) {
        sprintf(PPP_Glo.chMsg,"*** ERROR: no glonass ephemeris  : %s sat=%2d iode=%2d\n",time_str(time,0),
              sat,iode);
		outDebug(OUTWIN,OUTFIL,0);
        return NULL;
    }
    return nav->geph+j;
}
/* satellite clock with broadcast ephemeris ----------------------------------*/
static int ephclk(gtime_t time, gtime_t teph, int sat, unsigned char obs_code,
                  const nav_t *nav, double *dts)
{
    eph_t  *eph;
    geph_t *geph;
    int sys;
    
    sys=satsys(sat,NULL);
    
    if (sys==SYS_GPS||sys==SYS_GAL||sys==SYS_QZS||sys==SYS_CMP) {
        if (!(eph=seleph(teph,sat,-1,obs_code,nav))) return 0;
        *dts=eph2clk(time,eph);
    }
    else if (sys==SYS_GLO) {
        if (!(geph=selgeph(teph,sat,-1,nav))) return 0;
        *dts=geph2clk(time,geph);
    }
    else return 0;
    
    return 1;
}
/* satellite position and clock by broadcast ephemeris -----------------------*/
static int ephpos(gtime_t time, gtime_t teph, int sat, unsigned char obs_code,
                  const nav_t *nav, int iode, double *rs, double *dts,
                  double *var, int *svh)
{
    eph_t  *eph;
    geph_t *geph;
    double rst[3],dtst[1],tt=1E-3;
    int i,sys;
    
    sys=satsys(sat,NULL);
    
    *svh=-1;
    
    if (sys==SYS_GPS||sys==SYS_GAL||sys==SYS_QZS||sys==SYS_CMP) {
        if (!(eph=seleph(teph,sat,iode,obs_code,nav))) return 0;
        eph2pos(time,eph,rs,dts,var);
        time=timeadd(time,tt);
        eph2pos(time,eph,rst,dtst,var);
        *svh=sys==SYS_QZS?ionospp_qzss_signal_unhealthy(eph,obs_code):eph->svh;
    }
    else if (sys==SYS_GLO) {
        if (!(geph=selgeph(teph,sat,iode,nav))) return 0;
        geph2pos(time,geph,rs,dts,var);
        time=timeadd(time,tt);
        geph2pos(time,geph,rst,dtst,var);
        *svh=geph->svh;
    }
    else return 0;
    
    /* satellite velocity and clock drift by differential approx */
    for (i=0;i<3;i++) rs[i+3]=(rst[i]-rs[i])/tt;
    dts[1]=(dtst[0]-dts[0])/tt;
    
    return 1;
}
/* satellite position and clock ------------------------------------------------
* compute satellite position, velocity and clock
* args   : gtime_t time     I   time (gpst)
*          gtime_t teph     I   time to select ephemeris (gpst)
*          int    sat       I   satellite number
*          nav_t  *nav      I   navigation data
*          int    ephopt    I   ephemeris option (EPHOPT_???)
*          double *rs       O   sat position and velocity (ecef)
*                               {x,y,z,vx,vy,vz} (m|m/s)
*          double *dts      O   sat clock {bias,drift} (s|s/s)
*          double *var      O   sat position and clock error variance (m^2)
*          int    *svh      O   sat health flag (-1:correction not available)
* return : status (1:ok,0:error)
* notes  : satellite position is referenced to antenna phase center
*          satellite clock does not include code bias correction (tgd or bgd)
*-----------------------------------------------------------------------------*/
extern int satpos(gtime_t time, gtime_t teph, int sat, int ephopt,
                  const nav_t *nav, double *rs, double *dts, double *var,
                  int *svh)
{   
    *svh=0;
    
    switch (ephopt) {
        case EPHOPT_BRDC: return ephpos(time,teph,sat,CODE_NONE,nav,-1,rs,dts,var,svh);
        case EPHOPT_PREC:
            if(nav->nc<2 || nav->pcvs[sat-1].sat!=sat || (nav->pcvs[sat-1].ts.time && timediff(time,nav->pcvs[sat-1].ts)<0) || (nav->pcvs[sat-1].te.time && timediff(time,nav->pcvs[sat-1].te)>0)) { *svh=-1;return 0; }
            if(!peph2pos(time,sat,nav,1,rs,dts,var)||!isfinite(dts[0])||dts[0]==0) { *svh=-1;return 0; }
            return 1;
    }
    *svh=-1;
    return 0;
}

/* satellite positions and clocks ----------------------------------------------
* compute satellite positions, velocities and clocks
* args   : gtime_t teph     I   time to select ephemeris (gpst)
*          obsd_t *obs      I   observation data
*          int    n         I   number of observation data
*          nav_t  *nav      I   navigation data
*          int    ephopt    I   ephemeris option (EPHOPT_???)
*          double *rs       O   satellite positions and velocities (ecef)
*          double *dts      O   satellite clocks
*          double *var      O   sat position and clock error variances (m^2)
*          int    *svh      O   sat health flag (-1:correction not available)
* return : none
* notes  : rs [(0:2)+i*6]= obs[i] sat position {x,y,z} (m)
*          rs [(3:5)+i*6]= obs[i] sat velocity {vx,vy,vz} (m/s)
*          dts[(0:1)+i*2]= obs[i] sat clock {bias,drift} (s|s/s)
*          var[i]        = obs[i] sat position and clock error variance (m^2)
*          svh[i]        = obs[i] sat health flag
*          if no navigation data, set 0 to rs[], dts[], var[] and svh[]
*          satellite position and clock are values at signal transmission time
*          satellite position is referenced to antenna phase center
*          satellite clock does not include code bias correction (tgd or bgd)
*          any pseudorange and broadcast ephemeris are always needed to get
*          signal transmission time
*-----------------------------------------------------------------------------*/
extern void ionospp_sat_states_from_pseudorange(gtime_t teph, const obsd_t *obs, int n, const nav_t *nav,
                    int ephopt, double *rs, double *dts, double *var, int *svh)
{
    gtime_t time[MAXOBS]={{0}};
    double dt,pr;
    int i,j;
    
    for (i=0;i<n&&i<2*MAXOBS;i++) {
        for (j=0;j<6;j++) rs [j+i*6]=0.0;
        for (j=0;j<2;j++) dts[j+i*2]=0.0;
        var[i]=0.0; svh[i]=0;
        
        /* search any psuedorange */
        for (j=0,pr=0.0;j<NFREQ;j++) if ((pr=obs[i].P[j])!=0.0) break;
        
        if (j>=NFREQ) {
            sprintf(PPP_Glo.chMsg,"*** WARNING: no pseudorange %s sat=%2d\n",
				time_str(obs[i].time,3),obs[i].sat);
			outDebug(OUTWIN,OUTFIL,0);
            continue;
        }
        /* transmission time by satellite clock */
        time[i]=timeadd(obs[i].time,-pr/CLIGHT);
        
        /* Strict precise path obtains transmit-time correction from CLK only. */
        if(ephopt==EPHOPT_PREC) {
            if(!satpos(time[i],teph,obs[i].sat,ephopt,nav,rs+i*6,dts+i*2,var+i,svh+i))continue;
            time[i]=timeadd(time[i],-dts[i*2]);
            if(!satpos(time[i],teph,obs[i].sat,ephopt,nav,rs+i*6,dts+i*2,var+i,svh+i)) {
                memset(rs+i*6,0,6*sizeof(double));svh[i]=-1;
            }
            continue;
        }
        /* satellite clock bias by broadcast ephemeris */
        if (!ephclk(time[i],teph,obs[i].sat,obs[i].code[j],nav,&dt)) {
            sprintf(PPP_Glo.chMsg,"*** WARNING: no broadcast clock %s sat=%2d (nav->n=%d, nav->ng=%d)\n",
				time_str(time[i],3),obs[i].sat,nav->n,nav->ng);
			outDebug(0,OUTFIL,0);
            continue;
        }
        time[i]=timeadd(time[i],-dt);
        
        /* satellite position and clock at transmission time */
        if (ephopt==EPHOPT_BRDC) {
            if (!ephpos(time[i],teph,obs[i].sat,obs[i].code[j],nav,-1,
                        rs+i*6,dts+i*2,var+i,svh+i)) {
                sprintf(PPP_Glo.chMsg,"*** WARNING: no ephemeris %s sat=%2d (nav->n=%d, nav->ng=%d)\n",
                    time_str(time[i],3),obs[i].sat,nav->n,nav->ng);
                outDebug(0,0,0);
                continue;
            }
        }
        else if (!satpos(time[i],teph,obs[i].sat,ephopt,nav,rs+i*6,dts+i*2,var+i,
                         svh+i)) {
            sprintf(PPP_Glo.chMsg,"*** WARNING: no ephemeris %s sat=%2d (nav->n=%d, nav->ng=%d)\n",
				time_str(time[i],3),obs[i].sat,nav->n,nav->ng);
			outDebug(0,0,0);
            continue;
        }
        /* if no precise clock available, use broadcast clock instead */
        if (dts[i*2]==0.0) {
            if (!ephclk(time[i],teph,obs[i].sat,obs[i].code[j],nav,dts+i*2)) continue;
            dts[1+i*2]=0.0;
            *var=SQR(STD_BRDCCLK);
        }
    }
}

/*
 * Satellite positions for IFLC observations.  The planner has already bound
 * each accepted code pair to one navigation record; use that exact record for
 * transmission time, clock, position and clock drift.
 */
extern void ionospp_satposs_with_plans(
        gtime_t teph, const obsd_t *obs, int n, const nav_t *nav, int ephopt,
        const ionospp_iflc_plan_t *plans,
        double *rs, double *dts, double *var, int *svh)
{
    int i, j;
    (void)teph;
    for (i = 0; i < n && i < MAXOBS; i++) {
        gtime_t tx;
        double dt, rst[3], dtst[1], tt = 1E-3;
        const ionospp_iflc_plan_t *plan = plans + i;

        for (j = 0; j < 6; j++) rs[j + i * 6] = 0.0;
        for (j = 0; j < 2; j++) dts[j + i * 2] = 0.0;
        var[i] = 0.0;
        svh[i] = -1;
        if (!plan->valid || plan->sat != obs[i].sat ||
            !isfinite(plan->pseudorange) || plan->pseudorange == 0.0) continue;

        tx = timeadd(obs[i].time, -plan->pseudorange / CLIGHT);
        if (ephopt != EPHOPT_BRDC) {
            if (!satpos(tx, obs[i].time, obs[i].sat, ephopt, nav,
                        rs + i * 6, dts + i * 2, var + i, svh + i)) continue;
            tx=timeadd(tx,-dts[i*2]);
            if(!satpos(tx,obs[i].time,obs[i].sat,ephopt,nav,rs+i*6,dts+i*2,var+i,svh+i))continue;
            continue;
        }

        if (plan->geph_index >= 0 && plan->geph_index < nav->ng) {
            const geph_t *geph = nav->geph + plan->geph_index;
            dt = geph2clk(tx, geph);
            tx = timeadd(tx, -dt);
            geph2pos(tx, geph, rs + i * 6, dts + i * 2, var + i);
            geph2pos(timeadd(tx, tt), geph, rst, dtst, var + i);
            svh[i] = geph->svh;
        }
        else if (plan->eph_index >= 0 && plan->eph_index < nav->n) {
            const eph_t *eph = nav->eph + plan->eph_index;
            dt = eph2clk(tx, eph);
            tx = timeadd(tx, -dt);
            eph2pos(tx, eph, rs + i * 6, dts + i * 2, var + i);
            eph2pos(timeadd(tx, tt), eph, rst, dtst, var + i);
            svh[i] = eph->svh;
            /* Admission checked the two selected signals. An unrelated
             * Galileo/QZSS unhealthy signal must not be rejected again by
             * the generic whole-satellite satexclude() test. */
            if (plan->sys == SYS_GAL || plan->sys == SYS_QZS ||
                (plan->sys==SYS_GPS&&(eph->nav_family==IONOSPP_NAV_CNAV||eph->nav_family==IONOSPP_NAV_CNAV2))) svh[i] = 0;
        }
        else continue;

        for (j = 0; j < 3; j++) {
            rs[i * 6 + 3 + j] = (rst[j] - rs[i * 6 + j]) / tt;
        }
        dts[i * 2 + 1] = (dtst[0] - dts[i * 2]) / tt;
    }
}
