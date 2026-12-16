/* Known-position IF code noise extraction, precise products,
 * receiver-clock arithmetic mean. No positioning truth is fixed in SPP.
 * Hopfield: quartic dry/wet refractivity integrated along a spherical ray;
 * explicit surface meteorology. Integration/QC details were not published. */
#include "ionospp_roti_precise.h"
#include "ionospp_roti.h"
#include <float.h>
#include <memory>
#include <new>
static int fail(char *e,size_t n,const char *s) {snprintf(e,n,"Precise ROTI: %s",s);return 0;}
static int line(FILE *f,char *s,int n) {
    if(!fgets(s,n,f))return 0;
    size_t k=strlen(s);if(!k||s[k-1]!='\n')return 0;
    while(k&&(s[k-1]=='\n'||s[k-1]=='\r'))s[--k]=0;
    return k>0;
}
int ionospp_roti_load_precise_config(const char *path,nav_t *nav,ionospp_roti_precise_config_t *c,char *err,size_t cap) {
    FILE *f=fopen(path,"r");char s[4096],extra;pcvs_t pcvs={0};int i,sp3n,clkn,week1,week2,v2;double tow1,tow2;
    if(!f)return fail(err,cap,"cannot open frozen configuration");
    memset(c,0,sizeof(*c));
#define READ() do {if(!line(f,s,sizeof(s)))goto bad;}while(0)
    READ();
    v2=!strcmp(s,"IONOSPP_ROTI_PRECISE_V2")||!strcmp(s,"IONOSPP_WENG_PRECISE_V2");
    if(!v2&&strcmp(s,"IONOSPP_ROTI_PRECISE_V1")&&strcmp(s,"IONOSPP_WENG_PRECISE_V1"))goto bad;
    READ();if(sscanf(s,"%lf %lf %lf %c",&c->marker[0],&c->marker[1],&c->marker[2],&extra)!=3||norm(c->marker,3)<6e6||norm(c->marker,3)>7e6)goto bad;
    READ();if(sscanf(s,"%lf %lf %lf %c",&c->antenna_enu[0],&c->antenna_enu[1],&c->antenna_enu[2],&extra)!=3||norm(c->antenna_enu,3)>100)goto bad;
    READ();if(sscanf(s,"%d %lf %d %lf %c",&week1,&tow1,&week2,&tow2,&extra)!=4||week1<0||week2<0||tow1<0||tow1>=604800||tow2<0||tow2>=604800)goto bad;
    if(!isfinite(tow1)||!isfinite(tow2))goto bad;
    for(i=0;i<3;i++)if(!isfinite(c->marker[i])||!isfinite(c->antenna_enu[i]))goto bad;
    c->valid_from=gpst2time(week1,tow1);c->valid_until=gpst2time(week2,tow2);if(timediff(c->valid_until,c->valid_from)<=0)goto bad;
    READ();if(sscanf(s,"%lf %lf %lf %c",&c->pressure_hpa,&c->temperature_k,&c->humidity,&extra)!=3||!isfinite(c->pressure_hpa)||!isfinite(c->temperature_k)||!isfinite(c->humidity)||c->pressure_hpa<100||c->pressure_hpa>1100||c->temperature_k<200||c->temperature_k>330||c->humidity<0||c->humidity>1)goto bad;
    READ();if(sscanf(s,"%d %c",&c->fitted,&extra)!=1||(c->fitted!=0&&c->fitted!=1))goto bad;
    for(i=0;i<4;i++) {READ();if(sscanf(s,"%lf %lf %lf %c",c->coefficients[i],c->coefficients[i]+1,c->coefficients[i]+2,&extra)!=3)goto bad;
        for(int j=0;j<3;j++)if(!isfinite(c->coefficients[i][j]))goto bad;
        if(c->coefficients[i][0]<=0||c->coefficients[i][1]<0||c->coefficients[i][2]<=0)goto bad;
    }
    READ();if(sscanf(s,"%d %c",&sp3n,&extra)!=1||sp3n<1||sp3n>16)goto bad;
    for(i=0;i<sp3n;i++){READ();readsp3(s,nav,0);}
    READ();if(sscanf(s,"%d %c",&clkn,&extra)!=1||clkn<1||clkn>16)goto bad;
    for(i=0;i<clkn;i++){READ();if(!readrnxc(s,nav))goto bad;}
    READ();if(!readpcv(s,&pcvs)||!pcvs.n)goto bad;
    for(i=0;i<32;i++){pcv_t *p=searchpcv(i+1,"",c->valid_from,&pcvs);if(p)nav->pcvs[i]=*p;}
    free(pcvs.pcv);pcvs.pcv=NULL;
    if(v2) {
        int cells;double lo,hi;
        READ();if(sscanf(s,"%d %d %lf %lf %c",&c->solver_broadcast_corrections,&cells,&lo,&hi,&extra)!=4||
            (c->solver_broadcast_corrections!=0&&c->solver_broadcast_corrections!=1)||cells!=0||
            !isfinite(lo)||!isfinite(hi)||lo<0||hi<=lo||hi>timediff(c->valid_until,c->valid_from))goto bad;
    }
    if(fgetc(f)!=EOF)goto bad;fclose(f);
    if(nav->ne<11||nav->nc<2)return fail(err,cap,"insufficient precise SP3/CLK records");
    {double pos[3],delta[3];ecef2pos(c->marker,pos);enu2ecef(pos,c->antenna_enu,delta);for(i=0;i<3;i++)c->receiver[i]=c->marker[i]+delta[i];}
    return 1;
bad: free(pcvs.pcv);fclose(f);return fail(err,cap,"invalid configuration, product or antenna data");
#undef READ
}
static double layer(double el,double height,double refractivity) {
    const double radius=6371000.;double se=sin(el),distance=sqrt(radius*radius*se*se+2*radius*height+height*height)-radius*se,sum=0;
    const int count=128;double step=distance/count;
    for(int i=0;i<=count;i++) {double t=i*step,h=sqrt(radius*radius+t*t+2*radius*t*se)-radius;double b=fmax(0,1-h/height);sum+=(i==0||i==count?1:i%2?4:2)*b*b*b*b;}
    return refractivity*1e-6*sum*step/3;
}
double ionospp_roti_hopfield_delay(double el,const ionospp_roti_precise_config_t *c) {
    if(!c||!isfinite(el)||el<=0||el>PI/2||!isfinite(c->pressure_hpa)||c->pressure_hpa<=0||!isfinite(c->temperature_k)||c->temperature_k<200||c->temperature_k>330||!isfinite(c->humidity)||c->humidity<0||c->humidity>1)return NAN;
    double t=c->temperature_k,e=c->humidity*6.11*pow(10,7.5*(t-273.15)/(t-35.85));
    return layer(el,40136+148.72*(t-273.16),77.64*c->pressure_hpa/t)+layer(el,11000,371800*e/(t*t)-12.96*e/t);
}
int ionospp_roti_write_noise_epoch(FILE *out,const obsd_t *obs,int n,const nav_t *nav,const prcopt_t *opt,const ionospp_roti_precise_config_t *c,const void *ptr) {
    const ionospp_roti_sample_t *samples=(const ionospp_roti_sample_t *)ptr;
    double residual[MAXOBS],el[MAXOBS],p3[MAXOBS],rho[MAXOBS],clk[MAXOBS],trop[MAXOBS],sum=0,pos[3];int usable[MAXOBS]={0},count=0;
    std::unique_ptr<ionospp_iflc_plan_t[]> plan_storage(new (std::nothrow) ionospp_iflc_plan_t[MAXOBS]);
    if(!plan_storage)return 0;
    ionospp_iflc_plan_t *plans=plan_storage.get();
    if(n>MAXOBS||timediff(obs[0].time,c->valid_from)<0||timediff(obs[0].time,c->valid_until)>=0)return 0;
    ecef2pos(c->receiver,pos);ionospp_iflc_build_epoch(obs,n,nav,opt,IONOSPP_SPP_DOMAIN_POSTPROCESSED,plans);
    for(int i=0;i<n;i++) {
        double rs[6],dts[2],v,e[3],azel[2];int svh;
        p3[i]=rho[i]=clk[i]=trop[i]=el[i]=residual[i]=NAN;
        if(!plans[i].valid||plans[i].pair!=IONOSPP_IFPAIR_GPS_L1_L2)continue;
        p3[i]=plans[i].pseudorange;gtime_t tx=timeadd(obs[i].time,-p3[i]/CLIGHT);
        if(!satpos(tx,obs[i].time,obs[i].sat,EPHOPT_PREC,nav,rs,dts,&v,&svh)||svh<0)continue;
        tx=timeadd(tx,-dts[0]);if(!satpos(tx,obs[i].time,obs[i].sat,EPHOPT_PREC,nav,rs,dts,&v,&svh)||svh<0)continue;
        rho[i]=geodist(rs,c->receiver,e);satazel(pos,e,azel);el[i]=azel[1];if(el[i]<15*D2R)continue;
        clk[i]=CLIGHT*dts[0];trop[i]=ionospp_roti_hopfield_delay(el[i],c);residual[i]=p3[i]-rho[i]+clk[i]-trop[i];
        if(!isfinite(residual[i]))continue;
        usable[i]=1;sum+=residual[i];count++;
    }
    double mean=count?sum/count:NAN;
    for(int i=0;i<n;i++) {if(satsys(obs[i].sat,NULL)!=SYS_GPS)continue;int week;double tow=time2gpst(obs[i].time,&week);
        fprintf(out,"%d,%.17g,%d,%d,%d,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%d,%.17g,%d,%d\n",week,tow,obs[i].sat,usable[i],count,samples[i].arc_id,samples[i].valid,el[i]*R2D,p3[i],rho[i],clk[i],trop[i],residual[i],mean,usable[i]?residual[i]-mean:NAN,samples[i].valid, samples[i].roti,ionospp_roti_disturbance_class(samples[i].roti),c->fitted);
    }
    return !ferror(out);
}
static int precise_selftest(void) {
    nav_t *nav=(nav_t *)calloc(1,sizeof(nav_t));int ok=0,svh;double rs[6],clk[2],v,com[6],pcoclk[2];
    if(!nav)return 0;
    gtime_t time=gpst2time(2000,100000);nav->ne=nav->nemax=13;nav->nc=nav->ncmax=5;
    nav->peph=(peph_t *)calloc(nav->ne,sizeof(peph_t));nav->pclk=(pclk_t *)calloc(nav->nc,sizeof(pclk_t));
    if(!nav->peph||!nav->pclk)goto done;
    nav->lam[0][0]=CLIGHT/FREQ1;nav->lam[0][1]=CLIGHT/FREQ2;
    for(int i=0;i<nav->ne;i++) {double dt=(i-6)*300.;double angle=dt*.000145;
        nav->peph[i].time=timeadd(time,dt);nav->peph[i].pos[0][0]=26560000*cos(angle);nav->peph[i].pos[0][1]=26560000*sin(angle);nav->peph[i].pos[0][2]=1000000;nav->peph[i].pos[0][3]=1e-4;
    }
    for(int i=0;i<nav->nc;i++){nav->pclk[i].time=timeadd(time,(i-2)*30.);nav->pclk[i].clk[0][0]=2e-4;}
    if(satpos(time,time,1,EPHOPT_PREC,nav,rs,clk,&v,&svh))goto done; /* missing PCO must reject */
    nav->pcvs[0].sat=1;nav->pcvs[0].off[0][2]=nav->pcvs[0].off[1][2]=2.;
    if(!peph2pos(time,1,nav,0,com,pcoclk,&v))goto done;
    if(!satpos(time,time,1,EPHOPT_PREC,nav,rs,clk,&v,&svh)||fabs(clk[0]-2e-4)>1e-7)goto done;
    {double d[3];for(int i=0;i<3;i++)d[i]=rs[i]-com[i];if(fabs(norm(d,3)-2)>1e-7)goto done;}
    if(satpos(timeadd(time,100),time,1,EPHOPT_PREC,nav,rs,clk,&v,&svh))goto done; /* no CLK extrapolation */
    for(int i=0;i<nav->nc;i++)nav->pclk[i].clk[0][0]=0;
    if(satpos(time,time,1,EPHOPT_PREC,nav,rs,clk,&v,&svh))goto done; /* never fall back to valid SP3 clock */
    ok=1;
done: free(nav->peph);free(nav->pclk);free(nav);return ok;
}
int ionospp_roti_precise_selftest(void) {
    ionospp_roti_precise_config_t c={0};c.pressure_hpa=1013.25;c.temperature_k=293.15;c.humidity=.5;
    double z=ionospp_roti_hopfield_delay(PI/2,&c),low=ionospp_roti_hopfield_delay(15*D2R,&c);
    double e=.5*6.11*pow(10,7.5*20/(293.15-35.85));
    double expected=(77.64*1013.25/293.15*(40136+148.72*(293.15-273.16))+(371800*e/(293.15*293.15)-12.96*e/293.15)*11000)*1e-6/5;
    return precise_selftest()&&isfinite(z)&&fabs(z-expected)<1e-8&&low>z&&low<4*z&&isnan(ionospp_roti_hopfield_delay(0,&c));
}

int ionospp_roti_precise_config_selftest(const char *path,char *error,size_t capacity) {
    nav_t *nav=(nav_t *)calloc(1,sizeof(nav_t));ionospp_roti_precise_config_t c;double rs[6],com[6],clk[2],v;int svh,ok=0;
    if(!nav)return fail(error,capacity,"test allocation failure");
    nav->lam[0][0]=CLIGHT/FREQ1;nav->lam[0][1]=CLIGHT/FREQ2;
    gtime_t time;
    if(!ionospp_roti_load_precise_config(path,nav,&c,error,capacity))goto done;
    time=timeadd(c.valid_from,10);
    if(nav->ne!=13||nav->nc!=5||fabs(nav->pcvs[0].off[0][2]-2)>1e-12||fabs(c.receiver[0]-6378139)>1e-8) {fail(error,capacity,"SP3/CLK/PCO/antenna units or parsing");goto done;}
    if(!peph2pos(time,1,nav,0,com,clk,&v)||!satpos(time,time,1,EPHOPT_PREC,nav,rs,clk,&v,&svh)){fail(error,capacity,"precise fixture state unavailable");goto done;}
    {double d[3];for(int i=0;i<3;i++)d[i]=rs[i]-com[i];if(fabs(norm(d,3)-2)>1e-7){fail(error,capacity,"PCO not applied once");goto done;}}
    ok=1;
done: freenav(nav,0xFF);free(nav);return ok;
}
