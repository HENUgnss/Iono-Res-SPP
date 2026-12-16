#include "ionospp_observation_metadata.h"
/* RINEX 3.05 OBS and 4.02 EPH output. Unknown optional parameters are blank. */
#include <math.h>
#include <string.h>
#include <pthread.h>
#include "ionospp_rinex_writer.h"
#include "ionospp_observation.h"
#include "ionospp_ion_records.h"
#include "ionospp_nav_quality.h"
#include "ionospp_android_constellation.h"

int ionospp_android_obs_from_signals(int64_t time, int64_t full_bias, double bias,
    const int *systems, const int *svids, const int *bands, const int *codes,
    const double *ranges, const double *phases, const float *doppler, const float *cn0,
    const ionospp_raw_bias_t *bias_rows, int bias_count, int count, int discontinuity)
{
    if (!systems || !svids || !bands || !codes || !ranges || count <= 0 ||
        full_bias == INT64_MIN || !isfinite(bias) ||
        (full_bias > 0 && time < INT64_MIN + full_bias) ||
        (full_bias < 0 && time > INT64_MAX + full_bias)) return 0;
    const int64_t delta = time - full_bias;
    if (delta < 0) return 0;
    const int64_t rest = delta % 604800000000000LL;
    gtime_t epoch = gpst2time((int)(delta / 604800000000000LL), (double)(rest / 1000000000LL));
    epoch = timeadd(epoch, ((double)(rest % 1000000000LL) - bias) * 1e-9);
    obsd_t *rows = (obsd_t *)calloc(MAXSAT, sizeof(*rows));
    if (!rows) return 0;
    for (int i = 0; i < count; ++i) {
        const int system = ionospp_android_const_to_sys(systems[i]);
        const int sat = satno(system, svids[i]);
        const int band = bands[i], code = codes[i];
        if (!sat || band < 0 || band >= NFREQ || code <= 0 || code > MAXCODE ||
            ionospp_signal_band(system, (unsigned char)code) != band ||
            !isfinite(ranges[i]) || ranges[i] <= 0) continue;
        obsd_t candidate = {0};
        candidate.code[band] = (unsigned char)code;
        candidate.P[band] = ranges[i];
        if (bias_rows && i < bias_count) {
            candidate.bias[band] = bias_rows[i];
            candidate.bias[band].realtime_device_only = 1;
            candidate.Pstd[band] = candidate.bias[band].pstd;
            candidate.Pstd_state[band] = (unsigned char)candidate.bias[band].pstd_state;
            candidate.alignment_std[band] = candidate.bias[band].alignment_std;
        }
        candidate.L[band] = phases && isfinite(phases[i]) ? phases[i] : 0;
        candidate.D[band] = doppler && isfinite(doppler[i]) ? doppler[i] : 0;
        candidate.SNR[band] = cn0 && isfinite(cn0[i])
            ? (unsigned char)fmin(255., fmax(0., cn0[i] * 4. + .5)) : 0;
        rows[sat - 1].sat = (unsigned char)sat;
        rows[sat - 1].time = epoch;
        ionospp_observation_merge(rows + sat - 1, &candidate, band);
    }
    int kept = 0;
    for (int i = 0; i < MAXSAT; ++i) if (rows[i].sat) rows[kept++] = rows[i];
    const int result = ionospp_android_obs_epoch(rows, kept, discontinuity);
    free(rows);
    return result;
}

static void number(FILE *f,double d){if(isfinite(d))fprintf(f,"%19.12E",d);else fprintf(f,"%19s","");}
static int record(FILE *f,int sat,const char *family,gtime_t toc,const double *d,int n) {
    char id[8];double ep[6];int i;
    if(!f||!sat||!toc.time)return 0;satno2id(sat,id);time2epoch(toc,ep);
    fprintf(f,"> EPH %s %s\n%s %04d %02d %02d %02d %02d %02d",id,family,id,
        (int)ep[0],(int)ep[1],(int)ep[2],(int)ep[3],(int)ep[4],(int)ep[5]);
    for(i=0;i<3;i++)number(f,d[i]);fputc('\n',f);
    for(i=3;i<n;i++){if((i-3)%4==0)fprintf(f,"    ");number(f,d[i]);if((i-3)%4==3||i==n-1)fputc('\n',f);}
    return !ferror(f);
}
int ionospp_rinex4_header(FILE *f,const char *source) {
    if(!f)return 0;
    fprintf(f,"%-60sRINEX VERSION / TYPE\n","     4.02           NAVIGATION DATA     MIXED");
    fprintf(f,"%-60sPGM / RUN BY / DATE\n","IonoRes-Spp");
    fprintf(f,"%-60.60sCOMMENT\n",source?source:"Decoded broadcast parameters");
    fprintf(f,"%-60sEND OF HEADER\n","");return !ferror(f);
}
static double sisa(const eph_t *e) {
    if(e->sisa_valid)return e->sisa_m;
    if(e->sva<0||e->sva>125)return -1;
    if(e->sva<50)return .01*e->sva;if(e->sva<75)return .5+.02*(e->sva-50);
    if(e->sva<100)return 1.+.04*(e->sva-75);return 2.+.16*(e->sva-100);
}
int ionospp_rinex4_eph(FILE *f,const eph_t *e) {
    double d[39],ttr;int i,n=31,sys;const char *family;gtime_t toc;
    const double ura[]={2.4,3.4,4.85,6.85,9.65,13.65,24,48,96,192,384,768,1536,3072,6144};
    if(!e||!f||e->A<=0||e->nav_family==IONOSPP_NAV_REDCED)return 0;
    sys=satsys(e->sat,NULL);if(!(sys&(SYS_GPS|SYS_QZS|SYS_GAL|SYS_CMP)))return 0;
    for(i=0;i<39;i++)d[i]=NAN;
    toc=sys==SYS_CMP?gpst2bdt(e->toc):e->toc;
    ttr=!e->ttr.time?NAN:sys==SYS_CMP?time2bdt(gpst2bdt(e->ttr),NULL):time2gpst(e->ttr,NULL);
    d[0]=e->f0;d[1]=e->f1;d[2]=e->f2;d[4]=e->crs;d[5]=e->deln;d[6]=e->M0;
    d[7]=e->cuc;d[8]=e->e;d[9]=e->cus;d[10]=sqrt(e->A);d[12]=e->cic;d[13]=e->OMG0;d[14]=e->cis;
    d[15]=e->i0;d[16]=e->crc;d[17]=e->omg;d[18]=e->OMGd;d[19]=e->idot;d[24]=e->svh;
    if((sys==SYS_GPS||sys==SYS_QZS)&&(e->nav_family==2||e->nav_family==3)) {
        int modern2=e->nav_family==3;family=modern2?"CNV2":"CNAV";n=modern2?39:35;
        d[3]=e->Adot;d[11]=e->top;d[20]=e->ndot;d[23]=e->sva;
        {unsigned p=e->modern_ura_valid?15U:e->modern_ura_present;
         if(p&1)d[21]=e->modern_ura[0];if(p&2)d[22]=e->modern_ura[1];if(p&4)d[26]=e->modern_ura[2];if(p&8)d[modern2?36:32]=e->wnop;}
        if(e->gps_isc_valid&0x40)d[25]=e->tgd[0];
        for(i=0;i<4;i++)if(e->gps_isc_valid&(1U<<i))d[27+i]=e->gps_isc[i];
        if(modern2)for(i=0;i<2;i++)if(e->gps_isc_valid&(1U<<(4+i)))d[31+i]=e->gps_isc[4+i];
        d[modern2?35:31]=ttr;if(e->modern_flags_valid)d[modern2?37:33]=e->modern_flags;
    }else if(sys==SYS_CMP&&(e->flag==BDS_NAV_TYPE_CNAV1||e->flag==BDS_NAV_TYPE_CNAV2)) {
        family=e->flag==BDS_NAV_TYPE_CNAV1?"CNV1":"CNV2";n=39;
        d[3]=e->Adot;d[11]=e->toes;d[20]=e->ndot;d[21]=e->orbit_type;d[22]=e->top;
        if(e->bias_valid&BDS_BIAS_ISC_B1CD)d[27]=e->isc[0];
        if(e->bias_valid&BDS_BIAS_ISC_B2AD)d[28]=e->isc[1];
        if(e->bias_valid&BDS_BIAS_TGD_B1CP)d[29]=e->tgd[0];
        if(e->bias_valid&BDS_BIAS_TGD_B2AP)d[30]=e->tgd[1];
        d[24]=NAN;d[32]=e->svh;d[34]=e->iodc;d[35]=ttr;d[38]=e->iode;
        if(e->modern_flags_valid)d[33]=e->modern_flags;
        for(i=0;i<5;i++)if(e->bds_accuracy_valid&(1U<<i))d[i<4?23+i:31]=e->bds_accuracy[i];
    }else {
        family=sys==SYS_GAL?(e->nav_family==5||e->code==2||(e->code&0x100)?"FNAV":"INAV"):
            sys==SYS_CMP?(e->flag==BDS_NAV_TYPE_D2?"D2":"D1"):"LNAV";
        d[3]=e->iode;d[11]=e->toes;d[20]=sys==SYS_CMP?NAN:e->code;d[21]=e->week;
        d[23]=sys==SYS_GAL?sisa(e):(e->sva>=0&&e->sva<15?ura[e->sva]:8192.);
        d[27]=ttr;d[28]=sys==SYS_CMP?e->iodc:e->fit;
        if(sys==SYS_GAL){
            if(e->bias_valid&GAL_BIAS_BGD_E1E5A)d[25]=e->tgd[0];
            if(e->bias_valid&GAL_BIAS_BGD_E1E5B)d[26]=e->tgd[1];
        }else if(sys==SYS_CMP){
            if(e->bias_valid&BDS_BIAS_TGD_B1I)d[25]=e->tgd[0];
            if(e->bias_valid&BDS_BIAS_TGD_B2I)d[26]=e->tgd[1];
        }else {d[22]=e->flag;if(e->bias_valid&GPS_BIAS_TGD)d[25]=e->tgd[0];d[26]=e->iodc;}
    }
    if(e->accuracy_flags&NAVQ_MISSING_ACCURACY)d[23]=NAN;
    if(e->accuracy_flags&NAVQ_UNUSABLE_ACCURACY)d[23]=sys==SYS_GAL?-1:
        ((e->nav_family==IONOSPP_NAV_CNAV||e->nav_family==IONOSPP_NAV_CNAV2)?15:8192);
    return record(f,e->sat,family,toc,d,n);
}
int ionospp_rinex4_geph(FILE *f,const geph_t *e) {
    double d[19];int i;
    if(!f||!e)return 0;d[0]=-e->taun;d[1]=e->gamn;d[2]=time2gpst(gpst2utc(e->tof),NULL);
    for(i=0;i<3;i++){d[3+4*i]=e->pos[i]/1000.;d[4+4*i]=e->vel[i]/1000.;d[5+4*i]=e->acc[i]/1000.;}
    d[6]=e->svh;d[10]=e->frq;d[14]=e->age;d[15]=e->status_flags;
    d[16]=e->dtaun_valid?e->dtaun:NAN;d[17]=e->sva_valid?e->sva:NAN;d[18]=e->health_flags_valid?e->health_flags:NAN;
    return record(f,e->sat,"FDMA",gpst2utc(e->toe),d,19);
}
static pthread_mutex_t logger_mutex=PTHREAD_MUTEX_INITIALIZER;
static FILE *android_file;
static const char *nav_error="none",*obs_error="none";
int ionospp_android_rinex_start(const char *path) {
    FILE *f;pthread_mutex_lock(&logger_mutex);if(android_file)fclose(android_file);android_file=NULL;nav_error="none";
    if(!path||!path[0]||!(f=fopen(path,"w"))){nav_error="open_failed";pthread_mutex_unlock(&logger_mutex);return 0;}
    android_file=f;
    ionospp_rinex4_header(f,"Android Nav callbacks; original bitstreams remain in companion raw log");
    ionospp_ion_snapshot(f,utc2gpst(timeget()));
    if(ferror(f)||fflush(f)){nav_error="header_write_failed";fclose(f);android_file=NULL;pthread_mutex_unlock(&logger_mutex);return 0;}
    pthread_mutex_unlock(&logger_mutex);return 1;
}
void ionospp_android_rinex_stop(void){pthread_mutex_lock(&logger_mutex);if(android_file)fclose(android_file);android_file=NULL;pthread_mutex_unlock(&logger_mutex);}
void ionospp_android_rinex_ion(const ionospp_ion_record_t *r){pthread_mutex_lock(&logger_mutex);
    if(android_file){ionospp_ion_write(android_file,r);if(ferror(android_file)||fflush(android_file)){nav_error="write_failed";fclose(android_file);android_file=NULL;}}pthread_mutex_unlock(&logger_mutex);}
void ionospp_android_rinex_eph(const eph_t *e){pthread_mutex_lock(&logger_mutex);if(android_file){ionospp_rinex4_eph(android_file,e);if(ferror(android_file)||fflush(android_file)){nav_error="write_failed";fclose(android_file);android_file=NULL;}}pthread_mutex_unlock(&logger_mutex);}
void ionospp_android_rinex_geph(const geph_t *e){pthread_mutex_lock(&logger_mutex);if(android_file){ionospp_rinex4_geph(android_file,e);if(ferror(android_file)||fflush(android_file)){nav_error="write_failed";fclose(android_file);android_file=NULL;}}pthread_mutex_unlock(&logger_mutex);}

static void obs_header(FILE *f,int codes[5][MAXCODE],const int counts[5],gtime_t first) {
    const char letters[5]={'G','R','E','C','J'},types[4]={'C','L','D','S'};
    int s,i,j;double ep[6];char line[128];
    fprintf(f,"%-60sRINEX VERSION / TYPE\n","     3.05           OBSERVATION DATA    M");
    fprintf(f,"%-60sPGM / RUN BY / DATE\n","IonoRes-Spp");
    fprintf(f,"%-60sMARKER NAME\n","Android raw observations");
    fprintf(f,"%-60sOBSERVER / AGENCY\n","");
    fprintf(f,"%-60sREC # / TYPE / VERS\n","");
    fprintf(f,"%-60sANT # / TYPE\n","");
    fprintf(f,"%14.4f%14.4f%14.4f%18sAPPROX POSITION XYZ\n",0.,0.,0.,"");
    fprintf(f,"%14.4f%14.4f%14.4f%18sANTENNA: DELTA H/E/N\n",0.,0.,0.,"");
    fprintf(f,"%-60sCOMMENT\n","Raw ranges: Android Full ISB has NOT been applied");
    fprintf(f,"%-60sCOMMENT\n","No antenna calibration; unknown receiver metadata left blank");
    for(s=0;s<5;s++)if(counts[s])for(i=0;i<counts[s]*4;){
        int pos=7;memset(line,' ',60);line[60]=0;
        if(i==0){char first_line[32];snprintf(first_line,sizeof(first_line),"%c  %3d ",letters[s],counts[s]*4);memcpy(line,first_line,7);}
        for(j=0;j<13&&i<counts[s]*4;j++,i++,pos+=4){
            const char *name=code2obs(codes[s][i/4],NULL);line[pos]=types[i%4];line[pos+1]=name[0];line[pos+2]=name[1];
        }
        fprintf(f,"%sSYS / # / OBS TYPES\n",line);
    }
    time2epoch(first,ep);
    fprintf(f,"  %4d    %2d    %2d    %2d    %2d   %10.7f     GPS         TIME OF FIRST OBS\n",
        (int)ep[0],(int)ep[1],(int)ep[2],(int)ep[3],(int)ep[4],ep[5]);
    fprintf(f,"%-60sEND OF HEADER\n","");
}
static void obs_epoch(FILE *f,const obsd_t *obs,int n,int codes[5][MAXCODE],const int counts[5],int flag) {
    const int systems[5]={SYS_GPS,SYS_GLO,SYS_GAL,SYS_CMP,SYS_QZS};
    double ep[6];int i,j,k,s,slot;char id[8];
    time2epoch(obs[0].time,ep);
    fprintf(f,"> %04d %02d %02d %02d %02d %10.7f  %d%3d\n",(int)ep[0],(int)ep[1],(int)ep[2],(int)ep[3],(int)ep[4],ep[5],flag,n);
    for(i=0;i<n;i++){
        const obsd_t *o=obs+i;int sys=satsys(o->sat,NULL);
        for(s=0;s<5&&systems[s]!=sys;s++){}if(s==5)continue;
        satno2id(o->sat,id);fprintf(f,"%s",id);
        for(j=0;j<counts[s];j++){
            for(slot=0;slot<NFREQ+NEXOBS&&o->code[slot]!=codes[s][j];slot++){}
            for(k=0;k<4;k++){
                double v=slot>=NFREQ+NEXOBS?0:k==0?o->P[slot]:k==1?o->L[slot]:k==2?o->D[slot]:o->SNR[slot]*.25;
                if(!isfinite(v)||v==0)fprintf(f,"%16s","");
                else if(k==1)fprintf(f,"%14.3f%d ",v,o->LLI[slot]&7);
                else fprintf(f,"%14.3f  ",v);
            }
        }
        fputc('\n',f);
    }
}
int ionospp_rinex3_observations(const char *path,const obs_t *obs,const nav_t *nav) {
    const int systems[5]={SYS_GPS,SYS_GLO,SYS_GAL,SYS_CMP,SYS_QZS};
    unsigned char used[5][MAXCODE+1]={{0}};int codes[5][MAXCODE],counts[5]={0};
    int i,k,s,a,b,code;FILE *f;
    (void)nav;
    if(!path||!obs||!obs->data||obs->n<=0)return 0;
    for(i=0;i<obs->n;i++){
        int sys=satsys(obs->data[i].sat,NULL);
        for(s=0;s<5&&systems[s]!=sys;s++){}if(s==5)return 0;
        for(k=0;k<NFREQ+NEXOBS;k++)if((code=obs->data[i].code[k])>0){
            if(code>MAXCODE||ionospp_signal_band(sys,code)<0)return 0;used[s][code]=1;
        }
        if(i&&timediff(obs->data[i].time,obs->data[i-1].time)<0)return 0;
    }
    for(s=0;s<5;s++)for(code=1;code<=MAXCODE;code++)if(used[s][code]){
        if((counts[s]+1)*4>MAXOBSTYPE)return 0;codes[s][counts[s]++]=code;
    }
    if(!(f=fopen(path,"w")))return 0;
    obs_header(f,codes,counts,obs->data[0].time);
    for(a=0;a<obs->n;a=b){
        for(b=a+1;b<obs->n&&fabs(timediff(obs->data[b].time,obs->data[a].time))<1e-9;b++);
        obs_epoch(f,obs->data+a,b-a,codes,counts,0);
    }
    {int ok=!ferror(f);if(fclose(f))ok=0;return ok;}
}

static FILE *android_obs_file,*android_metadata_file;
static int android_obs_header_written,android_obs_discontinuity;
static gtime_t android_obs_last;
static int stream_codes[5][MAXCODE],stream_counts[5];
int ionospp_android_obs_start(const char *path) {
    /* Stable declared columns allow new signals to appear during capture;
     * blank columns do not assert that the handset receives those signals. */
    const char *names[5]={
        "1C 1S 1L 1X 2S 2L 2X 5I 5Q 5X 1P 1W 1Y 2P 2W 2Y 2C",
        "1C 2C 1P 2P",
        "1B 1C 1X 5I 5Q 5X 7I 7Q 7X",
        "2I 2Q 2X 7I 7Q 7X 6I 6Q 6X 1D 1P 1X 5D 5P 5X",
        "1C 1E 1S 1L 1X 2S 2L 2X 5I 5Q 5X"};
    FILE *f;int s;pthread_mutex_lock(&logger_mutex);if(android_obs_file)fclose(android_obs_file);android_obs_file=NULL;obs_error="none";
    if(android_metadata_file)fclose(android_metadata_file);android_metadata_file=NULL;
    if(!path||!path[0]||!(f=fopen(path,"w"))){obs_error="open_failed";pthread_mutex_unlock(&logger_mutex);return 0;}
    {char companion[MAXSTRPATH+16];
     if(snprintf(companion,sizeof(companion),"%s.if12meta",path)<sizeof(companion)) {
        android_metadata_file=fopen(companion,"w");
        if(android_metadata_file)fprintf(android_metadata_file,"#IONOSPP_IF_METADATA 1\n");
     }}
    android_obs_file=f;android_obs_header_written=0;memset(&android_obs_last,0,sizeof(android_obs_last));
    memset(stream_counts,0,sizeof(stream_counts));
    for(s=0;s<5;s++) {const char *p=names[s];while(*p){char name[3]={p[0],p[1],0};
        stream_codes[s][stream_counts[s]++]=obs2code(name,NULL);p+=2;if(*p==' ')p++;}}
    pthread_mutex_unlock(&logger_mutex);return 1;
}
int ionospp_android_obs_epoch(const obsd_t *obs,int count,int discontinuity) {
    int ok=0,flag=0,s,i,k;
    const int systems[5]={SYS_GPS,SYS_GLO,SYS_GAL,SYS_CMP,SYS_QZS};
    if(!obs||count<=0||count>MAXOBS)return 0;
    pthread_mutex_lock(&logger_mutex);
    if(!android_obs_file)goto done;
    for(i=0;i<count;i++){
        int sys=satsys(obs[i].sat,NULL);for(s=0;s<5&&systems[s]!=sys;s++){}if(s==5)goto done;
        if(fabs(timediff(obs[i].time,obs[0].time))>1e-9)goto done;
        for(k=0;k<NFREQ+NEXOBS;k++)if(obs[i].code[k]){
            int j;for(j=0;j<stream_counts[s]&&stream_codes[s][j]!=obs[i].code[k];j++){}
            if(j==stream_counts[s])goto done;
        }
    }
    if(!android_obs_header_written){obs_header(android_obs_file,stream_codes,stream_counts,obs[0].time);android_obs_header_written=1;}
    else if(discontinuity!=android_obs_discontinuity)flag=1;
    if(android_obs_last.time&&timediff(obs[0].time,android_obs_last)<=0)goto done;
    obs_epoch(android_obs_file,obs,count,stream_codes,stream_counts,flag);
    android_obs_discontinuity=discontinuity;android_obs_last=obs[0].time;
    ok=!ferror(android_obs_file)&&fflush(android_obs_file)==0;
    if(!ok){obs_error="write_failed";fclose(android_obs_file);android_obs_file=NULL;}
    if(ok&&android_metadata_file){
        ionospp_metadata_write(android_metadata_file,obs,count);
        if(ferror(android_metadata_file)||fflush(android_metadata_file)){
            fclose(android_metadata_file);android_metadata_file=NULL;obs_error="metadata_write_failed";
        }
    }
done:pthread_mutex_unlock(&logger_mutex);return ok;
}
void ionospp_android_obs_stop(void){pthread_mutex_lock(&logger_mutex);if(android_metadata_file)fclose(android_metadata_file);android_metadata_file=NULL;if(android_obs_file)fclose(android_obs_file);android_obs_file=NULL;pthread_mutex_unlock(&logger_mutex);}
void ionospp_rinex_logger_summary(char *out,int size){pthread_mutex_lock(&logger_mutex);
    if(out&&size>0)snprintf(out,size,"rinex_io=obs_active=%d,nav_active=%d,obs_error=%s,nav_error=%s",android_obs_file!=NULL,android_file!=NULL,obs_error,nav_error);
    pthread_mutex_unlock(&logger_mutex);}
