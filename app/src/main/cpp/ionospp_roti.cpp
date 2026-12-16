#include "ionospp_roti.h"
#include "ionospp_roti_qc.h"
#include <errno.h>
#include <sys/stat.h>
#include <memory>
#include <new>

#define TEC_GF (40.3e16*(1.0/(FREQ2*FREQ2)-1.0/(FREQ1*FREQ1)))
#define GRID_TOL .001

const char *ionospp_roti_status_name(int s)
{
    static const char *names[]={"WARMUP","VALID","MISSING_DUAL_FREQUENCY",
      "UNSUPPORTED_RINEX_SEMANTICS","MONITOR_GEOMETRY_INVALID","ARC_RESET",
      "SLIP_SUSPECT","SLIP_REPAIRED","NOT_GPS_L1_L2","NO_EXACT_MONITOR_EPOCH"};
    return s>=0&&s<10?names[s]:"INVALID_INPUT";
}
const char *ionospp_roti_decision_name(int s)
{
    static const char *names[]={"LEGACY","RETIRED","EXCLUDE_UNAVAILABLE",
                                "RETIRED","GEOMETRY_NOT_READY","RETIRED","REPLACE_CODE_WEIGHTS"};
    return s>=0&&s<7?names[s]:"INVALID_INPUT";
}

double ionospp_roti_code_block(double base,const ionospp_iflc_plan_t *plan)
{
    if(!plan||!plan->valid)return base;
    return plan->has_raw_variance?base+plan->raw_variance:base*plan->noise_factor;
}
/* Elevation-dependent pseudorange noise model, with user-requested Severe
 * a1=0.5479 and theta_c=30.1800 overrides (2026-11-03);
 * the printed values were 0.1208 and 45.4545, respectively.
 * r is STD of 5-second TEC differences in TECU, not TECU/min.
 * This is an absolute noise WLS model; Table 3 integrity inflation is absent. */
int ionospp_roti_disturbance_class(double r)
{
    if(!isfinite(r)||r<0)return -1;
    return r<.1?0:r<.25?1:r<.5?2:3;
}
int ionospp_roti_evaluate_weight_model(double elevation,double r,int profile,
                              const ionospp_roti_precise_config_t *model,ionospp_roti_weight_terms_t *terms)
{
    static const double a[4][3]={{.0923,.1189,32.6797},{.0933,.4397,19.5694},
        {.0853,.5192,24.6305},{.0781,.5479,30.1800}};
    double c1=FREQ1*FREQ1/(FREQ1*FREQ1-FREQ2*FREQ2);
    double c2=FREQ2*FREQ2/(FREQ1*FREQ1-FREQ2*FREQ2);
    int k=ionospp_roti_disturbance_class(r);
    if(!terms)return 0;
    memset(terms,0,sizeof(*terms));
    if(!ionospp_roti_is_weighting_profile(profile)||k<0||!isfinite(elevation)||
       elevation<15*D2R||elevation>PI/2)return 0;
    if(profile==ROTI_WEIGHT_QUIET_WLS)k=0;
    terms->disturbance_class=k;
    const double *coeff=model?model->coefficients[k]:a[k];
    if(!isfinite(coeff[0])||!isfinite(coeff[1])||!isfinite(coeff[2])||coeff[0]<=0||coeff[1]<0||coeff[2]<=0)return 0;
    terms->sigma_single=coeff[0]+coeff[1]*exp(-(elevation*R2D)/coeff[2]);
    terms->if_noise_factor=c1*c1+c2*c2;
    terms->if_noise_variance=terms->if_noise_factor*terms->sigma_single*terms->sigma_single;
    terms->weight_variance=profile==ROTI_WEIGHT_EQUAL_ROWS?1:terms->if_noise_variance;
    return isfinite(terms->weight_variance)&&terms->weight_variance>0;
}
int ionospp_roti_evaluate_weight(double elevation,double r,int profile,ionospp_roti_weight_terms_t *terms)
{ return ionospp_roti_evaluate_weight_model(elevation,r,profile,NULL,terms); }
int ionospp_roti_policy(const ionospp_roti_input_t *in,int i,
                       const ionospp_iflc_plan_t *plan,int ready,double *g)
{
    const ionospp_roti_sample_t *s;
    *g=1;
    if(!in)return ROTI_LEGACY;
    if(!ionospp_roti_weight_supported(in->weight_profile))return ROTI_EXCLUDE;
    if(in->mode==ROTI_OFF||i<0||i>=in->n||!in->samples)return ROTI_LEGACY;
    s=in->samples+i;
    if(ionospp_roti_is_weighting_profile(in->weight_profile)&&in->mode==ROTI_AUGMENT) {
        if(!plan||!plan->valid||plan->pair!=IONOSPP_IFPAIR_GPS_L1_L2||
           plan->sat!=s->sat||plan->code1!=s->code1||plan->code2!=s->code2||
           !s->valid||!s->monitor_geometry_valid||ionospp_roti_disturbance_class(s->roti)<0)
            return ROTI_EXCLUDE;
        return ready?ROTI_REPLACE_CODE_WEIGHTS:ROTI_SOLVER_NOT_READY;
    }
    return ROTI_LEGACY;
}

static int field_int(const char *line,int offset,int count)
{ return (int)str2num(line,offset,count); }
/* The shared RINEX reader already leaves full-cycle phases unchanged. Accept
 * only a global, integer 1/1 declaration with no satellite overrides. Never
 * silently apply a half-cycle factor that the shared reader ignores. */
static int unity_wavelength_header(const char *line)
{
    int i,field;
    for(field=0;field<3;field++) {
        int value=0,digits=0;
        for(i=field*6;i<(field+1)*6;i++) {
            if(line[i]==' ')continue;
            if(line[i]<'0'||line[i]>'9')return 0;
            value=value*10+line[i]-'0';digits++;
        }
        if(field<2?(!digits||value!=1):(value!=0))return 0;
    }
    for(i=18;i<60;i++)if(line[i]!=' ')return 0;
    return 1;
}
static int comment_header_record(const char *line)
{
    int i;
    if(strncmp(line+60,"COMMENT",7))return 0;
    for(i=67;i<80;i++)if(line[i]!=' ')return 0;
    return 1;
}
static int line_read(FILE *f,char *line,size_t size,long *offset)
{
    size_t n;
    *offset=ftell(f);
    if(!fgets(line,(int)size,f))return 0;
    n=strcspn(line,"\r\n");line[n]=0;
    /* Fixed fields must not read beyond a short record's terminator. */
    memset(line+n,' ',size-n-1);line[size-1]=0;return 1;
}

/* Full-rate, read-only metadata scan. Unsupported semantics remain unsupported
 * for the entire following header segment. Never feed flag-6 values to ROTI. */
static int scan_events(const char *path,const obs_t *obs,
                       ionospp_roti_sample_t *meta,FILE *events,
                       const volatile int *cancel)
{
    FILE *f=fopen(path,"rb");char line[8192],types[7][MAXOBSTYPE][4]={{{0}}};
    int nt[7]={0},header=1,site=0,supported=1,flag6=0,cursor=0,i;
    int pending[MAXSAT]={0};
    double version=0;long offset=0;
    if(!f)return 0;
    while(line_read(f,line,sizeof(line),&offset)) {
        if(strstr(line,"RINEX VERSION / TYPE")) version=str2num(line,0,9);
        if(strstr(line,"# / TYPES OF OBSERV")) {
            int count=field_int(line,0,6),k=0;
            if(count<=0 ||count>=MAXOBSTYPE) {supported=0;continue;}
            nt[0]=count;
            for(k=0;k<count;k++) {
                int pos=10+(k%9)*6;
                if(k && k%9==0 && !line_read(f,line,sizeof(line),&offset)){fclose(f);return 0;}
                memcpy(types[0][k],line+pos,2);
            }
        }
        if(strstr(line,"SYS / # / OBS TYPES")) {
            const char *systems="GREJCIS";const char *c=strchr(systems,line[0]);
            int sys=c?(int)(c-systems):-1,count=field_int(line,3,3),k;
            if(sys<0||count<=0||count>=MAXOBSTYPE){supported=0;continue;}
            nt[sys]=count;
            for(k=0;k<count;k++) {
                int pos=7+(k%13)*4;
                if(k && k%13==0 && !line_read(f,line,sizeof(line),&offset)){fclose(f);return 0;}
                memcpy(types[sys][k],line+pos,3);
            }
        }
        if(strstr(line,"SYS / SCALE FACTOR"))supported=0;
        if(strstr(line,"WAVELENGTH FACT L1/2") &&
           (version>=3 || !unity_wavelength_header(line)))supported=0;
        if(strstr(line,"TIME OF FIRST OBS")) {
            /* Production decoder uses its own normalization. Unknown time
             * systems cannot be mapped safely by this private scanner. */
            if(version>=3 && strncmp(line+48,"GPS",3) && strncmp(line+48,"   ",3)) supported=0;
        }
        if(strstr(line,"END OF HEADER")) break;
    }
    if(version<2||version>=4) supported=0;
    fprintf(events,"record_offset,rinex_version,flag,site_segment,header_version,time_present,gps_week,gps_tow,supported\n");
    while(line_read(f,line,sizeof(line),&offset)) {
        gtime_t time={0};int count,flag,has_time,sats[MAXOBS]={0},j;
        long epoch_offset=offset;
        if(cancel && *cancel){fclose(f);return 0;}
        if(version>=3) {
            if(line[0]!='>')continue;
            flag=field_int(line,31,1);count=field_int(line,32,3);
            has_time=!str2time(line,1,28,&time);
        } else {
            flag=field_int(line,28,1);count=field_int(line,29,3);
            has_time=!str2time(line,0,26,&time);
        }
        /* Flag 3--5 count header/event records, not satellites. Real station
         * files contain repeated headers with >MAXOBS records. Consume those
         * records and keep the unsupported-segment fallback below. */
        if(count<0 || ((flag<3 || flag>5) && count>MAXOBS)){fclose(f);return 0;}
        if(flag!=0) {
            int week=0;double tow=has_time?time2gpst(time,&week):NAN;
            int comment_only=flag==4 && count>0;
            /* Flag-4 COMMENT records do not change phase/time/antenna
             * semantics. Consume payload first so only actual/unknown header
             * changes invalidate the following segment. Input stays intact. */
            if(flag>=3 && flag<=5) {
                for(i=0;i<count;i++) {
                    if(!line_read(f,line,sizeof(line),&offset)){fclose(f);return 0;}
                    if(!comment_header_record(line))comment_only=0;
                }
            }
            if(flag==3)site++;
            if(flag==2)supported=0; /* moving antenna: static-header geometry is stale */
            if(flag==4 && !comment_only){header++;supported=0;}
            if(flag==6){flag6=1;supported=0;}
            fprintf(events,"%ld,%.2f,%d,%d,%d,%d,",epoch_offset,version,flag,site,header,has_time);
            if(has_time)fprintf(events,"%d,%.17g,",week,tow);else fprintf(events,",,");
            fprintf(events,"%d\n",supported);
            if(!comment_only)for(i=0;i<MAXSAT;i++)pending[i]=1;
            /* No-time event takes effect by file order on all subsequent rows. */
            if(flag>=3 && flag<=5) {
                continue;
            }
        }
        if(version<3) {
            for(i=0,j=32;i<count;i++,j+=3) {
                char id[4]={0};
                if(j>=68){if(!line_read(f,line,sizeof(line),&offset)){fclose(f);return 0;}j=32;}
                memcpy(id,line+j,3);sats[i]=satid2no(id);
            }
        }
        for(i=0;i<count;i++) {
            char fields[MAXOBSTYPE*16+1]={0},id[4]={0};int sat,index=-1,nfields;
            if(!line_read(f,line,sizeof(line),&offset)){fclose(f);return 0;}
            if(version>=3){memcpy(id,line,3);sat=satid2no(id);
                nfields=id[0]=='G'?nt[0]:0;
                if(nfields)memcpy(fields,line+3,(size_t)nfields*16);
            } else {
                sat=sats[i];nfields=nt[0];
                for(j=0;j<nfields;j++) {
                    if(j && j%5==0 && !line_read(f,line,sizeof(line),&offset)){fclose(f);return 0;}
                    memcpy(fields+j*16,line+(j%5)*16,16);
                }
            }
            if(has_time) {
                while(cursor<obs->n && timediff(obs->data[cursor].time,time)<-DTTOL) cursor++;
                for(j=cursor;j<obs->n && fabs(timediff(obs->data[j].time,time))<DTTOL;j++)
                    if(obs->data[j].sat==sat){index=j;break;}
            }
            if(index>=0) {
                ionospp_roti_sample_t *s=meta+index;const obsd_t *o=obs->data+index;
                int frequency;char phase[4]={'L',0,0,0};
                s->flag=flag;s->header_version=header;s->site_segment=site;
                s->record_offset=epoch_offset;s->supported=supported&&flag!=6;
                /* Earlier event boundaries are kept by header/site changes;
                 * this row's own metadata is no longer a blanket boundary. */
                s->hard_boundary=pending[sat-1] || (flag!=0 && flag!=6);
                pending[sat-1]=0;
                for(frequency=0;frequency<2;frequency++) {
                    const char *code=code2obs(o->code[frequency],NULL);int found=0;
                    phase[1]=(char)('1'+frequency);phase[2]=version>=3&&strlen(code)>=2?code[1]:0;
                    for(j=0;j<nfields;j++) if(!strcmp(types[0][j],phase)) {
                        char lli=fields[j*16+14];unsigned char value=lli>='0'&&lli<='9'?(unsigned char)(lli-'0'):0;
                        if(frequency==0)s->lli1=value;else s->lli2=value;
                        found=1;break;
                    }
                    if(!found && satsys(sat,NULL)==SYS_GPS)s->supported=0;
                }
                /* R2 bit 1 describes opposite wavelength factor; R3 bit 1
                 * indicates unresolved half cycles. Both are unsupported. */
                if((s->lli1|s->lli2)&2)s->supported=0;
            }
        }
    }
    fclose(f);
    if(flag6) for(i=0;i<obs->n;i++)meta[i].supported=0;
    return 1;
}

static FILE *open_sidecar(const char *dir,const char *name)
{
    char path[4096];
    if(snprintf(path,sizeof(path),"%s/%s",dir,name)>=(int)sizeof(path))return NULL;
    return fopen(path,"w");
}
void ionospp_roti_close(ionospp_roti_session_t *s)
{
    if(s->decisions)fclose(s->decisions);
    if(s->equations)fclose(s->equations);
    if(s->epochs)fclose(s->epochs);
    if(s->solver_rows)fclose(s->solver_rows);
    if(s->solver_states)fclose(s->solver_states);
    free(s->samples);memset(s,0,sizeof(*s));
}

static void freeze_window_profile(ionospp_roti_sample_t *s,int *ids,int n,double dt,int rot_count,int delta_tec)
{
    int i,j,count=0,last_arc=-1;double values[60]={0};
    for(i=0;i<n;i++) {
        ionospp_roti_sample_t *p=s+ids[i];
        p->valid=0;p->roti=p->rot=NAN;
        if(p->qc_status==ROTI_SUSPECT || !p->supported ||
           !p->monitor_geometry_valid || p->status==ROTI_MISSING) {count=0;last_arc=-1;continue;}
        if(i==0||p->arc_id!=last_arc || !s[ids[i-1]].monitor_geometry_valid ||
           fabs(timediff(p->time,s[ids[i-1]].time)-dt)>2*GRID_TOL) {
            count=0;last_arc=p->arc_id;p->status=ROTI_WARMUP;continue;
        }
        p->rot=(p->gf_work-s[ids[i-1]].gf_work)/TEC_GF/
                (delta_tec?1:(timediff(p->time,s[ids[i-1]].time)/60));
        if(!isfinite(p->rot)){count=0;p->status=ROTI_SUSPECT;continue;}
        if(count==rot_count){memmove(values,values+1,(rot_count-1)*sizeof(double));count=rot_count-1;}
        values[count++]=p->rot;
        if(count==rot_count) {
            double mean=0,var=0;
            for(j=0;j<rot_count;j++)mean+=values[j]/rot_count;
            for(j=0;j<rot_count;j++){double d=values[j]-mean;var+=d*d/rot_count;}
            p->roti=sqrt(var);p->valid=isfinite(p->roti);p->status=p->valid?ROTI_VALID:ROTI_SUSPECT;
        } else p->status=ROTI_WARMUP;
        last_arc=p->arc_id;
    }
}

static void freeze_window(ionospp_roti_sample_t *s,int *ids,int n)
{ freeze_window_profile(s,ids,n,30,10,0); }

static int valid_roti_phase_endpoint(const ionospp_roti_sample_t *p)
{
    return p->supported && p->monitor_geometry_valid && isfinite(p->gf_work) &&
           p->qc_status!=ROTI_MISSING && p->qc_status!=ROTI_SUSPECT;
}

/* Keep only real within-arc increments whose END times lie in (t-300,t].
 * A phase reset/gap stops differencing, not the lifetime of earlier increments.
 * ROTI may therefore be available even when the current deltaTEC is missing.
 * Site/header/signal changes and unsupported semantics invalidate the domain. */
static void freeze_roti_valid_pairs(ionospp_roti_sample_t *s,int *ids,int n)
{
    double values[IONOSPP_ROTI_WINDOW_CAPACITY];
    gtime_t ends[IONOSPP_ROTI_WINDOW_CAPACITY];
    int i,j,count=0,last_code1=0,last_code2=0;
    for(i=0;i<n;i++) {
        ionospp_roti_sample_t *p=s+ids[i],*prev=i?s+ids[i-1]:NULL;
        int domain_change=prev && (p->site_segment!=prev->site_segment ||
            p->header_version!=prev->header_version ||
            (p->code1 && last_code1 && p->code1!=last_code1) ||
            (p->code2 && last_code2 && p->code2!=last_code2) ||
            timediff(p->time,prev->time)<=0);
        /* Missing code IDs are absence, not evidence of a signal change. */
        if(p->code1)last_code1=p->code1;
        if(p->code2)last_code2=p->code2;
        p->valid=0;p->rot=p->roti=NAN;
        p->window_latest_delta_age=p->window_oldest_delta_age=NAN;
        if(domain_change || !p->supported)count=0;
        /* No count-based substitution for elapsed-time expiration. */
        while(count && timediff(p->time,ends[0])>=IONOSPP_ROTI_WINDOW_SECONDS) {
            --count;memmove(values,values+1,count*sizeof(*values));
            memmove(ends,ends+1,count*sizeof(*ends));
        }
        if(prev && !domain_change && valid_roti_phase_endpoint(p) && valid_roti_phase_endpoint(prev) &&
           p->arc_id==prev->arc_id && !p->break_before && !p->hard_boundary &&
           fabs(timediff(p->time,prev->time)-5)<=2*GRID_TOL) {
            p->rot=(p->gf_work-prev->gf_work)/TEC_GF;
            if(isfinite(p->rot)) {
                if(count==IONOSPP_ROTI_WINDOW_CAPACITY) {
                    --count;memmove(values,values+1,count*sizeof(*values));
                    memmove(ends,ends+1,count*sizeof(*ends));
                }
                values[count]=p->rot;ends[count++]=p->time;
            }
        }
        p->window_sample_count=count;
        p->window_coverage=(double)count/IONOSPP_ROTI_WINDOW_CAPACITY;
        if(count) {
            p->window_latest_delta_age=timediff(p->time,ends[count-1]);
            p->window_oldest_delta_age=timediff(p->time,ends[0]);
        }
        if(!p->supported){p->status=ROTI_UNSUPPORTED;continue;}
        if(!p->monitor_geometry_valid){p->status=ROTI_GEOMETRY;continue;}
        if(count>=IONOSPP_ROTI_WINDOW_MIN_COUNT) {
            double mean=0,var=0;
            for(j=0;j<count;j++)mean+=values[j]/count;
            for(j=0;j<count;j++){double d=values[j]-mean;var+=d*d/count;}
            p->roti=sqrt(var);p->valid=isfinite(p->roti);
            p->status=p->valid?ROTI_VALID:ROTI_SUSPECT;
        } else p->status=ROTI_WARMUP;
    }
}

int ionospp_roti_window_selftest(void)
{
    ionospp_roti_sample_t s[22]={{0}};int ids[22],i;
    {char header[81];
        memset(header,' ',80);header[80]=0;
        memcpy(header,"     1     1",12);
        if(!unity_wavelength_header(header))return 0;
        memcpy(header+12,"     0",6);
        if(!unity_wavelength_header(header))return 0;
        header[11]='2';if(unity_wavelength_header(header))return 0;
        header[11]='1';header[5]='2';if(unity_wavelength_header(header))return 0;
        header[5]='1';header[17]='1';if(unity_wavelength_header(header))return 0;
        header[17]='0';header[18]='G';if(unity_wavelength_header(header))return 0;
        header[18]=' ';header[10]='.';if(unity_wavelength_header(header))return 0;
        header[10]=' ';header[5]=' ';if(unity_wavelength_header(header))return 0;
        memcpy(header+60,"COMMENT",7);
        if(!comment_header_record(header))return 0;
        header[67]='X';if(comment_header_record(header))return 0;
        header[67]=' ';header[60]='T';if(comment_header_record(header))return 0;
    }
    for(i=0;i<22;i++) {
        ids[i]=i;s[i].time=timeadd(gpst2time(2289,604680),i*30);
        s[i].supported=s[i].monitor_geometry_valid=1;
        s[i].status=ROTI_WARMUP;s[i].qc_status=ROTI_VALID;s[i].arc_id=1;
        s[i].gf_work=i*TEC_GF; /* constant ROT=2, across a week boundary */
    }
    freeze_window(s,ids,22);
    for(i=0;i<10;i++)if(s[i].valid)return 0;
    if(!s[10].valid||s[10].roti>1e-10||fabs(s[10].rot-2)>1e-10)return 0;
    for(i=1;i<22;i++)s[i].gf_work=s[i-1].gf_work+(i%2?20:-20)*TEC_GF*.5;
    freeze_window(s,ids,22);
    if(!s[10].valid||fabs(s[10].roti-20)>1e-10)return 0;
    s[5].monitor_geometry_valid=0;freeze_window(s,ids,22);
    if(s[15].valid||!s[16].valid)return 0;
    s[5].monitor_geometry_valid=1;s[11].arc_id=2;
    for(i=12;i<22;i++)s[i].arc_id=2;
    freeze_window(s,ids,22);
    if(s[20].valid||!s[21].valid)return 0;
    s[11].time=timeadd(s[11].time,.01);freeze_window(s,ids,22);
    if(s[21].valid)return 0;
    {std::unique_ptr<ionospp_roti_sample_t[]> storage(new (std::nothrow) ionospp_roti_sample_t[122]{});
     if(!storage)return 0;
     ionospp_roti_sample_t *one=storage.get();int index[122];
     for(i=0;i<122;i++){
        index[i]=i;one[i].time=timeadd(gpst2time(2289,604790),i);
        one[i].supported=one[i].monitor_geometry_valid=1;one[i].arc_id=1;
        one[i].gf_work=i*TEC_GF/60;
     }
     freeze_window_profile(one,index,122,1,60,0);
     for(i=0;i<60;i++)if(one[i].valid)return 0;
     if(!one[60].valid||one[60].roti>1e-10||fabs(one[60].rot-1)>1e-10)return 0;
     for(i=1;i<122;i++)one[i].gf_work=one[i-1].gf_work+(i%2?20:-20)*TEC_GF/60;
     freeze_window_profile(one,index,122,1,60,0);
     if(!one[60].valid||fabs(one[60].roti-20)>1e-10)return 0;
     one[61].monitor_geometry_valid=0;freeze_window_profile(one,index,122,1,60,0);
     if(one[121].valid)return 0;
     one[61].monitor_geometry_valid=1;one[61].arc_id=2;
     for(i=62;i<122;i++)one[i].arc_id=2;
     freeze_window_profile(one,index,122,1,60,0);
     if(one[120].valid||!one[121].valid)return 0;
    }
    {std::unique_ptr<ionospp_roti_sample_t[]> storage(new (std::nothrow) ionospp_roti_sample_t[122]{});
     if(!storage)return 0;
     ionospp_roti_sample_t *w=storage.get();int index[122];
     for(i=0;i<122;i++) {
       index[i]=i;w[i].time=timeadd(gpst2time(2289,604790),i*5);
       w[i].supported=w[i].monitor_geometry_valid=1;w[i].arc_id=1;
       w[i].gf_work=i*TEC_GF*.2;
     }
     freeze_window_profile(w,index,122,5,60,1);
     for(i=0;i<60;i++)if(w[i].valid)return 0;
     if(!w[60].valid||w[60].roti>1e-10||fabs(w[60].rot-.2)>1e-10)return 0;
     for(i=1;i<122;i++)w[i].gf_work=w[i-1].gf_work+(i%2?.2:-.2)*TEC_GF;
     freeze_window_profile(w,index,122,5,60,1);
     if(!w[60].valid||fabs(w[60].roti-.2)>1e-10)return 0;
     freeze_window_profile(w,index,122,5,60,0);
     if(!w[60].valid||fabs(w[60].roti-2.4)>1e-10)return 0;
     w[61].monitor_geometry_valid=0;freeze_window_profile(w,index,122,5,60,1);
     if(w[121].valid)return 0;
     w[61].monitor_geometry_valid=1;w[61].arc_id=2;
     for(i=62;i<122;i++)w[i].arc_id=2;
     freeze_window_profile(w,index,122,5,60,1);
     if(w[120].valid||!w[121].valid)return 0;
     w[70].time=timeadd(w[70].time,.01);freeze_window_profile(w,index,122,5,60,1);
     if(w[121].valid)return 0;
    }
    {std::unique_ptr<ionospp_roti_sample_t[]> storage(new (std::nothrow) ionospp_roti_sample_t[85]{});
     if(!storage)return 0;
     ionospp_roti_sample_t *w=storage.get();int index[85];
     gtime_t origin=gpst2time(2289,604790);
     for(i=0;i<85;i++) {
        index[i]=i;w[i].time=timeadd(origin,i*5);
        w[i].supported=w[i].monitor_geometry_valid=1;w[i].arc_id=i<30?1:2;
        w[i].qc_status=ROTI_VALID;
        w[i].gf_work=(i%2?.2:0)*TEC_GF+(i<30?0:1000);
     }
     w[30].break_before=1;
     w[35].qc_status=ROTI_MISSING;w[35].gf_work=NAN;
     w[40].qc_status=ROTI_SUSPECT;
     w[45].supported=0;
     for(i=80;i<85;i++)w[i].header_version=1;
     freeze_roti_valid_pairs(w,index,85);
     if(w[23].valid||w[23].window_sample_count!=23||!w[24].valid)return 0;
     if(!w[30].valid||isfinite(w[30].rot)||w[30].window_sample_count!=29||
        fabs(w[30].window_latest_delta_age-5)>1e-10||w[30].roti>.201)return 0;
     if(!w[35].valid||isfinite(w[35].rot)||isfinite(w[36].rot)||
        w[35].qc_status!=ROTI_MISSING||isfinite(w[40].rot)||isfinite(w[41].rot))return 0;
     if(w[45].valid||w[45].window_sample_count||w[46].window_sample_count)return 0;
     if(w[69].valid||!w[70].valid||w[80].valid||w[80].window_sample_count)return 0;
     /* Retained history at a new-arc first point, then exact left-edge expiry. */
     for(i=0;i<27;i++) {
        w[i].time=timeadd(origin,i*5);w[i].supported=w[i].monitor_geometry_valid=1;
        w[i].qc_status=ROTI_VALID;w[i].arc_id=1;w[i].break_before=0;
        w[i].gf_work=(i%2?.2:0)*TEC_GF;
     }
     w[25].time=timeadd(origin,300);w[26].time=timeadd(origin,305);
     w[25].arc_id=w[26].arc_id=2;w[25].gf_work=w[26].gf_work=1000;
     w[26].monitor_geometry_valid=0;
     freeze_roti_valid_pairs(w,index,27);
     if(!w[25].valid||isfinite(w[25].rot)||w[25].window_sample_count!=24||
        fabs(w[25].window_coverage-.4)>1e-12||w[25].window_latest_delta_age!=180||
        w[25].window_oldest_delta_age!=295||fabs(w[25].roti-.2)>1e-10)return 0;
     if(w[26].valid||w[26].window_sample_count!=23||w[26].status!=ROTI_GEOMETRY)return 0;
     w[26].monitor_geometry_valid=1;w[26].time=timeadd(origin,420);
     freeze_roti_valid_pairs(w,index,27);
     if(w[26].window_sample_count||isfinite(w[26].window_latest_delta_age)||w[26].valid)return 0;
     w[25].site_segment=1;freeze_roti_valid_pairs(w,index,26);
     if(w[25].window_sample_count||w[25].valid)return 0;
     w[25].site_segment=0;
     for(i=0;i<25;i++)w[i].code1=1;
     w[25].code1=2;freeze_roti_valid_pairs(w,index,26);
     if(w[25].window_sample_count)return 0;
    }
    return 1;
}

int ionospp_roti_prepare_profile(const char *path,const obs_t *obs,const nav_t *nav,
                        const sta_t *sta,int mode,int qc_profile,int monitor_profile,const char *dir,
                        const volatile int *cancel,obs_t *view,ionospp_roti_session_t *s)
{
    ionospp_roti_sample_t *meta=NULL;FILE *events=NULL,*frozen=NULL,*view_file=NULL,*raw_metadata=NULL;
    int *ids=NULL,i,j,n=0,sat,pending[MAXSAT]={0},prev[MAXSAT];
    double dt=monitor_profile==ROTI_MONITOR_DELTA_TEC_5S_300S?5:ionospp_roti_monitor_is_1s(monitor_profile)?1:30;
    int rot_count=monitor_profile==ROTI_MONITOR_DELTA_TEC_5S_300S?60:ionospp_roti_monitor_is_1s(monitor_profile)?60:10;
    double pos[3]={0},nominal=dt,source_min_interval=HUGE_VAL;int geo=0,ok=0;
    memset(s,0,sizeof(*s));memset(view,0,sizeof(*view));
    if(!ionospp_roti_monitor_supported(monitor_profile)||mode<=ROTI_OFF||mode>ROTI_AUGMENT||!ionospp_roti_qc_supported(qc_profile)||!dir||!dir[0]||obs->n<=0)return 0;
    s->mode=mode;s->qc_profile=qc_profile;s->monitor_profile=monitor_profile;
    meta=(ionospp_roti_sample_t*)calloc((size_t)obs->n,sizeof(*meta));ids=(int*)malloc((size_t)obs->n*sizeof(int));
    s->samples=(ionospp_roti_sample_t*)calloc((size_t)obs->n,sizeof(*s->samples));
    view->data=(obsd_t*)malloc((size_t)obs->n*sizeof(obsd_t));
    events=open_sidecar(dir,"roti_rinex_events.csv");
    frozen=open_sidecar(dir,"roti_frozen_samples.csv");
    view_file=open_sidecar(dir,"roti_input_view.csv");
    raw_metadata=open_sidecar(dir,"roti_raw_observation_metadata.csv");
    s->decisions=open_sidecar(dir,"roti_observation_decisions.csv");
    s->equations=open_sidecar(dir,"roti_equation_variances.csv");
    s->epochs=open_sidecar(dir,"roti_epoch_diagnostics.csv");
    s->solver_rows=open_sidecar(dir,"roti_solver_rows.csv");
    s->solver_states=open_sidecar(dir,"roti_solver_states.csv");
    if(!meta||!ids||!s->samples||!view->data||!events||!frozen||!view_file||!raw_metadata||
       !s->decisions||!s->equations||!s->epochs||!s->solver_rows||!s->solver_states)goto done;
    for(i=0;i<obs->n;i++) {
        meta[i].time=obs->data[i].time;meta[i].sat=obs->data[i].sat;
        meta[i].input_index=i;meta[i].record_offset=-1;meta[i].supported=0;
        meta[i].code1=obs->data[i].code[0];meta[i].code2=obs->data[i].code[1];
        meta[i].lli1=obs->data[i].LLI[0];meta[i].lli2=obs->data[i].LLI[1];
    }
    if(!scan_events(path,obs,meta,events,cancel))goto done;
    fprintf(raw_metadata,"input_index,record_offset,gps_week,gps_tow,satellite,flag,site_segment,header_version,code1,code2,lli1_full,lli2_full,supported,hard_boundary\n");
    for(i=0;i<obs->n;i++) {
        int week;double tow=time2gpst(meta[i].time,&week);
        fprintf(raw_metadata,"%d,%ld,%d,%.17g,%d,%d,%d,%d,%u,%u,%u,%u,%d,%d\n",i,
                meta[i].record_offset,week,tow,meta[i].sat,meta[i].flag,meta[i].site_segment,
                meta[i].header_version,meta[i].code1,meta[i].code2,meta[i].lli1,meta[i].lli2,
                meta[i].supported,meta[i].hard_boundary);
    }
    for(i=1;i<obs->n;i++) {
        double dt=timediff(obs->data[i].time,obs->data[i-1].time);
        if(dt>2*GRID_TOL){if(dt<nominal)nominal=dt;if(dt<source_min_interval)source_min_interval=dt;}
    }
    /* No upsampling or 30-second threshold reuse for the 5-second delta-TEC model. */
    if(monitor_profile==ROTI_MONITOR_DELTA_TEC_5S_300S && (!isfinite(source_min_interval)||source_min_interval>5+2*GRID_TOL))goto done;
    for(i=0;i<MAXSAT;i++)prev[i]=-1;
    s->grid_offset=fmod(time2gpst(obs->data[0].time,NULL),dt);
    fprintf(view_file,"view_index,input_index,gps_week,gps_tow,satellite,site_segment,record_offset,header_version\n");
    for(i=0;i<obs->n;i++) {
        const obsd_t *o=obs->data+i;int id=o->sat-1,week;double tow=time2gpst(o->time,&week);
        double phase=(tow-s->grid_offset)/dt;int ongrid=fabs(phase-round(phase))*dt<=GRID_TOL;
        if(id<0||id>=MAXSAT)goto done;
        if(prev[id]>=0) {
            const ionospp_roti_sample_t *last=meta+prev[id];
            if(last->header_version!=meta[i].header_version ||last->site_segment!=meta[i].site_segment ||
               last->code1!=meta[i].code1 ||last->code2!=meta[i].code2 ||
               timediff(o->time,last->time)<=0 ||
               timediff(o->time,last->time)>nominal+2*GRID_TOL)pending[id]=1;
        }
        if(meta[i].hard_boundary ||!meta[i].supported ||
           (!ongrid && (!o->L[0] || !o->L[1])))pending[id]=1;
        if(ongrid) {
            view->data[n]=*o;s->samples[n]=meta[i];s->samples[n].hard_boundary|=pending[id];
            pending[id]=0;
            fprintf(view_file,"%d,%d,%d,%.17g,%d,%d,%ld,%d\n",n,i,week,tow,o->sat,
                    meta[i].site_segment,meta[i].record_offset,meta[i].header_version);
            n++;
        }
        prev[id]=i;
    }
    view->n=view->nmax=s->n=n;
    if(n<=0)goto done;
    geo=isfinite(sta->pos[0])&&isfinite(sta->pos[1])&&isfinite(sta->pos[2])&&
          norm(sta->pos,3)>6.0e6&&norm(sta->pos,3)<7.0e6;
    if(geo)ecef2pos(sta->pos,pos);
    /* Frozen broadcast geometry, independent of selector/weights/truth. */
    for(i=0;i<n;) {
        int count=1,svh[MAXOBS];double rs[MAXOBS*6],dts[MAXOBS*2],var[MAXOBS];
        while(i+count<n && fabs(timediff(view->data[i+count].time,view->data[i].time))<DTTOL)count++;
        if(count>MAXOBS)goto done;
        if(cancel && *cancel)goto done;
        if(geo)ionospp_sat_states_from_pseudorange(view->data[i].time,view->data+i,count,nav,monitor_profile==ROTI_MONITOR_DELTA_TEC_5S_300S && nav->ne>0?EPHOPT_PREC:EPHOPT_BRDC,rs,dts,var,svh);
        for(j=0;j<count;j++) {
            ionospp_roti_sample_t *p=s->samples+i+j;double e[3],az[2];
            p->roti=p->rot=p->mw=p->gf_raw=p->gf_work=p->code_iono_fit=p->gf_residual=NAN;
            p->window_coverage=p->window_latest_delta_age=p->window_oldest_delta_age=NAN;
            p->monitor_elevation=p->jump1=p->jump2=NAN;
            p->d1=view->data[i+j].D[0];p->d2=view->data[i+j].D[1];
            p->gf_threshold=p->mw_threshold=p->threshold_index=NAN;
            p->status=satsys(p->sat,NULL)==SYS_GPS?ROTI_MISSING:ROTI_NOT_APPLICABLE;
            p->qc_status=p->status;
            if(geo && svh[j]==0 && norm(rs+j*6,3)>1e6 && geodist(rs+j*6,sta->pos,e)>0) {
                satazel(pos,e,az);p->monitor_elevation=az[1];
                p->monitor_geometry_valid=isfinite(az[1])&&az[1]>ionospp_roti_monitor_cutoff(monitor_profile)*D2R;
            }
        }
        i+=count;
    }
    /* Complete QC on selected endpoints before creating ROTI windows. */
    for(sat=1;sat<=MAXSAT;sat++) {
        int count=0,begin=0,raw_arc=0,arc_base=0;
        if(satsys(sat,NULL)!=SYS_GPS)continue;
        for(i=0;i<n;i++)if(view->data[i].sat==sat)ids[count++]=i;
        while(begin<count) {
            int end=begin+1,k,length;roti_qc_point_t *q;
            const obsd_t *o=view->data+ids[begin];ionospp_roti_sample_t *p=s->samples+ids[begin];
            int usable=p->supported && o->L[0]!=0 && o->L[1]!=0 && o->P[0]>0 && o->P[1]>0 &&
                       isfinite(o->L[0])&&isfinite(o->L[1])&&isfinite(o->P[0])&&isfinite(o->P[1]);
            /* Apply the elevation mask before cycle-slip detection. */
            if(!p->monitor_geometry_valid) {
                p->status=p->supported?ROTI_GEOMETRY:ROTI_UNSUPPORTED;p->qc_status=p->status;
                p->raw_segment_id=++raw_arc;p->arc_id=++arc_base;begin++;continue;
            }
            if(!usable) {
                p->status=p->supported?ROTI_MISSING:ROTI_UNSUPPORTED;p->qc_status=p->status;
                p->raw_segment_id=++raw_arc;p->arc_id=++arc_base;begin++;continue;
            }
            for(;end<count;end++) {
                const obsd_t *next=view->data+ids[end];ionospp_roti_sample_t *m=s->samples+ids[end];
                const ionospp_roti_sample_t *last=s->samples+ids[end-1];
                if(!m->supported||m->hard_boundary||!next->L[0]||!next->L[1]||
                   next->P[0]<=0||next->P[1]<=0||m->code1!=last->code1||m->code2!=last->code2||
                   fabs(timediff(m->time,last->time)-dt)>2*GRID_TOL)break;
                if(!m->monitor_geometry_valid)break;
            }
            length=end-begin;q=(roti_qc_point_t*)calloc((size_t)length,sizeof(*q));if(!q)goto done;
            for(k=0;k<length;k++) {
                const obsd_t *x=view->data+ids[begin+k];
                q[k].t=timediff(x->time,o->time);q[k].l1=x->L[0];q[k].l2=x->L[1];
                q[k].p1=x->P[0];q[k].p2=x->P[1];
                q[k].d1=x->D[0];q[k].d2=x->D[1];
                q[k].elevation_deg=s->samples[ids[begin+k]].monitor_elevation*R2D;
                q[k].lli=(s->samples[ids[begin+k]].lli1|s->samples[ids[begin+k]].lli2)&1;
            }
            if(!roti_qc_process(q,length,qc_profile,cancel)){free(q);goto done;}
            raw_arc++;
            for(k=0;k<length;k++) {
                ionospp_roti_sample_t *m=s->samples+ids[begin+k];const obsd_t *x=view->data+ids[begin+k];
                if(k && (q[k].candidate || q[k].repaired))raw_arc++;
                m->raw_segment_id=raw_arc;m->arc_id=arc_base+q[k].arc;
                m->mw=q[k].mw;m->gf_raw=CLIGHT/FREQ1*x->L[0]-CLIGHT/FREQ2*x->L[1];
                m->jump1=q[k].j1;m->jump2=q[k].j2;
                m->gf_work=q[k].gf_clean;
                m->code_iono_fit=q[k].q;m->gf_residual=q[k].residual;
                m->qc_status=q[k].invalid?ROTI_SUSPECT:q[k].repaired?ROTI_REPAIRED:
                             q[k].break_before?ROTI_RESET:ROTI_VALID;
                m->detected_slip=q[k].candidate;m->break_before=q[k].break_before;
                m->detect_reason=q[k].detect_reason;m->gf_enabled=q[k].gf_enabled;
                m->gf_threshold=q[k].gf_threshold;m->mw_threshold=q[k].mw_threshold;
                m->threshold_index=q[k].threshold_index;
                m->status=!m->monitor_geometry_valid?ROTI_GEOMETRY:ROTI_WARMUP;
            }
            arc_base+=q[length-1].arc;free(q);begin=end;
        }
        if(monitor_profile==ROTI_MONITOR_DELTA_TEC_5S_300S)
            freeze_roti_valid_pairs(s->samples,ids,count);
        else freeze_window_profile(s->samples,ids,count,dt,rot_count,0);
    }
    fprintf(frozen,"view_index,input_index,gps_week,gps_tow,satellite,site_segment,header_version,flag,lli1,lli2,code1,code2,supported,raw_segment_id,arc_id,qc_status,status,monitor_elevation_deg,monitor_geometry_valid,mw_cycles,gf_raw_m,code_iono_fit_m,gf_residual_m,jump1_cycles,jump2_cycles,gf_work_m,%svalid,qc_profile,detected_slip,break_before,detect_reason_bits,d1_hz,d2_hz,gf_enabled,gf_threshold_m,mw_threshold_cycles,threshold_index,window_sample_count,window_coverage,window_latest_delta_age_s,window_oldest_delta_age_s\n",monitor_profile==ROTI_MONITOR_DELTA_TEC_5S_300S?"delta_tec_tecu,roti_delta_tec_tecu,rot_tecu_min,roti_tecu_min,":"rot_tecu_min,roti_tecu_min,");
    for(i=0;i<n;i++) {
        const ionospp_roti_sample_t *p=s->samples+i;int week;double tow=time2gpst(p->time,&week);
        fprintf(frozen,"%d,%d,%d,%.17g,%d,%d,%d,%d,%u,%u,%u,%u,%d,%d,%d,%s,%s,",i,p->input_index,week,tow,p->sat,p->site_segment,p->header_version,p->flag,p->lli1,p->lli2,p->code1,p->code2,p->supported,p->raw_segment_id,p->arc_id,ionospp_roti_status_name(p->qc_status),ionospp_roti_status_name(p->status));
        /* IEEE missing values are written as empty fields, never measured zero. */
#define WRITE_NUM(value) do { if(isfinite(value))fprintf(frozen,"%.17g",value);fputc(',',frozen); } while(0)
        WRITE_NUM(p->monitor_elevation*R2D);fprintf(frozen,"%d,",p->monitor_geometry_valid);
        WRITE_NUM(p->mw);WRITE_NUM(p->gf_raw);WRITE_NUM(p->code_iono_fit);WRITE_NUM(p->gf_residual);
        WRITE_NUM(p->jump1);WRITE_NUM(p->jump2);WRITE_NUM(p->gf_work);WRITE_NUM(p->rot);WRITE_NUM(p->roti);
        if(monitor_profile==ROTI_MONITOR_DELTA_TEC_5S_300S){WRITE_NUM(p->rot*12);WRITE_NUM(p->roti*12);}
        fprintf(frozen,"%d,%d,%d,%d,%d,",p->valid,qc_profile,p->detected_slip,p->break_before,p->detect_reason);
        WRITE_NUM(p->d1);WRITE_NUM(p->d2);fprintf(frozen,"%d,",p->gf_enabled);
        WRITE_NUM(p->gf_threshold);WRITE_NUM(p->mw_threshold);
        if(isfinite(p->threshold_index))fprintf(frozen,"%.17g",p->threshold_index);
        fprintf(frozen,",%d,",p->window_sample_count);
        WRITE_NUM(p->window_coverage);WRITE_NUM(p->window_latest_delta_age);
        if(isfinite(p->window_oldest_delta_age))fprintf(frozen,"%.17g",p->window_oldest_delta_age);
        fputc('\n',frozen);
#undef WRITE_NUM
    }
    fprintf(s->decisions,"attempt_id,gps_week,gps_tow,obs_index,satellite,site_segment,arc_id,code1,code2,status,qc_status,valid,%s,decision,g,equation,reason,weight_profile\n",monitor_profile==ROTI_MONITOR_DELTA_TEC_5S_300S?"roti_delta_tec_tecu":"roti_tecu_min");
    fprintf(s->equations,"attempt_id,snapshot,gps_week,gps_tow,obs_index,row,satellite,g,code_old,bias,eph,iono,trop,total_old,code_new,before_scale,robust_scale,startup_scale,after_scale,weight_ratio,solver_geometry_ready,linearization_x,linearization_y,linearization_z,weight_profile,solver_elevation_rad,%s,roti_weight_terms_valid,roti_weight_class,roti_sigma_single_m,roti_if_noise_factor,roti_if_noise_variance_m2,roti_applied_variance_m2,legacy_other_variances_used,weight_applied_m_inv2\n",monitor_profile==ROTI_MONITOR_DELTA_TEC_5S_300S?"effective_roti_delta_tec_tecu":"effective_roti_tecu_min");
    fprintf(s->epochs,"attempt_id,gps_week,gps_tow,input_count,success,used_satellites,equation_calls,last_iteration,seed_x,seed_y,seed_z,seed_source,valid_roti,excluded,equations,replaced,code_variance_increased,code_variance_decreased\n");
    fprintf(s->solver_rows,"attempt_id,gps_week,gps_tow,success,equation_call,iteration,row,obs_index,satellite,artificial,prefit_m,variance_m2,h0,h1,h2,h3,h4,h5,h6,h7,solver_azimuth_rad,solver_elevation_rad,cn0_used_dbhz,cn0_l1_dbhz,cn0_l2_dbhz,postfit_m\n");
    fprintf(s->solver_states,"attempt_id,gps_week,gps_tow,success,equation_call,iteration,nx,nv,real_nv,solver_called,solver_info");
    for(i=0;i<8;i++)fprintf(s->solver_states,",x%d",i);
    for(i=0;i<8;i++)fprintf(s->solver_states,",dx%d",i);
    for(i=0;i<64;i++)fprintf(s->solver_states,",q%d_%d",i%8,i/8);
    fputc('\n',s->solver_states);
    ok=!ferror(events)&&!ferror(frozen)&&!ferror(view_file)&&!ferror(raw_metadata);
done:
    if(events)fclose(events);if(frozen)fclose(frozen);if(view_file)fclose(view_file);
    if(raw_metadata)fclose(raw_metadata);
    free(meta);free(ids);
    if(!ok){freeobs(view);ionospp_roti_close(s);}return ok;
}

int ionospp_roti_prepare(const char *path,const obs_t *obs,const nav_t *nav,
                        const sta_t *sta,int mode,int qc_profile,const char *dir,
                        const volatile int *cancel,obs_t *view,ionospp_roti_session_t *s)
{ return ionospp_roti_prepare_profile(path,obs,nav,sta,mode,qc_profile,
             ROTI_MONITOR_CURRENT_30S_300S,dir,cancel,view,s); }

int ionospp_roti_commit(ionospp_roti_session_t *s,int start,int n,int epoch,
                       int success,const sol_t *sol,const ionospp_roti_trace_t *trace,
                       const char *seed_source)
{
    int i,week,valid=0,excluded=0,equations=0,ns=0,replaced=0,increased=0,decreased=0;
    double tow=time2gpst(s->samples[start].time,&week);
    /* Export copies only: never feed diagnostic values back into estimation. */
    fprintf(s->solver_states,"%d,%d,%.17g,%d,%d,%d,%d,%d,%d,%d,%d",epoch,week,tow,success,
        trace->equation_calls,trace->last_iteration,trace->solver_nx,trace->solver_nv,
        trace->solver_real_nv,trace->solver_called,trace->solver_info);
    for(i=0;i<8;i++)fprintf(s->solver_states,",%.17g",trace->solver_x[i]);
    for(i=0;i<8;i++) {
        fputc(',',s->solver_states);
        if(trace->solver_called && !trace->solver_info)fprintf(s->solver_states,"%.17g",trace->solver_dx[i]);
    }
    for(i=0;i<64;i++) {
        fputc(',',s->solver_states);
        if(trace->solver_called && !trace->solver_info)fprintf(s->solver_states,"%.17g",trace->solver_q[i]);
    }
    fputc('\n',s->solver_states);
    for(i=0;i<trace->solver_nv;i++) {
        int k, oi=trace->solver_obs_map[i], real=oi>=0 && oi<n && oi<MAXOBS;
        double residual=trace->solver_v[i];
        fprintf(s->solver_rows,"%d,%d,%.17g,%d,%d,%d,%d,%d,%d,%d,%.17g,%.17g",
            epoch,week,tow,success,trace->equation_calls,trace->last_iteration,i,oi,
            real?s->samples[start+oi].sat:0,!real,trace->solver_v[i],trace->solver_var[i]);
        for(k=0;k<8;k++) {
            fprintf(s->solver_rows,",%.17g",trace->solver_h[k+i*8]);
            residual-=trace->solver_h[k+i*8]*trace->solver_dx[k];
        }
        if(real) {
            const ionospp_roti_equation_t *q=trace->obs+oi;
            fprintf(s->solver_rows,",%.17g,%.17g,%.17g,%.17g,%.17g",
                q->solver_azimuth,q->solver_elevation,q->cn0_used,q->cn0_l1,q->cn0_l2);
        } else fprintf(s->solver_rows,",,,,,");
        fputc(',',s->solver_rows);
        if(trace->solver_called && !trace->solver_info)fprintf(s->solver_rows,"%.17g",residual);
        fputc('\n',s->solver_rows);
    }
    for(i=0;i<n && i<MAXOBS;i++) {
        const ionospp_roti_sample_t *p=s->samples+start+i;
        const ionospp_roti_equation_t *q=trace->obs+i;
        valid+=p->valid;excluded+=q->decision==ROTI_EXCLUDE;equations+=q->equation;
        replaced+=q->equation && q->decision==ROTI_REPLACE_CODE_WEIGHTS;
        increased+=q->equation && q->code_new>q->code_old;
        decreased+=q->equation && q->code_new<q->code_old;
        fprintf(s->decisions,"%d,%d,%.17g,%d,%d,%d,%d,%u,%u,%s,%s,%d,",epoch,week,tow,i,p->sat,p->site_segment,p->arc_id,p->code1,p->code2,ionospp_roti_status_name(p->status),ionospp_roti_status_name(p->qc_status),p->valid);
        if(p->valid)fprintf(s->decisions,"%.17g",p->roti);
        fprintf(s->decisions,",%s,%.17g,%d,%s,%d\n",ionospp_roti_decision_name(q->decision),q->g,q->equation,q->reason?q->reason:"NOT_EVALUATED",q->weight_profile);
        if(q->equation) {
            fprintf(s->equations,"%d,%s,%d,%.17g,%d,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%d,%.17g,%.17g,%.17g,%d,%.17g,",epoch,success?"accepted":"terminal_attempt",week,tow,i,q->row,p->sat,q->g,q->code_old,q->bias,q->eph,q->iono,q->trop,q->total_old,q->code_new,q->before_scale,q->robust_scale,q->startup_scale,q->after_scale,q->total_old/q->before_scale,q->solver_geometry_ready,trace->linearization[0],trace->linearization[1],trace->linearization[2],q->weight_profile,q->solver_elevation);
            if(isfinite(q->effective_roti)) fprintf(s->equations,"%.17g",q->effective_roti);
            fprintf(s->equations,",%d",q->roti_weight_terms_valid);
            if(q->roti_weight_terms_valid)fprintf(s->equations,",%d,%.17g,%.17g,%.17g,%.17g,%d",
                q->weight_terms.disturbance_class,q->weight_terms.sigma_single,q->weight_terms.if_noise_factor,
                q->weight_terms.if_noise_variance,q->weight_terms.weight_variance,
                q->weight_profile!=ROTI_WEIGHT_EQUAL_ROWS);
            else fprintf(s->equations,",,,,,,%d",
                1);
            fputc(',',s->equations);
            if(isfinite(q->after_scale)&&q->after_scale>0)
                fprintf(s->equations,"%.17g",1/q->after_scale);
            fputc('\n',s->equations);
        }
    }
    if(success)for(i=0;i<NSYS_USED;i++)ns+=sol->ns[i];
    fprintf(s->epochs,"%d,%d,%.17g,%d,%d,%d,%d,%d,%.17g,%.17g,%.17g,%s,%d,%d,%d,%d,%d,%d\n",epoch,week,tow,n,success,ns,trace->equation_calls,trace->last_iteration,trace->seed[0],trace->seed[1],trace->seed[2],seed_source,valid,excluded,equations,replaced,increased,decreased);
    return !ferror(s->decisions)&&!ferror(s->equations)&&!ferror(s->epochs)&&
           !ferror(s->solver_rows)&&!ferror(s->solver_states);
}

