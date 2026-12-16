#include <stdio.h>
#include "ionospp_language.h"
#include <string.h>
#include <math.h>
#include <sys/stat.h>
#include "ionospp_gnss.h"
#include "cnav.h"
#include "ionospp_ion_records.h"
#include "ionospp_bdgim_pool.h"

/*
 * File-backed BDGIM parameters belong to one calculation session, not to the
 * process. JNI loads and solves on the same native thread, so thread-local
 * storage also prevents realtime and post-processing calculations on separate
 * threads from replacing each other's selected CNAV file.
 */
static IONOSPP_THREAD_LOCAL BDGimParas g_all_gim_paras[BDGIM_HOURS_PER_DAY];
static IONOSPP_THREAD_LOCAL unsigned char g_brd_mask[BDGIM_HOURS_PER_DAY];

static int char2num(char s)
{
    if (s >= 'a' && s <= 'x') return s - 'a';
    if (s >= 'A' && s <= 'X') return s - 'A';
    return -1;
}

static int cnav_number(const char* s, int i, int n, double* value)
{
    char str[256], *p = str;

    if (!s || !value || i < 0 || n <= 0 || (int)strlen(s) < i ||
        (int)sizeof(str) - 1 < n) return 0;
    for (s += i; *s && --n >= 0; s++) {
        *p++ = *s == 'd' || *s == 'D' ? 'E' : *s;
    }
    *p = '\0';
    return sscanf(str, "%lf", value) == 1 && isfinite(*value);
}

void ClearBrdParas(void)
{
    memset(g_all_gim_paras, 0, sizeof(g_all_gim_paras));
    memset(g_brd_mask, 0, sizeof(g_brd_mask));
}

unsigned int GetBrdParasValidHourMask(void)
{
    unsigned int mask = 0U;
    int i;

    for (i = 0; i < BDGIM_HOURS_PER_DAY; i++) {
        if (g_brd_mask[i] == 0x07U) mask |= 1U << i;
    }
    return mask;
}

int GetBrdParasValidHourCount(void)
{
    unsigned int mask = GetBrdParasValidHourMask();
    int count = 0;

    while (mask) {
        count += (int)(mask & 1U);
        mask >>= 1;
    }
    return count;
}

/* get parameters corresponding to BeiDou seconds of day -------------------*/
int GetCrspParas(double secInDay, double* brdPara)
{
    int idx;

    if (!brdPara || !isfinite(secInDay) || secInDay < 0.0) return 0;
    idx = (int)(secInDay / 3600.0);
    if (idx < 0 || idx >= BDGIM_HOURS_PER_DAY ||
        g_brd_mask[idx] != 0x07U) return 0;
    memcpy(brdPara, g_all_gim_paras[idx].brdPara, sizeof(double) * 9);
    return 1;
}

/* parse one hourly ionospheric-correction header record --------------------*/
static int ProcessBuff(const char* buff, BDGimParas* paras,
                       unsigned char* masks)
{
    const char* label;
    double values[4];
    int idx, count, i, j;

    if (!buff || !paras || !masks || strlen(buff) <= 60) return 0;
    label = buff + 54;
    idx = char2num(*label);
    if (idx < 0 || idx >= BDGIM_HOURS_PER_DAY) return 0;

    paras[idx].it = idx;
    if (!strncmp(buff, "BDSA", 4) || !strncmp(buff, "BDSB", 4)) count = 4;
    else if (!strncmp(buff, "BDS1", 4) || !strncmp(buff, "BDS2", 4) ||
             !strncmp(buff, "BDS3", 4)) count = 3;
    else return 0;

    for (i = 0, j = 5; i < count; i++, j += 12) {
        if (!cnav_number(buff, j, 12, values + i)) return 0;
    }
    if (!strncmp(buff, "BDSA", 4)) {
        memcpy(paras[idx].kloPara, values, sizeof(double) * 4);
    }
    else if (!strncmp(buff, "BDSB", 4)) {
        memcpy(paras[idx].kloPara + 4, values, sizeof(double) * 4);
    }
    else if (!strncmp(buff, "BDS1", 4)) {
        memcpy(paras[idx].brdPara, values, sizeof(double) * 3);
        masks[idx] |= 0x01U;
    }
    else if (!strncmp(buff, "BDS2", 4)) {
        memcpy(paras[idx].brdPara + 3, values, sizeof(double) * 3);
        masks[idx] |= 0x02U;
    }
    else {
        memcpy(paras[idx].brdPara + 6, values, sizeof(double) * 3);
        masks[idx] |= 0x04U;
    }
    return 1;
}

int ReadBrdParas(const char* fileName, double secInDay, double* brdPara)
{
    return ReadBrdParasToMem(fileName) > 0 &&
           GetCrspParas(secInDay, brdPara);
}

int ReadBrdParasToMem(const char* fileName)
{
    FILE* fp = NULL;
    BDGimParas parsed[BDGIM_HOURS_PER_DAY] = {{0}};
    unsigned char parsed_mask[BDGIM_HOURS_PER_DAY] = {0};
    char buff[MAXRNXLEN], *label = buff + 60;
    double ver = 0.0;
    int complete = 0, end_header = 0, i = 0, version_seen = 0;

    /* A failed or malformed replacement must never leave the prior file live. */
    ClearBrdParas();
    if (!fileName || !fileName[0] || !(fp = fopen(fileName, "r"))) return 0;

    while (fgets(buff, MAXRNXLEN, fp)) {
        if (strlen(buff) <= 60) continue;
        if (strstr(label, "RINEX VERSION / TYPE")) {
            version_seen = cnav_number(buff, 0, 9, &ver);
        }
        else if (strstr(label, "IONOSPHERIC CORR")) {
            ProcessBuff(buff, parsed, parsed_mask);
        }
        if (strstr(label, "END OF HEADER")) {
            end_header = 1;
            break;
        }
        if (++i >= MAXPOSHEAD) break;
    }
    fclose(fp);

    if (!version_seen || fabs(ver) < 3.0 || !end_header) return 0;
    for (i = 0; i < BDGIM_HOURS_PER_DAY; i++) {
        if (parsed_mask[i] == 0x07U) complete++;
    }
    if (complete <= 0) return 0;

    memcpy(g_all_gim_paras, parsed, sizeof(g_all_gim_paras));
    memcpy(g_brd_mask, parsed_mask, sizeof(g_brd_mask));
    return complete;
}

/* Independent versioned realtime file cache. Never writes legacy post slots. */
typedef struct {int hour,prn,mask;double p[9];} rt_candidate_t;
static IONOSPP_THREAD_LOCAL rt_candidate_t *rt_candidates;
static IONOSPP_THREAD_LOCAL int rt_count;
static IONOSPP_THREAD_LOCAL char rt_path[MAXSTRPATH];
static IONOSPP_THREAD_LOCAL struct stat rt_stat;
static IONOSPP_THREAD_LOCAL double rt_start,rt_end,rt_header_start,rt_header_end;
static int rt_parameters_valid(const double *p)
{
    const double low[]={0,-16,0,0,-31.875,-16,-16,-16,-16};
    const double high[]={127.875,15.875,31.875,31.875,0,15.875,15.875,15.875,15.875};
    /* Extended RINEX fields may be decimal-rounded; do not require exact
     * multiples of the broadcast quantization step. */
    for(int i=0;i<9;i++){
        if(!isfinite(p[i]))return 0;
        double rounding=.0005*pow(10,floor(log10(fmax(1,fabs(p[i])))))+1E-9;
        if(p[i]<low[i]-rounding||p[i]>high[i]+rounding)return 0;
    }
    return 1;
}
int ionospp_cnav_set_realtime_coverage(double start,double end)
{
    if(!isfinite(start)||!isfinite(end)||start<0||end<0||start>1E10||end>1E10||
       ((start!=0||end!=0)&&(start<=0||end<=start||end-start>86400.001)))return 0;
    if(start){int w;double s=time2bdt(gpst2bdt(timeadd(gpst2time(0,0),start)),&w);
        if(fabs(fmod(s,86400))>1E-6)return 0;}
    rt_start=start;rt_end=end;return 1;
}
void ionospp_cnav_clear_realtime_cache(void)
{
    free(rt_candidates);rt_candidates=NULL;rt_count=0;rt_path[0]=0;
    memset(&rt_stat,0,sizeof(rt_stat));rt_start=rt_end=rt_header_start=rt_header_end=0;
}
static int rt_identity(const struct stat *a,const struct stat *b)
{
    int same=a->st_size==b->st_size&&a->st_ino==b->st_ino&&a->st_dev==b->st_dev&&
        a->st_mtime==b->st_mtime&&a->st_ctime==b->st_ctime;
#if defined(__APPLE__)
    return same&&a->st_mtimespec.tv_nsec==b->st_mtimespec.tv_nsec&&a->st_ctimespec.tv_nsec==b->st_ctimespec.tv_nsec;
#elif !defined(_WIN32)
    return same&&a->st_mtim.tv_nsec==b->st_mtim.tv_nsec&&a->st_ctim.tv_nsec==b->st_ctim.tv_nsec;
#else
    return same;
#endif
}
static int rt_load(const char *path)
{
    struct stat before,after;FILE *f;char line[MAXRNXLEN];int n=0,ended=0,version=0;
    double start=0,end=0;int bad_coverage=0;rt_candidate_t *next;
    if(!path||!*path||strlen(path)>=sizeof(rt_path)||stat(path,&before))return 0;
    if(rt_candidates&&!strcmp(rt_path,path)&&rt_identity(&before,&rt_stat))return rt_count>0;
    if(!(f=fopen(path,"r")))return 0;
    next=(rt_candidate_t*)calloc(4096,sizeof(*next));if(!next){fclose(f);return 0;}
    for(int records=0;records<16384&&fgets(line,sizeof(line),f);records++){
        if(strlen(line)<61)continue;
        if(strstr(line+60,"RINEX VERSION / TYPE")){double v;version=cnav_number(line,0,9,&v)&&v>=3;}
        /* Explicit application metadata, NOT arbitrary COMMENT/creation date.
         * The label declares its timescale; ordinary iGMAS comments do not. */
        if(strstr(line+60,"COMMENT")){
            int y,m,d;char extra;double ep[6];
            char header[61];memcpy(header,line,60);header[60]=0;
            if(!strncmp(header,"IONOSPP COVERAGE BDT",19)){
              if(sscanf(header,"IONOSPP COVERAGE BDT %d %d %d %c",&y,&m,&d,&extra)!=3){bad_coverage=1;continue;}
                ep[0]=y;ep[1]=m;ep[2]=d;ep[3]=ep[4]=ep[5]=0;
                gtime_t day=epoch2time(ep);double check[6];time2epoch(day,check);
                if(check[0]==y&&check[1]==m&&check[2]==d&&y>=2006){
                    double next_start=timediff(bdt2gpst(day),gpst2time(0,0));
                    if(start&&start!=next_start)bad_coverage=1;
                    start=next_start;end=start+86400;
                }else bad_coverage=1;
            }
        }
        if(strstr(line+60,"END OF HEADER")){ended=1;break;}
        if(!strstr(line+60,"IONOSPHERIC CORR")||strncmp(line,"BDS",3)||line[3]<'1'||line[3]>'3')continue;
        int part=line[3]-'1',hour=char2num(line[54]),prn=0,g=-1;
        double values[3];if(hour<0)continue;
        if(line[56]=='C'){double p;if(!cnav_number(line,57,2,&p)||p<1||p>63)continue;prn=(int)p;}
        int ok=1;for(int i=0;i<3;i++)ok&=cnav_number(line,5+12*i,12,values+i);if(!ok)continue;
        if(part==0){if(n>=4096)break;g=n++;next[g].hour=hour;next[g].prn=prn;}
        else for(int i=n-1;i>=0;i--)if(next[i].hour==hour&&next[i].prn==prn&&next[i].mask!=7&&
                (next[i].mask&1)&&!(next[i].mask&(1<<part))){g=i;break;}
        if(g>=0){memcpy(next[g].p+3*part,values,sizeof(values));next[g].mask|=1<<part;}
    }
    fclose(f);
    if(!version||!ended||bad_coverage||stat(path,&after)||!rt_identity(&before,&after)){free(next);return 0;}
    int complete=0;for(int i=0;i<n;i++){
        if(next[i].mask==7&&!rt_parameters_valid(next[i].p))next[i].mask=0;
        complete+=next[i].mask==7;
    }
    if(!complete){free(next);return 0;}
    free(rt_candidates);rt_candidates=next;rt_count=n;rt_stat=after;strcpy(rt_path,path);
    rt_header_start=start;rt_header_end=end;return 1;
}
int ionospp_cnav_select_realtime(nav_t *navigation,double gps,const char *file)
{
    nav_t *nav=navigation;gtime_t t;double p[9];int history;
    if(!nav)return 0;
    ionospp_bdgim_realtime_t *out=&nav->realtime_bdgim;memset(out,0,sizeof(*out));
    if(!isfinite(gps)||gps<=0||gps>1E10)return 0;
    t=timeadd(gpst2time(0,0),gps);
    if(ionospp_ion_parameters(nav,SYS_CMP,ION_RECORD_BDGIM,0,t,p)){
        memcpy(out->p,p,sizeof(p));out->valid=1;
        ionospp_ion_record_t r={0};ionospp_ion_find(nav,SYS_CMP,ION_RECORD_BDGIM,0,t,&r);
        out->flags=(r.source_detail&IONOSPP_BDGIM_COARSE_TIME)?16:0;
        snprintf(out->trace,sizeof(out->trace),"BDGIM source=DECODED_RECORD time=%s,sat=%d,flags=%d,batch_frozen=1",
            out->flags?"COARSE_BROADCAST":"TRANSMIT",r.sat,out->flags);return 1;
    }
    history=ionospp_ion_find(nav,SYS_CMP,ION_RECORD_BDGIM,0,t,NULL);
    ionospp_bdgim_meta_t meta;
    if(history==0&&ionospp_bdgim_pool_get(t,7200,p,&meta)){
        memcpy(out->p,p,sizeof(p));out->valid=1;
        out->flags=meta.coarse_time?16:0;
        snprintf(out->trace,sizeof(out->trace),"BDGIM source=LIVE_POOL family=%d,svid=%d,age_s=%.3f,coarse_time=%d,batch_frozen=1",meta.source,meta.source_svid,meta.age_seconds,meta.coarse_time);return 1;
    }
    const char *prior=history<0?"EXPIRED_OR_FUTURE":"NO_RECORD";
    if(!file||!*file){snprintf(out->trace,sizeof(out->trace),"BDGIM unavailable prior=%s,file_assistance=DISABLED",prior);return 0;}
    if(!rt_load(file)){snprintf(out->trace,sizeof(out->trace),"BDGIM unavailable prior=%s,file=INCOMPLETE_OR_INVALID",prior);return 0;}
    double start=rt_start?rt_start:rt_header_start,end=rt_end?rt_end:rt_header_end;
    if(start&&(gps<start||gps>=end)){
        snprintf(out->trace,sizeof(out->trace),"BDGIM FILE_OUT_OF_COVERAGE prior=%s,start_gps=%.0f,end_gps=%.0f",prior,start,end);return 0;
    }
    int week,best=-1;double sow=time2bdt(gpst2bdt(t),&week);int hour=(int)(fmod(sow,86400)/3600);
    for(int i=0;i<rt_count;i++){
        const rt_candidate_t *c=rt_candidates+i;if(c->mask!=7||(start&&c->hour>hour))continue;
        if(best<0)best=i;
        else{
            int a=c->hour<=hour,b=rt_candidates[best].hour<=hour;
            if(a>b||(a==b&&(a?c->hour>=rt_candidates[best].hour:c->hour<=rt_candidates[best].hour)))best=i;
        }
    }
    if(best<0){snprintf(out->trace,sizeof(out->trace),"BDGIM FILE_FUTURE_HOUR prior=%s",prior);return 0;}
    memcpy(out->p,rt_candidates[best].p,sizeof(out->p));out->valid=1;
    out->flags=1|(!start?2:0)|(rt_candidates[best].hour!=hour?4:0)|(history<0?8:0);
    snprintf(out->trace,sizeof(out->trace),"BDGIM source=FILE_INPUT family=FILE_UNSPECIFIED,time=%s,svid=%d,BDT_hour=%d,flags=%d,prior=%s,batch_frozen=1",
        start?"FILE_COVERAGE":"TIME_UNKNOWN",rt_candidates[best].prn,rt_candidates[best].hour,out->flags,prior);
    return 1;
}
