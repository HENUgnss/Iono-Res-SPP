/*------------------------------------------------------------------------------
* rinex.c : rinex functions
*-----------------------------------------------------------------------------*/
#include "ionospp_gnss.h"
#include "ionospp_rinex_preprocess.h"
#include "ionospp_qzss.h"
#include "ionospp_modern_nav.h"
#include "ionospp_ion_records.h"
#include "ionospp_observation.h"
#include "bds_b1i.h"
#include <errno.h>

/* constants/macros ----------------------------------------------------------*/
#define SQR(x)      ((x)*(x))

#define NUMSYS      6                   /* number of systems */
#define MAXRNXLEN   (16*MAXOBSTYPE+4)   /* max rinex record length */
#define MAXPOSHEAD  1024                /* max head line position */
#define MINFREQ_GLO -7                  /* min frequency number glonass */
#define MAXFREQ_GLO 13                  /* max frequency number glonass */
#define NINCOBS     262144              /* inclimental number of obs data */

static const int navsys[]={             /* satellite systems */
    SYS_GPS,SYS_GLO,SYS_GAL,SYS_QZS,SYS_SBS,SYS_CMP,0
};
static const char syscodes[]="GREJSC";  /* satellite system codes */

static const char obscodes[]="CLDS";    /* obs type codes */

static const char frqcodes[]="125678";  /* frequency codes */

static const double ura_eph[]={         /* ura values (ref [3] 20.3.3.3.1.1) */
    2.4,3.4,4.85,6.85,9.65,13.65,24.0,48.0,96.0,192.0,384.0,768.0,1536.0,
    3072.0,6144.0,0.0
};
/* type definition -----------------------------------------------------------*/
typedef struct {                        /* signal index type */
    int n;                              /* number of index */
    int frq[MAXOBSTYPE];                /* signal frequency (1:L1,2:L2,...) */
    int pos[MAXOBSTYPE];                /* signal index in obs data (-1:no) */
    unsigned char pri [MAXOBSTYPE];     /* signal priority (15-0) */
    unsigned char type[MAXOBSTYPE];     /* type (0:C,1:L,2:D,3:S) */
    unsigned char code[MAXOBSTYPE];     /* obs code (CODE_L??) */
    double shift[MAXOBSTYPE];           /* phase shift (cycle) */
    unsigned char post_primary_code;    /* fixed RTKLIB primary from header */
    unsigned char post_secondary_code;  /* fixed RTKLIB IF12 partner */
} sigind_t;

/* set string without tail space ---------------------------------------------*/
static void setstr(char *dst, const char *src, int n)
{
    char *p=dst;
    const char *q=src;
    while (*q&&q<src+n) *p++=*q++;
    *p--='\0';
    while (p>=dst&&*p==' ') *p--='\0';
}
/* adjust time considering week handover -------------------------------------*/
static gtime_t adjweek(gtime_t t, gtime_t t0)
{
    double tt=timediff(t,t0);
    if (tt<-302400.0) return timeadd(t, 604800.0);
    if (tt> 302400.0) return timeadd(t,-604800.0);
    return t;
}
/* adjust time considering week handover -------------------------------------*/
static gtime_t adjday(gtime_t t, gtime_t t0)
{
    double tt=timediff(t,t0);
    if (tt<-43200.0) return timeadd(t, 86400.0);
    if (tt> 43200.0) return timeadd(t,-86400.0);
    return t;
}
/* ura value (m) to ura index ------------------------------------------------*/
static int uraindex(double value)
{
    int i;
    for (i=0;i<15;i++) if (ura_eph[i]>=value) break;
    return i;
}
/* initialize station parameter ----------------------------------------------*/
static void init_sta(sta_t *sta)
{
    int i;
    *sta->name   ='\0';
    *sta->marker ='\0';
    *sta->antdes ='\0';
    *sta->antsno ='\0';
    *sta->rectype='\0';
    *sta->recver ='\0';
    *sta->recsno ='\0';
    sta->antsetup=sta->itrf=sta->deltype=0;
    for (i=0;i<3;i++) sta->pos[i]=0.0;
    for (i=0;i<3;i++) sta->del[i]=0.0;
    sta->hgt=0.0;
}
/*------------------------------------------------------------------------------
* input rinex functions
*-----------------------------------------------------------------------------*/

/* convert rinex obs type ver.2 -> ver.3 -------------------------------------*/
static void convcode(double ver, int sys, const char *str, char *type)
{
    strcpy(type,"   ");
    
    if      (!strcmp(str,"P1")) { /* ver.2.11 GPS L1PY,GLO L2P */
        if      (sys==SYS_GPS) sprintf(type,"%c1W",'C');
        else if (sys==SYS_GLO) sprintf(type,"%c1P",'C');
    }
    else if (!strcmp(str,"P2")) { /* ver.2.11 GPS L2PY,GLO L2P */
        if      (sys==SYS_GPS) sprintf(type,"%c2W",'C');
        else if (sys==SYS_GLO) sprintf(type,"%c2P",'C');
    }
    else if (!strcmp(str,"C1")) { /* ver.2.11 GPS L1C,GLO L1C/A */
        if      (ver>=2.12) ; /* reject C1 for 2.12 */
        else if (sys==SYS_GPS) sprintf(type,"%c1C",'C');
        else if (sys==SYS_GLO) sprintf(type,"%c1C",'C');
        else if (sys==SYS_GAL) sprintf(type,"%c1X",'C'); /* ver.2.12 */
        else if (sys==SYS_QZS) sprintf(type,"%c1C",'C');
        else if (sys==SYS_SBS) sprintf(type,"%c1C",'C');
    }
    else if (!strcmp(str,"C2")) {
        if (sys==SYS_GPS) {
            if (ver>=2.12) sprintf(type,"%c2W",'C'); /* L2P(Y) */
            else           sprintf(type,"%c2X",'C'); /* L2C */
        }
        else if (sys==SYS_GLO) sprintf(type,"%c2C",'C');
        else if (sys==SYS_QZS) sprintf(type,"%c2X",'C');
        else if (sys==SYS_CMP) sprintf(type,"%c1X",'C'); /* ver.2.12 B1 */
    }
    else if (ver>=2.12&&str[1]=='A') { /* ver.2.12 L1C/A */
        if      (sys==SYS_GPS) sprintf(type,"%c1C",str[0]);
        else if (sys==SYS_GLO) sprintf(type,"%c1C",str[0]);
        else if (sys==SYS_QZS) sprintf(type,"%c1C",str[0]);
        else if (sys==SYS_SBS) sprintf(type,"%c1C",str[0]);
    }
    else if (ver>=2.12&&str[1]=='B') { /* ver.2.12 GPS L1C */
        if      (sys==SYS_GPS) sprintf(type,"%c1X",str[0]);
        else if (sys==SYS_QZS) sprintf(type,"%c1X",str[0]);
    }
    else if (ver>=2.12&&str[1]=='C') { /* ver.2.12 GPS L2C */
        if      (sys==SYS_GPS) sprintf(type,"%c2X",str[0]);
        else if (sys==SYS_QZS) sprintf(type,"%c2X",str[0]);
    }
    else if (ver>=2.12&&str[1]=='D') { /* ver.2.12 GLO L2C/A */
        if      (sys==SYS_GLO) sprintf(type,"%c2C",str[0]);
    }
    else if (ver>=2.12&&str[1]=='1') { /* ver.2.12 GPS L1PY,GLO L1P */
        if      (sys==SYS_GPS) sprintf(type,"%c1W",str[0]);
        else if (sys==SYS_GLO) sprintf(type,"%c1P",str[0]);
        else if (sys==SYS_GAL) sprintf(type,"%c1X",str[0]); /* tentative */
        else if (sys==SYS_CMP) sprintf(type,"%c1X",str[0]); /* extension */
    }
    else if (ver<2.12&&str[1]=='1') {
        if      (sys==SYS_GPS) sprintf(type,"%c1C",str[0]);
        else if (sys==SYS_GLO) sprintf(type,"%c1C",str[0]);
        else if (sys==SYS_GAL) sprintf(type,"%c1X",str[0]); /* tentative */
        else if (sys==SYS_QZS) sprintf(type,"%c1C",str[0]);
        else if (sys==SYS_SBS) sprintf(type,"%c1C",str[0]);
    }
    else if (str[1]=='2') {
        if      (sys==SYS_GPS) sprintf(type,"%c2W",str[0]);
        else if (sys==SYS_GLO) sprintf(type,"%c2P",str[0]);
        else if (sys==SYS_QZS) sprintf(type,"%c2X",str[0]);
        else if (sys==SYS_CMP) sprintf(type,"%c1X",str[0]); /* ver.2.12 B1 */
    }
    else if (str[1]=='5') {
        if      (sys==SYS_GPS) sprintf(type,"%c5X",str[0]);
        else if (sys==SYS_GAL) sprintf(type,"%c5X",str[0]);
        else if (sys==SYS_QZS) sprintf(type,"%c5X",str[0]);
        else if (sys==SYS_SBS) sprintf(type,"%c5X",str[0]);
    }
    else if (str[1]=='6') {
        if      (sys==SYS_GAL) sprintf(type,"%c6X",str[0]);
        else if (sys==SYS_QZS) sprintf(type,"%c6X",str[0]);
        else if (sys==SYS_CMP) sprintf(type,"%c6X",str[0]); /* ver.2.12 B3 */
    }
    else if (str[1]=='7') {
        if      (sys==SYS_GAL) sprintf(type,"%c7X",str[0]);
        else if (sys==SYS_CMP) sprintf(type,"%c7X",str[0]); /* ver.2.12 B2 */
    }
    else if (str[1]=='8') {
        if      (sys==SYS_GAL) sprintf(type,"%c8X",str[0]);
    }
}
/* decode obs header ---------------------------------------------------------*/
static void decode_obsh(FILE *fp, char *buff, double ver, int *tsys,
                        char tobs[][MAXOBSTYPE][4], nav_t *nav, sta_t *sta)
{
    /* default codes for unknown code */
    const char *defcodes[]={
        "CWX   ",   /* GPS: L125___ */
        "CC    ",   /* GLO: L12____ */
        "X XXXX",   /* GAL: L1_5678 */
        "CXXX  ",   /* QZS: L1256__ */
        "C X   ",   /* SBS: L1_5___ */
        "X  XX "    /* BDS: L1__67_ */
    };
    double del[3];
    int i,j,k,n,nt,prn,fcn;
    const char *p;
    char *label=buff+60,str[4];
    
    if      (strstr(label,"MARKER NAME"         )) {
        if (sta) setstr(sta->name,buff,60);
    }
    else if (strstr(label,"MARKER NUMBER"       )) { /* opt */
        if (sta) setstr(sta->marker,buff,20);
    }
    else if (strstr(label,"MARKER TYPE"         )) ; /* ver.3 */
    else if (strstr(label,"OBSERVER / AGENCY"   )) ;
    else if (strstr(label,"REC # / TYPE / VERS" )) {
        if (sta) {
            setstr(sta->recsno, buff,   20);
            setstr(sta->rectype,buff+20,20);
            setstr(sta->recver, buff+40,20);
        }
    }
    else if (strstr(label,"ANT # / TYPE"        )) {
        if (sta) {
            setstr(sta->antsno,buff   ,20);
            setstr(sta->antdes,buff+20,20);
        }
    }
    else if (strstr(label,"APPROX POSITION XYZ" )) {
        if (sta) {
            for (i=0,j=0;i<3;i++,j+=14) sta->pos[i]=str2num(buff,j,14);
        }
    }
    else if (strstr(label,"ANTENNA: DELTA H/E/N")) {
        if (sta) {
            for (i=0,j=0;i<3;i++,j+=14) del[i]=str2num(buff,j,14);
            sta->del[2]=del[0]; /* h */
            sta->del[0]=del[1]; /* e */
            sta->del[1]=del[2]; /* n */
        }
    }
    else if (strstr(label,"ANTENNA: DELTA X/Y/Z")) ; /* opt ver.3 */
    else if (strstr(label,"ANTENNA: PHASECENTER")) ; /* opt ver.3 */
    else if (strstr(label,"ANTENNA: B.SIGHT XYZ")) ; /* opt ver.3 */
    else if (strstr(label,"ANTENNA: ZERODIR AZI")) ; /* opt ver.3 */
    else if (strstr(label,"ANTENNA: ZERODIR XYZ")) ; /* opt ver.3 */
    else if (strstr(label,"CENTER OF MASS: XYZ" )) ; /* opt ver.3 */
    else if (strstr(label,"SYS / # / OBS TYPES" )) { /* ver.3 */
        if (!(p=strchr(syscodes,buff[0]))) {
            printf("invalid system code: sys=%c\n",buff[0]);
            return;
        }
        i=(int)(p-syscodes);
        n=(int)str2num(buff,3,3);
        for (j=nt=0,k=7;j<n;j++,k+=4) {
            if (k>58) {
                if (!fgets(buff,MAXRNXLEN,fp)) break;
                k=7;
            }
            if (nt<MAXOBSTYPE-1) setstr(tobs[i][nt++],buff+k,3);
        }
        *tobs[i][nt]='\0';
        
        /* Canonical B1I is 2I/2Q. Only the unambiguous historical 1I/1Q
         * aliases are normalized; 1D/1P/1X identify modern B1C. */
        if (i==5) {
            for (j=0;j<nt;j++) if (tobs[i][j][1]=='1' &&
                    (tobs[i][j][2]=='I'||tobs[i][j][2]=='Q')) {
                trace(2,"RINEX legacy BDS alias normalized: %s -> %c2%c\n",
                      tobs[i][j],tobs[i][j][0],tobs[i][j][2]);
                tobs[i][j][1]='2';
            }
        }
        /* if unknown code in ver.3, set default code */
        for (j=0;j<nt;j++) {
            if (tobs[i][j][2]) continue;
            if (!(p=strchr(frqcodes,tobs[i][j][1]))) continue;
            tobs[i][j][2]=defcodes[i][(int)(p-frqcodes)];
        }
    }
    else if (strstr(label,"WAVELENGTH FACT L1/2")) ; /* opt ver.2 */
    else if (strstr(label,"# / TYPES OF OBSERV" )) { /* ver.2 */
        n=(int)str2num(buff,0,6);
        for (i=nt=0,j=10;i<n;i++,j+=6) {
            if (j>58) {
                if (!fgets(buff,MAXRNXLEN,fp)) break;
                j=10;
            }
            if (nt>=MAXOBSTYPE-1) continue;
            if (ver<=2.99) {
                setstr(str,buff+j,2);
                convcode(ver,SYS_GPS,str,tobs[0][nt]);
                convcode(ver,SYS_GLO,str,tobs[1][nt]);
                convcode(ver,SYS_GAL,str,tobs[2][nt]);
                convcode(ver,SYS_QZS,str,tobs[3][nt]);
                convcode(ver,SYS_SBS,str,tobs[4][nt]);
                convcode(ver,SYS_CMP,str,tobs[5][nt]);
            }
            nt++;
        }
        *tobs[0][nt]='\0';
    }
    else if (strstr(label,"SIGNAL STRENGTH UNIT")) ; /* opt ver.3 */
    else if (strstr(label,"INTERVAL"            )) ; /* opt */
    else if (strstr(label,"TIME OF FIRST OBS"   )) {
        if      (!strncmp(buff+48,"GPS",3)) *tsys=TSYS_GPS;
        else if (!strncmp(buff+48,"GLO",3)) *tsys=TSYS_UTC;
        else if (!strncmp(buff+48,"GAL",3)) *tsys=TSYS_GAL;
        else if (!strncmp(buff+48,"QZS",3)) *tsys=TSYS_QZS; /* ver.3.02 */
        else if (!strncmp(buff+48,"BDT",3)) *tsys=TSYS_CMP; /* ver.3.02 */
    }
    else if (strstr(label,"TIME OF LAST OBS"    )) ; /* opt */
    else if (strstr(label,"RCV CLOCK OFFS APPL" )) ; /* opt */
    else if (strstr(label,"SYS / DCBS APPLIED"  )) ; /* opt ver.3 */
    else if (strstr(label,"SYS / PCVS APPLIED"  )) ; /* opt ver.3 */
    else if (strstr(label,"SYS / SCALE FACTOR"  )) ; /* opt ver.3 */
    else if (strstr(label,"SYS / PHASE SHIFTS"  )) ; /* ver.3.01 */
    else if (strstr(label,"GLONASS SLOT / FRQ #")) { /* ver.3.02 */
        if (nav) {
            for (i=0,p=buff+4;i<8;i++,p+=8) {
                if (sscanf(p,"R%2d %2d",&prn,&fcn)<2) continue;
                if (1<=prn&&prn<=MAXPRNGLO) nav->glo_fcn[prn-1]=fcn+8;
            }
        }
    }
    else if (strstr(label,"GLONASS COD/PHS/BIS" )) { /* ver.3.02 */
        if (nav) {
            for (i=0,p=buff;i<4;i++,p+=13) {
                if      (strncmp(p+1,"C1C",3)) nav->glo_cpbias[0]=str2num(p,5,8);
                else if (strncmp(p+1,"C1P",3)) nav->glo_cpbias[1]=str2num(p,5,8);
                else if (strncmp(p+1,"C2C",3)) nav->glo_cpbias[2]=str2num(p,5,8);
                else if (strncmp(p+1,"C2P",3)) nav->glo_cpbias[3]=str2num(p,5,8);
            }
        }
    }
    else if (strstr(label,"LEAP SECONDS"        )) { /* opt */
        if (nav) nav->leaps=(int)str2num(buff,0,6);
    }
    else if (strstr(label,"# OF SALTELLITES"    )) { /* opt */ }
    else if (strstr(label,"PRN / # OF OBS"      )) { /* opt */ }
}
/* decode nav header ---------------------------------------------------------*/
typedef struct {
    double p[8];
    unsigned seen;
    int sat,hour,alpha_line,beta_line;
} bds_header_candidate_t;
typedef struct {
    bds_header_candidate_t *data;
    int n,cap,seen,rejected,allocation_failed;
} bds_header_set_t;

/* Unlike str2num, distinguish a numeric zero from a missing/invalid field. */
static int header_number(const char *line,int pos,int width,double *value)
{
    char field[32],*end;int i,nonblank=0,len=(int)strlen(line);
    if(width<=0||width>=(int)sizeof(field))return -1;
    for(i=0;i<width;i++) {
        char c=pos+i<len?line[pos+i]:' ';
        if(c=='\r'||c=='\n')c=' ';
        if(!isspace((unsigned char)c))nonblank=1;
        field[i]=(c=='D'||c=='d')?'E':c;
    }
    field[width]=0;if(!nonblank)return 0;
    errno=0;*value=strtod(field,&end);
    if(end==field||errno==ERANGE||!isfinite(*value))return -1;
    while(*end&&isspace((unsigned char)*end))end++;
    return *end?-1:1;
}
static void bds_header_group(const char *buff,int group,bds_header_set_t *set,int line)
{
    double values[8]={0},prn=0;int i,j,sat=0,hour=-1,field;
    set->seen=1;
    /* RINEX 3.04 A19-A20: columns 55 and 57-58. Blank legacy metadata
       stays unknown; malformed metadata must not contaminate another pair. */
    if(strlen(buff)>54&&!isspace((unsigned char)buff[54])){
        if(buff[54]<'A'||buff[54]>'X'){set->rejected++;return;}
        hour=buff[54]-'A';
    }
    field=header_number(buff,56,2,&prn);
    if(field<0||(field==1&&(prn!=floor(prn)||prn<1||!(sat=satno(SYS_CMP,(int)prn))))){set->rejected++;return;}
    for(i=0;i<4;i++)if(header_number(buff,5+i*12,12,values+group*4+i)!=1){set->rejected++;return;}
    if(!bds_b1i_parameters_valid(values)){set->rejected++;return;}
    /* Pair occurrences of alpha and beta only within the same SV/hour key.
       Completed pairs are immutable, including when later records are bad. */
    for(j=0;j<set->n;j++)if(set->data[j].sat==sat&&set->data[j].hour==hour&&
        !(set->data[j].seen&(1U<<group)))break;
    if(j==set->n){
        if(set->n==set->cap){
            int cap=set->cap?set->cap*2:16;bds_header_candidate_t *p;
            if(cap>65536||(p=(bds_header_candidate_t*)realloc(set->data,(size_t)cap*sizeof(*p)))==NULL){set->allocation_failed=1;return;}
            set->data=p;set->cap=cap;
        }
        memset(set->data+j,0,sizeof(*set->data));set->data[j].sat=sat;set->data[j].hour=hour;set->n++;
    }
    memcpy(set->data[j].p+group*4,values+group*4,4*sizeof(double));
    set->data[j].seen|=1U<<group;
    if(group)set->data[j].beta_line=line;else set->data[j].alpha_line=line;
}
static int bds_header_finish(nav_t *nav,bds_header_set_t *set,const char *file)
{
    int i,accepted=0;
    if(nav&&set->seen){
        for(i=0;i<set->n;i++){
            bds_header_candidate_t *p=set->data+i;ionospp_bds_header_t c={0};
            if(p->seen!=3||!bds_b1i_parameters_valid(p->p)){set->rejected++;continue;}
            memcpy(c.p,p->p,sizeof(c.p));c.sat=p->sat;c.hour=p->hour;
            c.alpha_line=p->alpha_line;c.beta_line=p->beta_line;
            snprintf(c.source_file,sizeof(c.source_file),"%s",file);
            if(!ionospp_bds_header_add(nav,&c)){set->allocation_failed=1;break;}
            accepted++;
            /* Flat array remains an explicitly non-authoritative compatibility
               snapshot. BDSK always selects from the complete candidate pool. */
            if(nav->ion_cmp_valid!=BDS_IONO_VALID_ALL){
                memcpy(nav->ion_cmp,c.p,sizeof(c.p));nav->ion_cmp_valid=BDS_IONO_VALID_ALL;
                nav->ion_cmp_time=(gtime_t){0};nav->ion_cmp_source_sat=c.sat;
                nav->ion_cmp_source=BDS_IONO_SOURCE_RINEX;
                snprintf(nav->ion_cmp_file,sizeof(nav->ion_cmp_file),"%s",file);
            }
        }
        nav->ion_cmp_header_rejected+=set->rejected;
        if(accepted)nav->ion_cmp_header_status=1;
        else if(nav->ion_cmp_valid!=BDS_IONO_VALID_ALL)nav->ion_cmp_header_status=2;
    }
    free(set->data);set->data=NULL;
    return !set->allocation_failed;
}
static void decode_navh(char *buff, nav_t *nav,bds_header_set_t *bds,int line,const char *source_file)
{
    int i,j;
    char *label=buff+60;
    
    if      (strstr(label,"ION ALPHA"           )) { /* opt ver.2 */
        if (nav) {
            for (i=0,j=2;i<4;i++,j+=12) nav->ion_gps[i]=str2num(buff,j,12);
            nav->ion_gps_valid|=1;
        }
    }
    else if (strstr(label,"ION BETA"            )) { /* opt ver.2 */
        if (nav) {
            for (i=0,j=2;i<4;i++,j+=12) nav->ion_gps[i+4]=str2num(buff,j,12);
            nav->ion_gps_valid|=2;
        }
    }
    else if (strstr(label,"DELTA-UTC: A0,A1,T,W")) { /* opt ver.2 */
        if (nav) {
            for (i=0,j=3;i<2;i++,j+=19) nav->utc_gps[i]=str2num(buff,j,19);
            for (;i<4;i++,j+=9) nav->utc_gps[i]=str2num(buff,j,9);
        }
    }
    else if (strstr(label,"IONOSPHERIC CORR"    )) { /* opt ver.3 */
        if (nav) {
            if (!strncmp(buff,"GPSA",4)) {
                for (i=0,j=5;i<4;i++,j+=12) nav->ion_gps[i]=str2num(buff,j,12);
                nav->ion_gps_valid|=1;
            }
            else if (!strncmp(buff,"GPSB",4)) {
                for (i=0,j=5;i<4;i++,j+=12) nav->ion_gps[i+4]=str2num(buff,j,12);
                nav->ion_gps_valid|=2;
            }
            else if (!strncmp(buff,"GAL",3)) {
                ionospp_gal_header_t c={0};double prn=0;int bad=0,field;
                c.hour=-1;c.line=line;c.present=7;
                for(i=0;i<3;i++)if(header_number(buff,5+12*i,12,c.p+i)!=1)bad=1;
                /* Table A5 specifies a blank fourth slot, not missing ai2.
                   Retain an explicit flags value from compatible producers. */
                field=header_number(buff,41,12,c.p+3);
                if(field<0)bad=1;else if(field==1)c.present|=8;
                if(strlen(buff)>54&&!isspace((unsigned char)buff[54])){
                    if(buff[54]<'A'||buff[54]>'X')bad=1;else c.hour=buff[54]-'A';
                }
                field=header_number(buff,56,2,&prn);
                if(field<0||(field==1&&(prn!=floor(prn)||prn<1||!(c.sat=satno(SYS_GAL,(int)prn)))))bad=1;
                if(bad||!ionospp_gal_parameters_valid(c.p)){nav->gal_ion_header_rejected++;}
                else {
                    snprintf(c.source_file,sizeof(c.source_file),"%s",source_file);
                    if(!ionospp_gal_header_add(nav,&c))bds->allocation_failed=1;
                }
            }
            else if (!strncmp(buff,"QZSA",4)) { /* v.3.02 */
                for (i=0,j=5;i<4;i++,j+=12) nav->ion_qzs[i]=str2num(buff,j,12);
                nav->ion_qzs_valid|=1;
            }
            else if (!strncmp(buff,"QZSB",4)) { /* v.3.02 */
                for (i=0,j=5;i<4;i++,j+=12) nav->ion_qzs[i+4]=str2num(buff,j,12);
                nav->ion_qzs_valid|=2;
            }
            else if (!strncmp(buff,"BDSA",4)) { /* v.3.02 */
                bds_header_group(buff,0,bds,line);
            }
            else if (!strncmp(buff,"BDSB",4)) { /* v.3.02 */
                bds_header_group(buff,1,bds,line);
            }
        }
    }
    else if (strstr(label,"TIME SYSTEM CORR"    )) { /* opt ver.3 */
        if (nav) {
            if (!strncmp(buff,"GPUT",4)) {
                nav->utc_gps[0]=str2num(buff, 5,17);
                nav->utc_gps[1]=str2num(buff,22,16);
                nav->utc_gps[2]=str2num(buff,38, 7);
                nav->utc_gps[3]=str2num(buff,45, 5);
            }
            else if (!strncmp(buff,"GLUT",4)) {
                nav->utc_glo[0]=str2num(buff, 5,17);
                nav->utc_glo[1]=str2num(buff,22,16);
            }
            else if (!strncmp(buff,"GAUT",4)) { /* v.3.02 */
                nav->utc_gal[0]=str2num(buff, 5,17);
                nav->utc_gal[1]=str2num(buff,22,16);
                nav->utc_gal[2]=str2num(buff,38, 7);
                nav->utc_gal[3]=str2num(buff,45, 5);
            }
            else if (!strncmp(buff,"QZUT",4)) { /* v.3.02 */
                nav->utc_qzs[0]=str2num(buff, 5,17);
                nav->utc_qzs[1]=str2num(buff,22,16);
                nav->utc_qzs[2]=str2num(buff,38, 7);
                nav->utc_qzs[3]=str2num(buff,45, 5);
            }
            else if (!strncmp(buff,"BDUT",4)) { /* v.3.02 */
                nav->utc_cmp[0]=str2num(buff, 5,17);
                nav->utc_cmp[1]=str2num(buff,22,16);
                nav->utc_cmp[2]=str2num(buff,38, 7);
                nav->utc_cmp[3]=str2num(buff,45, 5);
            }
            else if (!strncmp(buff,"SBUT",4)) { /* v.3.02 */
                nav->utc_cmp[0]=str2num(buff, 5,17);
                nav->utc_cmp[1]=str2num(buff,22,16);
                nav->utc_cmp[2]=str2num(buff,38, 7);
                nav->utc_cmp[3]=str2num(buff,45, 5);
            }
        }
    }
    else if (strstr(label,"LEAP SECONDS"        )) { /* opt */
        if (nav) nav->leaps=(int)str2num(buff,0,6);
    }
}
/* decode gnav header --------------------------------------------------------*/
static void decode_gnavh(char *buff, nav_t *nav)
{
    char *label=buff+60;
    
    if      (strstr(label,"CORR TO SYTEM TIME"  )) ; /* opt */
    else if (strstr(label,"LEAP SECONDS"        )) { /* opt */
        if (nav) nav->leaps=(int)str2num(buff,0,6);
    }
}
/* read rinex header ---------------------------------------------------------*/
static int readrnxh(FILE *fp, double *ver, char *type, int *sys, int *tsys,
                    char tobs[][MAXOBSTYPE][4], nav_t *nav, sta_t *sta,const char *source_file)
{
    double bias;
    char buff[MAXRNXLEN],*label=buff+60;
    int i=0,block=0,sat,line=0;
    bds_header_set_t bds={0};
    
    *ver=2.10; *type=' '; *sys=SYS_GPS; *tsys=TSYS_GPS;
    
    while (fgets(buff,MAXRNXLEN,fp)) {
        line++;
        if (strlen(buff)<=60) continue;
        else if (strstr(label,"RINEX VERSION / TYPE")) {
            *ver=str2num(buff,0,9);
            *type=*(buff+20);
            
            /* satellite system */
            switch (*(buff+40)) {
                case ' ':
                case 'G': *sys=SYS_GPS;  *tsys=TSYS_GPS; break;
                case 'R': *sys=SYS_GLO;  *tsys=TSYS_UTC; break;
                case 'E': *sys=SYS_GAL;  *tsys=TSYS_GAL; break; /* v.2.12 */
                case 'J': *sys=SYS_QZS;  *tsys=TSYS_QZS; break; /* v.3.02 */
                case 'C': *sys=SYS_CMP;  *tsys=TSYS_CMP; break; /* v.2.12 */
                case 'M': *sys=SYS_NONE; *tsys=TSYS_GPS; break; /* mixed */
                default :
                    printf("not supported satellite system: %c\n",*(buff+40));
                    break;
            }
            continue;
        }
        else if (strstr(label,"PGM / RUN BY / DATE")) continue;
        else if (strstr(label,"COMMENT")) { /* opt */
            /* read cnes wl satellite fractional bias */
            if (strstr(buff,"WIDELANE SATELLITE FRACTIONAL BIASES")||
                strstr(buff,"WIDELANE SATELLITE FRACTIONNAL BIASES")) {
                block=1;
            }
            else if (block) {
                /* cnes/cls grg clock */
                if (!strncmp(buff,"WL",2)&&(sat=satid2no(buff+3))&&
                    sscanf(buff+40,"%lf",&bias)==1) {
                    nav->wlbias[sat-1]=bias;
                }
                /* cnes ppp-wizard clock */
                else if ((sat=satid2no(buff+1))&&sscanf(buff+6,"%lf",&bias)==1) {
                    nav->wlbias[sat-1]=bias;
                }
            }
            continue; 
        }
        /* file type */
        switch (*type) {
            case 'O': decode_obsh(fp,buff,*ver,tsys,tobs,nav,sta); break;
            case 'N': decode_navh (buff,nav,&bds,line,source_file); break;
            case 'G': decode_gnavh(buff,nav); break;
            case 'J': decode_navh (buff,nav,&bds,line,source_file); break; /* extension */
            case 'L': decode_navh (buff,nav,&bds,line,source_file); break; /* extension */
        }
        if (strstr(label,"END OF HEADER")) {
            return bds_header_finish(nav,&bds,source_file);
        }
        
        if (++i>=MAXPOSHEAD&&*type==' ') break; /* no rinex file */
    }
    free(bds.data);return 0;
}
/* decode obs epoch ----------------------------------------------------------*/
static int decode_obsepoch(FILE *fp, char *buff, double ver, gtime_t *time,
                           int *flag, int *sats)
{
    int i,j,n;
    char satid[8]="";
    
    if (ver<=2.99) { /* ver.2 */
        if ((n=(int)str2num(buff,29,3))<=0) return 0;
        
        /* epoch flag: 3:new site,4:header info,5:external event */
        *flag=(int)str2num(buff,28,1);
        
        if (3<=*flag&&*flag<=5) return n;

        if (str2time(buff,0,26,time)) {
            printf("rinex obs invalid epoch: epoch=%26.26s\n",buff);
            return 0;
        }
        for (i=0,j=32;i<n;i++,j+=3) {
            if (j>=68) {
                if (!fgets(buff,MAXRNXLEN,fp)) break;
                j=32;
            }
            if (i<MAXOBS) {
                strncpy(satid,buff+j,3);
                sats[i]=satid2no(satid);
            }
        }
    }
    else { /* ver.3 */
        if ((n=(int)str2num(buff,32,3))<=0) return 0;
        
        *flag=(int)str2num(buff,31,1);
        
        if (3<=*flag&&*flag<=5) return n;
        
        if (buff[0]!='>'||str2time(buff,1,28,time)) {
            printf("rinex obs invalid epoch: epoch=%29.29s\n",buff);
            return 0;
        }
    }

    return n;
}
/* decode obs data -----------------------------------------------------------*/
static int decode_obsdata(FILE *fp, char *buff, double ver, int mask,
                          sigind_t *index, obsd_t *obs)
{
    sigind_t *ind;
    double val[MAXOBSTYPE]={0};
    unsigned char lli[MAXOBSTYPE]={0};
    char satid[8]="";
    int i,j,n,m,stat=1,p[MAXOBSTYPE],k[16],l[16];
    unsigned char selected_code[NFREQ]={0},best_pri[NFREQ]={0};
    
    if (ver>2.99) { /* ver.3 */
        strncpy(satid,buff,3);
		//strncpy(obs->csat,buff,3);
        obs->sat=(unsigned char)satid2no(satid);
    }
    if (!obs->sat) {
        //printf("decode_obsdata: unsupported sat sat=%s\n",satid);
        stat=0;
    }
    else if (!(satsys(obs->sat,NULL)&mask)) {
        stat=0;
    }
    /* read obs data fields */
    switch (satsys(obs->sat,NULL)) {
        case SYS_GLO: ind=index+1; break;
        case SYS_GAL: ind=index+2; break;
        case SYS_QZS: ind=index+3; break;
        case SYS_SBS: ind=index+4; break;
        case SYS_CMP: ind=index+5; break;
        default:      ind=index  ; break;
    }
    for (i=0,j=ver<=2.99?0:3;i<ind->n;i++,j+=16) {
        
        if (ver<=2.99&&j>=80) { /* ver.2 */
            if (!fgets(buff,MAXRNXLEN,fp)) break;
            j=0;
        }
        if (stat) {
            val[i]=str2num(buff,j,14)+ind->shift[i];
            lli[i]=(unsigned char)str2num(buff,j+14,1)&3;
        }
    }
    if (!stat) return 0;
    
    for (i=0;i<NFREQ+NEXOBS;i++) {
        obs->P[i]=obs->L[i]=0.0; obs->D[i]=0.0f;
        obs->SNR[i]=obs->LLI[i]=obs->code[i]=0;
    }
    /* assign position in obs data */
    for (i=n=m=0;i<ind->n;i++) {
        
        p[i]=ver<=2.11?ind->frq[i]-1:ind->pos[i];
        
        if (ind->type[i]==0&&p[i]==0) k[n++]=i; /* C1? index */
        if (ind->type[i]==0&&p[i]==1) l[m++]=i; /* C2? index */
    }
    if (ver>2.11) {
        int positions[MAXCODE+1],active[MAXCODE+1]={0},extra=NFREQ,c;
        for(c=0;c<=MAXCODE;c++)positions[c]=-1;
        for(i=0;i<ind->n;i++) {
            int f=ind->frq[i]-1;
            if(!ind->code[i]||!ind->pri[i]||f<0||f>=MAXFREQ)continue;
            if(val[i]!=0.0)active[ind->code[i]]=1;
            if(f<NFREQ&&ind->type[i]==0&&val[i]!=0.0&&(!selected_code[f]||ind->pri[i]>best_pri[f])) {
                selected_code[f]=ind->code[i];best_pri[f]=ind->pri[i];
            }
        }
        for(i=0;i<NFREQ;i++)if(selected_code[i])positions[selected_code[i]]=i;
        for(c=1;c<=MAXCODE;c++)if(active[c]&&positions[c]<0) {
            if(extra<NFREQ+NEXOBS)positions[c]=extra++;
            else trace(2,"RINEX observation code storage full: sat=%d code=%s\n",obs->sat,code2obs(c,NULL));
        }
        for(i=0;i<ind->n;i++)p[i]=ind->pri[i]?positions[ind->code[i]]:-1;
    }
    if (ver<=2.11) {
        /* if multiple codes (C1/P1,C2/P2), select higher priority */
        if (n>=2) {
            if (val[k[0]]==0.0&&val[k[1]]==0.0) {
                p[k[0]]=-1; p[k[1]]=-1;
            }
            else if (val[k[0]]!=0.0&&val[k[1]]==0.0) {
                p[k[0]]=0; p[k[1]]=-1;
            }
            else if (val[k[0]]==0.0&&val[k[1]]!=0.0) {
                p[k[0]]=-1; p[k[1]]=0;
            }
            else if (ind->pri[k[1]]>ind->pri[k[0]]) {
                p[k[1]]=0; p[k[0]]=NEXOBS<1?-1:NFREQ;
            }
            else {
                p[k[0]]=0; p[k[1]]=NEXOBS<1?-1:NFREQ;
            }
        }
        if (m>=2) {
            if (val[l[0]]==0.0&&val[l[1]]==0.0) {
                p[l[0]]=-1; p[l[1]]=-1;
            }
            else if (val[l[0]]!=0.0&&val[l[1]]==0.0) {
                p[l[0]]=1; p[l[1]]=-1;
            }
            else if (val[l[0]]==0.0&&val[l[1]]!=0.0) {
                p[l[0]]=-1; p[l[1]]=1; 
            }
            else if (ind->pri[l[1]]>ind->pri[l[0]]) {
                p[l[1]]=1; p[l[0]]=NEXOBS<2?-1:NFREQ+1;
            }
            else {
                p[l[0]]=1; p[l[1]]=NEXOBS<2?-1:NFREQ+1;
            }
        }
    }
    /* save obs data */
    for (i=0;i<ind->n;i++) {
        if (p[i]<0||val[i]==0.0) continue;
        switch (ind->type[i]) {
            case 0: obs->P[p[i]]=val[i]; obs->code[p[i]]=ind->code[i]; break;
            case 1: obs->L[p[i]]=val[i]; obs->LLI [p[i]]=lli[i];      break;
            case 2: obs->D[p[i]]=(float)val[i];                        break;
            case 3: obs->SNR[p[i]]=(unsigned char)(val[i]*4.0+0.5);    break;
        }
    }
    obs->post_spp_primary_known=1;
    obs->post_spp_primary_code=ver<=2.11?
        ionospp_canonical_code(satsys(obs->sat,NULL),obs->code[satsys(obs->sat,NULL)==SYS_CMP?1:0]):
        ind->post_primary_code;
    obs->post_spp_secondary_code=ver<=2.11?
        ionospp_canonical_code(satsys(obs->sat,NULL),obs->code[satsys(obs->sat,NULL)==SYS_GAL?2:satsys(obs->sat,NULL)==SYS_CMP?4:1]):
        ind->post_secondary_code;
    return 1;
}
/* save slips ----------------------------------------------------------------*/
static void saveslips(unsigned char slips[][NFREQ], obsd_t *data)
{
    int i;
    for (i=0;i<NFREQ;i++) {
        if (data->LLI[i]&1) slips[data->sat-1][i]|=1;
    }
}
/* restore slips -------------------------------------------------------------*/
static void restslips(unsigned char slips[][NFREQ], obsd_t *data)
{
    int i;
    for (i=0;i<NFREQ;i++) {
        if (slips[data->sat-1][i]&1) data->LLI[i]|=1;
        slips[data->sat-1][i]=0;
    }
}
/* add obs data --------------------------------------------------------------*/
static int addobsdata(obs_t *obs, const obsd_t *data)
{
    obsd_t *obs_data;
	double dt;

    if (!(satsys(data->sat,NULL)&PPP_Glo.prcOpt_Ex.navSys)) {
        return 1;
    }
    if (PPP_Glo.prcOpt_Ex.tPrcUnit>0.0) {
        dt=fmod(data->time.time+data->time.sec,PPP_Glo.prcOpt_Ex.tPrcUnit);
        if (fabs(dt)>0.005)
            return 1;
    }
    
    if (obs->nmax<=obs->n) {
        if (obs->nmax<=0) obs->nmax=NINCOBS; else obs->nmax*=2;
        if (!(obs_data=(obsd_t *)realloc(obs->data,sizeof(obsd_t)*obs->nmax))) {
            //sprintf(PPP_Glo.chMsg,"*** ERROR: addobsdata: memalloc error n=%dx%d\n",sizeof(obsd_t),obs->nmax);
            //outDebug(1,1,0);
            free(obs->data); obs->data=NULL; obs->n=obs->nmax=0;
            return -1;
        }
        obs->data=obs_data;
    }
    obs->data[obs->n++]=*data;
    return 1;
}
/* set system mask -----------------------------------------------------------*/
static int set_sysmask(const char *opt)
{
    const char *p;
    int mask=SYS_NONE;
    
    if (!(p=strstr(opt,"-SYS="))) return SYS_ALL;
    
    for (p+=5;*p&&*p!=' ';p++) {
        switch (*p) {
            case 'G': mask|=SYS_GPS; break;
            case 'R': mask|=SYS_GLO; break;
            case 'E': mask|=SYS_GAL; break;
            case 'J': mask|=SYS_QZS; break;
            case 'C': mask|=SYS_CMP; break;
            case 'S': mask|=SYS_SBS; break;
        }
    }
    return mask;
}
/* set signal index ----------------------------------------------------------*/
static void set_index(double ver, int sys, const char *opt,
                      char tobs[MAXOBSTYPE][4], sigind_t *ind)
{
    const char *p;
    char str[8];
    const char *optstr="";
    double shift;
    int i,j,k,n;

    ind->post_primary_code=0;
    ind->post_secondary_code=0;
    
    for (i=n=0;*tobs[i];i++,n++) {
        if(sys==SYS_CMP&&tobs[i][1]=='1'&&
           (tobs[i][2]=='I'||tobs[i][2]=='Q'))tobs[i][1]='2';
        ind->code[i]=obs2code(tobs[i]+1,ind->frq+i);
        ind->type[i]=(p=strchr(obscodes,tobs[i][0]))?(int)(p-obscodes):0;
        ind->pri[i]=getcodepri(sys,ind->code[i],opt);
        ind->pos[i]=-1;

        /* Freeze the reference primary from all header observation types,
           independent of per-epoch missing fields or modern storage slots. */
        if(ionospp_post_single_priority(sys,ind->code[i],opt)>
           ionospp_post_single_priority(sys,ind->post_primary_code,opt))
            ind->post_primary_code=ionospp_canonical_code(sys,ind->code[i]);
        if(ionospp_post_code_priority(sys,ind->code[i],1,opt)>
           ionospp_post_code_priority(sys,ind->post_secondary_code,1,opt))
            ind->post_secondary_code=ionospp_canonical_code(sys,ind->code[i]);
        
        /* BDS uses the canonical RINEX slots 1/2/5/6/7 -> 0/1/2/3/4. */
    }
    /* parse phase shift options */
    switch (sys) {
        case SYS_GPS: optstr="-GL%2s=%lf"; break;
        case SYS_GLO: optstr="-RL%2s=%lf"; break;
        case SYS_GAL: optstr="-EL%2s=%lf"; break;
        case SYS_QZS: optstr="-JL%2s=%lf"; break;
        case SYS_SBS: optstr="-SL%2s=%lf"; break;
        case SYS_CMP: optstr="-CL%2s=%lf"; break;
    }
    for (p=opt;p&&(p=strchr(p,'-'));p++) {
        if (sscanf(p,optstr,str,&shift)<2) continue;
        for (i=0;i<n;i++) {
            if (strcmp(code2obs(ind->code[i],NULL),str)) continue;
            ind->shift[i]=shift;
            trace(2,"phase shift: sys=%2d tobs=%s shift=%.3f\n",sys,
                  tobs[i],shift);
        }
    }
    /* assign index for highest priority code */
    for (i=0;i<NFREQ;i++) {
        for (j=0,k=-1;j<n;j++) {
            if (ind->frq[j]==i+1&&ind->pri[j]&&(k<0||ind->pri[j]>ind->pri[k])) {
                k=j;
            }
        }
        if (k<0) continue;
        
        for (j=0;j<n;j++) {
            if (ind->code[j]==ind->code[k]) ind->pos[j]=i;
        }
    }
    /* assign index of extended obs data */
    for (i=0;i<NEXOBS;i++) {
        for (j=0;j<n;j++) {
            if (ind->code[j]&&ind->pri[j]&&ind->pos[j]<0) break;
        }
        if (j>=n) break;
        
        for (k=0;k<n;k++) {
            if (ind->code[k]==ind->code[j]) ind->pos[k]=NFREQ+i;
        }
    }
    for (i=0;i<n;i++) {
        if (!ind->code[i]||!ind->pri[i]||ind->pos[i]>=0) continue;
        trace(4,"reject obs type: sys=%2d, obs=%s\n",sys,tobs[i]);
    }
    ind->n=n;
}
/* read rinex obs data body --------------------------------------------------*/
static int readrnxobsb(FILE *fp, const char *opt, double ver,
                       char tobs[][MAXOBSTYPE][4], int *flag, obsd_t *data)
{
    gtime_t time={0};
    sigind_t index[6]={{0}};
    char buff[MAXRNXLEN];
    int i=0,n=0,nsat=0,sats[MAXOBS]={0},mask;
    
    /* set system mask */
    mask=set_sysmask(opt);
    
    /* set signal index */
    set_index(ver,SYS_GPS,opt,tobs[0],index  );
    set_index(ver,SYS_GLO,opt,tobs[1],index+1);
    set_index(ver,SYS_GAL,opt,tobs[2],index+2);
    set_index(ver,SYS_QZS,opt,tobs[3],index+3);
    set_index(ver,SYS_SBS,opt,tobs[4],index+4);
    set_index(ver,SYS_CMP,opt,tobs[5],index+5);
    
    /* read record */
    while (fgets(buff,MAXRNXLEN,fp)) {
        
        /* decode obs epoch */
        if (i==0) {
            if ((nsat=decode_obsepoch(fp,buff,ver,&time,flag,sats))<=0) {
                continue;
            }
        }
        else if (*flag<=2||*flag==6) {
            
            data[n].time=time;
            data[n].sat=(unsigned char)sats[i-1];
            
            /* decode obs data */
            if (decode_obsdata(fp,buff,ver,mask,index,data+n)&&n<MAXOBS) n++;
        }
        if (++i>nsat) return n;
    }
    return -1;
}
/* read rinex obs ------------------------------------------------------------*/
static int readrnxobs(FILE *fp, gtime_t ts, gtime_t te, double tint,
                      const char *opt, int rcv, double ver, int tsys,
                      char tobs[][MAXOBSTYPE][4], obs_t *obs)
{
    obsd_t *data;
    unsigned char (*slips)[NFREQ] = NULL;
    int i,n,flag=0,stat=0;
    
    rcv=1;
    
    if (!obs||rcv>MAXRCV) return 0;
    
    /* allocate slips array on heap to avoid stack overflow */
    slips = (unsigned char (*)[NFREQ])calloc(MAXSAT, sizeof(unsigned char[NFREQ]));
    if (!slips) return 0;
    
    if (!(data=(obsd_t *)malloc(sizeof(obsd_t)*MAXOBS))) {
        free(slips);
        return 0;
    }
    memset(data, 0, sizeof(obsd_t) * MAXOBS);
    
    /* read rinex obs data body */
    while ((n=readrnxobsb(fp,opt,ver,tobs,&flag,data))>=0&&stat>=0) {
        for (i=0;i<n;i++) {
            /* utc -> gpst */
            if (tsys==TSYS_UTC) data[i].time=utc2gpst(data[i].time);
            
            /* save cycle-slip */
            saveslips(slips,data+i);
        }
        /* screen data by time */
        if (n>0&&!screent(data[0].time,ts,te,tint)) continue;
        
        for (i=0;i<n;i++) {
            /* restore cycle-slip */
            restslips(slips,data+i);
            
            data[i].rcv=(unsigned char)rcv;
            
            /* save obs data */
            if ((stat=addobsdata(obs,data+i))<0) break;
        }
    }
    
    free(data);
    if (slips) free(slips);
    
    return stat;
}
/* decode ephemeris ----------------------------------------------------------*/
static int decode_eph(double ver, int sat, gtime_t toc, const double *data,
                      eph_t *eph)
{
    eph_t eph0={0};
    int sys;
    
    sys=satsys(sat,NULL);
    
    if (!(sys&(SYS_GPS|SYS_GAL|SYS_QZS|SYS_CMP))) {
        //printf("ephemeris error: invalid satellite sat=%2d\n",sat);
        return 0;
    }
    *eph=eph0;
    
    eph->sat=sat;
    eph->toc=toc;
    
    eph->f0=data[0];
    eph->f1=data[1];
    eph->f2=data[2];
    
    eph->A=SQR(data[10]); eph->e=data[ 8]; eph->i0  =data[15]; eph->OMG0=data[13];
    eph->omg =data[17]; eph->M0 =data[ 6]; eph->deln=data[ 5]; eph->OMGd=data[18];
    eph->idot=data[19]; eph->crc=data[16]; eph->crs =data[ 4]; eph->cuc =data[ 7];
    eph->cus =data[ 9]; eph->cic=data[12]; eph->cis =data[14];
    
    if (sys==SYS_GPS||sys==SYS_QZS) {
        eph->iode=(int)data[ 3];      /* IODE */
        eph->iodc=(int)data[26];      /* IODC */
        eph->toes=     data[11];      /* toe (s) in gps week */
        eph->week=(int)data[21];      /* gps week */
        eph->toe=adjweek(gpst2time(eph->week,data[11]),toc);
        eph->ttr=adjweek(gpst2time(eph->week,data[27]),toc);
        
        eph->code=(int)data[20];      /* GPS: codes on L2 ch */
        eph->svh =(int)data[24];      /* sv health */
        eph->sva=uraindex(data[23]);  /* ura (m->index) */
        if(!isfinite(data[23])||data[23]<0)eph->accuracy_flags|=8U;
        eph->flag=(int)data[22];      /* GPS: L2 P data flag */
        
        eph->tgd[0]=   data[25];      /* TGD */
        eph->fit   =   data[28];      /* fit interval */
    }
    else if (sys==SYS_GAL) { /* GAL ver.3 */
        eph->iode=(int)data[ 3];      /* IODnav */
        eph->toes=     data[11];      /* toe (s) in galileo week */
        eph->week=(int)data[21];      /* gal week = gps week */
        eph->toe=adjweek(gpst2time(eph->week,data[11]),toc);
        eph->ttr=adjweek(gpst2time(eph->week,data[27]),toc);
        
        eph->code=(int)data[20];      /* data sources */
                                      /* bit 0 set: I/NAV E1-B */
                                      /* bit 1 set: F/NAV E5a-I */
                                      /* bit 2 set: I/NAV E5b-I */
                                      /* bit 8 set: af0-af2 toc are for E5a.E1 */
                                      /* bit 9 set: af0-af2 toc are for E5b.E1 */
        eph->svh =(int)data[24];      /* sv health */
                                      /* bit     0: E1B DVS */
                                      /* bit   1-2: E1B HS */
                                      /* bit     3: E5a DVS */
                                      /* bit   4-5: E5a HS */
                                      /* bit     6: E5b DVS */
                                      /* bit   7-8: E5b HS */
        eph->signal_bad_known=(eph->code==2||(eph->code&0x100))?2:5;
        eph->sisa_m=data[23];eph->sisa_valid=1;
        eph->sva =255; /* RINEX carries SISA metres; never reinterpret as GPS URA. */
        
        eph->tgd[0]=   data[25];      /* BGD E5a/E1 */
        eph->tgd[1]=   data[26];      /* BGD E5b/E1 */
    }
    else if (sys==SYS_CMP) { /* BeiDou v.3.02 */
        eph->toc=bdt2gpst(eph->toc);  /* bdt -> gpst */
        eph->iode=(int)data[ 3];      /* AODE */
        eph->iodc=(int)data[28];      /* AODC */
        eph->toes=     data[11];      /* toe (s) in bdt week */
        eph->week=(int)data[21];      /* bdt week */
        eph->toe=bdt2gpst(bdt2time(eph->week,data[11])); /* bdt -> gpst */
        eph->ttr=bdt2gpst(bdt2time(eph->week,data[27])); /* bdt -> gpst */
        eph->toe=adjweek(eph->toe,toc);
        eph->ttr=adjweek(eph->ttr,toc);
        
        eph->svh =(int)data[24];      /* satH1 */
        eph->sva=uraindex(data[23]);  /* ura (m->index) */
        if(!isfinite(data[23])||data[23]<0)eph->accuracy_flags|=8U;
        
        eph->tgd[0]=   data[25];      /* TGD1 B1/B3 */
        eph->tgd[1]=   data[26];      /* TGD2 B2/B3 */
    }
    if (eph->iode<0||1023<eph->iode) {
        printf("rinex nav invalid: sat=%2d iode=%d\n",sat,eph->iode);
    }
    if (eph->iodc<0||1023<eph->iodc) {
        printf("rinex nav invalid: sat=%2d iodc=%d\n",sat,eph->iodc);
    }
    if (sys==SYS_QZS) ionospp_qzss_decode_health(eph);
    return 1;
}
/* decode glonass ephemeris --------------------------------------------------*/
static int decode_geph(double ver, int sat, gtime_t toc, double *data,
                       geph_t *geph)
{
    geph_t geph0={0};
    gtime_t tof;
    double tow,tod;
    int week,dow;
    
    if (satsys(sat,NULL)!=SYS_GLO) {
        printf("glonass ephemeris error: invalid satellite sat=%2d\n",sat);
        return 0;
    }
    *geph=geph0;
    
    geph->sat=sat;
    
    /* toc rounded by 15 min in utc */
    tow=time2gpst(toc,&week);
    toc=gpst2time(week,floor((tow+450.0)/900.0)*900);
    dow=(int)floor(tow/86400.0);
    
    /* time of frame in utc */
    tod=ver<=2.99?data[2]:fmod(data[2],86400.0); /* tod (v.2), tow (v.3) in utc */
    tof=gpst2time(week,tod+dow*86400.0);
    tof=adjday(tof,toc);
    
    geph->toe=utc2gpst(toc);   /* toc (gpst) */
    geph->tof=utc2gpst(tof);   /* tof (gpst) */
    
    /* iode = tb (7bit), tb =index of UTC+3H within current day */
    geph->iode=(int)(fmod(tow+10800.0,86400.0)/900.0+0.5);
    
    geph->taun=-data[0];       /* -taun */
    geph->gamn= data[1];       /* +gamman */
    
    geph->pos[0]=data[3]*1E3; geph->pos[1]=data[7]*1E3; geph->pos[2]=data[11]*1E3;
    geph->vel[0]=data[4]*1E3; geph->vel[1]=data[8]*1E3; geph->vel[2]=data[12]*1E3;
    geph->acc[0]=data[5]*1E3; geph->acc[1]=data[9]*1E3; geph->acc[2]=data[13]*1E3;
    
    geph->svh=(int)data[ 6];
    geph->frq=(int)data[10];
    geph->age=(int)data[14];
    if(ver>=3.05) {
        geph->status_flags=isfinite(data[15])?(int)data[15]:0;
        if(isfinite(data[16])&&fabs(data[16])<1E-5){geph->dtaun=data[16];geph->dtaun_valid=1;}
        geph->sva=isfinite(data[17])?(int)data[17]:15;
        geph->sva_valid=isfinite(data[17]);
        geph->health_flags=isfinite(data[18])?(int)data[18]:0;geph->health_flags_valid=isfinite(data[18]);
        if((geph->health_flags&4)||((geph->health_flags&2)&&!(geph->health_flags&1)))geph->svh|=1;
    }
    
    /* some receiver output >128 for minus frequency number */
    if (geph->frq>128) geph->frq-=256;
    
    if (geph->frq<MINFREQ_GLO||MAXFREQ_GLO<geph->frq) {
        printf("rinex gnav invalid freq: sat=%2d fn=%d\n",sat,geph->frq);
    }
    return 1;
}
/* read rinex navigation data body -------------------------------------------*/
static int readrnxnavb(FILE *fp, const char *opt, double ver, int sys,
                       int *type, eph_t *eph, geph_t *geph)
{
    gtime_t toc;
    double data[64];
    int i=0,j,prn,sat=0,sp=3,mask,gal_sisa_present=0,accuracy_present=0;
    unsigned int gal_bias_valid=0;
    char buff[MAXRNXLEN],id[8]="",*p;
    
    /* set system mask */
    mask=set_sysmask(opt);
    
    while (fgets(buff,MAXRNXLEN,fp)) {
        if (i==0) {
            /* decode satellite field */
            if (ver>=3.0||sys==SYS_GAL||sys==SYS_QZS) { /* ver.3 or GAL/QZS */
                strncpy(id,buff,3);
                sat=satid2no(id);
                sp=4;
                if (ver>=3.0) sys=satsys(sat,NULL);
            }
            else {
                prn=(int)str2num(buff,0,2);
                
                if (sys==SYS_SBS) {
                    sat=satno(SYS_SBS,prn+100);
                }
                else if (sys==SYS_GLO) {
                    sat=satno(SYS_GLO,prn);
                }
                else if (93<=prn&&prn<=97) { /* extension */
                    sat=satno(SYS_QZS,prn+100);
                }
                else sat=satno(SYS_GPS,prn);
            }
            /* decode toc field */
            if (str2time(buff+sp,0,19,&toc)) {
                printf("rinex nav toc error: %23.23s\n",buff);
                return 0;
            }
            /* decode data fields */
            for (j=0,p=buff+sp+19;j<3;j++,p+=19) {
                if(sys==SYS_GLO&&i>=15) {
                    int k,available=0;
                    for(k=0;k<19&&p+k<buff+strlen(buff);k++)if(!isspace((unsigned char)p[k]))available=1;
                    data[i++]=available?str2num(p,0,19):NAN;
                }else data[i++]=str2num(p,0,19);
            }
        }
        else {
            /* decode data fields */
            for (j=0,p=buff+sp;j<4;j++,p+=19) {
                if(i==23){int k;for(k=0;k<19&&p+k<buff+strlen(buff);k++)
                    if(!isspace((unsigned char)p[k]))accuracy_present=1;}
                if(sys==SYS_GAL&&i==23){int k;for(k=0;k<19&&p+k<buff+strlen(buff);k++)
                    if(!isspace((unsigned char)p[k]))gal_sisa_present=1;}
                if ((sys==SYS_GAL || sys==SYS_CMP) && (i==25 || i==26)) {
                    int k, present=0;
                    for (k=0;k<19 && p+k<buff+strlen(buff);k++)
                        if (!isspace((unsigned char)p[k])) present=1;
                    if (present) gal_bias_valid |= sys==SYS_GAL ?
                        (i==25 ? GAL_BIAS_BGD_E1E5A : GAL_BIAS_BGD_E1E5B) :
                        (i==25 ? BDS_BIAS_TGD_B1I : BDS_BIAS_TGD_B2I);
                }
                if((sys==SYS_GPS||sys==SYS_QZS)&&i==25){int k,present=0;
                    for(k=0;k<19&&p+k<buff+strlen(buff);k++)if(!isspace((unsigned char)p[k]))present=1;
                    if(present)gal_bias_valid|=GPS_BIAS_TGD;}
                if(sys==SYS_GLO&&i>=15) {
                    int k,available=0;
                    for(k=0;k<19&&p+k<buff+strlen(buff);k++)if(!isspace((unsigned char)p[k]))available=1;
                    data[i++]=available?str2num(p,0,19):NAN;
                }else data[i++]=str2num(p,0,19);
            }
            /* decode ephemeris */
            if (sys==SYS_GLO&&i>=(ver>=3.05?19:15)) {
                if (!(mask&sys)) return 0;
                *type=1;
                return decode_geph(ver,sat,toc,data,geph);
            }
            else if (i>=31) {
                if (!(mask&sys)) return 0;
                *type=0;
                if (!decode_eph(ver,sat,toc,data,eph)) return 0;
                eph->bias_valid |= gal_bias_valid;
                if(!accuracy_present)eph->accuracy_flags|=4U;
                if(sys==SYS_GAL){eph->sisa_valid=gal_sisa_present;if(!gal_sisa_present)eph->sva=255;}
                return 1;
            }
        }
    }
    return -1;
}
/* add ephemeris to navigation data ------------------------------------------*/
static int add_eph(nav_t *nav, const eph_t *eph)
{
    eph_t *nav_eph;
    
    if (nav->nmax<=nav->n) {
        nav->nmax+=1024;
        if (!(nav_eph=(eph_t *)realloc(nav->eph,sizeof(eph_t)*nav->nmax))) {
            printf("decode_eph malloc error: n=%d\n",nav->nmax);
            free(nav->eph); nav->eph=NULL; nav->n=nav->nmax=0;
            return 0;
        }
        nav->eph=nav_eph;
    }
    nav->eph[nav->n]=*eph;nav->eph[nav->n++].source_mask=1;
    return 1;
}
static int add_geph(nav_t *nav, const geph_t *geph)
{
    geph_t *nav_geph;
    
    if (nav->ngmax<=nav->ng) {
        nav->ngmax+=1024;
        if (!(nav_geph=(geph_t *)realloc(nav->geph,sizeof(geph_t)*nav->ngmax))) {
            printf("decode_geph malloc error: n=%d\n",nav->ngmax);
            free(nav->geph); nav->geph=NULL; nav->ng=nav->ngmax=0;
            return 0;
        }
        nav->geph=nav_geph;
    }
    nav->geph[nav->ng]=*geph;nav->geph[nav->ng++].source_mask=1;
    return 1;
}

/* RINEX 4 record boundaries are explicit. Unknown records are consumed as a
 * whole, not interpreted as legacy fixed-length ephemeris lines. */
static int rnx4_number(const char *line,int pos,double *value)
{
    char field[20],*end;int i,len=(int)strlen(line),nonblank=0;
    memset(field,' ',19);field[19]=0;
    for(i=0;i<19&&pos+i<len;i++) {
        char c=line[pos+i];if(c=='\n'||c=='\r')break;
        field[i]=(c=='D'||c=='d')?'E':c;
        if(!isspace((unsigned char)c))nonblank=1;
    }
    if(!nonblank)return 0;
    *value=strtod(field,&end);
    if(end==field||!isfinite(*value))return -1;
    while(*end&&isspace((unsigned char)*end))end++;
    return *end?-1:1;
}

static int readrnxnav4_aux(const char *header,char body[20][256],int lines,
                           const char *opt,nav_t *nav)
{
    char kind[8],id[8],family[8],sub[8]="",type[5]={0};
    double d[12]={0};unsigned char v[12]={0};gtime_t epoch;int i,j,n=0,sys;
    ionospp_ion_record_t record={0};
    if(sscanf(header,"> %7s %7s %7s %7s",kind,id,family,sub)<3||lines<1||
       str2time(body[0],4,19,&epoch))return 0;
    sys=id[0]=='G'?SYS_GPS:id[0]=='J'?SYS_QZS:id[0]=='E'?SYS_GAL:id[0]=='C'?SYS_CMP:
        id[0]=='R'?SYS_GLO:0;
    if(!sys||!(set_sysmask(opt)&sys))return 0;
    record.sys=sys;record.sat=satid2no(id);record.source=ION_SOURCE_RINEX;
    snprintf(record.source_file,sizeof(record.source_file),"%s",nav->rnx_current_file);
    snprintf(record.family,sizeof(record.family),"%.4s",family);
    record.transmit=sys==SYS_CMP?bdt2gpst(epoch):epoch;
    if(!strcmp(kind,"STO")) {
        int k;double values[4];
        if(lines!=2||strlen(body[0])<28)return 0;
        memcpy(type,body[0]+24,4);
        for(j=0;j<4;j++)if(rnx4_number(body[1],4+19*j,values+j)!=1)return 0;
        for(k=0;k<nav->nsto;k++)if(!strcmp(nav->sto[k].type,type)&&
            !strcmp(nav->sto[k].family,family))break;
        if(k>=16)return 0;
        if(k==nav->nsto)nav->nsto++;
        memcpy(nav->sto[k].type,type,5);snprintf(nav->sto[k].family,5,"%.4s",family);
        nav->sto[k].epoch=epoch;nav->sto[k].ttr=values[0];
        nav->sto[k].a0=values[1];nav->sto[k].a1=values[2];nav->sto[k].a2=values[3];
        return 1;
    }
    if(strcmp(kind,"ION")||lines>3)return 0;
    for(i=0;i<lines;i++)for(j=0;j<(i==0?3:4)&&n<12;j++,n++) {
        int valid=rnx4_number(body[i],(i==0?23:4)+19*j,d+n);
        if(valid<0)return 0;v[n]=(unsigned char)valid;
    }
    if(sys==SYS_GAL&&!strcmp(family,"IFNV")&&lines==2) {
        for(i=0;i<4;i++)if(!v[i])return 0;
        if(d[3]<0||d[3]>31||d[3]!=(int)d[3])return 0;
        record.model=ION_RECORD_GAL;record.present=15;memcpy(record.p,d,4*sizeof(double));
        if(!ionospp_ion_add(nav,&record))return 0;
        memcpy(nav->ion_gal,d,4*sizeof(double));nav->ion_gal_valid=1;
        return 1;
    }
    if(sys==SYS_CMP&&!strcmp(family,"CNVX")&&lines==3) {
        for(i=0;i<9;i++)if(!v[i])return 0;
        record.model=ION_RECORD_BDGIM;record.present=511;
        memcpy(record.p,d,9*sizeof(double));
        if(!ionospp_ion_add(nav,&record))return 0;
        memcpy(nav->bdgim,d,9*sizeof(double));nav->bdgim_time=bdt2gpst(epoch);
        nav->bdgim_valid=1;return 1;
    }
    if(lines!=3||(!strcmp(family,"CNVX")&&sys==SYS_QZS&&strcmp(sub,"JAPN")&&strcmp(sub,"WIDE")))return 0;
    if(strcmp(family,"LNAV")&&strcmp(family,"D1D2")&&strcmp(family,"CNVX"))return 0;
    for(i=0;i<8;i++)if(!v[i])return 0;
    if(sys!=SYS_GPS&&sys!=SYS_QZS&&sys!=SYS_CMP)return 0;
    record.model=sys==SYS_CMP?ION_RECORD_BDSK:ION_RECORD_KLOB;
    record.region=sys==SYS_QZS?(!strcmp(sub,"JAPN")?ION_REGION_JAPAN:ION_REGION_WIDE):0;
    record.present=255;memcpy(record.p,d,8*sizeof(double));
    if(!ionospp_ion_add(nav,&record))return 0;
    /* Dated BDSK records never become a timeless/last-value fallback. */
    if(sys==SYS_CMP)return 1;
    if(sys==SYS_GPS){memcpy(nav->ion_gps,d,8*sizeof(double));nav->ion_gps_valid=3;}
    else if(sys==SYS_QZS) {
        if(!strcmp(sub,"WIDE")) {
            memcpy(nav->ion_qzs_wide,d,8*sizeof(double));
            nav->ion_qzs_wide_valid=3;nav->ion_qzs_wide_time=epoch;
        }else if(!strcmp(sub,"JAPN")){memcpy(nav->ion_qzs_japan,d,8*sizeof(double));nav->ion_qzs_japan_valid=3;}
        else {memcpy(nav->ion_qzs,d,8*sizeof(double));nav->ion_qzs_valid=3;}
    }
    return 1;
}

static int readrnxnav4_record(const char *header,char body[20][256],int lines,
                              const char *opt,nav_t *nav)
{
    char kind[8],id[8],family[8],bodyid[4]={0};
    double d[76]={0};unsigned char present[76]={0};gtime_t toc;
    eph_t eph;geph_t geph;int i,j,n=0,sat,sys,modern;
    if(sscanf(header,"> %7s %7s %7s",kind,id,family)!=3||lines<1)return 0;
    sat=satid2no(id);sys=satsys(sat,NULL);
    if(strcmp(kind,"EPH"))return readrnxnav4_aux(header,body,lines,opt,nav);
    if(!sat||!(set_sysmask(opt)&sys))return 0;
    memcpy(bodyid,body[0],3);
    if(strcmp(bodyid,id)||str2time(body[0],4,19,&toc))return 0;
    for(i=0;i<lines;i++) {
        int start=i==0?23:4,count=i==0?3:4;
        for(j=0;j<count&&n<76;j++,n++) {
            int valid=rnx4_number(body[i],start+19*j,d+n);
            if(valid<0)return 0;present[n]=(unsigned char)valid;
        }
    }
    modern=(!strcmp(family,"CNAV")||!strcmp(family,"CNV1")||!strcmp(family,"CNV2"));
    if(modern) {
        if(!ionospp_modern_rinex_eph(sat,family,toc,d,present,n,&eph))return 0;
        return add_eph(nav,&eph);
    }
    if(sys==SYS_GLO&&!strcmp(family,"FDMA")) {
        if(n<19)return 0;
        for(i=0;i<15;i++)if(!present[i])return 0;
        if(!decode_geph(3.05,sat,toc,d,&geph))return 0;
        if(!present[16])geph.dtaun_valid=0;
        if(!present[17])geph.sva_valid=0;
        if(!present[18])geph.health_flags_valid=0;
        return add_geph(nav,&geph);
    }
    if(n<31||!((sys==SYS_GPS||sys==SYS_QZS)?!strcmp(family,"LNAV"):
        (sys==SYS_GAL?(!strcmp(family,"INAV")||!strcmp(family,"FNAV")):
        (sys==SYS_CMP?(!strcmp(family,"D1")||!strcmp(family,"D2")):0))))return 0;
    for(i=0;i<20;i++)if(!present[i])return 0;
    if(!present[21]||!present[24]||!decode_eph(3.05,sat,toc,d,&eph))return 0;
    if(!isfinite(eph.A)||eph.A<2e7||eph.A>5e7||eph.e<0||eph.e>=1)return 0;
    if(!present[23])eph.accuracy_flags|=4U;
    if(sys==SYS_GAL){
        if(present[25])eph.bias_valid|=GAL_BIAS_BGD_E1E5A;
        if(present[26])eph.bias_valid|=GAL_BIAS_BGD_E1E5B;
        eph.nav_family=!strcmp(family,"FNAV")?IONOSPP_NAV_FNAV:IONOSPP_NAV_INAV;
        eph.signal_bad_known=!strcmp(family,"FNAV")?2:5;
        if(!present[23]){eph.sisa_valid=0;eph.sva=255;}
    }
    if(sys==SYS_CMP){
        if(present[25])eph.bias_valid|=BDS_BIAS_TGD_B1I;
        if(present[26])eph.bias_valid|=BDS_BIAS_TGD_B2I;
        eph.flag=!strcmp(family,"D2")?BDS_NAV_TYPE_D2:BDS_NAV_TYPE_D1;
    }
    if((sys==SYS_GPS||sys==SYS_QZS)&&present[25])eph.bias_valid|=GPS_BIAS_TGD;
    return add_eph(nav,&eph);
}
static int readrnxnav4(FILE *fp,const char *opt,nav_t *nav)
{
    char line[256],header[256]="",body[20][256];int lines=0,overflow=0;
    while(fgets(line,sizeof(line),fp)) {
        if(line[0]=='>'){
            if(header[0]){int ok=!overflow&&readrnxnav4_record(header,body,lines,opt,nav);
                nav->rnx4_records++;if(ok)nav->rnx4_accepted++;else nav->rnx4_rejected++;}
            strcpy(header,line);lines=0;overflow=0;
        }else if(header[0]){
            if(lines<20){strcpy(body[lines++],line);}else overflow=1;
        }
    }
    if(header[0]){int ok=!overflow&&readrnxnav4_record(header,body,lines,opt,nav);
        nav->rnx4_records++;if(ok)nav->rnx4_accepted++;else nav->rnx4_rejected++;}
    return nav->rnx4_accepted>0;
}

/* read rinex nav/gnav/geo nav -----------------------------------------------*/
static int readrnxnav(FILE *fp, const char *opt, double ver, int sys,
                      nav_t *nav)
{
	eph_t eph={0};
	geph_t geph={0};
    int stat,type;
    
    if (!nav) return 0;
    if (ver>=4.0) return readrnxnav4(fp,opt,nav);
    
    /* read rinex navigation data body */
    while ((stat=readrnxnavb(fp,opt,ver,sys,&type,&eph,&geph))>=0) {
        
        /* add ephemeris to navigation data */
        if (stat) {
            switch (type) {
                case 1 : stat=add_geph(nav,&geph); break;
                default: stat=add_eph (nav,&eph ); break;
            }
            if (!stat) return 0;
        }
    }
    return nav->n>0||nav->ng>0;
}
/* read rinex clock ----------------------------------------------------------*/
static int readrnxclk(FILE *fp, const char *opt, int index, nav_t *nav)
{
    pclk_t *nav_pclk;
    gtime_t time;
    double data[2];
    int i,j,sat,mask;
    char buff[MAXRNXLEN],satid[8]="";
    
    if (!nav) return 0;
    
    /* set system mask */
    mask=set_sysmask(opt);
    
    while (fgets(buff,sizeof(buff),fp)) {
        
        if (str2time(buff,8,26,&time)) {
            continue;
        }
        strncpy(satid,buff+3,4);
        
        /* only read AS (satellite clock) record */
        if (strncmp(buff,"AS",2)||!(sat=satid2no(satid))) continue;
        
        if (!(satsys(sat,NULL)&mask)) continue;
        
        for (i=0,j=40;i<2;i++,j+=20) data[i]=str2num(buff,j,19);
        
        if (nav->nc>=nav->ncmax) {
            nav->ncmax+=1024;
            if (!(nav_pclk=(pclk_t *)realloc(nav->pclk,sizeof(pclk_t)*(nav->ncmax)))) {
                printf("readrnxclk malloc error: nmax=%d\n",nav->ncmax);
                free(nav->pclk); nav->pclk=NULL; nav->nc=nav->ncmax=0;
                return -1;
            }
            nav->pclk=nav_pclk;
        }
        if (nav->nc<=0||fabs(timediff(time,nav->pclk[nav->nc-1].time))>1E-9) {
            nav->nc++;
            nav->pclk[nav->nc-1].time =time;
            nav->pclk[nav->nc-1].index=index;
            for (i=0;i<MAXSAT;i++) {
                nav->pclk[nav->nc-1].clk[i][0]=0.0;
                nav->pclk[nav->nc-1].std[i][0]=0.0f;
            }
        }
        nav->pclk[nav->nc-1].clk[sat-1][0]=data[0];
        nav->pclk[nav->nc-1].std[sat-1][0]=(float)data[1];
    }
    return nav->nc>0;
}
/* read rinex file -----------------------------------------------------------*/
static int readrnxfp(FILE *fp, gtime_t ts, gtime_t te, double tint,
                     const char *opt, int flag, int index, char *type,
                     obs_t *obs, nav_t *nav, sta_t *sta,const char *source_file)
{
    double ver;
    int sys,tsys;
    char (*tobs)[MAXOBSTYPE][4] = NULL;
    int ret = 0;
    int header_start=nav?nav->nbds_ion_headers:0,eph_start=nav?nav->n:0;
    
    /* allocate tobs array on heap to avoid stack overflow */
    tobs = (char (*)[MAXOBSTYPE][4])calloc(NUMSYS, sizeof(char[MAXOBSTYPE][4]));
    if (!tobs) return 0;
    
    /* read rinex header */
    if (!readrnxh(fp,&ver,type,&sys,&tsys,tobs,nav,sta,source_file)) {
        free(tobs);
        return 0;
    }
    
    /* flag=0:except for clock,1:clock */
    if ((!flag&&*type=='C')||(flag&&*type!='C')) {
        free(tobs);
        return 0;
    }
    
    /* read rinex body */
    if(nav)snprintf(nav->rnx_current_file,sizeof(nav->rnx_current_file),"%s",source_file);
    switch (*type) {
        case 'O': ret = readrnxobs(fp,ts,te,tint,opt,index,ver,tsys,tobs,obs); break;
        case 'N': ret = readrnxnav(fp,opt,ver,sys    ,nav); break;
        case 'G': ret = readrnxnav(fp,opt,ver,SYS_GLO,nav); break;
        case 'J': ret = readrnxnav(fp,opt,ver,SYS_QZS,nav); break; /* extension */
        case 'L': ret = readrnxnav(fp,opt,ver,SYS_GAL,nav); break; /* extension */
        case 'C': ret = readrnxclk(fp,opt,index,nav); break;
        default: ret = 0; break;
    }
    /* Cache source orbit classes from this file's broadcast elements. Do not
       infer a fixed GEO/IGSO/MEO mapping from a potentially reassigned PRN. */
    if(nav)for(int h=header_start;h<nav->nbds_ion_headers;h++){
        int orbit=0;ionospp_bds_header_t *candidate=nav->bds_ion_headers+h;
        for(int j=eph_start;j<nav->n;j++)if(nav->eph[j].sat==candidate->sat){
            int value=bds_b1i_orbit_from_eph(nav->eph+j);
            if(!value)continue;
            if(orbit&&orbit!=value){orbit=0;break;}
            orbit=value;
        }
        candidate->orbit_type=orbit;
    }
    
    if(nav)nav->rnx_current_file[0]=0;
    if (tobs) free(tobs);
    return ret;
}
/* uncompress and read rinex file --------------------------------------------*/
static int readrnxfile(const char *file, gtime_t ts, gtime_t te, double tint,
                       const char *opt, int flag, int index, char *type,
                       obs_t *obs, nav_t *nav, sta_t *sta)
{
    FILE *fp;
    int stat;
    int cleanup_count = 0;
    char prepared_file[IONOSPP_RINEX_PREPROCESS_MAX_PATH];
    char cleanup_paths[IONOSPP_RINEX_PREPROCESS_MAX_CLEANUP]
                      [IONOSPP_RINEX_PREPROCESS_MAX_PATH];
    
    if (sta) init_sta(sta);
    
    if ( strlen(file)<2 ) 
        return ' ';

    if (!ionospp_prepare_rinex_input(file, prepared_file, sizeof(prepared_file),
                                     cleanup_paths, &cleanup_count)) {
        ionospp_cleanup_prepared_rinex(cleanup_paths, cleanup_count);
        return ' ';
    }

    if (!(fp=fopen(prepared_file,"r"))) {
        ionospp_cleanup_prepared_rinex(cleanup_paths, cleanup_count);
        return ' ';
    }

    if (strstr(file,"cod")||strstr(file,"COD")) index=10;
    else if (strstr(file,"igs")||strstr(file,"IGS")) index=9;
    else if (strstr(file,"igr")||strstr(file,"IGR")) index=8;
    else if (strstr(file,"gfz")||strstr(file,"GFZ")) index=7;
    else if (strstr(file,"esa")||strstr(file,"ESA")) index=6;
    else if (strstr(file,"iac")||strstr(file,"IAC")) index=-1;
    else index=0;

    /* read rinex file */
    stat=readrnxfp(fp,ts,te,tint,opt,flag,index,type,obs,nav,sta,file);
    
    fclose(fp);
    
    /* delete temporary decompressed/decoded file */
    ionospp_cleanup_prepared_rinex(cleanup_paths, cleanup_count);
    
    return stat;
}
/* read rinex obs and nav files ------------------------------------------------
* read rinex obs and nav files
* args   : char *file    I      file (wild-card * expanded) ("": stdin)
*          int   rcv     I      receiver number for obs data
*         (gtime_t ts)   I      observation time start (ts.time==0: no limit)
*         (gtime_t te)   I      observation time end   (te.time==0: no limit)
*         (double tint)  I      observation time interval (s) (0:all)
*          char  *opt    I      rinex options (see below,"": no option)
*          obs_t *obs    IO     observation data   (NULL: no input)
*          nav_t *nav    IO     navigation data    (NULL: no input)
*          sta_t *sta    IO     station parameters (NULL: no input)
* return : status (1:ok,0:no data,-1:error)
* notes  : read data are appended to obs and nav struct
*          before calling the function, obs and nav should be initialized.
*          observation data and navigation data are not sorted.
*          navigation data may be duplicated.
*          call sortobs() or uniqnav() to sort data or delete duplicated eph.
*
*          read rinex options (separated by spaces) :
*
*            -GLss[=shift]: select GPS signal ss (ss: RINEX 3 code, "1C","2W"...)
*            -RLss[=shift]: select GLO signal ss
*            -ELss[=shift]: select GAL signal ss
*            -JLss[=shift]: select QZS signal ss
*            -CLss[=shift]: select BDS signal ss
*            -SLss[=shift]: select SBS signal ss
*
*                 shift: carrier phase shift to be added (cycle)
*            
*            -SYS=sys[,sys...]: select navi systems
*                               (sys=G:GPS,R:GLO,E:GAL,J:QZS,C:BDS,S:SBS)
*
*-----------------------------------------------------------------------------*/
extern int readrnxt(const char *file, int rcv, gtime_t ts, gtime_t te,
                    double tint, const char *opt, obs_t *obs, nav_t *nav,
                    sta_t *sta)
{
    int i,stat=0;
    const char *p;
    char type=' ',*files[MAXEXFILE]={0};
    
    /*if (!*file) {
        return readrnxfp(stdin,ts,te,tint,opt,0,1,&type,obs,nav,sta,"stdin");
    }
    for (i=0;i<MAXEXFILE;i++) {
        if (!(files[i]=(char *)malloc(1024))) {
            for (i--;i>=0;i--) free(files[i]);
            return -1;
        }
    }*/
    /* expand wild-card */
    /*if ((n=expath(file,files,MAXEXFILE))<=0) {
        for (i=0;i<MAXEXFILE;i++) free(files[i]);
        return 0;
    }*/
    /* read rinex files */
    //for (i=0;i<n&&stat>=0;i++) {
        stat=readrnxfile(file,ts,te,tint,opt,0,rcv,&type,obs,nav,sta);
    //}
    /* if station name empty, set 4-char name from file head */
    if (type=='O'&&sta) {
        if (!(p=strrchr(file,FILEPATHSEP))) p=file-1;
        if (!*sta->name) setstr(sta->name,p+1,4);
    }
    for (i=0;i<MAXEXFILE;i++) free(files[i]);
    
    return stat;
}
extern int readrnx(const char *file, int rcv, const char *opt, obs_t *obs,
                   nav_t *nav, sta_t *sta)
{
    gtime_t t={0};
    
    return readrnxt(file,rcv,t,t,0.0,opt,obs,nav,sta);
}
/* compare precise clock -----------------------------------------------------*/
static int cmppclk(const void *p1, const void *p2)
{
    pclk_t *q1=(pclk_t *)p1,*q2=(pclk_t *)p2;
    double tt=timediff(q1->time,q2->time);
    return tt<-1E-9?-1:(tt>1E-9?1:q1->index-q2->index);
}
/* combine precise clock -----------------------------------------------------*/
static void combpclk(nav_t *nav)
{
    pclk_t *nav_pclk;
    int i,j,k;
    
    if (nav->nc<=0) return;
    
    qsort(nav->pclk,nav->nc,sizeof(pclk_t),cmppclk);
    
    for (i=0,j=1;j<nav->nc;j++) {
        if (fabs(timediff(nav->pclk[i].time,nav->pclk[j].time))<1E-9) {
            for (k=0;k<MAXSAT;k++) {
                if (nav->pclk[j].clk[k][0]==0.0) continue;
                nav->pclk[i].clk[k][0]=nav->pclk[j].clk[k][0];
                nav->pclk[i].std[k][0]=nav->pclk[j].std[k][0];
            }
        }
        else if (++i<j) nav->pclk[i]=nav->pclk[j];
    }
    nav->nc=i+1;
    
    if (!(nav_pclk=(pclk_t *)realloc(nav->pclk,sizeof(pclk_t)*nav->nc))) {
        free(nav->pclk); nav->pclk=NULL; nav->nc=nav->ncmax=0;
        printf("combpclk malloc error nc=%d\n",nav->nc);
        return;
    }
    nav->pclk=nav_pclk;
    nav->ncmax=nav->nc;
}
/* read rinex clock files ------------------------------------------------------
* read rinex clock files
* args   : char *file    I      file (wild-card * expanded)
*          nav_t *nav    IO     navigation data    (NULL: no input)
* return : number of precise clock
*-----------------------------------------------------------------------------*/
extern int readrnxc(const char *file, nav_t *nav)
{
    gtime_t t={0};
    int i,n,index=0,stat=1;
    char *files[MAXEXFILE]={0},type;
    
    for (i=0;i<MAXEXFILE;i++) {
        if (!(files[i]=(char *)malloc(450))) {
            for (i--;i>=0;i--) free(files[i]); return 0;
        }
    }
    /* expand wild-card */
    //n=expath(file,files,MAXEXFILE);
    n=1;
    
    /* read rinex clock files */
    for (i=0;i<n;i++) {
        if (readrnxfile(file,t,t,0.0,"",1,index++,&type,NULL,nav,NULL)) {
            continue;
        }
        stat=0;
        break;
    }
    for (i=0;i<MAXEXFILE;i++) free(files[i]);
    
    if (!stat) return 0;
    
    /* unique and combine ephemeris and precise clock */
    combpclk(nav);
    
    return nav->nc;
}
