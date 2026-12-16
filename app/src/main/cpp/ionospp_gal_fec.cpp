/* Galileo OS SIS ICD 2.2, Tables 87-90, Annex F/Table110.
 * Original erasure solver. Matrix indexing is low polynomial degree first;
 * ordinary high-degree-first shortened RS libraries cannot be used unchanged. */
#include <math.h>
#include <string.h>
#include <pthread.h>
#include "ionospp_gal_fec.h"
static const unsigned char g[61]={193,91,190,154,101,58,231,197,152,88,73,62,169,88,188,
    23,36,202,63,20,102,230,131,141,214,45,101,94,62,65,66,46,131,42,187,9,122,3,19,118,
    6,154,14,193,79,251,124,18,186,244,166,235,167,108,41,19,76,48,42,208,1};
static unsigned char generator[118][58];
static pthread_once_t once=PTHREAD_ONCE_INIT;
static unsigned char mul(unsigned char a,unsigned char b) {
    unsigned result=0,x=a;while(b){if(b&1)result^=x;b>>=1;x<<=1;if(x&256)x^=0x11d;}return result;
}
static unsigned char inverse(unsigned char a) {
    unsigned char r=1,b=a;int n=254;while(n){if(n&1)r=mul(r,b);b=mul(b,b);n>>=1;}return r;
}
static void initialize(void) {
    int col,i,k;for(col=0;col<58;col++) {
        unsigned char p[118]={0};p[60+col]=1;generator[col][col]=1;
        for(i=60+col;i>=60;i--)if(p[i]){
            unsigned char value=p[i];for(k=0;k<=60;k++)p[i-60+k]^=mul(value,g[k]);
        }
        for(k=0;k<60;k++)generator[58+k][col]=p[k];
    }
}
int ionospp_gal_rs_recover(unsigned char symbols[118],const unsigned char known[118]) {
    unsigned char matrix[118][59],result[58];int rows=0,i,j,k,pivot;
    if(!symbols||!known)return 0;pthread_once(&once,initialize);
    for(i=0;i<118;i++)if(known[i]){
        memcpy(matrix[rows],generator[i],58);matrix[rows++][58]=symbols[i];
    }
    if(rows<58)return 0;
    for(j=0;j<58;j++){
        for(pivot=j;pivot<rows&&!matrix[pivot][j];pivot++);
        if(pivot==rows)return 0;
        if(pivot!=j)for(k=j;k<=58;k++){unsigned char t=matrix[j][k];matrix[j][k]=matrix[pivot][k];matrix[pivot][k]=t;}
        {unsigned char inv=inverse(matrix[j][j]);for(k=j;k<=58;k++)matrix[j][k]=mul(matrix[j][k],inv);}
        for(i=0;i<rows;i++)if(i!=j&&matrix[i][j]){
            unsigned char f=matrix[i][j];for(k=j;k<=58;k++)matrix[i][k]^=mul(f,matrix[j][k]);
        }
    }
    for(i=58;i<rows;i++)if(matrix[i][58])return 0;
    for(i=0;i<58;i++)result[i]=matrix[i][58];
    for(i=0;i<118;i++){
        unsigned char v=0;for(k=0;k<58;k++)v^=mul(generator[i][k],result[k]);
        if(known[i]&&symbols[i]!=v)return 0;
    }
    for(i=0;i<118;i++){
        unsigned char v=0;for(k=0;k<58;k++)v^=mul(generator[i][k],result[k]);symbols[i]=v;
    }
    return 1;
}
int ionospp_gal_redced_decode(int svid,const unsigned char w[16],gtime_t tot,eph_t *e) {
    double ex,ey,tow;int week;
    if(!w||!e||svid<1||svid>36||getbitu(w,0,6)!=16||!tot.time)return 0;
    memset(e,0,sizeof(*e));tow=time2gpst(tot,&week);
    e->sat=satno(SYS_GAL,svid);e->nav_family=IONOSPP_NAV_REDCED;
    e->A=29600000.0+getbits(w,6,5)*256.0;
    ex=ldexp(getbits(w,11,13),-22);ey=ldexp(getbits(w,24,13),-22);
    e->e=hypot(ex,ey);e->omg=atan2(ey,ex);
    e->i0=56.0*D2R+ldexp(getbits(w,37,17),-22)*PI;
    e->OMG0=ldexp(getbits(w,54,23),-22)*PI;
    e->M0=ldexp(getbits(w,77,23),-22)*PI-e->omg;
    e->f0=ldexp(getbits(w,100,22),-26);e->f1=ldexp(getbits(w,122,6),-35);
    e->toes=fmod(30.0*floor(tow/30.0)+1.0,604800.0);e->week=week;
    e->toe=e->toc=gpst2time(week,e->toes);e->ttr=tot;e->code=0x0200;
    e->fit=1.0/6.0;e->sva=255;
    /* No BGD is present. IF E1/E5b is usable; SF requires independently
     * obtained BGD. Broadcast of this word implies E1/E5b HS/DVS healthy. */
    return 1;
}
