#include "ionospp_gnss.h"

//convert number to string
extern void num2str(int num, char *str, int len)
{
	int i,j=0,n;
	char tmp[MAXCHARS]={'\0'};

	n=len-(int)(log10((float)num))-1;
	if (n<0) {
		tmp[0]='\0';
		return;
	}

	for (i=0;i<n;i++) {
		tmp[j++] = '0';
	}
	tmp[j] = '\0';
	snprintf(str, MAXCHARS, "%s%d", tmp, num);
}

//string clipping
extern void xStrMid (char *szDest, const int nPos, const int nCount, char *szSrc)
{
	int i,n;
	char *str,c;

	n=strlen(szSrc);
	if (n<=0) return;

	str=szSrc+nPos;
	for (i=0;i<nCount;i++) {
		c=*(str+i);
		if (c) {
			*(szDest+i)=c;
		}
		else {
			*(szDest+i)='\0';
			break;
		}
	}
	*(szDest+nCount)	='\0';
}

extern void trimSpace(char *strsrc)
{
    int i=0,j=0,ps,pe;
    int len=strlen(strsrc);
    char str[MAXCHARS+1];
    
    if (len<=0) return;
    
    str[0]='\0';
    strncpy(str, strsrc, MAXCHARS);
    str[MAXCHARS] = '\0';
    
    ps=0;
    for (i=0;i<len;i++) {
        if (*(str+i)!=' '&&*(str+i)!='\t') {
            ps=i;
            break;
        }
    }

    pe=ps;
    for (j=len-1;j>=0;j--) {
        if (*(str+j)!=' '&&*(str+j)!='\t'&&*(str+j)!='\n') {
            pe=j;
            break;
        }
    }

    if (pe==ps) 
        *(str+pe)='\0';
    else
        *(str+pe+1)='\0';
    
    strncpy(strsrc, str+ps, MAXCHARS);
    strsrc[MAXCHARS] = '\0';
}

extern void cutFilePathSep(char *strPath)
{
	int i,len;

	for (i=0;i<4;i++) {
		len=strlen(strPath);

		if (len<=0) 
			break;

		if (strPath[len-1]==FILEPATHSEP) 
			strPath[len-1]='\0';
		else
			break;
	}
}

/* simplified outDebug function for SPP testing */
extern void outDebug(int bWinOut, int bFpOut, int bTMOut)
{
	if (bWinOut) {
		if (bTMOut && strlen(PPP_Glo.chTime) > 0) {
			printf("%s  ", PPP_Glo.chTime);
		}
		if (strlen(PPP_Glo.chMsg) > 0) {
			printf("%s", PPP_Glo.chMsg);
		}
	}
	
	/* File output is optional and can be added later if needed */
	if (bFpOut && PPP_Glo.outFp[OFILE_DEBUG] != NULL) {
		if (bTMOut && strlen(PPP_Glo.chTime) > 0) {
			fprintf(PPP_Glo.outFp[OFILE_DEBUG], "%s  ", PPP_Glo.chTime);
		}
		if (strlen(PPP_Glo.chMsg) > 0) {
			fprintf(PPP_Glo.outFp[OFILE_DEBUG], "%s", PPP_Glo.chMsg);
		}
	}
}
