#ifndef __CNAV_H__
#define __CNAV_H__


#pragma once
#include "ionospp_gnss.h"

#ifdef __cplusplus
extern "C" {
#endif
/**************************************************************
* cnav.h : read BDGIM 9 params in cnav brodcast file
***************************************************************/
#define MAXPOSHEAD  1024                /* max head line position */
#ifndef MAXOBSTYPE
#define MAXOBSTYPE 96
#endif
#ifndef MAXRNXLEN
#define MAXRNXLEN (16*MAXOBSTYPE+4)
#endif
#define BDGIM_HOURS_PER_DAY 24          /* number of hourly parameter sets */

typedef struct
{
    int it;              //time mark
    double kloPara[8];   //8 Klobuchar ionospheric correction parameters
    double brdPara[9];   //9 BDGIMS ionospheric correction parameters
} BDGimParas;

/* read paras from canv brdc --------------------------------*/
extern int ReadBrdParas(const char* fileName, double secInDay, double* brdPara);
extern int GetCrspParas(double secInDay, double* brdPara);
/* Return the number (0..24) of complete BDS1/BDS2/BDS3 hourly sets.
 * Every call replaces the previous cache, including on failure. */
extern int ReadBrdParasToMem(const char* fileName);
extern void ClearBrdParas(void);
extern unsigned int GetBrdParasValidHourMask(void);
extern int GetBrdParasValidHourCount(void);
/* New realtime input contract; legacy hourly APIs above remain post policy.
 * Coverage is GPST seconds since GPS epoch (0,0 = unknown), at most one day. */
extern int ionospp_cnav_set_realtime_coverage(double start_gps,double end_gps);
extern int ionospp_cnav_select_realtime(nav_t *navigation,double epoch_gps,const char *explicit_file);
extern void ionospp_cnav_clear_realtime_cache(void);
#ifdef __cplusplus
}
#endif
#endif // !__CNAV_H__
