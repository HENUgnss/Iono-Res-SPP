#include "ionospp_gnss.h"
#include "ionospp_sbas_pool.h"
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* constants -----------------------------------------------------------------*/
#define WEEKOFFSET 1024 /* gps week offset for NovAtel OEM-3 */
/* MT10 is not represented by nav_t. Explicit engineering fallback, m/s of
   additional sigma, within the existing 600 s validity limit. Not full MOPS. */
#define SBS_IONO_SIGMA_GROWTH 0.005

/* sbas igp definition -------------------------------------------------------*/
static const short
    x1[] = {-75, -65, -55, -50, -45, -40, -35, -30, -25, -20, -15, -10, -5, 0, 5, 10, 15, 20,
            25, 30, 35, 40, 45, 50, 55, 65, 75, 85},
    x2[] = {-55, -50, -45, -40, -35, -30, -25, -20, -15, -10, -5, 0, 5, 10, 15, 20, 25, 30,
            35, 40, 45, 50, 55},
    x3[] = {-75, -65, -55, -50, -45, -40, -35, -30, -25, -20, -15, -10, -5, 0, 5, 10, 15, 20,
            25, 30, 35, 40, 45, 50, 55, 65, 75},
    x4[] = {-85, -75, -65, -55, -50, -45, -40, -35, -30, -25, -20, -15, -10, -5, 0, 5, 10, 15,
            20, 25, 30, 35, 40, 45, 50, 55, 65, 75},
    x5[] = {-180, -175, -170, -165, -160, -155, -150, -145, -140, -135, -130, -125, -120, -115,
            -110, -105, -100, -95, -90, -85, -80, -75, -70, -65, -60, -55, -50, -45, -40, -35,
            -30, -25, -20, -15, -10, -5, 0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65,
            70, 75, 80, 85, 90, 95, 100, 105, 110, 115, 120, 125, 130, 135, 140, 145, 150, 155,
            160, 165, 170, 175},
    x6[] = {-180, -170, -160, -150, -140, -130, -120, -110, -100, -90, -80, -70, -60, -50,
            -40, -30, -20, -10, 0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130, 140,
            150, 160, 170},
    x7[] = {-180, -150, -120, -90, -60, -30, 0, 30, 60, 90, 120, 150},
    x8[] = {-170, -140, -110, -80, -50, -20, 10, 40, 70, 100, 130, 160};

const sbsigpband_t igpband1[9][8] = { /* band 0-8 */
    {{-180, x1, 1, 28}, {-175, x2, 29, 51}, {-170, x3, 52, 78}, {-165, x2, 79, 101},
     {-160, x3, 102, 128}, {-155, x2, 129, 151}, {-150, x3, 152, 178}, {-145, x2, 179, 201}},
    {{-140, x4, 1, 28}, {-135, x2, 29, 51}, {-130, x3, 52, 78}, {-125, x2, 79, 101},
     {-120, x3, 102, 128}, {-115, x2, 129, 151}, {-110, x3, 152, 178}, {-105, x2, 179, 201}},
    {{-100, x3, 1, 27}, {-95, x2, 28, 50}, {-90, x1, 51, 78}, {-85, x2, 79, 101},
     {-80, x3, 102, 128}, {-75, x2, 129, 151}, {-70, x3, 152, 178}, {-65, x2, 179, 201}},
    {{-60, x3, 1, 27}, {-55, x2, 28, 50}, {-50, x4, 51, 78}, {-45, x2, 79, 101},
     {-40, x3, 102, 128}, {-35, x2, 129, 151}, {-30, x3, 152, 178}, {-25, x2, 179, 201}},
    {{-20, x3, 1, 27}, {-15, x2, 28, 50}, {-10, x3, 51, 77}, {-5, x2, 78, 100},
     {0, x1, 101, 128}, {5, x2, 129, 151}, {10, x3, 152, 178}, {15, x2, 179, 201}},
    {{20, x3, 1, 27}, {25, x2, 28, 50}, {30, x3, 51, 77}, {35, x2, 78, 100},
     {40, x4, 101, 128}, {45, x2, 129, 151}, {50, x3, 152, 178}, {55, x2, 179, 201}},
    {{60, x3, 1, 27}, {65, x2, 28, 50}, {70, x3, 51, 77}, {75, x2, 78, 100},
     {80, x3, 101, 127}, {85, x2, 128, 150}, {90, x1, 151, 178}, {95, x2, 179, 201}},
    {{100, x3, 1, 27}, {105, x2, 28, 50}, {110, x3, 51, 77}, {115, x2, 78, 100},
     {120, x3, 101, 127}, {125, x2, 128, 150}, {130, x4, 151, 178}, {135, x2, 179, 201}},
    {{140, x3, 1, 27}, {145, x2, 28, 50}, {150, x3, 51, 77}, {155, x2, 78, 100},
     {160, x3, 101, 127}, {165, x2, 128, 150}, {170, x3, 151, 177}, {175, x2, 178, 200}}};

const sbsigpband_t igpband2[2][5] = { /* band 9-10 */
    {{60, x5, 1, 72}, {65, x6, 73, 108}, {70, x6, 109, 144}, {75, x6, 145, 180}, {85, x7, 181, 192}},
    {{-60, x5, 1, 72}, {-65, x6, 73, 108}, {-70, x6, 109, 144}, {-75, x6, 145, 180}, {-85, x8, 181, 192}}};

/* extract field from line ---------------------------------------------------*/
static char *getfield(char *p, int pos)
{
  for (pos--; pos > 0; pos--, p++)
    if (!(p = strchr(p, ',')))
      return NULL;
  return p;
}

/* variance of ionosphere correction (give=GIVEI+1) --------------------------*/
static double varicorr(int give)
{
  const double var[15] = {
      0.0084, 0.0333, 0.0749, 0.1331, 0.2079, 0.2994, 0.4075, 0.5322, 0.6735, 0.8315,
      1.1974, 1.8709, 3.326, 20.787, 187.0826};
  return 0 < give && give <= 15 ? var[give - 1] : 0.0;
}

/* decode type 18: ionospheric grid point masks ------------------------------*/
static int decode_sbstype18(const sbsmsg_t *msg, sbsion_t *sbsion, int post)
{
  const sbsigpband_t *p;
  sbsion_t mask = {0};
  int i, j, n, m, band = getbitu(msg->msg, 18, 4);

  if (0 <= band && band <= 8)
  {
    p = igpband1[band];
    m = 8;
  }
  else if (9 <= band && band <= 10)
  {
    p = igpband2[band - 9];
    m = 5;
  }
  else
    return 0;

  mask.iodi = (short)getbitu(msg->msg, 22, 2);

  for (i = 1, n = 0; i <= 201; i++)
  {
    if (!getbitu(msg->msg, 23 + i, 1))
      continue;
    for (j = 0; j < m; j++)
    {
      if (i < p[j].bits || p[j].bite < i)
        continue;
      mask.igp[n].lat = band <= 8 ? p[j].y[i - p[j].bits] : p[j].x;
      mask.igp[n++].lon = band <= 8 ? p[j].x : p[j].y[i - p[j].bits];
      break;
    }
  }
  mask.nigp = n;

  if (post) {
    /* RTKLIB 2.4.2 p13 updates mask coordinates in place. It retains MT26
     * fields by index even when IODI/coordinates change; reproduce that
     * convention only for postprocessing, leaving realtime invalidation. */
    sbsion[band].iodi=mask.iodi;
    sbsion[band].nigp=mask.nigp;
    for(i=0;i<n;i++) {
      sbsion[band].igp[i].lat=mask.igp[i].lat;
      sbsion[band].igp[i].lon=mask.igp[i].lon;
    }
    return 1;
  }

  /* A repeated mask keeps its MT26 corrections and their original timestamps.
     Compare the ordered points as well as IODI: a changed mask must not reuse
     delays belonging to different IGP indices, even if IODI was not changed. */
  if (sbsion[band].iodi == mask.iodi && sbsion[band].nigp == mask.nigp)
  {
    for (i = 0; i < n; i++)
      if (sbsion[band].igp[i].lat != mask.igp[i].lat ||
          sbsion[band].igp[i].lon != mask.igp[i].lon)
        break;
    if (i == n)
      return 1;
  }
  /* A genuinely new mask/IODI invalidates all corrections in this band. */
  sbsion[band] = mask;
  return 1;
}

/* decode type 26: ionospheric delay corrections -----------------------------*/
static int decode_sbstype26(const sbsmsg_t *msg, sbsion_t *sbsion)
{
  int i, j, block, delay, give, band = getbitu(msg->msg, 14, 4);

  if (band > MAXBAND || sbsion[band].iodi != (int)getbitu(msg->msg, 217, 2))
    return 0;

  block = getbitu(msg->msg, 18, 4);

  for (i = 0; i < 15; i++)
  {
    if ((j = block * 15 + i) >= sbsion[band].nigp)
      continue;
    give = getbitu(msg->msg, 22 + i * 13 + 9, 4);

    delay = getbitu(msg->msg, 22 + i * 13, 9);
    sbsion[band].igp[j].t0 = gpst2time(msg->week, msg->tow);
    sbsion[band].igp[j].delay = delay == 0x1FF ? 0.0f : (float)(delay * 0.125);
    sbsion[band].igp[j].give = (short)(give + 1);

    if (sbsion[band].igp[j].give >= 16)
      sbsion[band].igp[j].give = 0;
  }
  return 1;
}

/* Compact realtime pool decoder: no nav_t-sized allocation per GEO. */
int ionospp_sbas_update_ion(const sbsmsg_t *msg,sbsion_t *ion)
{
  int type=getbitu(msg->msg,8,6),ok=0;
  if(type==18)ok=decode_sbstype18(msg,ion,0);
  if(type==26)ok=decode_sbstype26(msg,ion);
  return ok?type:-1;
}

/* update sbas corrections ---------------------------------------------------*/
static int sbsupdatecorr_impl(const sbsmsg_t *msg, nav_t *nav, int post)
{
  int type = getbitu(msg->msg, 8, 6), stat = -1;

  if (msg->week == 0)
    return -1;

  switch (type)
  {
  case 18:
    stat = decode_sbstype18(msg, nav->sbsion, post);
    break;
  case 26:
    stat = decode_sbstype26(msg, nav->sbsion);
    break;
  case 63:
    stat = 1; /* null message */
    break;
  default:
    break;
  }
  return stat ? type : -1;
}

extern int sbsupdatecorr(const sbsmsg_t *msg, nav_t *nav)
{ return sbsupdatecorr_impl(msg,nav,0); }
extern int sbsupdatecorr_post(const sbsmsg_t *msg, nav_t *nav)
{ return sbsupdatecorr_impl(msg,nav,1); }

/* read sbas log file --------------------------------------------------------*/
static void readmsgs(const char *file, int sel, gtime_t ts, gtime_t te, sbs_t *sbs)
{
  sbsmsg_t *sbs_msgs;
  int i, week, prn, ch, msg;
  unsigned int b;
  double tow, ep[6] = {0};
  char buff[256], *p;
  gtime_t time;
  FILE *fp;

  if (!(fp = fopen(file, "r")))
    return;

  while (fgets(buff, sizeof(buff), fp))
  {
    if (sscanf(buff, "%d %lf %d", &week, &tow, &prn) == 3 && (p = strstr(buff, ": ")))
    {
      p += 2; /* rtklib form */
    }
    else if (sscanf(buff, "%d %lf %lf %lf %lf %lf %lf %d",
                    &prn, ep, ep + 1, ep + 2, ep + 3, ep + 4, ep + 5, &msg) == 8)
    {
      ep[0] += ep[0] < 70.0 ? 2000.0 : 1900.0;
      tow = time2gpst(epoch2time(ep), &week);
      p = buff + (msg >= 10 ? 25 : 24);
    }
    else if (!strncmp(buff, "#RAWWAASFRAMEA", 14))
    { /* NovAtel OEM4/V */
      if (!(p = getfield(buff, 6)))
        continue;
      if (sscanf(p, "%d,%lf", &week, &tow) < 2)
        continue;
      if (!(p = strchr(++p, ';')))
        continue;
      if (sscanf(++p, "%d,%d", &ch, &prn) < 2)
        continue;
      if (!(p = getfield(p, 4)))
        continue;
    }
    else if (!strncmp(buff, "$FRMA", 5))
    { /* NovAtel OEM3 */
      if (!(p = getfield(buff, 2)))
        continue;
      if (sscanf(p, "%d,%lf,%d", &week, &tow, &prn) < 3)
        continue;
      if (!(p = getfield(p, 6)))
        continue;
      if (week < WEEKOFFSET)
        week += WEEKOFFSET;
    }
    else
      continue;

    if (sel != 0 && sel != prn)
      continue;

    time = gpst2time(week, tow);
    if (!screent(time, ts, te, 0.0))
      continue;

    if (sbs->n >= sbs->nmax)
    {
      sbs->nmax = sbs->nmax == 0 ? 1024 : sbs->nmax * 2;
      if (!(sbs_msgs = (sbsmsg_t *)realloc(sbs->msgs, sbs->nmax * sizeof(sbsmsg_t))))
      {
        free(sbs->msgs);
        sbs->msgs = NULL;
        sbs->n = sbs->nmax = 0;
        return;
      }
      sbs->msgs = sbs_msgs;
    }
    sbs->msgs[sbs->n].week = week;
    sbs->msgs[sbs->n].tow = (int)(tow + 0.5);
    sbs->msgs[sbs->n].prn = prn;
    for (i = 0; i < 29; i++)
      sbs->msgs[sbs->n].msg[i] = 0;
    for (i = 0; *(p - 1) && *p && i < 29; p += 2, i++)
    {
      if (sscanf(p, "%2X", &b) == 1)
        sbs->msgs[sbs->n].msg[i] = (unsigned char)b;
    }
    sbs->msgs[sbs->n++].msg[28] &= 0xC0;
  }
  fclose(fp);
}

/* append one validated SBAS message ----------------------------------------*/
static int appendsbsmsg(sbs_t *sbs, const sbsmsg_t *msg)
{
  sbsmsg_t *msgs;

  if (!sbs || !msg)
    return 0;
  if (sbs->n >= sbs->nmax)
  {
    sbs->nmax = sbs->nmax == 0 ? 1024 : sbs->nmax * 2;
    if (!(msgs = (sbsmsg_t *)realloc(sbs->msgs, sbs->nmax * sizeof(sbsmsg_t))))
    {
      free(sbs->msgs);
      sbs->msgs = NULL;
      sbs->n = sbs->nmax = 0;
      return 0;
    }
    sbs->msgs = msgs;
  }
  sbs->msgs[sbs->n++] = *msg;
  return 1;
}

/* test CRC-24Q over the 226 information bits of a 250-bit SBAS frame -------*/
static int sbscrcok(const unsigned char *frame)
{
  unsigned int crc = 0, expected;
  int i, feedback;

  for (i = 0; i < 226; i++)
  {
    feedback = (int)((crc >> 23) & 1U) ^ (int)getbitu(frame, i, 1);
    crc = (crc << 1) & 0xFFFFFFU;
    if (feedback)
      crc ^= 0x864CFBU;
  }
  expected = getbitu(frame, 226, 24);
  return crc == expected;
}

/* parse a RINEX-B payload line ---------------------------------------------*/
static int parsernxbshex(const char *line, int first, int *reported_type,
                         unsigned char *frame, int max_bytes)
{
  const char *p = line;
  char *end;
  int n = 0;
  unsigned long value;

  if (first)
  {
    long type = strtol(p, &end, 10);
    if (end == p || type < 0 || type > 63)
      return -1;
    if (reported_type)
      *reported_type = (int)type;
    p = end;
  }
  while (*p)
  {
    while (*p && isspace((unsigned char)*p))
      p++;
    if (!*p)
      break;
    if (!isxdigit((unsigned char)p[0]) || !isxdigit((unsigned char)p[1]) ||
        (p[2] && !isspace((unsigned char)p[2])))
      return -1;
    value = strtoul(p, &end, 16);
    if (end != p + 2 || value > 0xFFUL)
      return -1;
    if (n >= max_bytes)
      return -1;
    frame[n++] = (unsigned char)value;
    p = end;
  }
  return n;
}

/* read RINEX-B 2.x SBAS broadcast data -------------------------------------*/
static void readrnxbs(const char *file, int sel, gtime_t ts, gtime_t te, sbs_t *sbs)
{
  FILE *fp;
  char buff[256], band[16], source[16];
  unsigned char frame[64];
  double ep[6], sec, tow;
  gtime_t time;
  sbsmsg_t msg;
  int header_ok = 0, end_header = 0;
  int prn, year, month, day, hour, minute, nbyte, quality;
  int nfield, nframe, nline, reported_type, embedded_type, week, itow;
  int total = 0, accepted = 0, bad_crc = 0, bad_frame = 0;

  if (!(fp = fopen(file, "r")))
    return;

  while (fgets(buff, sizeof(buff), fp))
  {
    if (strstr(buff, "RINEX VERSION / TYPE"))
    {
      size_t len = strlen(buff);
      header_ok = len > 20 && buff[20] == 'B';
    }
    if (strstr(buff, "END OF HEADER"))
    {
      end_header = 1;
      break;
    }
  }
  if (!header_ok || !end_header)
  {
    fclose(fp);
    return;
  }

  while (fgets(buff, sizeof(buff), fp))
  {
    band[0] = source[0] = '\0';
    nfield = sscanf(buff, "%d %d %d %d %d %d %lf %15s %d %d %15s",
                    &prn, &year, &month, &day, &hour, &minute, &sec,
                    band, &nbyte, &quality, source);
    if (nfield < 9)
      continue;
    total++;
    if (nbyte <= 0 || nbyte > (int)sizeof(frame))
    {
      bad_frame++;
      break;
    }

    nframe = 0;
    nline = 0;
    reported_type = -1;
    while (nframe < nbyte && fgets(buff, sizeof(buff), fp))
    {
      int n = parsernxbshex(buff, nline == 0, &reported_type,
                            frame + nframe, nbyte - nframe);
      if (n <= 0)
      {
        nframe = -1;
        break;
      }
      nframe += n;
      nline++;
    }
    if (nframe != nbyte || nbyte != 32 || strcmp(band, "L1"))
    {
      bad_frame++;
      continue;
    }
    embedded_type = (int)getbitu(frame, 8, 6);
    {
      int crc_ok = sbscrcok(frame);
      if ((frame[0] != 0x53 && frame[0] != 0x9A && frame[0] != 0xC6) ||
          reported_type != embedded_type || !crc_ok)
      {
        if (!crc_ok)
          bad_crc++;
        else
          bad_frame++;
        continue;
      }
    }
    if (sel != 0 && sel != prn)
      continue;
    if (prn < 1 || prn > 200 || month < 1 || month > 12 ||
        day < 1 || day > 31 || hour < 0 || hour > 23 ||
        minute < 0 || minute > 59 || sec < 0.0 || sec >= 61.0)
    {
      bad_frame++;
      continue;
    }

    ep[0] = year < 80 ? year + 2000.0 : year + 1900.0;
    ep[1] = month;
    ep[2] = day;
    ep[3] = hour;
    ep[4] = minute;
    ep[5] = sec;
    time = epoch2time(ep);
    if (!screent(time, ts, te, 0.0))
      continue;
    tow = time2gpst(time, &week);
    itow = (int)(tow + 0.5);
    if (itow >= 604800)
    {
      week++;
      itow -= 604800;
    }

    memset(&msg, 0, sizeof(msg));
    msg.week = week;
    msg.tow = itow;
    msg.prn = prn;
    memcpy(msg.msg, frame, sizeof(msg.msg));
    msg.msg[sizeof(msg.msg) - 1] &= 0xC0U;
    if (!appendsbsmsg(sbs, &msg))
      break;
    accepted++;
  }
  trace(3, "readrnxbs: file=%s total=%d accepted=%d bad_crc=%d bad_frame=%d\n",
        file, total, accepted, bad_crc, bad_frame);
  fclose(fp);
}

/* compare sbas messages -----------------------------------------------------*/
static int cmpmsgs(const void *p1, const void *p2)
{
  sbsmsg_t *q1 = (sbsmsg_t *)p1, *q2 = (sbsmsg_t *)p2;
  return q1->week != q2->week ? q1->week - q2->week
                              : (q1->tow < q2->tow ? -1 : (q1->tow > q2->tow ? 1 : q1->prn - q2->prn));
}

/* read sbas message file ----------------------------------------------------*/
extern int sbsreadmsgt(const char *file, int sel, gtime_t ts, gtime_t te, sbs_t *sbs)
{
  char *efiles[MAXEXFILE] = {0}, *ext;
  int i, n;

  for (i = 0; i < MAXEXFILE; i++)
  {
    if (!(efiles[i] = (char *)malloc(1024)))
    {
      for (i--; i >= 0; i--)
        free(efiles[i]);
      return 0;
    }
  }
  n = expath(file, efiles, MAXEXFILE);

  for (i = 0; i < n; i++)
  {
    ext = strrchr(efiles[i], '.');
    if (ext && (!strcmp(ext, ".sbs") || !strcmp(ext, ".SBS") ||
                !strcmp(ext, ".ems") || !strcmp(ext, ".EMS")))
      readmsgs(efiles[i], sel, ts, te, sbs);
    else
      readrnxbs(efiles[i], sel, ts, te, sbs);
  }
  for (i = 0; i < MAXEXFILE; i++)
    free(efiles[i]);

  if (sbs->n > 0)
    qsort(sbs->msgs, sbs->n, sizeof(sbsmsg_t), cmpmsgs);
  return sbs->n;
}

extern int sbsreadmsg(const char *file, int sel, sbs_t *sbs)
{
  gtime_t ts = {0}, te = {0};
  return sbsreadmsgt(file, sel, ts, te, sbs);
}

/* search igps ---------------------------------------------------------------*/
static void searchigp(gtime_t time, const double *pos, const sbsion_t *ion,
                      const sbsigp_t **igp, double *x, double *y, int post)
{
  int i, latp[2], lonp[4];
  double lat = pos[0] * R2D, lon = pos[1] * R2D;
  const sbsigp_t *p;

  if (lon >= 180.0)
    lon -= 360.0;
  if (-55.0 <= lat && lat < 55.0)
  {
    latp[0] = (int)floor(lat / 5.0) * 5;
    latp[1] = latp[0] + 5;
    lonp[0] = lonp[1] = (int)floor(lon / 5.0) * 5;
    lonp[2] = lonp[3] = lonp[0] + 5;
    *x = (lon - lonp[0]) / 5.0;
    *y = (lat - latp[0]) / 5.0;
  }
  else
  {
    latp[0] = (int)floor((lat - 5.0) / 10.0) * 10 + 5;
    latp[1] = latp[0] + 10;
    lonp[0] = lonp[1] = (int)floor(lon / 10.0) * 10;
    lonp[2] = lonp[3] = lonp[0] + 10;
    *x = (lon - lonp[0]) / 10.0;
    *y = (lat - latp[0]) / 10.0;
    if (75.0 <= lat && lat < 85.0)
    {
      lonp[1] = (int)floor(lon / 90.0) * 90;
      lonp[3] = lonp[1] + 90;
    }
    else if (-85.0 <= lat && lat < -75.0)
    {
      lonp[0] = (int)floor((lon - 50.0) / 90.0) * 90 + 40;
      lonp[2] = lonp[0] + 90;
    }
    else if (lat >= 85.0)
    {
      for (i = 0; i < 4; i++)
        lonp[i] = (int)floor(lon / 90.0) * 90;
    }
    else if (lat < -85.0)
    {
      for (i = 0; i < 4; i++)
        lonp[i] = (int)floor((lon - 50.0) / 90.0) * 90 + 40;
    }
  }
  for (i = 0; i < 4; i++)
    if (lonp[i] == 180)
      lonp[i] = -180;
  for (i = 0; i <= MAXBAND; i++)
  {
    for (p = ion[i].igp; p < ion[i].igp + ion[i].nigp; p++)
    {
      if (p->t0.time == 0) continue;
      if (!post && (p->give < 1 || p->give > 15 ||
          timediff(time, p->t0) < -MAXSBSIONFUTURE ||
          timediff(time, p->t0) > MAXSBSIONAGE))
        continue;
      if (p->lat == latp[0] && p->lon == lonp[0] && p->give > 0)
        igp[0] = p;
      else if (p->lat == latp[1] && p->lon == lonp[1] && p->give > 0)
        igp[1] = p;
      else if (p->lat == latp[0] && p->lon == lonp[2] && p->give > 0)
        igp[2] = p;
      else if (p->lat == latp[1] && p->lon == lonp[3] && p->give > 0)
        igp[3] = p;
      if (igp[0] && igp[1] && igp[2] && igp[3])
        return;
    }
  }
}

/* sbas ionospheric delay correction -----------------------------------------*/
static int sbsioncorr_impl(gtime_t time, const nav_t *nav, const double *pos,
                      const double *azel, double *delay, double *var, int post)
{
  const double re = 6378.1363, hion = 350.0;
  int i, err = 0;
  double fp, posp[2], x = 0.0, y = 0.0, t, w[4] = {0};
  const sbsigp_t *igp[4] = {0}; /* {ws,wn,es,en} */

  *delay = *var = 0.0;
  if (pos[2] < -100.0 || azel[1] <= 0)
    return 1;

  fp = ionppp(pos, azel, re, hion, posp);
  searchigp(time, posp, nav->sbsion, igp, &x, &y, post);

  if (igp[0] && igp[1] && igp[2] && igp[3])
  {
    w[0] = (1.0 - x) * (1.0 - y);
    w[1] = (1.0 - x) * y;
    w[2] = x * (1.0 - y);
    w[3] = x * y;
  }
  else if (igp[0] && igp[1] && igp[2])
  {
    w[1] = y;
    w[2] = x;
    if ((w[0] = 1.0 - w[1] - w[2]) < 0.0)
      err = 1;
  }
  else if (igp[0] && igp[2] && igp[3])
  {
    w[0] = 1.0 - x;
    w[3] = y;
    if ((w[2] = 1.0 - w[0] - w[3]) < 0.0)
      err = 1;
  }
  else if (igp[0] && igp[1] && igp[3])
  {
    w[0] = 1.0 - y;
    w[3] = x;
    if ((w[1] = 1.0 - w[0] - w[3]) < 0.0)
      err = 1;
  }
  else if (igp[1] && igp[2] && igp[3])
  {
    w[1] = 1.0 - x;
    w[2] = 1.0 - y;
    if ((w[3] = 1.0 - w[1] - w[2]) < 0.0)
      err = 1;
  }
  else
    err = 1;

  if (err)
    return 0;

  for (i = 0; i < 4; i++)
  {
    if (!igp[i])
      continue;
    t = timediff(time, igp[i]->t0);
    *delay += w[i] * igp[i]->delay;
    if(post) {
      *var += w[i]*varicorr(igp[i]->give)*9E-8*fabs(t);
    } else {
      double a=fmax(0.0,t),base=varicorr(igp[i]->give),epsilon;
      const ionospp_sbas_realtime_t *m=&nav->realtime_sbas;
      if(m->enabled)a+=m->age_margin;
      if(a>MAXSBSIONAGE)return 0;
      if(m->enabled&&m->mt10_valid&&m->interval>0&&
         timediff(time,m->mt10_time)>=-MAXSBSIONFUTURE&&
         timediff(time,m->mt10_time)+m->age_margin<=360.0) {
        epsilon=m->step*floor(a/m->interval)+m->ramp*a;
        *var+=w[i]*(m->rss?base+epsilon*epsilon:
                    pow(sqrt(base)+epsilon,2));
      }else{
        /* Explicit non-PA engineering fallback, not broadcast MT10. */
        double sigma=sqrt(base)+SBS_IONO_SIGMA_GROWTH*a;
        *var+=w[i]*sigma*sigma;
      }
    }
  }
  *delay *= fp;
  *var *= fp * fp;

  return 1;
}

extern int sbsioncorr(gtime_t time, const nav_t *nav, const double *pos,
                      const double *azel, double *delay, double *var)
{ return sbsioncorr_impl(time,nav,pos,azel,delay,var,0); }
extern int sbsioncorr_post(gtime_t time, const nav_t *nav, const double *pos,
                      const double *azel, double *delay, double *var)
{ return sbsioncorr_impl(time,nav,pos,azel,delay,var,1); }
