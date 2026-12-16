#ifndef IONOSPP_PHONE_REPLAY_H
#define IONOSPP_PHONE_REPLAY_H

/* Replays the recorded ingress format used by the native comparison harness. */
static void quote(FILE*f,const char*s){fputc('"',f);for(;s&&*s;s++){if(*s=='"')fputc('"',f);fputc(*s=='\n'||*s=='\r'?' ':*s,f);}fputc('"',f);}
static int ji(const char *p,const char*end,const char*k){char key[128];snprintf(key,sizeof(key),"\"%s\":",k);const char *v=strstr(p,key);return v&&v<end?atoi(v+strlen(key)):0;}
static void plans(const char *json,char *out,int size,char *reason,int rsize){
 int used=0,counts[8]={0};out[0]=reason[0]=0;const char *p=json?json:"";
 while((p=strstr(p,"\"sv\":\""))){const char *end=strstr(p+7,"\"sv\":\"");if(!end)end=p+strlen(p);
  char sv[12]={0},a[8]={0},b[8]={0};sscanf(p,"\"sv\":\"%11[^\"]",sv);
  const char *q=strstr(p,"\"codes\":[");if(q&&q<end)sscanf(q,"\"codes\":[\"%7[^\"]\",\"%7[^\"]",a,b);
  if(ji(p,end,"plan_valid")){
   int n=snprintf(out+used,size-used,"%s%s:%s/%s:%d:%d:%d:%d",used?"|":"",sv,a,b,ji(p,end,"pair"),ji(p,end,"bias_source"),ji(p,end,"quality"),ji(p,end,"used"));
   if(n<0||n>=size-used){fprintf(stderr,"plan signature overflow\n");exit(20);}used+=n;
   int r=ji(p,end,"selection_reason");if(r>=0&&r<8)counts[r]++;
  }p+=7;
 }
 int at=0;for(int i=0;i<8;i++)if(counts[i])at+=snprintf(reason+at,rsize-at,"%s%d:%d",at?"|":"",i,counts[i]);
}
static int unpack(char*hex,unsigned char*d){int n=(int)strlen(hex)/2;for(int i=0;i<n;i++){unsigned x;if(sscanf(hex+i*2,"%2x",&x)!=1)exit(21);d[i]=(unsigned char)x;}return n;}
struct PhoneNav {
 int type, id, status, mid, sid, length;
 long long ns;
 unsigned long long sequence;
 unsigned char data[6000];
};

static bool read_phone_nav(const char *line, PhoneNav &message)
{
 char hex[12000];
 if (sscanf(line, "N %d %d %d %d %d %lld %llu %11999s", &message.type, &message.id,
     &message.status, &message.mid, &message.sid, &message.ns, &message.sequence, hex) != 8)
  return false;
 const size_t length = strlen(hex);
 if (length % 2 || strspn(hex, "0123456789abcdefABCDEF") != length) return false;
 message.length = unpack(hex, message.data);
 return true;
}

static bool recorded_clock_usable(int anchor_week, int week, double tow)
{
 return week >= 0 && std::abs(static_cast<long long>(week) - anchor_week) <= 1 &&
        std::isfinite(tow) && tow >= 0 && tow < 604800;
}

static int gps_lnav_products(const char *input_path, const char *output_path)
{
 const auto close_file = [](FILE *file) { fclose(file); };
 using File = std::unique_ptr<FILE, decltype(close_file)>;
 File in(fopen(input_path, "r"), close_file);
 if (!in) { perror(input_path); return 3; }
 File out(fopen(output_path, "wx"), close_file);
 if (!out) { perror(output_path); return 3; }
 ionospp::GpsLnavDecoder decoder;
 const ionospp::GpsLnavDecoder::EphemerisSink ephemeris = [&](const ionospp::LnavEphemeris &e) {
  fprintf(out.get(), "P %d %d %d %d %d %d %d %d", e.prn, e.week, e.iode, e.iodc,
          e.ura, e.health, e.code, e.flag);
  for (double value : e.fields) fprintf(out.get(), " %.17g", value);
  fputc('\n', out.get());
  return true;
 };
 const ionospp::GpsLnavDecoder::IonosphereSink ionosphere =
     [&](int prn, int week, double tow, const std::array<double, 8> &values) {
  fprintf(out.get(), "I 1 %d 0 %d %.17g", prn, week, tow);
  for (double value : values) fprintf(out.get(), " %.17g", value);
  fputc('\n', out.get());
  return true;
 };
 char line[16384];
 int anchor_week = -1;
 while (fgets(line, sizeof(line), in.get())) {
  int week;
  double tow;
  if (!strncmp(line, "CONFIG ", 7) && sscanf(line + 7, "%*f %*f %*d %d", &week) == 1) {
   anchor_week = week;
   decoder.set_clock(week, NAN);
  } else if (line[0] == 'C' && sscanf(line, "C %d %lf", &week, &tow) == 2 &&
             (anchor_week < 0 || recorded_clock_usable(anchor_week, week, tow))) {
   decoder.set_clock(week, tow);
  } else if (!strncmp(line, "N 257 ", 6)) {
   PhoneNav message;
   if (!read_phone_nav(line, message)) return 10;
   decoder.feed(message.id, message.status, message.data, message.length, ephemeris, ionosphere);
  }
 }
 const bool failed = ferror(in.get()) || ferror(out.get());
 return fclose(out.release()) || failed ? 5 : 0;
}

static void gps_ephemeris(char *line){
 int v[8];double p[23];char *save,*token=strtok_r(line," \n",&save);int n=0;
 while((token=strtok_r(NULL," \n",&save))){if(n<8)v[n]=atoi(token);else if(n<31)p[n-8]=atof(token);n++;}if(n!=31)exit(22);
 feed_gps_l1ca_ephemeris(v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],
 p[0],p[1],p[2],p[3],p[4],p[5],p[6],p[7],p[8],p[9],p[10],p[11],p[12],p[13],p[14],p[15],p[16],p[17],p[18],p[19],p[20],p[21],p[22]);
}
static int replay_phone(const char *input_path, const char *output_path, int limit, int mask)
{
 const auto close_file = [](FILE *file) { fclose(file); };
 using File = std::unique_ptr<FILE, decltype(close_file)>;
 File input(fopen(input_path,"r"),close_file);
 if(!input){perror(input_path);return 3;}
 File output(fopen(output_path,"wx"),close_file);
 if(!output){perror(output_path);return 3;}
 File rtcm(nullptr,close_file);
 FILE *in=input.get(),*out=output.get();
 char line[16384],profile[2048]="",tec[2048]="";double snr=25,elev=15;int mtk=0,week=2443,epochs=0;
 long long rtcm_offset=0,cutoff=0,clock_ns=0;double clock_tow=0;
 bool timed = false;
 int anchor_week = -1, ignored_clocks = 0;
 long long event_ns = 0, attached_ns = 0;
 const auto advance = [&](long long ns) {
  if (ns <= 0 || ns < event_ns) return false;
  event_ns = ns;
  return true;
 };
 ionospp::GpsLnavDecoder lnav, qzss_lnav(true);
 bool qzss_seen = false, sbas_seen = false;
 int navic_publications = 0;
 const ionospp::GpsLnavDecoder::EphemerisSink publish_ephemeris = [](const ionospp::LnavEphemeris &e) {
  const auto &p = e.fields;
  return feed_gps_l1ca_ephemeris(e.prn,e.week,e.iode,e.iodc,e.ura,e.health,e.code,e.flag,
      p[0],p[1],p[2],p[3],p[4],p[5],p[6],p[7],p[8],p[9],p[10],p[11],
      p[12],p[13],p[14],p[15],p[16],p[17],p[18],p[19],p[20],p[21],p[22]) != 0;
 };
 const ionospp::GpsLnavDecoder::IonosphereSink publish_ionosphere =
     [](int prn, int w, double tow, const std::array<double, 8> &p) {
  const bool ok = ionospp_ion_publish(1,ION_RECORD_KLOB,0,"LNAV",prn,gpst2time(w,tow),p.data(),8);
  if (ok)
   ionospp_android_nav_set_gps_ion(p.data());
  return ok;
 };
 const ionospp::GpsLnavDecoder::EphemerisSink publish_qzss_ephemeris = [](const ionospp::LnavEphemeris &e) {
  eph_t eph;
  return ionospp_qzss_lnav_ephemeris(e.prn,e.week,e.iode,e.iodc,e.ura,e.health,e.code,e.flag,
      e.fields.data(),&eph) && ionospp_android_nav_add_qzs_eph(&eph);
 };
 const ionospp::GpsLnavDecoder::IonosphereSink publish_qzss_ionosphere =
     [](int prn, int w, double tow, const std::array<double, 8> &p) {
  const bool ok = ionospp_ion_publish(SYS_QZS,ION_RECORD_KLOB,ION_REGION_WIDE,"LNAV",prn,gpst2time(w,tow),p.data(),8);
  if (ok) ionospp_android_nav_set_qzs_ion(p.data());
  return ok;
 };
 int models[]={0,1,2,13,15,9,10,11,12,14,5};
 int sys[MAXRAWSIG],sv[MAXRAWSIG],slot[MAXRAWSIG],code[MAXRAWSIG];
 double pr[MAXRAWSIG],phase[MAXRAWSIG],sb[MAXRAWSIG],ss[MAXRAWSIG];
 float cn[MAXRAWSIG],ps[MAXRAWSIG],dop[MAXRAWSIG],ds[MAXRAWSIG];unsigned char valid[MAXRAWSIG]={0};
  auto bias_context = std::make_unique<ionospp_raw_bias_t[]>(MAXRAWSIG);
 raw_bias_context=bias_context.get();
 init_global();ionospp_iflc_reset_selector_domain(IONOSPP_SPP_DOMAIN_REALTIME);g_realtime_batch_nav_capture=1;
 fputs("sequence,week,tow,model,success,status,failure,integrity,degradation,nsat,x,y,z,pdop,dof,if_class,if_delta,cpu_ms,rtcm_prefix_bytes,plans,selection_reasons,used_satellites,error,ion_trace,gim_trace\n",out);
 while(fgets(line,sizeof(line),in)){
  if (timed && ((attached_ns && strncmp(line,"PRODUCT ",8) && strncmp(line,"R ",2)) ||
                (cutoff && strncmp(line,"E ",2)))) return 15;
  if (!strcmp(line,"INGRESS 2\n") || !strcmp(line,"INGRESS 2\r\n")) {
   if (timed || epochs || event_ns) return 15;
   timed = true;
   continue;
  }
  if (timed && !strncmp(line,"AT ",3)) {
   if (sscanf(line+3,"%lld",&attached_ns)!=1 || !advance(attached_ns)) return 15;
   continue;
  }
  if(!strncmp(line,"PROFILE ",8)){
   const size_t length = strcspn(line+8,"\r\n");
   if (length >= sizeof(profile)) return 15;
   memcpy(profile,line+8,length);profile[length]=0;continue;
  }
  if(!strncmp(line,"CONFIG ",7)){
   const int fields=sscanf(line+7,"%lf %lf %d %d",&snr,&elev,&mtk,&week);
   if(timed && (fields!=4 || week<0 || week>=65536 || anchor_week>=0))return 15;
   anchor_week=week;lnav.set_clock(week,NAN);qzss_lnav.set_clock(week,NAN);continue;
  }
  if(!strncmp(line,"RTCM ",5)){line[strcspn(line,"\r\n")]=0;if(strcmp(line+5,"-")){rtcm.reset(fopen(line+5,"rb"));if(!rtcm)return 5;}continue;}
  if(!strncmp(line,"PRODUCT ",8)){
   if (timed && !attached_ns) return 15;
   attached_ns = 0;
   const size_t length = strcspn(line+8,"\r\n");
   if (length >= sizeof(tec)) return 15;
   memcpy(tec,line+8,length);tec[length]=0;continue;
  }
  if(!strncmp(line,"T ",2)){
   if (sscanf(line+1,"%lld",&cutoff)!=1 || (timed && !advance(cutoff))) return 15;
   continue;
  }
  if(line[0]=='R'){
   if (timed && !attached_ns) return 15;
   attached_ns = 0;
   long long target;if(sscanf(line+1,"%lld",&target)!=1)return 6;unsigned char buf[8192];if(!rtcm||target<rtcm_offset)return 6;
   while(rtcm_offset<target){int n=(int)fmin(sizeof(buf),target-rtcm_offset);if(fread(buf,1,n,rtcm.get())!=n)return 7;ionospp_rtcm_nav_feed(buf,n);rtcm_offset+=n;}continue;
  }
  if(line[0]=='C'){
   int n,ids[32],candidate_week;double hz[32],candidate_tow;long long candidate_ns;
   if(sscanf(line+1,"%d %lf %lld %d",&candidate_week,&candidate_tow,&candidate_ns,&n)!=4||n<0||n>32)return 8;
   for(int i=0;i<n;i++){if(!fgets(line,sizeof(line),in)||sscanf(line+1,"%d %lf",ids+i,hz+i)!=2)return 9;}
   if (timed && (!advance(candidate_ns) || anchor_week < 0)) return 15;
   if (timed && !recorded_clock_usable(anchor_week,candidate_week,candidate_tow)) {
    ++ignored_clocks;
    continue;
   }
   week=candidate_week;clock_tow=candidate_tow;clock_ns=candidate_ns;
   lnav.set_clock(week,clock_tow);
   qzss_lnav.set_clock(week,clock_tow);
   timeset(gpst2utc(gpst2time(week,clock_tow)));ionospp_glo_l1ca_update_context(week,clock_tow,ids,hz,n,clock_ns);continue;
  }
  if(line[0]=='N'){
   PhoneNav message;
   if(!read_phone_nav(line,message))return 10;
   auto &[type,id,status,mid,sid,len,ns,sequence,data] = message;
   if (timed && !advance(ns)) return 15;
   if(type==257 && timed)lnav.feed(id,status,data,len,publish_ephemeris,publish_ionosphere);
   else if(type==1025 && timed){
    qzss_seen=true;qzss_lnav.feed(id,status,data,len,publish_qzss_ephemeris,publish_qzss_ionosphere,sid);
   }
   else if(type==258||type==259)ionospp_gps_cnav_feed(id,type,status,data,len,ns);
   else if(type==260)ionospp_gps_cnav2_feed(id,sid,data,len,ns);
   else if(type==1537)ionospp_gal_inav_feed(id,status,mid,sid,data,len,ns);
   else if(type==1538)ionospp_gal_fnav_feed(id,status,mid,sid,data,len,ns);
   else if(type==769)ionospp_glo_l1ca_feed(id,status,mid,sid,data,len,ns);
   else if(type==1281||type==1282)ionospp_bds_d1d2_feed_with_profile(id,type,status,mid,sid,data,len,ns,mtk);
   else if(type==1283||type==1284)ionospp_bds_cnav_feed(id,type,status,mid,sid,data,len,ns);
   else if(timed && (type==1793 || type==1794) && clock_ns && ns>=clock_ns && ns-clock_ns<=10000000000LL){
    const auto reference = timeadd(gpst2time(week,clock_tow),(ns-clock_ns)*1e-9);
    if (ionospp::feed_navic_l5(id,status,sid,data,len,ns,reference)==2) ++navic_publications;
   }
   else if((type==513||(!timed&&type==1793))&&clock_ns&&ns>=clock_ns&&ns-clock_ns<=10000000000LL){
    double tow=clock_tow+(ns-clock_ns)*1e-9;int w=week;if(tow>=604800){tow-=604800;w++;}
    sbas_seen=true;
    ionospp_sbas_pool_feed_ex(id,status,sid,data,len,w,tow,ns,sequence,1,IONOSPP_SBAS_TIME_RECEPTION,-1);
   }continue;
  }
  if(line[0]=='P'){if(timed)return 15;gps_ephemeris(line);continue;}
  if(line[0]=='I'){
   if(timed)return 15;
   int sy,id,region,w;double tow,p[8];if(sscanf(line+1,"%d %d %d %d %lf %lf %lf %lf %lf %lf %lf %lf %lf",&sy,&id,&region,&w,&tow,p,p+1,p+2,p+3,p+4,p+5,p+6,p+7)!=13)return 11;
   if(ionospp_ion_publish(sy,ION_RECORD_KLOB,region,"LNAV",id,gpst2time(w,tow),p,8))ionospp_android_nav_set_gps_ion(p);continue;
  }
  if(line[0]!='E')continue;
  if(timed && !cutoff)return 15;
  cutoff = 0;
  int sequence,w,n,segment,refsys,refcode;long long tn,fb,utc;double tow,bn,refhz,seed[3];char hash[128];
  if(sscanf(line,"E %d %d %lf %d %lld %lld %lf %d %d %d %lf %lf %lf %lf %127s %lld",&sequence,&w,&tow,&n,&tn,&fb,&bn,&segment,&refsys,&refcode,&refhz,seed,seed+1,seed+2,hash,&utc)!=16||n<1||n>MAXRAWSIG)return 12;
  raw_bias_count=n;
  uint64_t observation_hash=UINT64_C(0xcbf29ce484222325);
  for(int k=0;k<n;k++){
   double pp,cc,dd,unc;int present;ionospp_raw_bias_t *b=raw_bias_context+k;memset(b,0,sizeof(*b));
   int used=0;
   if(!fgets(line,sizeof(line),in)||sscanf(line,"S %d %d %d %d %lf %lf %lf %lf %lf %lf %lf %lf %d %lf %lf %lf%n",sys+k,sv+k,slot+k,code+k,pr+k,&pp,&cc,&b->signal_hz,&b->full,&b->full_sigma,&b->satellite,&b->satellite_sigma,&present,phase+k,&dd,&unc,&used)!=16)return 13;
   ps[k]=pp;cn[k]=cc;dop[k]=dd;ds[k]=unc;b->present=present;b->metadata=1;b->ref_sys=ionospp_android_const_to_sys(refsys);b->ref_code=refcode;b->ref_hz=refhz;b->segment=segment;b->profile=ionospp_bias_profile(profile);
   b->pstd_state=isfinite(pp)&&pp>=0?2:3;b->pstd=(float)pp;sb[k]=ss[k]=NAN;
   if(timed){
    int state, flag, isb;
    if(sscanf(line+used,"%d %f %lf %lf %d %d %lf %lf",&state,&b->alignment_std,
       &b->raw_time_offset_ns,&b->raw_rate_mps,&flag,&isb,sb+k,ss+k)!=8 ||
       state<0||state>3||flag<0||flag>2||isb<0||isb>1)return 13;
    b->pstd_state=state;b->alignment_flags=flag;valid[k]=isb;
    for (uint32_t value : {sys[k],sv[k],slot[k],code[k]})
     for (int shift=0;shift<32;shift+=8) {
      observation_hash ^= (value >> shift) & 255;
      observation_hash *= UINT64_C(0x100000001b3);
     }
   }
  }
  if(timed){
   char actual[17];snprintf(actual,sizeof(actual),"%llx",static_cast<unsigned long long>(observation_hash));
   if(strcmp(hash,actual)){
    fprintf(stderr,"Observation identity mismatch at epoch %d\n",sequence);
    return 16;
   }
  }
  timeset(gpst2utc(gpst2time(w,tow)));free_realtime_obs_snapshot();free_realtime_nav_snapshot();
  for(int m=0;m<11;m++)if(mask&(1<<models[m])){
   init_global();clock_t start=clock();SppResult r={0};int ok=run_spp_from_raw("",models[m],"",tec,"",tn,fb,bn,sys,sv,slot,pr,phase,dop,ds,cn,ps,sb,ss,valid,refsys,seed,snr,elev,code,n,&r);
   double ms=1000.*(clock()-start)/CLOCKS_PER_SEC;char signature[12000],reasons[256];plans(r.signal_diagnostics,signature,sizeof(signature),reasons,sizeof(reasons));
   fprintf(out,"%d,%d,%.12f,%d,%d,%d,%d,%d,%d,%d,%.9f,%.9f,%.9f,%.6f,%d,%d,%.6f,%.6f,%lld,",sequence,w,tow,models[m],ok,ok?REALTIME_MODEL_SUCCESS:realtime_model_failure_status(&r),r.failure_code,r.integrity_status,r.degradation_reasons,r.nsat,r.x,r.y,r.z,r.pdop,r.residual_dof,r.if_sf_classification,r.if_sf_delta_m,ms,rtcm_offset);
   quote(out,signature);fputc(',',out);quote(out,reasons);fputc(',',out);quote(out,r.used_satellites);fputc(',',out);quote(out,r.error_msg);fputc(',',out);quote(out,r.ion_input_trace);fputc(',',out);quote(out,r.gim_trace);fputc('\n',out);free_result_extras(&r);
  }
  if(++epochs%100==0){printf("epochs=%d sequence=%d\n",epochs,sequence);fflush(stdout);fflush(out);}if(limit&&epochs>=limit)break;
 }
  const bool io_failed = ferror(in) || ferror(out);
 free_realtime_obs_snapshot();free_realtime_nav_snapshot();raw_bias_context=nullptr;
 init_global();
 if(fclose(output.release()) || io_failed || epochs == 0 || (timed && (attached_ns || cutoff)))return 14;
 if(timed)printf("Ignored out-of-range clock contexts=%d\n",ignored_clocks);
 if(qzss_seen)printf("%s\n",qzss_lnav.summary().c_str());
 if(navic_publications)printf("NavIC L5 ephemeris publications=%d\n",navic_publications);
 if(sbas_seen){
  char summary[1024];ionospp_sbas_pool_get_summary(summary,sizeof(summary));printf("%s\n",summary);
 }
 printf("PASS recorded phone replay epochs=%d\n",epochs);return 0;
}

#endif
