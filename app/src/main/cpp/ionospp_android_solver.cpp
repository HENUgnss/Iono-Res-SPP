#include <android/log.h>
#include <dirent.h>
#include <strings.h>

#include "ionospp_gnss.h"
#include "common.h"
#include "cnav.h"
#include "bds_b1i.h"
#include "ionospp_android_nav.h"
#include "ionospp_bdgim_pool.h"
#include "ionospp_gim_cache.h"
#include "ionospp_ion_records.h"
#include "ionospp_observation.h"
#include "ionospp_observation_metadata.h"
#include "ionospp_receiver_bias.h"
#include "ionospp_iflc.h"
#include "ionospp_rinex_preprocess.h"
#include "ionospp_roti.h"
#include "ionospp_rtcm_nav.h"
#include "ionospp_sbas_pool.h"
#include "ionospp_spp_integrity.h"
#include "ionospp_spp_outcome.h"

#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, "IonoSpp", __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "IonoSpp", __VA_ARGS__)

extern "C" int spp_debug_dump_enabled(void);
extern "C" void spp_debug_append_line(const char *line);

#define IONOSPP_DRIVER_IMPLEMENTATION
#include "ionospp_post_state.h"
#include "ionospp_realtime_state.h"
#include "ionospp_post_support.h"
#include "ionospp_post_single.h"
#include "ionospp_post_batch.h"
#include "ionospp_realtime_solve.h"
#include "ionospp_realtime_batch.h"
