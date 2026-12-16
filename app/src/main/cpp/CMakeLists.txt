cmake_minimum_required(VERSION 3.22.1)
project(ionospp LANGUAGES CXX)

set_source_files_properties(ionospp_android_nav_clock.cpp ionospp_post_analysis_jni.cpp
    ionospp_raw_epoch_jni.cpp PROPERTIES COMPILE_OPTIONS "-ffp-contract=off")

add_library(ionospp SHARED
    spp.cpp
    ionospp_spp_integrity.cpp
    ionospp_iflc.cpp
    ionospp_spp_variance.cpp
    ionospp_roti.cpp
    ionospp_roti_qc.cpp
    ionospp_roti_test.cpp
    ionospp_signal_bias.cpp
    ionospp_ion_records.cpp
    ionospp_nav_quality.cpp
    ionospp_receiver_bias.cpp
    ionospp_gnss_common.cpp
    myMath.cpp
    myStr.cpp
    common.cpp
    brdceph.cpp
    ionospp_preceph.cpp
    ionospp_roti_precise.cpp
    bdgim.cpp
    bds_b1i.cpp
    nequick.cpp
    ntcmg.cpp
    sbas.cpp
    ionex.cpp
    cnav.cpp
    rinex.cpp
    ionospp_crx2rnx.cpp
    ionospp_rinex_preprocess.cpp
    ionospp_jni.cpp
    ntrip_rtcm_monitor.cpp
    rtcm_min.cpp
    rtcm3.cpp
    ionospp_rtcm_nav.cpp
    ionospp_android_nav.cpp
    ionospp_sbas_pool.cpp
    ionospp_gal_inav.cpp
    ionospp_gal_fnav.cpp
    ionospp_observation.cpp
    ionospp_observation_metadata.cpp
    ionospp_modern_nav.cpp
    ionospp_single_frequency.cpp
    ionospp_gal_fec.cpp
    ionospp_rinex_writer.cpp
    ionospp_bds_d1d2.cpp
    ionospp_bds_cnav.cpp
    ionospp_glo_l1ca.cpp
    ionospp_qzss.cpp
    ionospp_bdgim_pool.cpp
    ionospp_gim_cache.cpp
    rtcm_rinex_logger.cpp
    ionospp_roti_cycle_slip.cpp
    ionospp_raw_range.cpp
    ionospp_raw_epoch.cpp
    ionospp_raw_epoch_jni.cpp
    ionospp_realtime_admission.cpp
    ionospp_realtime_admission_jni.cpp
    ionospp_gps_lnav.cpp
    ionospp_gps_lnav_jni.cpp
    ionospp_android_nav_clock.cpp
    ionospp_navic_l5.cpp
    ionospp_navic_l5_jni.cpp
    ionospp_android_device_jni.cpp
    ionospp_post_analysis_jni.cpp
    ionospp_research_text.cpp
    ionospp_post_file_matcher.cpp
    ionospp_observation_seal_jni.cpp
    ionospp_sha256.cpp
    ionospp_roti_batch_jni.cpp
    ionospp_rt_gim_product.cpp
    ionospp_ntrip_ingress.cpp
    ionospp_android_solver.cpp
)
target_compile_features(ionospp PRIVATE cxx_std_17)
set_target_properties(ionospp PROPERTIES CXX_STANDARD_REQUIRED ON)
target_compile_definitions(ionospp PRIVATE
    ANDROID _CRT_SECURE_NO_WARNINGS _POSIX_C_SOURCE=200809L
    ENAGLO ENAGAL ENAQZS ENACMP ENAIRN IONOSPP_ANDROID_CPP_SOLVER
)

# Keep the native kernels optimized in debuggable research builds.
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    target_compile_options(ionospp PRIVATE -O2 -Wframe-larger-than=32768)
endif()

target_link_libraries(ionospp PRIVATE android log m z)
