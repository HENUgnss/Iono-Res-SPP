#include "ionospp_realtime_admission.h"

#include <jni.h>
#include <algorithm>
#include <limits>
#include <new>
#include <vector>
#include <unordered_set>

#include "ionospp_gnss.h"

extern "C" void ionospp_commit_verified_realtime_seeds(const int *models, const double *positions, int count);

namespace {
ionospp::RealtimeAdmission *state(jlong handle)
{
    return reinterpret_cast<ionospp::RealtimeAdmission *>(static_cast<uintptr_t>(handle));
}

std::string string_value(JNIEnv *env, jstring value)
{
    if (!value) return {};
    const char *chars = env->GetStringUTFChars(value, nullptr);
    if (!chars) return {};
    std::string result(chars);
    env->ReleaseStringUTFChars(value, chars);
    return result;
}
}

extern "C" JNIEXPORT jlong JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_create(JNIEnv *, jclass)
{
    return reinterpret_cast<uintptr_t>(new (std::nothrow) ionospp::RealtimeAdmission());
}

extern "C" JNIEXPORT jbooleanArray JNICALL
Java_com_ionores_spp_IonoSppNative_evaluateVerifiedRealtimeResults(JNIEnv *env, jclass,
    jintArray model_ids, jintArray model_statuses, jobjectArray rows, jboolean commit)
{
    if (!model_ids || !model_statuses || !rows) return nullptr;
    const auto size = env->GetArrayLength(rows);
    if (size > 16 || env->GetArrayLength(model_ids) != size ||
        env->GetArrayLength(model_statuses) != size) return nullptr;
    if (size == 0) return env->NewBooleanArray(0);
    jint models[16], statuses[16];
    env->GetIntArrayRegion(model_ids, 0, size, models);
    env->GetIntArrayRegion(model_statuses, 0, size, statuses);
    if (env->ExceptionCheck()) return nullptr;
    const auto type = env->FindClass("com/ionores/spp/SppResult");
    if (!type) return nullptr;
    const auto integrity = env->GetFieldID(type, "integrityStatus", "I");
    const auto failure = env->GetFieldID(type, "failureCode", "I");
    const auto error = env->GetFieldID(type, "errorMsg", "Ljava/lang/String;");
    const auto x = env->GetFieldID(type, "x", "D");
    const auto y = env->GetFieldID(type, "y", "D");
    const auto z = env->GetFieldID(type, "z", "D");
    if (env->ExceptionCheck()) return nullptr;
    int committed_models[16], count = 0;
    double positions[16*3];
    jboolean eligible[16]{};
    for (jsize i = 0; i < size; ++i) {
        if (statuses[i] != 1) continue; // REALTIME_MODEL_SUCCESS
        auto row = env->GetObjectArrayElement(rows, i);
        if (!row) continue;
        const auto quality = env->GetIntField(row, integrity);
        const auto message = static_cast<jstring>(env->GetObjectField(row, error));
        if ((quality == SPP_INTEGRITY_MONITORED || quality == SPP_INTEGRITY_ROBUST) &&
            env->GetIntField(row, failure) == 0 && (!message || env->GetStringLength(message) == 0)) {
            eligible[i] = JNI_TRUE;
            committed_models[count] = models[i];
            positions[3*count] = env->GetDoubleField(row, x);
            positions[3*count+1] = env->GetDoubleField(row, y);
            positions[3*count+2] = env->GetDoubleField(row, z);
            ++count;
        }
        if (message) env->DeleteLocalRef(message);
        env->DeleteLocalRef(row);
        if (env->ExceptionCheck()) return nullptr;
    }
    auto result = env->NewBooleanArray(size);
    if (!result) return nullptr;
    env->SetBooleanArrayRegion(result, 0, size, eligible);
    if (env->ExceptionCheck()) return nullptr;
    if (commit && count) ionospp_commit_verified_realtime_seeds(committed_models, positions, count);
    return result;
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_destroy(JNIEnv *, jclass, jlong handle)
{
    delete state(handle);
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_resetNative(JNIEnv *, jclass, jlong handle)
{
    *state(handle) = {};
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_firstInBucketNative(JNIEnv *, jclass, jlong handle,
    jlong time_ns, jlong full_bias_ns, jdouble bias_ns, jlong interval_ms)
{
    return state(handle)->first_in_bucket(time_ns, full_bias_ns, bias_ns, interval_ms);
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_observeSatellitesNative(JNIEnv *, jclass, jlong handle, jint count)
{
    return state(handle)->observe_satellites(count);
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_offerNative(JNIEnv *, jclass, jlong handle)
{
    return state(handle)->offer();
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_finishSolveNative(JNIEnv *, jclass, jlong handle)
{
    return state(handle)->finish_solve();
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_busyNative(JNIEnv *, jclass, jlong handle)
{
    return state(handle)->busy();
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_beginSolveNative(JNIEnv *env, jclass,
    jlong handle, jint clock_segment, jdouble x, jdouble y, jdouble z)
{
    const auto seed = state(handle)->begin_solve(clock_segment, {x, y, z});
    const jdouble values[] = {seed.position[0], seed.position[1], seed.position[2],
                              seed.reset_solver ? 1.0 : 0.0};
    jdoubleArray result = env->NewDoubleArray(4);
    if (result) env->SetDoubleArrayRegion(result, 0, 4, values);
    return result;
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_recordResultsNative(JNIEnv *env, jclass,
    jlong handle, jboolean strict, jint primary, jintArray models, jbooleanArray eligible,
    jdoubleArray coordinates, jobjectArray excluded)
{
    const int count = env->GetArrayLength(models);
    if (count < 0 || count > 64 || env->GetArrayLength(eligible) != count ||
        env->GetArrayLength(coordinates) != count * 3 ||
        env->GetArrayLength(excluded) != count) return;
    std::vector<jint> ids(count);
    std::vector<jboolean> ok(count);
    std::vector<jdouble> xyz(count * 3);
    if (count) {
        env->GetIntArrayRegion(models, 0, count, ids.data());
        env->GetBooleanArrayRegion(eligible, 0, count, ok.data());
        env->GetDoubleArrayRegion(coordinates, 0, count * 3, xyz.data());
    }
    if (env->ExceptionCheck()) return;
    std::vector<ionospp::RealtimeOutcome> outcomes;
    outcomes.reserve(count);
    for (int i = 0; i < count; ++i) {
        auto value = static_cast<jstring>(env->GetObjectArrayElement(excluded, i));
        if (env->ExceptionCheck()) return;
        auto ids_text = string_value(env, value);
        if (value) env->DeleteLocalRef(value);
        if (env->ExceptionCheck()) return;
        outcomes.push_back({ids[i], ok[i] != JNI_FALSE,
            {xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]}, std::move(ids_text)});
    }
    state(handle)->record_results(strict != JNI_FALSE, primary, outcomes);
}

extern "C" JNIEXPORT jlongArray JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_quarantinedNative(JNIEnv *env, jclass, jlong handle)
{
    const auto keys = state(handle)->quarantined();
    const std::vector<jlong> values(keys.begin(), keys.end());
    jlongArray result = env->NewLongArray(values.size());
    if (result && !values.empty()) env->SetLongArrayRegion(result, 0, values.size(), values.data());
    return result;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_navigationReady(JNIEnv *env, jclass, jstring summary)
{
    return ionospp::realtime_navigation_ready(string_value(env, summary));
}

extern "C" JNIEXPORT jobjectArray JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_preflightNative(JNIEnv *env, jclass, jintArray model_ids,
    jboolean rinex, jboolean cnav, jboolean ionex, jstring summary, jboolean attempt_gps)
{
    const int count = env->GetArrayLength(model_ids);
    if (count < 0 || count > 64) return nullptr;
    std::vector<jint> models(count);
    if (count) env->GetIntArrayRegion(model_ids, 0, count, models.data());
    const auto text = string_value(env, summary);
    if (env->ExceptionCheck()) return nullptr;
    jclass string = env->FindClass("java/lang/String");
    if (!string) return nullptr;
    jobjectArray result = env->NewObjectArray(count, string, nullptr);
    if (!result) return nullptr;
    for (int i = 0; i < count; ++i) {
        // For GPSK the frozen native batch is authoritative about causal ionosphere input.
        if (attempt_gps && models[i] == IONOOPT_KLOBUCHAR) continue;
        const char *reason = ionospp::realtime_model_preflight(models[i], rinex, cnav, ionex, text);
        if (*reason) {
            jstring value = env->NewStringUTF(reason);
            if (!value) return nullptr;
            env->SetObjectArrayElement(result, i, value);
            env->DeleteLocalRef(value);
            if (env->ExceptionCheck()) return nullptr;
        }
    }
    return result;
}

extern "C" JNIEXPORT jintArray JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_selectModels(JNIEnv *env, jclass, jint primary,
    jintArray requested, jboolean multi)
{
    const jsize count = multi && requested ? env->GetArrayLength(requested) : 0;
    std::vector<jint> ids(count);
    if (count) env->GetIntArrayRegion(requested, 0, count, ids.data());
    if (env->ExceptionCheck()) return nullptr;
    const auto selected = ionospp::realtime_model_selection(primary, ids, multi != JNI_FALSE);
    jintArray result = env->NewIntArray(selected.size());
    if (result) env->SetIntArrayRegion(result, 0, selected.size(), selected.data());
    return result;
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_gpsTime(JNIEnv *env, jclass,
    jlong time_ns, jlong full_bias_ns, jdouble bias_ns)
{
    ionospp::RealtimeGpsTime time;
    if (!ionospp::realtime_gps_time(time_ns, full_bias_ns, bias_ns, time)) return nullptr;
    const jdouble values[] = {static_cast<double>(time.week), time.tow};
    jdoubleArray result = env->NewDoubleArray(2);
    if (result) env->SetDoubleArrayRegion(result, 0, 2, values);
    return result;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_warmupRemaining(JNIEnv *, jclass, jint ready,
                                                          jint target)
{
    const int warmup = std::max(1, target);
    return ready >= 0 && ready < warmup ? warmup - ready : 0;
}

extern "C" JNIEXPORT jlong JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_latencyDeadline(JNIEnv *, jclass, jlong received,
                                                          jlong budget_ms)
{
    if (received <= 0) return 0;
    constexpr jlong nanos_per_ms = 1000000;
    constexpr jlong maximum = std::numeric_limits<jlong>::max();
    const jlong budget = std::max<jlong>(1, budget_ms);
    return budget > (maximum - received) / nanos_per_ms
            ? maximum : received + budget * nanos_per_ms;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_latencyExceeded(JNIEnv *, jclass, jlong start,
                                                          jlong end, jlong budget_ms)
{
    constexpr jlong nanos_per_ms = 1000000;
    return start > 0 && end >= start &&
        (end - start - 1) / nanos_per_ms >= std::max<jlong>(1, budget_ms);
}

extern "C" JNIEXPORT jintArray JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_runnableIndexes(JNIEnv *env, jclass, jint count,
                                                          jobjectArray failures)
{
    if (count < 0 || (failures && env->GetArrayLength(failures) != count)) return nullptr;
    std::vector<jint> indexes;
    for (jint i = 0; i < count; ++i) {
        const auto value = failures ? static_cast<jstring>(env->GetObjectArrayElement(failures, i)) : nullptr;
        if (env->ExceptionCheck()) return nullptr;
        if (!value || !env->GetStringLength(value)) indexes.push_back(i);
        if (value) env->DeleteLocalRef(value);
    }
    const auto result = env->NewIntArray(indexes.size());
    if (result && !indexes.empty()) env->SetIntArrayRegion(result, 0, indexes.size(), indexes.data());
    return result;
}

namespace {
const char *model_error(std::string text, const char *fallback)
{
    for (auto &c : text) if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
    const auto has = [&](const char *fragment) { return text.find(fragment) != std::string::npos; };
    const char *error = nullptr;
    if (has("ephemeris")) error = "EPHEMERIS_UNAVAILABLE";
    else if (has("bdgim") || has("cnav")) error = "BDGIM_INPUT_UNAVAILABLE";
    else if (has("ionex") || (has("rt-gim") &&
             (has("unavailable") || has("not ready") || has("missing")))) error = "IONEX_UNAVAILABLE";
    else if (has("sbas")) error = "SBAS_INPUT_UNAVAILABLE";
    else if (has("satellite")) error = "INSUFFICIENT_SATELLITES";
    else if (has("chi-square")) error = "QUALITY_CHI_SQUARE";
    else if (has("busy")) error = "ENGINE_BUSY";
    return error ? error : fallback;
}

constexpr char outcome_type[] = "com/ionores/spp/RealtimeSppEngine$ModelOutcome";
constexpr char result_type[] = "com/ionores/spp/SppResult";
constexpr char result_signature[] = "Lcom/ionores/spp/SppResult;";
constexpr char status_type[] = "com/ionores/spp/RealtimeSppEngine$ModelStatus";
constexpr char status_signature[] = "Lcom/ionores/spp/RealtimeSppEngine$ModelStatus;";
constexpr char state_type[] = "com/ionores/spp/RealtimeSppEngine$State";
constexpr char state_signature[] = "Lcom/ionores/spp/RealtimeSppEngine$State;";
constexpr char string_signature[] = "Ljava/lang/String;";
constexpr jint model_success = 1, model_input_unavailable = 3;

jobject enum_value(JNIEnv *env, jclass type, const char *signature, const char *name)
{
    const auto id = env->GetStaticFieldID(type, name, signature);
    return id ? env->GetStaticObjectField(type, id) : nullptr;
}

const char *failure_name(jint code)
{
    switch (code) {
        case SPP_FAILURE_NO_EPHEMERIS: return "NO_EPHEMERIS";
        case SPP_FAILURE_INSUFFICIENT_OBSERVATIONS: return "INSUFFICIENT_OBSERVATIONS";
        case SPP_FAILURE_UNDERDETERMINED: return "UNDERDETERMINED";
        case SPP_FAILURE_NO_REDUNDANCY: return "NO_REDUNDANCY";
        case SPP_FAILURE_LSQ_SINGULAR: return "LSQ_SINGULAR";
        case SPP_FAILURE_ITERATION_DIVERGED: return "ITERATION_DIVERGED";
        case SPP_FAILURE_GLOBAL_TEST_FAILED: return "GLOBAL_TEST_FAILED";
        case SPP_FAILURE_PDOP_EXCEEDED: return "PDOP_EXCEEDED";
        case SPP_FAILURE_ROBUST_EXHAUSTED: return "ROBUST_EXHAUSTED";
        case SPP_FAILURE_IF_NO_PAIR: return "NO_USABLE_IF_PAIR";
        case SPP_FAILURE_IF_VARIANCE_INVALID: return "IF_VARIANCE_INVALID";
        case SPP_FAILURE_IF_SF_INCONSISTENT: return "IF_SF_INCONSISTENT";
        case SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE: return "IONO_PRODUCT_UNAVAILABLE";
        case SPP_FAILURE_ENGINE_BUSY: return "ENGINE_BUSY";
        case SPP_FAILURE_DETECTED_NOT_IDENTIFIABLE: return "DETECTED_NOT_IDENTIFIABLE";
        default: return "";
    }
}

const char *solution_quality(bool success, jint integrity, jint degradation)
{
    if (!success) return "FAILED";
    if (degradation & (1 << 6)) return "DEGRADED_IONOSPHERE_INPUT";
    if (integrity == SPP_INTEGRITY_ROBUST) return "OK_ROBUST";
    if (integrity == SPP_INTEGRITY_MONITORED) return "OK_MONITORED";
    return "DEGRADED_UNMONITORED";
}

struct RealtimeResultFields {
    jclass type;
    jfieldID failure, integrity, degradation, message, sequence, source_mask;
    explicit RealtimeResultFields(JNIEnv *env) : type(env->FindClass(result_type))
    {
        failure = env->GetFieldID(type, "failureCode", "I");
        integrity = env->GetFieldID(type, "integrityStatus", "I");
        degradation = env->GetFieldID(type, "degradationReasons", "I");
        message = env->GetFieldID(type, "errorMsg", string_signature);
        sequence = env->GetFieldID(type, "navSnapshotSequence", "I");
        source_mask = env->GetFieldID(type, "navSourceMask", "I");
    }
    const char *quality(JNIEnv *env, jobject row, bool success) const
    {
        return solution_quality(success, env->GetIntField(row, integrity),
                                env->GetIntField(row, degradation));
    }
};

struct ModelFields {
    jclass type;
    jfieldID model, status, native_ok, elapsed, result, error, eligible, quality;
    explicit ModelFields(JNIEnv *env) : type(env->FindClass(outcome_type))
    {
        model = env->GetFieldID(type, "modelId", "I");
        status = env->GetFieldID(type, "status", status_signature);
        native_ok = env->GetFieldID(type, "nativeOk", "I");
        elapsed = env->GetFieldID(type, "elapsedMs", "J");
        result = env->GetFieldID(type, "result", result_signature);
        error = env->GetFieldID(type, "errorCode", string_signature);
        eligible = env->GetFieldID(type, "integrityEligible", "Z");
        quality = env->GetFieldID(type, "solutionQuality", string_signature);
    }
};

void put_text(JNIEnv *env, jobject object, jfieldID field, const char *value)
{
    const auto str = env->NewStringUTF(value);
    if (!str) return;
    env->SetObjectField(object, field, str);
    env->DeleteLocalRef(str);
}
}

extern "C" JNIEXPORT jobjectArray JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_mergeResults(JNIEnv *env, jclass,
    jintArray selected, jintArray runnable, jobjectArray failures, jobjectArray results,
    jintArray statuses, jlongArray elapsed, jbooleanArray eligible)
{
    if (!selected || !runnable || !results || !statuses || !elapsed || !eligible) {
        env->ThrowNew(env->FindClass("java/lang/IllegalArgumentException"), "Missing realtime result arrays");
        return nullptr;
    }
    const auto count = env->GetArrayLength(selected);
    const auto solved = env->GetArrayLength(runnable);
    if (count > 16 || solved > count || (failures && env->GetArrayLength(failures) != count) ||
        env->GetArrayLength(results) != solved || env->GetArrayLength(statuses) != solved ||
        env->GetArrayLength(elapsed) != solved || env->GetArrayLength(eligible) != solved) {
        env->ThrowNew(env->FindClass("java/lang/IllegalArgumentException"), "Invalid realtime result dimensions");
        return nullptr;
    }
    jint ids[16], run_ids[16], native_status[16];
    jlong elapsed_ms[16];
    jboolean can_seed[16];
    env->GetIntArrayRegion(selected, 0, count, ids);
    env->GetIntArrayRegion(runnable, 0, solved, run_ids);
    env->GetIntArrayRegion(statuses, 0, solved, native_status);
    env->GetLongArrayRegion(elapsed, 0, solved, elapsed_ms);
    env->GetBooleanArrayRegion(eligible, 0, solved, can_seed);
    if (env->ExceptionCheck()) return nullptr;

    const ModelFields model(env);
    const RealtimeResultFields result(env);
    const auto status_class = env->FindClass(status_type);
    const auto success = enum_value(env, status_class, status_signature, "SUCCESS");
    const auto unavailable = enum_value(env, status_class, status_signature, "INPUT_UNAVAILABLE");
    const auto failed = enum_value(env, status_class, status_signature, "SOLVE_FAILED");
    const auto outcome_ctor = env->GetMethodID(model.type, "<init>", "()V");
    const auto result_ctor = env->GetMethodID(result.type, "<init>", "()V");
    const auto stage = env->GetFieldID(result.type, "failureStage", "I");
    const auto trace = env->GetFieldID(result.type, "ionInputTrace", string_signature);
    if (env->ExceptionCheck()) return nullptr;
    const auto outcomes = env->NewObjectArray(count, model.type, nullptr);
    if (!outcomes) return nullptr;
    for (jsize i = 0; i < count; ++i) {
        if (env->PushLocalFrame(12) < 0) return nullptr;
        const auto outcome = env->NewObject(model.type, outcome_ctor);
        const auto index = std::find(run_ids, run_ids + solved, ids[i]) - run_ids;
        const bool ran = index < solved;
        const bool ok = ran && native_status[index] == model_success;
        const bool missing = !ran || native_status[index] == model_input_unavailable;
        const auto row = ran ? env->GetObjectArrayElement(results, index)
                             : env->NewObject(result.type, result_ctor);
        if (!outcome || !row) {
            env->PopLocalFrame(nullptr);
            return nullptr;
        }
        if (!ran) {
            const auto reason = failures ? static_cast<jstring>(env->GetObjectArrayElement(failures, i)) : nullptr;
            const auto text = string_value(env, reason);
            env->SetIntField(row, stage, SPP_STAGE_IONOSPHERE);
            env->SetIntField(row, result.failure, SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE);
            env->SetIntField(row, result.integrity, SPP_INTEGRITY_FAILED);
            if (reason) env->SetObjectField(row, result.message, reason);
            else put_text(env, row, result.message, "model input unavailable");
            if (text.find("ionosphere") != std::string::npos)
                put_text(env, row, trace, ("state=MISSING " + text).c_str());
        }
        const jint code = env->GetIntField(row, result.failure);
        const auto message = static_cast<jstring>(env->GetObjectField(row, result.message));
        const bool numerical = code == SPP_FAILURE_NONE && (!message || env->GetStringLength(message) == 0);
        env->SetIntField(outcome, model.model, ids[i]);
        env->SetObjectField(outcome, model.result, row);
        env->SetObjectField(outcome, model.status, ok ? success : missing ? unavailable : failed);
        env->SetIntField(outcome, model.native_ok, ok);
        if (ran) env->SetLongField(outcome, model.elapsed, elapsed_ms[index]);
        env->SetBooleanField(outcome, model.eligible, ran && can_seed[index]);
        put_text(env, outcome, model.quality, result.quality(env, row, numerical));
        const auto error = ok ? "" : code != SPP_FAILURE_NONE ? failure_name(code) :
            model_error(string_value(env, message), missing ? "INPUT_UNAVAILABLE" : "SOLVE_FAILED");
        put_text(env, outcome, model.error, error);
        env->SetObjectArrayElement(outcomes, i, outcome);
        env->PopLocalFrame(nullptr);
        if (env->ExceptionCheck()) return nullptr;
    }
    return outcomes;
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_finishEvent(JNIEnv *env, jclass, jobject event,
    jobjectArray outcomes, jint primary, jint batch_ok)
{
    const ModelFields model(env);
    const RealtimeResultFields result(env);
    const auto event_type = env->GetObjectClass(event);
    const auto event_result = env->GetFieldID(event_type, "result", result_signature);
    auto row = env->GetObjectField(event, event_result);
    if (!row || env->ExceptionCheck()) return;
    const auto count = outcomes ? env->GetArrayLength(outcomes) : 0;
    jobject first_snapshot = nullptr;
    jint successes = 0, eligible = 0, primary_ok = 0;
    for (jsize i = 0; i < count; ++i) {
        const auto outcome = env->GetObjectArrayElement(outcomes, i);
        const auto model_result = env->GetObjectField(outcome, model.result);
        const auto ok = env->GetIntField(outcome, model.native_ok);
        successes += ok;
        eligible += env->GetBooleanField(outcome, model.eligible) != JNI_FALSE;
        if (!first_snapshot && env->GetIntField(model_result, result.sequence) > 0)
            first_snapshot = env->NewLocalRef(model_result);
        if (env->GetIntField(outcome, model.model) == primary) {
            env->DeleteLocalRef(row);
            row = env->NewLocalRef(model_result);
            primary_ok = ok;
        }
        env->DeleteLocalRef(model_result);
        env->DeleteLocalRef(outcome);
    }
    const auto message = static_cast<jstring>(env->GetObjectField(row, result.message));
    bool no_error = !message || env->GetStringLength(message) == 0;
    if (!batch_ok && no_error) {
        put_text(env, row, result.message, "Realtime multi-model batch was not executed");
        no_error = false;
    }
    const auto code = env->GetIntField(row, result.failure);
    const auto integrity = env->GetIntField(row, result.integrity);
    const bool numerical = no_error && code == SPP_FAILURE_NONE;
    const bool success = primary_ok && numerical;
    const bool monitored = integrity == SPP_INTEGRITY_MONITORED || integrity == SPP_INTEGRITY_ROBUST;
    const auto state = success ? monitored ? "OK" : "DEGRADED" :
        code == SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE ? "WAITING_NAV" : "ERROR";
    const auto nav = env->GetIntField(row, result.sequence) <= 0 && first_snapshot ? first_snapshot : row;
    const jint sources = env->GetIntField(nav, result.source_mask);
    env->SetObjectField(event, event_result, row);
    env->SetIntField(event, env->GetFieldID(event_type, "nativeOk", "I"), primary_ok);
    env->SetIntField(event, env->GetFieldID(event_type, "selectedModelCount", "I"), count);
    env->SetIntField(event, env->GetFieldID(event_type, "successfulModelCount", "I"), successes);
    env->SetIntField(event, env->GetFieldID(event_type, "integrityEligibleModelCount", "I"), eligible);
    env->SetIntField(event, env->GetFieldID(event_type, "navSnapshotSequence", "I"),
                     env->GetIntField(nav, result.sequence));
    env->SetIntField(event, env->GetFieldID(event_type, "navSourceMask", "I"), sources);
    env->SetObjectField(event, env->GetFieldID(event_type, "state", state_signature),
                        enum_value(env, env->FindClass(state_type), state_signature, state));
    put_text(env, event, env->GetFieldID(event_type, "solutionQuality", string_signature),
             result.quality(env, row, numerical));
    put_text(env, event, env->GetFieldID(event_type, "navSnapshotState", string_signature),
             sources ? "USABLE" : "EMPTY_OR_UNAVAILABLE");
}

extern "C" JNIEXPORT jobjectArray JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_supersededOutcomes(JNIEnv *env, jclass, jintArray models,
    jobject event)
{
    const ModelFields model(env);
    const RealtimeResultFields result(env);
    const auto outcome_ctor = env->GetMethodID(model.type, "<init>", "()V");
    const auto result_ctor = env->GetMethodID(result.type, "<init>", "()V");
    const auto status = enum_value(env, env->FindClass(status_type), status_signature, "SUPERSEDED");
    const auto event_type = env->GetObjectClass(event);
    const auto count = env->GetArrayLength(models);
    const auto outcomes = env->NewObjectArray(count, model.type, nullptr);
    if (!outcomes || env->ExceptionCheck()) return nullptr;
    const auto reason = env->NewStringUTF("Pending epoch superseded by a newer epoch");
    const auto unsolved = env->NewObject(result.type, result_ctor);
    if (!reason || !unsolved) return nullptr;
    env->SetObjectField(unsolved, result.message, reason);
    env->SetObjectField(event, env->GetFieldID(event_type, "result", result_signature), unsolved);
    env->SetObjectField(event, env->GetFieldID(event_type, "state", state_signature),
                        enum_value(env, env->FindClass(state_type), state_signature, "DEGRADED"));
    env->SetIntField(event, env->GetFieldID(event_type, "selectedModelCount", "I"), count);
    put_text(env, event, env->GetFieldID(event_type, "navSnapshotState", string_signature), "NOT_SOLVED");
    for (jsize i = 0; i < count; ++i) {
        jint id;
        env->GetIntArrayRegion(models, i, 1, &id);
        const auto outcome = env->NewObject(model.type, outcome_ctor);
        const auto row = outcome ? env->NewObject(result.type, result_ctor) : nullptr;
        if (!row) return nullptr;
        env->SetObjectField(row, result.message, reason);
        env->SetIntField(outcome, model.model, id);
        env->SetObjectField(outcome, model.status, status);
        env->SetObjectField(outcome, model.result, row);
        put_text(env, outcome, model.error, "SUPERSEDED");
        env->SetObjectArrayElement(outcomes, i, outcome);
        env->DeleteLocalRef(row);
        env->DeleteLocalRef(outcome);
    }
    return outcomes;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_deadlineMissed(JNIEnv *, jclass,
    jboolean solved, jlong deadline, jlong delivered)
{
    return solved && deadline > 0 && delivered > deadline;
}

extern "C" JNIEXPORT jintArray JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_modelSummary(JNIEnv *env, jclass, jintArray models,
    jintArray statuses, jbooleanArray eligible, jint primary)
{
    if (!models || !statuses || !eligible) return nullptr;
    const int count = env->GetArrayLength(models);
    if (env->GetArrayLength(statuses) != count || env->GetArrayLength(eligible) != count) return nullptr;
    std::vector<jint> ids(count), status(count);
    std::vector<jboolean> can_seed(count);
    if (count) {
        env->GetIntArrayRegion(models, 0, count, ids.data());
        env->GetIntArrayRegion(statuses, 0, count, status.data());
        env->GetBooleanArrayRegion(eligible, 0, count, can_seed.data());
    }
    if (env->ExceptionCheck()) return nullptr;
    // Primary result index, numerical successes and integrity-eligible results.
    jint summary[] = {-1, 0, 0};
    for (int i = 0; i < count; ++i) {
        if (ids[i] == primary) summary[0] = i;
        if (status[i] == 1) ++summary[1];
        if (can_seed[i]) ++summary[2];
    }
    const auto result = env->NewIntArray(3);
    if (result) env->SetIntArrayRegion(result, 0, 3, summary);
    return result;
}

extern "C" JNIEXPORT jintArray JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_timeAlignmentCounts(JNIEnv *env, jclass, jintArray flags)
{
    jint counts[] = {0, 0};
    if (flags) {
        const auto count = env->GetArrayLength(flags);
        std::vector<jint> values(count);
        if (count) env->GetIntArrayRegion(flags, 0, count, values.data());
        if (env->ExceptionCheck()) return nullptr;
        for (const auto value : values) {
            counts[0] += (value & 1) != 0;
            counts[1] += (value & 2) != 0;
        }
    }
    const auto result = env->NewIntArray(2);
    if (result) env->SetIntArrayRegion(result, 0, 2, counts);
    return result;
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_transportState(JNIEnv *env, jclass, jstring summary)
{
    auto text = string_value(env, summary);
    auto start = text.find("state=");
    constexpr const char *fallback = "UNKNOWN";
    if (env->ExceptionCheck()) return nullptr;
    if (start == text.npos) return env->NewStringUTF(fallback);
    start += 6;
    const auto delimiter = text.find(',', start);
    auto field = text.substr(start, delimiter == text.npos ? text.npos : delimiter - start);
    const auto begin = field.find_first_not_of(" \t\n\r\f\v");
    if (begin == field.npos) return env->NewStringUTF(fallback);
    field = field.substr(begin, field.find_last_not_of(" \t\n\r\f\v") - begin + 1);
    return env->NewStringUTF(field.c_str());
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_CppRealtimeAdmission_snapshotId(JNIEnv *env, jclass, jint sequence,
                                                    jint sources, jstring transport)
{
    if (sequence > 0) {
        const auto id = "native-" + std::to_string(sequence) + "-src-" + std::to_string(sources);
        return env->NewStringUTF(id.c_str());
    }
    const auto id = "preflight-" + string_value(env, transport);
    return env->ExceptionCheck() ? nullptr : env->NewStringUTF(id.c_str());
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_GnssRawMeasurementHelper_accumulateReceiverObservation(JNIEnv *env, jclass,
    jlongArray totals, jint count, jintArray systems, jintArray svids, jintArray bands, jbooleanArray bias,
    jobject seen_systems, jobject seen_bands)
{
    if (!totals || env->GetArrayLength(totals) != 5 || count < 0 || !systems || !svids || !bands ||
        env->GetArrayLength(systems) < count || env->GetArrayLength(svids) < count ||
        env->GetArrayLength(bands) < count || !seen_systems || !seen_bands) return;
    jlong aggregate[5]{};
    env->GetLongArrayRegion(totals, 0, 5, aggregate);
    if (env->ExceptionCheck()) return;
    std::vector<jint> system(count), svid(count), band(count);
    std::vector<jboolean> valid(count);
    if (count) {
        env->GetIntArrayRegion(systems, 0, count, system.data());
        env->GetIntArrayRegion(svids, 0, count, svid.data());
        env->GetIntArrayRegion(bands, 0, count, band.data());
        if (bias) {
            const int length = std::min(count, env->GetArrayLength(bias));
            if (length) env->GetBooleanArrayRegion(bias, 0, length, valid.data());
        }
    }
    if (env->ExceptionCheck()) return;
    const auto set = env->FindClass("java/util/Set");
    const auto add = set ? env->GetMethodID(set, "add", "(Ljava/lang/Object;)Z") : nullptr;
    if (!add) return;
    const auto integer = env->FindClass("java/lang/Integer");
    const auto box = integer ? env->GetStaticMethodID(integer, "valueOf", "(I)Ljava/lang/Integer;") : nullptr;
    if (!box) return;
    const auto key = [](jint left, jint right) {
        return static_cast<jlong>(static_cast<uint64_t>(static_cast<uint32_t>(left)) << 32 |
                                  static_cast<uint32_t>(right));
    };
    std::unordered_set<jlong> satellites, visited_bands;
    std::unordered_set<jint> visited_systems;
    ++aggregate[0];
    aggregate[1] = std::max<jlong>(aggregate[1], count);
    aggregate[3] += count;
    for (int i = 0; i < count; ++i) {
        satellites.insert(key(system[i], svid[i]));
        aggregate[4] += valid[i] != JNI_FALSE;
        if (visited_systems.insert(system[i]).second) {
            const auto value = env->CallStaticObjectMethod(integer, box, system[i]);
            if (env->ExceptionCheck()) return;
            env->CallBooleanMethod(seen_systems, add, value);
            env->DeleteLocalRef(value);
            if (env->ExceptionCheck()) return;
        }
        if (visited_bands.insert(key(system[i], band[i])).second) {
            const auto label = std::to_string(system[i]) + ":" + std::to_string(band[i]);
            const auto value = env->NewStringUTF(label.c_str());
            if (!value) return;
            env->CallBooleanMethod(seen_bands, add, value);
            env->DeleteLocalRef(value);
            if (env->ExceptionCheck()) return;
        }
    }
    aggregate[2] = std::max(aggregate[2], static_cast<jlong>(satellites.size()));
    env->SetLongArrayRegion(totals, 0, 5, aggregate);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_GnssRawMeasurementHelper_receiverProfileSummary(JNIEnv *env, jclass type, jint sdk,
    jlongArray totals, jstring systems, jstring bands)
{
    if (!totals || env->GetArrayLength(totals) != 5) return nullptr;
    jlong aggregate[5]{};
    env->GetLongArrayRegion(totals, 0, 5, aggregate);
    const auto format = env->ExceptionCheck() ? nullptr :
        env->GetStaticMethodID(type, "receiverRate", "(D)Ljava/lang/String;");
    if (!format) return nullptr;
    const auto rate = static_cast<jstring>(env->CallStaticObjectMethod(type, format,
        aggregate[3] > 0 ? 100.0 * aggregate[4] / aggregate[3] : 0.0));
    if (env->ExceptionCheck()) return nullptr;
    const auto result = "api=" + std::to_string(sdk) + ",epochs=" + std::to_string(aggregate[0]) +
        ",max_signal_slots=" + std::to_string(aggregate[1]) + ",max_unique_satellites=" +
        std::to_string(aggregate[2]) + ",constellations=" + string_value(env, systems) +
        ",bands=" + string_value(env, bands) + ",composite_isb_rate=" + string_value(env, rate) +
        "%,isb_policy=full_only_gps_l1ca_reference,missing_full_isb_sigma_ns=20.0";
    return env->ExceptionCheck() ? nullptr : env->NewStringUTF(result.c_str());
}
