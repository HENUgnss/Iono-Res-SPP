#include <jni.h>
#include "ionospp_sha256.h"

namespace {
std::string path(JNIEnv *env, jbyteArray bytes)
{
    if (!bytes) return {};
    std::string result(env->GetArrayLength(bytes), '\0');
    if (!result.empty())
        env->GetByteArrayRegion(bytes, 0, result.size(), reinterpret_cast<jbyte *>(result.data()));
    return result;
}

void invalid_seal(JNIEnv *env, const char *message)
{
    if (auto type = env->FindClass("java/io/IOException")) env->ThrowNew(type, message);
}
}

extern "C" JNIEXPORT jbyteArray JNICALL
Java_com_ionores_spp_ObservationMetadata_buildSealNative(JNIEnv *env, jclass,
    jbyteArray observation, jbyteArray metadata, jlong metadata_length)
{
    const auto obs = path(env, observation), meta = path(env, metadata);
    if (env->ExceptionCheck()) return nullptr;
    std::string obs_digest, meta_digest;
    if (!ionospp::sha256_file(obs, obs_digest) ||
        !ionospp::sha256_file(meta, meta_digest, metadata_length)) {
        invalid_seal(env, "Cannot hash OBS or metadata");
        return nullptr;
    }
    const std::string footer = "#SHA256 " + std::to_string(metadata_length) + " " +
                               obs_digest + " " + meta_digest + "\n";
    const auto length = static_cast<jsize>(footer.size());
    const auto bytes = env->NewByteArray(length);
    if (bytes) env->SetByteArrayRegion(bytes, 0, length,
                                     reinterpret_cast<const jbyte *>(footer.data()));
    return bytes;
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_ObservationMetadata_verifySealNative(JNIEnv *env, jclass,
    jbyteArray observation, jbyteArray metadata)
{
    const auto obs = path(env, observation), meta = path(env, metadata);
    if (env->ExceptionCheck()) return;
    if (const auto error = ionospp::verify_observation_seal(obs, meta))
        invalid_seal(env, error);
}
