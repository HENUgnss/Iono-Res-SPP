#include <jni.h>

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <limits>
#include <new>
#include <sstream>
#include <string>
#include <string_view>
#include <stdexcept>
#include <vector>

#include "ionospp_gnss.h"

namespace {
struct Body {
    enum State { size_line, data, data_cr, data_lf, trailer, finished };
    explicit Body(bool chunked) : state(chunked ? size_line : data), chunked(chunked) {}
    State state;
    bool chunked;
    int remaining = 0;
    std::string line;
};

struct Scanner {
    std::vector<unsigned char> pending;
    std::vector<int> types;
    int64_t bytes = 0;
    int frames = 0;
};

constexpr size_t response_header_limit = 16 * 1024;

struct ResponseHeader {
    std::string bytes;
};

template<class T> T *at(jlong handle)
{
    return reinterpret_cast<T *>(static_cast<uintptr_t>(handle));
}

template<class T> jlong handle(T *value)
{
    return reinterpret_cast<uintptr_t>(value);
}

void io_error(JNIEnv *env, const char *error)
{
    if (auto type = env->FindClass("java/io/IOException")) env->ThrowNew(type, error);
}

const char *chunk_size(std::string_view line, int &remaining)
{
    int64_t value = 0;
    const auto length = std::min(line.size(), line.find(';'));
    if (!length) return "Missing HTTP chunk size";
    for (size_t i = 0; i < length; ++i) {
        const char c = line[i];
        const int hex = c >= '0' && c <= '9' ? c - '0' :
            c >= 'A' && c <= 'F' ? c - 'A' + 10 : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
        if (hex < 0) return "Invalid HTTP chunk size";
        value = value * 16 + hex;
        if (value > std::numeric_limits<int>::max()) return "HTTP chunk is too large";
    }
    remaining = static_cast<int>(value);
    return nullptr;
}

void scan(Scanner &state)
{
    auto &bytes = state.pending;
    size_t index = 0;
    while (index + 6 <= bytes.size()) {
        const auto *frame = bytes.data() + index;
        if (frame[0] != 0xd3) {
            ++index;
            continue;
        }
        const int payload = ((frame[1] & 3) << 8) | frame[2];
        const int length = payload + 6;
        if (index + length > bytes.size()) break;
        const auto crc = (unsigned(frame[length-3]) << 16) | (unsigned(frame[length-2]) << 8) | frame[length-1];
        if (rtk_crc24q(frame, length - 3) != crc) {
            ++index;
            continue;
        }
        ++state.frames;
        if (payload >= 2) {
            const int type = (frame[3] << 4) | (frame[4] >> 4);
            if (std::find(state.types.begin(), state.types.end(), type) == state.types.end())
                state.types.push_back(type);
        }
        index += length;
    }
    bytes.erase(bytes.begin(), bytes.begin() + index);
}

std::string lower_ascii(std::string_view input)
{
    std::string value(input);
    for (char &ch : value) if (ch >= 'A' && ch <= 'Z') ch += 'a' - 'A';
    return value;
}

std::string_view trim(std::string_view line)
{
    while (!line.empty() && static_cast<unsigned char>(line.front()) <= ' ') line.remove_prefix(1);
    while (!line.empty() && static_cast<unsigned char>(line.back()) <= ' ') line.remove_suffix(1);
    return line;
}

constexpr int initial_backoff = 1000, max_backoff = 300000;
enum Failure { transient, rate_limited, auth_retry, recovery, stop_auth, stop_forbidden, stop_config };
}

extern "C" JNIEXPORT jlong JNICALL
Java_com_ionores_spp_NtripHttpBodyDecoder_createNative(JNIEnv *, jclass, jboolean chunked)
{
    return handle(new (std::nothrow) Body(chunked != JNI_FALSE));
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_NtripHttpBodyDecoder_closeNative(JNIEnv *, jclass, jlong value)
{
    delete at<Body>(value);
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_NtripHttpBodyDecoder_acceptNative(JNIEnv *env, jclass, jlong value,
    jbyteArray source, jint offset, jint length, jobject consumer)
{
    auto *body = at<Body>(value);
    if (!body || !source || !consumer || length <= 0 || offset < 0 ||
        offset > env->GetArrayLength(source) - length) return;
    auto cls = env->GetObjectClass(consumer);
    if (!cls) return;
    const auto accept = env->GetMethodID(cls, "accept", "([BII)V");
    if (!accept) return;
    if (!body->chunked) {
        env->CallVoidMethod(consumer, accept, source, offset, length);
        return;
    }
    std::vector<jbyte> bytes(length);
    env->GetByteArrayRegion(source, offset, length, bytes.data());
    if (env->ExceptionCheck()) return;
    for (int i = 0; i < length && body->state != Body::finished;) {
        switch (body->state) {
        case Body::size_line: case Body::trailer:
            body->line.push_back(static_cast<char>(bytes[i++]));
            if (body->line.size() > 8192) {
                io_error(env, "HTTP chunk line exceeds 8 KiB");
                return;
            }
            if (body->line.size() < 2 || body->line.compare(body->line.size()-2, 2, "\r\n") != 0) break;
            if (body->state == Body::trailer) {
                if (body->line.size() == 2) body->state = Body::finished;
            } else {
                if (auto error = chunk_size(std::string_view(body->line).substr(0, body->line.size()-2),
                                            body->remaining)) {
                    io_error(env, error);
                    return;
                }
                body->state = body->remaining ? Body::data : Body::trailer;
            }
            body->line.clear();
            break;
        case Body::data: {
            const int take = std::min(body->remaining, length - i);
            env->CallVoidMethod(consumer, accept, source, offset + i, take);
            if (env->ExceptionCheck()) return;
            i += take;
            body->remaining -= take;
            if (!body->remaining) body->state = Body::data_cr;
            break;
        }
        case Body::data_cr: case Body::data_lf: {
            const bool cr = body->state == Body::data_cr;
            if (bytes[i++] != (cr ? '\r' : '\n')) {
                io_error(env, "Invalid HTTP chunk terminator");
                return;
            }
            body->state = cr ? Body::data_lf : Body::size_line;
            break;
        }
        case Body::finished: break;
        }
    }
}

extern "C" JNIEXPORT jlong JNICALL
Java_com_ionores_spp_Rtcm3FrameScanner_createNative(JNIEnv *, jclass)
{
    return handle(new (std::nothrow) Scanner);
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_Rtcm3FrameScanner_closeNative(JNIEnv *, jclass, jlong value)
{
    delete at<Scanner>(value);
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_Rtcm3FrameScanner_acceptNative(JNIEnv *env, jclass, jlong value,
    jbyteArray source, jint offset, jint length)
{
    auto *scanner = at<Scanner>(value);
    if (!scanner || !source || length <= 0 || offset < 0 ||
        offset > env->GetArrayLength(source) - length) return;
    auto &pending = scanner->pending;
    const auto old_size = pending.size();
    pending.resize(old_size + length);
    env->GetByteArrayRegion(source, offset, length, reinterpret_cast<jbyte *>(pending.data() + old_size));
    if (env->ExceptionCheck()) return;
    scanner->bytes += length;
    scan(*scanner);
}

extern "C" JNIEXPORT jlong JNICALL
Java_com_ionores_spp_Rtcm3FrameScanner_bytesNative(JNIEnv *, jclass, jlong value)
{
    return at<Scanner>(value)->bytes;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_Rtcm3FrameScanner_framesNative(JNIEnv *, jclass, jlong value)
{
    return at<Scanner>(value)->frames;
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_Rtcm3FrameScanner_typesNative(JNIEnv *env, jclass, jlong value)
{
    const auto &types = at<Scanner>(value)->types;
    if (types.empty()) return env->NewStringUTF("none");
    std::string text = "[";
    for (int type : types) {
        if (text.size() > 1) text += ", ";
        text += std::to_string(type);
    }
    text += "]";
    return env->NewStringUTF(text.c_str());
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_NtripEndpoint_failurePolicyNative(JNIEnv *, jclass, jint http,
    jboolean configuration, jboolean verified, jint retries)
{
    if (configuration) return stop_config;
    if (http == 401) return !verified ? stop_auth : retries < 3 ? auth_retry : recovery;
    if (http == 403) return stop_forbidden;
    if (http == 429) return rate_limited;
    if (http != 408 && http >= 400 && http < 500) return stop_config;
    return transient;
}

extern "C" JNIEXPORT jbyteArray JNICALL
Java_com_ionores_spp_NtripRequestBuilder_buildNative(JNIEnv *env, jclass, jstring host,
    jstring mount, jstring version, jstring user, jstring password, jstring gga)
{
    const auto read = [&](jstring value) {
        if (!value) return std::u16string{};
        auto chars = env->GetStringChars(value, nullptr);
        if (!chars) return std::u16string{};
        std::u16string text(chars, chars + env->GetStringLength(value));
        env->ReleaseStringChars(value, chars);
        return text;
    };
    const auto trimmed = [](std::u16string_view value) {
        while (!value.empty() && value.front() <= u' ') value.remove_prefix(1);
        while (!value.empty() && value.back() <= u' ') value.remove_suffix(1);
        return value;
    };
    const auto control = [](std::u16string_view value) {
        return std::any_of(value.begin(), value.end(), [](char16_t ch) { return ch < 0x20 || ch == 0x7f; });
    };
    const auto latin1 = [](std::u16string_view value) {
        std::string result;
        result.reserve(value.size());
        for (size_t i = 0; i < value.size(); ++i) {
            const auto ch = value[i];
            result += ch <= 255 ? static_cast<char>(ch) : '?';
            if (ch >= 0xd800 && ch <= 0xdbff && i + 1 < value.size() &&
                value[i+1] >= 0xdc00 && value[i+1] <= 0xdfff) ++i;
        }
        return result;
    };
    try {
        const auto h = read(host), v = read(version), m = read(mount), u = read(user),
                   p = read(password), g = read(gga);
        if (env->ExceptionCheck()) return nullptr;
        const auto hostname = trimmed(h), protocol = trimmed(v), position = trimmed(g);
        if (hostname.empty() || control(hostname)) throw std::invalid_argument("Invalid host");
        if (protocol.empty() || control(protocol)) throw std::invalid_argument("Invalid Ntrip-Version");
        if (u.empty() || control(u) || u.find(u':') != u.npos)
            throw std::invalid_argument("Invalid NTRIP username");
        if (p.empty() || control(p)) throw std::invalid_argument("Invalid NTRIP password");
        auto path = trimmed(m);
        while (!path.empty() && path.front() == u'/') path.remove_prefix(1);
        while (!path.empty() && path.back() == u'/') path.remove_suffix(1);
        if (path.empty() || path.find(u' ') != path.npos || control(path))
            throw std::invalid_argument("Invalid NTRIP mountpoint");
        const auto credential = u + u":" + p;
        if (std::any_of(credential.begin(), credential.end(), [](char16_t ch) { return ch > 255; }))
            throw std::invalid_argument("NTRIP credentials are not ISO-8859-1 encodable");
        constexpr char alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        std::string authorization;
        for (size_t i = 0; i < credential.size(); i += 3) {
            const unsigned a = credential[i], b = i+1 < credential.size() ? credential[i+1] : 0,
                           c = i+2 < credential.size() ? credential[i+2] : 0;
            authorization += alphabet[a >> 2];
            authorization += alphabet[((a & 3) << 4) | (b >> 4)];
            authorization += i+1 < credential.size() ? alphabet[((b & 15) << 2) | (c >> 6)] : '=';
            authorization += i+2 < credential.size() ? alphabet[c & 63] : '=';
        }
        std::string request = "GET /" + latin1(path) + " HTTP/1.1\r\nHost: " + latin1(hostname) +
            "\r\nNtrip-Version: " + latin1(protocol) +
            "\r\nUser-Agent: NTRIP IonoSpp/1.0 (Android)\r\nAuthorization: Basic " + authorization + "\r\n";
        if (!position.empty()) {
            if (position.front() != u'$' || control(position))
                throw std::invalid_argument("Invalid Ntrip-GGA value");
            request += "Ntrip-GGA: " + latin1(position) + "\r\n";
        }
        request += "Connection: close\r\n\r\n";
        auto output = env->NewByteArray(request.size());
        if (output) env->SetByteArrayRegion(output, 0, request.size(),
            reinterpret_cast<const jbyte *>(request.data()));
        return output;
    } catch (const std::invalid_argument &error) {
        if (auto type = env->FindClass("java/lang/IllegalArgumentException")) env->ThrowNew(type, error.what());
        return nullptr;
    } catch (const std::bad_alloc &) {
        if (auto type = env->FindClass("java/lang/OutOfMemoryError")) env->ThrowNew(type, "NTRIP request");
        return nullptr;
    }
}

extern "C" JNIEXPORT jintArray JNICALL
Java_com_ionores_spp_NtripEndpoint_retryStateNative(JNIEnv *env, jclass, jlong duration, jlong bytes,
    jboolean delivered, jint backoff, jint retries)
{
    const bool healthy = duration >= 120000 || bytes >= 256 * 1024;
    const jint state[] = {delivered || healthy ? initial_backoff : backoff, delivered ? 0 : retries};
    auto result = env->NewIntArray(2);
    if (result) env->SetIntArrayRegion(result, 0, 2, state);
    return result;
}

extern "C" JNIEXPORT jintArray JNICALL
Java_com_ionores_spp_NtripEndpoint_retryScheduleNative(JNIEnv *env, jclass, jint policy,
    jint backoff, jboolean valid, jlong nonce)
{
    int base = std::clamp(backoff, initial_backoff, max_backoff);
    if (policy == recovery) base = max_backoff;
    else if (valid || policy == auth_retry || policy == rate_limited) base = std::max(base, 30000);
    const int radius = base / 5;
    const int width = 2 * radius + 1;
    const int offset = static_cast<int>((nonce % width + width) % width) - radius;
    const jint schedule[] = {base + offset, std::min(max_backoff, base * 2)};
    auto result = env->NewIntArray(2);
    if (result) env->SetIntArrayRegion(result, 0, 2, schedule);
    return result;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_NtripEndpoint_nextAuthRetryCountNative(JNIEnv *, jclass, jint policy, jint retries)
{
    return policy == auth_retry && retries < std::numeric_limits<jint>::max() ? retries + 1 : retries;
}

extern "C" JNIEXPORT jintArray JNICALL
Java_com_ionores_spp_NtripEndpoint_reconnectNative(JNIEnv *env, jclass type, jint http,
    jboolean configuration, jlong duration, jlong bytes, jboolean delivered, jint backoff,
    jint retries, jint evidence)
{
    // Evidence is scoped to one credential revision and connection generation.
    // 0 = none, 1 = verified probe, 2 = realtime RTCM.
    if (delivered) {
        evidence = 2;
        retries = 0;
    }
    if (delivered || duration >= 120000 || bytes >= 256 * 1024) backoff = initial_backoff;
    const auto policy = Java_com_ionores_spp_NtripEndpoint_failurePolicyNative(
        env, type, http, configuration, evidence != 0, retries);
    retries = Java_com_ionores_spp_NtripEndpoint_nextAuthRetryCountNative(env, type, policy, retries);
    const jint status[] = {policy, backoff, retries, evidence, policy >= stop_auth,
                           policy == stop_auth || policy == stop_forbidden};
    const auto output = env->NewIntArray(6);
    if (output) env->SetIntArrayRegion(output, 0, 6, status);
    return output;
}

extern "C" JNIEXPORT jlong JNICALL
Java_com_ionores_spp_NtripResponseHeader_createHeader(JNIEnv *, jclass)
{
    return handle(new (std::nothrow) ResponseHeader);
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_NtripResponseHeader_destroyHeader(JNIEnv *, jclass, jlong value)
{
    delete at<ResponseHeader>(value);
}

extern "C" JNIEXPORT jobjectArray JNICALL
Java_com_ionores_spp_NtripResponseHeader_appendHeader(JNIEnv *env, jclass, jlong value,
                                                     jbyteArray source, jint length)
{
    auto *state = at<ResponseHeader>(value);
    if (!state || !source || length <= 0 || length > env->GetArrayLength(source)) return nullptr;
    auto &bytes = state->bytes;
    const size_t previous = bytes.size();
    if (static_cast<size_t>(length) > response_header_limit - previous) {
        io_error(env, "NTRIP response header exceeds 16 KiB");
        return nullptr;
    }
    bytes.resize(previous + length);
    env->GetByteArrayRegion(source, 0, length, reinterpret_cast<jbyte *>(bytes.data() + previous));
    if (env->ExceptionCheck()) return nullptr;
    const size_t delimiter = bytes.find("\r\n\r\n", previous > 3 ? previous - 3 : 0);
    if (delimiter == std::string::npos) return nullptr;

    const size_t body_offset = delimiter + 4;
    const size_t body_size = bytes.size() - body_offset;
    const auto array_class = env->GetObjectClass(source);
    if (!array_class) return nullptr;
    const auto result = env->NewObjectArray(2, array_class, nullptr);
    env->DeleteLocalRef(array_class);
    if (!result) return nullptr;
    const auto header = env->NewByteArray(static_cast<jsize>(delimiter));
    if (!header) return nullptr;
    const auto prefix = env->NewByteArray(static_cast<jsize>(body_size));
    if (!prefix) return nullptr;
    const auto *data = reinterpret_cast<const jbyte *>(bytes.data());
    if (delimiter) env->SetByteArrayRegion(header, 0, static_cast<jsize>(delimiter), data);
    if (body_size) env->SetByteArrayRegion(prefix, 0, static_cast<jsize>(body_size), data + body_offset);
    env->SetObjectArrayElement(result, 0, header);
    env->SetObjectArrayElement(result, 1, prefix);
    return result;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_NtripResponseHeader_needsProbeBytes(JNIEnv *, jclass, jint frames, jlong bytes)
{
    return frames == 0 && bytes < 1024L * 1024L;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_NtripResponseHeader_probeDecisionNative(JNIEnv *, jclass, jint status, jint frames)
{
    if (status == 401) return 1; // Include safe authentication details.
    if (status != 200) return 2;
    return frames > 0 ? 4 : 3; // Verified, or HTTP OK without valid RTCM.
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_NtripEndpoint_verifiedEvidenceNative(JNIEnv *env, jclass, jstring revision,
                                                         jstring verified, jlong at)
{
    if (at <= 0 || !revision || !verified) return JNI_FALSE;
    const jsize length = env->GetStringLength(revision);
    if (!length || length != env->GetStringLength(verified)) return JNI_FALSE;
    const auto a = env->GetStringChars(revision, nullptr);
    if (!a) return JNI_FALSE;
    const auto b = env->GetStringChars(verified, nullptr);
    const bool same = b && std::equal(a, a + length, b);
    if (b) env->ReleaseStringChars(verified, b);
    env->ReleaseStringChars(revision, a);
    return same;
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_NtripEndpoint_monitorStateNative(JNIEnv *env, jclass, jint policy)
{
    const char *name = "BACKOFF";
    switch (policy) {
    case stop_auth: name = "AUTH_REQUIRED"; break;
    case stop_forbidden: name = "NOT_AUTHORIZED"; break;
    case stop_config: name = "CONFIGURATION_ERROR"; break;
    case rate_limited: name = "RATE_LIMITED"; break;
    case auth_retry: name = "AUTH_RETRY"; break;
    case recovery: name = "SESSION_RECOVERY"; break;
    }
    return env->NewStringUTF(name);
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_NtripEndpoint_terminalNative(JNIEnv *, jclass, jint policy)
{
    return policy == stop_auth || policy == stop_forbidden || policy == stop_config;
}

extern "C" JNIEXPORT jintArray JNICALL
Java_com_ionores_spp_NtripResponseHeader_parseNative(JNIEnv *env, jclass, jbyteArray source, jint length)
{
    if (!source || length < 0 || length > env->GetArrayLength(source)) return nullptr;
    std::string header(length, '\0');
    if (length) env->GetByteArrayRegion(source, 0, length, reinterpret_cast<jbyte *>(header.data()));
    if (env->ExceptionCheck()) return nullptr;
    std::istringstream lines(header);
    std::string line, protocol, token;
    std::getline(lines, line);
    int status = -1, authentication = 0;
    bool chunked = false, utf8 = false;
    const auto first = lower_ascii(trim(line));
    if (first == "icy 200 ok") status = 200;
    else {
        std::istringstream first_fields(first);
        first_fields >> protocol >> token;
        if (protocol.rfind("http/", 0) == 0 && !token.empty()) {
            const auto *start = token.data() + (token.front() == '+');
            const auto *end = token.data() + token.size();
            if (start < end) {
                const auto parsed = std::from_chars(start, end, status);
                if (parsed.ec != std::errc() || parsed.ptr != end) status = -1;
            }
        }
    }
    while (std::getline(lines, line)) {
        const auto colon = line.find(':');
        if (colon == std::string::npos) continue;
        const auto name = lower_ascii(trim(std::string_view(line).substr(0, colon)));
        const auto value = lower_ascii(trim(std::string_view(line).substr(colon + 1)));
        if (name == "transfer-encoding" && value.find("chunked") != std::string::npos) chunked = true;
        if (name == "www-authenticate") {
            if (authentication == 0) authentication = value.rfind("basic", 0) == 0 ? 1 : 2;
            if (value.find("charset=utf-8") != std::string::npos ||
                value.find("charset=\"utf-8\"") != std::string::npos) utf8 = true;
        }
    }
    const jint fields[] = {status, chunked, authentication, utf8};
    auto result = env->NewIntArray(4);
    if (result) env->SetIntArrayRegion(result, 0, 4, fields);
    return result;
}
