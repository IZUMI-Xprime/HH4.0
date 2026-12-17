#include "GestureLibrary.h"

#include <cstring>

namespace {
bool equalsIgnoreCase(const char* a, const char* b) {
    if (a == nullptr || b == nullptr) return false;
    while (*a && *b) {
        char ca = *a++;
        char cb = *b++;
        if (ca >= 'A' && ca <= 'Z') ca = static_cast<char>(ca - 'A' + 'a');
        if (cb >= 'A' && cb <= 'Z') cb = static_cast<char>(cb - 'A' + 'a');
        if (ca != cb) return false;
    }
    return *a == '\0' && *b == '\0';
}

void copyName(char* dst, size_t dst_size, const char* src) {
    if (dst_size == 0) return;
    if (src == nullptr) {
        dst[0] = '\0';
        return;
    }
    std::strncpy(dst, src, dst_size - 1);
    dst[dst_size - 1] = '\0';
}
}  // namespace

GestureLibrary::GestureLibrary() : count_(0) {}

bool GestureLibrary::isValidName(const char* name) {
    if (name == nullptr) return false;
    const size_t len = std::strlen(name);
    if (len == 0 || len >= 24) return false;
    for (size_t i = 0; i < len; ++i) {
        const char c = name[i];
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                        (c >= '0' && c <= '9') || c == '_' || c == '-';
        if (!ok) return false;
    }
    return true;
}

void GestureLibrary::begin() {
    count_ = 0;
    for (uint8_t i = 0; i < kMaxGestures; ++i) {
        gestures_[i].name[0] = '\0';
        gestures_[i].keyframe_count = 0;
        gestures_[i].builtin = false;
    }
    // Semantic poses. "closed" means fraction 1.0 for that finger.
    addBuiltin("open_hand", 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 700);
    addBuiltin("closed_fist", 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 700);
    addBuiltin("pointing", 1.0f, 0.0f, 1.0f, 1.0f, 1.0f, 700);
    addBuiltin("peace", 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 700);
    addBuiltin("thumbs_up", 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 700);
    addBuiltin("pinch", 0.85f, 0.85f, 0.10f, 0.10f, 0.10f, 700);
}

void GestureLibrary::addBuiltin(const char* name, float f0, float f1, float f2, float f3,
                                float f4, uint32_t duration_ms) {
    if (count_ >= kMaxGestures) return;
    Gesture& g = gestures_[count_++];
    copyName(g.name, sizeof(g.name), name);
    g.builtin = true;
    g.keyframe_count = 1;
    g.keyframes[0].fraction[0] = f0;
    g.keyframes[0].fraction[1] = f1;
    g.keyframes[0].fraction[2] = f2;
    g.keyframes[0].fraction[3] = f3;
    g.keyframes[0].fraction[4] = f4;
    g.keyframes[0].duration_ms = duration_ms;
}

const Gesture* GestureLibrary::at(uint8_t index) const {
    if (index >= count_) return nullptr;
    return &gestures_[index];
}

int GestureLibrary::findIndex(const char* name) const {
    if (name == nullptr) return -1;
    for (uint8_t i = 0; i < count_; ++i) {
        if (equalsIgnoreCase(gestures_[i].name, name)) return static_cast<int>(i);
    }
    return -1;
}

const Gesture* GestureLibrary::find(const char* name) const {
    const int index = findIndex(name);
    return index >= 0 ? &gestures_[index] : nullptr;
}

GestureAddResult GestureLibrary::addSavedPose(const char* name, const float fractions[hw::kFingerCount]) {
    if (!isValidName(name)) return GestureAddResult::INVALID_NAME;
    const int existing = findIndex(name);
    if (existing >= 0 && gestures_[existing].builtin) return GestureAddResult::BUILTIN_NAME;

    int slot = existing;
    if (slot < 0) {
        if (count_ >= kMaxGestures) return GestureAddResult::STORAGE_FULL;
        slot = count_++;
    }
    Gesture& g = gestures_[slot];
    copyName(g.name, sizeof(g.name), name);
    g.builtin = false;
    g.keyframe_count = 1;
    for (uint8_t i = 0; i < hw::kFingerCount; ++i) {
        float f = fractions[i];
        if (f < 0.0f) f = 0.0f;
        if (f > 1.0f) f = 1.0f;
        g.keyframes[0].fraction[i] = f;
    }
    g.keyframes[0].duration_ms = 700;
    return GestureAddResult::OK;
}

bool GestureLibrary::removeSavedPose(const char* name) {
    const int index = findIndex(name);
    if (index < 0) return false;
    if (gestures_[index].builtin) return false;
    for (uint8_t i = static_cast<uint8_t>(index); i + 1 < count_; ++i) {
        gestures_[i] = gestures_[i + 1];
    }
    --count_;
    return true;
}
