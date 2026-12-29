#pragma once
#ifndef DM_POCKET_TEACH_STACKCHAN_AVATAR_HPP
#define DM_POCKET_TEACH_STACKCHAN_AVATAR_HPP

// ============================================================
// DM-PocketTeach v2.0 — Stack-chan 风格状态联动表情渲染器
// 灵感来源: stack-chan/stack-chan & m5stack-avatar (Apache 2.0)
// 特点: 纯 C++17 / 零堆分配 / 零锁 / LovyanGFX 15 Hz 流畅渲染
// ============================================================

#include <cstdint>
#include <cstdio>
#include <cmath>
#include <algorithm>
#include "arm_config.h"
#include "espnow_packets.h"

namespace avatar {

enum class Emotion : uint8_t {
    NEUTRAL = 0,  // 待机/位置保持: 经典 [• _ •] 呼吸眨眼
    HAPPY   = 1,  // 零重力拖动: 开心弯眼 (^ ‿ ^)
    FOCUS   = 2,  // 回放/柔顺阻抗: 专注追随运动
    WORRIED = 3,  // 高温预警/接近软限位: 冒汗皱眉
    DIZZY   = 4,  // 急停 E-STOP / 故障码: (X _ X) 红颊报警
    SLEEPY  = 5,  // 底座离线 / 久未操作: 半闭眼 zZ
};

// 允许在 FACE 页手动切换预览模式（安全原则：真实急停/超温永远最高优先覆盖！）
enum class FaceOverride : uint8_t {
    LIVE   = 0,  // 实时联动机械臂真实状态
    HAPPY  = 1,  // 开心预览
    FOCUS  = 2,  // 专注预览
    SLEEPY = 3,  // 瞌睡预览
};

enum class GazeMode : uint8_t {
    AUTO = 0,  // 在线执行任务跟随机械臂，空闲轻度漫游
    ARM  = 1,  // 跟随机械臂底座 J1 / 腕部 J5
    IDLE = 2,  // 自由呼吸漫游
};

struct AvatarInput {
    uint32_t now_ms;
    bool     link_online;
    uint8_t  mode;
    uint8_t  safety_trip;
    uint8_t  status_flags;
    uint8_t  temp_max_c;
    float    q_j1;          // 底座偏航角 (rad)
    float    q_j5;          // 腕部俯仰角 (rad)
    float    tau_max_abs;   // 当前最大外力矩残差 (Nm)
    bool     is_recording;
    bool     is_playing;
    FaceOverride face_override;
    GazeMode     gaze_mode;
};

struct AvatarPalette {
    uint16_t bg;
    uint16_t face_fg;
    uint16_t accent;
    uint16_t ok;
    uint16_t warn;
    uint16_t err;
    uint16_t muted;
    uint16_t cheek_soft;
    uint16_t sweat;
};

inline const char* emotion_label(Emotion e) {
    switch (e) {
        case Emotion::HAPPY:   return "HAPPY";
        case Emotion::FOCUS:   return "FOCUS";
        case Emotion::WORRIED: return "WARM!";
        case Emotion::DIZZY:   return "ALERT";
        case Emotion::SLEEPY:  return "SLEEP";
        default:               return "READY";
    }
}

inline const char* override_label(FaceOverride o) {
    switch (o) {
        case FaceOverride::HAPPY:  return "HAPPY";
        case FaceOverride::FOCUS:  return "FOCUS";
        case FaceOverride::SLEEPY: return "SLEEP";
        default:                   return "LIVE";
    }
}

inline const char* gaze_label(GazeMode g) {
    switch (g) {
        case GazeMode::ARM:  return "ARM";
        case GazeMode::IDLE: return "IDLE";
        default:             return "AUTO";
    }
}

inline float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

// 依据真实机械臂状态解析表情（急停/超温永远最高优先级，不会被手动预览遮蔽）
inline Emotion resolve_emotion(const AvatarInput& in) {
    if (in.safety_trip != 0 || in.mode == static_cast<uint8_t>(BaseMode::SOFT_ESTOP)) {
        return Emotion::DIZZY;
    }
    if (in.status_flags & (TELEM_FLAG_TEMP_PAUSE | TELEM_FLAG_TEMP_WARN)) {
        return Emotion::WORRIED;
    }
    if (in.face_override == FaceOverride::HAPPY)  return Emotion::HAPPY;
    if (in.face_override == FaceOverride::FOCUS)  return Emotion::FOCUS;
    if (in.face_override == FaceOverride::SLEEPY) return Emotion::SLEEPY;

    if (!in.link_online) {
        return Emotion::SLEEPY;
    }
    if (in.is_recording || in.is_playing ||
        in.mode == static_cast<uint8_t>(BaseMode::TRAJ_PLAY) ||
        in.mode == static_cast<uint8_t>(BaseMode::IMP_COMPLIANT)) {
        return Emotion::FOCUS;
    }
    if (in.mode == static_cast<uint8_t>(BaseMode::ZERO_G_DRAG)) {
        return Emotion::HAPPY;
    }
    return Emotion::NEUTRAL;
}

// 计算平滑眼珠视线 [-1, +1]（无状态纯函数，Core 0 安全）
inline void compute_gaze(const AvatarInput& in, Emotion emo, float& gx, float& gy) {
    float t = static_cast<float>(in.now_ms) * 0.001f;

    if (emo == Emotion::DIZZY) {
        gx = 0.0f;
        gy = 0.0f;
        return;
    }
    if (in.gaze_mode != GazeMode::IDLE && in.link_online &&
        (in.gaze_mode == GazeMode::ARM || emo == Emotion::FOCUS)) {
        // J1 底座偏航 (~-2.4..-0.6 rad) 映射到左右视线，J5 腕部俯仰映射到上下视线
        float j1_centered = (in.q_j1 + 1.50f) * 1.15f;
        float j5_centered = (in.q_j5 - 0.35f) * 1.35f;
        gx = clampf(j1_centered, -1.0f, 1.0f);
        gy = clampf(-j5_centered, -1.0f, 1.0f);
        return;
    }
    // 轻柔自主漫游（双正弦合成，自然不机械）
    gx = 0.65f * std::sin(t * 0.65f) + 0.20f * std::sin(t * 1.73f);
    gy = 0.38f * std::sin(t * 0.43f + 0.9f);
    gx = clampf(gx, -1.0f, 1.0f);
    gy = clampf(gy, -1.0f, 1.0f);
}

// 周期性自然眨眼：0.0 = 睁眼, 1.0 = 闭眼
inline float compute_blink(uint32_t now_ms, Emotion emo) {
    if (emo == Emotion::DIZZY) return 0.0f;
    uint32_t period = (emo == Emotion::SLEEPY) ? 4200U : 3700U;
    uint32_t phase  = now_ms % period;
    // 主眨眼 (180 ms)
    if (phase < 180U) {
        float u = static_cast<float>(phase) / 180.0f;
        return std::sin(u * 3.14159265f);
    }
    // 每 3 个周期补一次俏皮双眨眼
    uint32_t cycle = now_ms / period;
    if ((cycle % 3U == 1U) && phase >= 260U && phase < 420U) {
        float u = static_cast<float>(phase - 260U) / 160.0f;
        return std::sin(u * 3.14159265f);
    }
    return 0.0f;
}

template <typename SpriteT>
inline void draw_thick_line(SpriteT& c, int x0, int y0, int x1, int y1, int r, uint16_t col) {
    // 端点圆润粗线（兼容任意版本 LovyanGFX）
    int steps = std::max(std::abs(x1 - x0), std::abs(y1 - y0));
    if (steps <= 0) {
        c.fillCircle(x0, y0, r, col);
        return;
    }
    int inc = std::max(1, r / 2);
    for (int i = 0; i <= steps; i += inc) {
        int x = x0 + ((x1 - x0) * i) / steps;
        int y = y0 + ((y1 - y0) * i) / steps;
        c.fillCircle(x, y, r, col);
    }
    c.fillCircle(x1, y1, r, col);
}

template <typename SpriteT>
inline void draw_eye_pair(SpriteT& c, int lx, int rx, int ey,
                          Emotion emo, float gx, float gy, float blink,
                          uint16_t fg, uint16_t bg, uint16_t accent, uint16_t err) {
    int dx = static_cast<int>(std::lround(gx * 10.0f));
    int dy = static_cast<int>(std::lround(gy * 7.0f));

    if (emo == Emotion::DIZZY) {
        // (X   X) 急停/故障眩晕叉眼
        const int sz = 14;
        for (int ex : {lx, rx}) {
            draw_thick_line(c, ex - sz, ey - sz, ex + sz, ey + sz, 3, err);
            draw_thick_line(c, ex - sz, ey + sz, ex + sz, ey - sz, 3, err);
        }
        return;
    }

    if (emo == Emotion::HAPPY) {
        // (^   ^) 开心弯弧眼
        for (int ex : {lx, rx}) {
            c.fillCircle(ex + dx / 2, ey + 6 + dy / 2, 17, fg);
            c.fillCircle(ex + dx / 2, ey + 15 + dy / 2, 17, bg);
            // 抹掉下半边多余圆弧
            c.fillRect(ex + dx / 2 - 20, ey + 10 + dy / 2, 40, 22, bg);
        }
        return;
    }

    if (emo == Emotion::SLEEPY) {
        // (-   -) 半闭困倦眼
        for (int ex : {lx, rx}) {
            c.fillRoundRect(ex - 16, ey + 1, 32, 8, 4, fg);
            if (blink < 0.5f) {
                c.fillCircle(ex + dx / 2, ey + 7, 5, fg);
                c.fillRect(ex - 18, ey - 8, 36, 9, bg);
            }
        }
        return;
    }

    // NEUTRAL / FOCUS / WORRIED：圆润眼珠 + 自然眨眼
    int base_r = (emo == Emotion::FOCUS) ? 14 : 13;
    int px_l = lx + dx;
    int px_r = rx + dx;
    int py   = ey + dy;

    if (blink > 0.78f) {
        c.fillRoundRect(px_l - base_r, py - 2, base_r * 2, 5, 2, fg);
        c.fillRoundRect(px_r - base_r, py - 2, base_r * 2, 5, 2, fg);
        return;
    }

    int eye_h = std::max(5, static_cast<int>(std::lround(base_r * 2.0f * (1.0f - blink * 0.85f))));
    for (int ex : {px_l, px_r}) {
        c.fillRoundRect(ex - base_r, py - eye_h / 2, base_r * 2, eye_h,
                        std::min(base_r, eye_h / 2), fg);
        if (eye_h >= 16) {
            // 灵动高光点
            c.fillCircle(ex - 4, py - eye_h / 4, 3, (emo == Emotion::FOCUS) ? accent : bg);
        }
    }

    if (emo == Emotion::FOCUS) {
        // 轻微集中精神上斜眉
        draw_thick_line(c, lx - 14, ey - 25, lx + 12, ey - 20, 2, accent);
        draw_thick_line(c, rx + 14, ey - 25, rx - 12, ey - 20, 2, accent);
    } else if (emo == Emotion::WORRIED) {
        // 八字担心眉
        draw_thick_line(c, lx - 14, ey - 19, lx + 12, ey - 26, 2, fg);
        draw_thick_line(c, rx + 14, ey - 19, rx - 12, ey - 26, 2, fg);
    }
}

template <typename SpriteT>
inline void draw_mouth(SpriteT& c, int mx, int my, Emotion emo,
                       const AvatarInput& in, uint16_t fg, uint16_t err, uint16_t warn, uint16_t bg) {
    float t = static_cast<float>(in.now_ms) * 0.001f;
    switch (emo) {
        case Emotion::HAPPY:
            // 大大咧嘴笑
            c.fillCircle(mx, my - 2, 16, fg);
            c.fillRect(mx - 18, my - 20, 36, 18, bg);
            c.fillCircle(mx, my - 3, 10, bg);
            c.fillRect(mx - 12, my - 15, 24, 12, bg);
            break;
        case Emotion::DIZZY: {
            // 震惊 'O' 嘴闪烁
            int r = 10 + static_cast<int>(std::lround(std::fabs(std::sin(t * 7.0f)) * 2.5f));
            c.fillCircle(mx, my + 2, r, err);
            c.fillCircle(mx, my + 2, std::max(3, r - 4), bg);
            break;
        }
        case Emotion::WORRIED: {
            // 波浪嘴
            int last_x = mx - 18;
            int last_y = my + 2;
            for (int i = 1; i <= 12; ++i) {
                int nx = mx - 18 + i * 3;
                int ny = my + 2 + static_cast<int>(std::lround(std::sin(i * 1.15f + t * 4.0f) * 3.5f));
                draw_thick_line(c, last_x, last_y, nx, ny, 2, warn);
                last_x = nx; last_y = ny;
            }
            break;
        }
        case Emotion::SLEEPY:
            // 小圆呼噜嘴
            c.fillCircle(mx, my + 2, 4, fg);
            break;
        case Emotion::FOCUS: {
            // 随动作微微呼吸的小直嘴
            int w = in.is_playing ? (22 + static_cast<int>(std::lround(std::sin(t * 6.0f) * 4.0f))) : 26;
            c.fillRoundRect(mx - w / 2, my - 2, w, 6, 3, fg);
            break;
        }
        default: {
            // 经典 Stack-chan 平静小嘴 + 微弱呼吸起伏
            int h = 5 + (in.is_recording ? static_cast<int>(std::lround(std::fabs(std::sin(t * 5.0f)) * 5.0f)) : 0);
            c.fillRoundRect(mx - 18, my - h / 2, 36, h, 3, fg);
            break;
        }
    }
}

template <typename SpriteT>
inline void draw_avatar_page(SpriteT& c, const AvatarInput& in, const AvatarPalette& p,
                             int cursor, bool fullscreen = false) {
    Emotion emo = resolve_emotion(in);
    float gx = 0.0f, gy = 0.0f;
    compute_gaze(in, emo, gx, gy);
    float blink = compute_blink(in.now_ms, emo);

    float t = static_cast<float>(in.now_ms) * 0.001f;
    int bob_y = (emo == Emotion::DIZZY)
        ? static_cast<int>(std::lround(std::sin(t * 16.0f) * 2.5f))
        : static_cast<int>(std::lround(std::sin(t * 1.9f) * (fullscreen ? 4.0f : 3.0f)));

    // 全屏模式居中 (160, 120)；分页模式居中 (160, 114) 避开顶栏/底栏/底部胶囊
    const int cx     = 160;
    const int cy     = (fullscreen ? 120 : 114) + bob_y;
    const int eye_dx = fullscreen ? 76 : 68;
    const int ey     = cy - (fullscreen ? 16 : 12);
    const int my     = cy + (fullscreen ? 38 : 32);

    // 1. 脸颊腮红 / 急停红晕
    if (emo == Emotion::HAPPY) {
        c.fillRoundRect(cx - eye_dx - 24, ey + 20, 22, 9, 4, p.cheek_soft);
        c.fillRoundRect(cx + eye_dx + 2,  ey + 20, 22, 9, 4, p.cheek_soft);
    } else if (emo == Emotion::DIZZY) {
        if (((in.now_ms / 280U) & 1U) != 0U) {
            c.fillRoundRect(cx - eye_dx - 24, ey + 20, 24, 9, 4, p.err);
            c.fillRoundRect(cx + eye_dx,      ey + 20, 24, 9, 4, p.err);
        }
    }

    // 2. 双眼 + 嘴
    draw_eye_pair(c, cx - eye_dx, cx + eye_dx, ey, emo, gx, gy, blink,
                  p.face_fg, p.bg, p.accent, p.err);
    draw_mouth(c, cx, my, emo, in, p.face_fg, p.err, p.warn, p.bg);

    // 3. 情绪小装饰 (zZ / 汗滴 / 录制红点)
    if (emo == Emotion::SLEEPY) {
        int drift = static_cast<int>((in.now_ms / 70U) % 24U);
        c.setFont(&fonts::Font2);
        c.setTextColor(p.muted);
        c.drawString("z", fullscreen ? 260 : 252, (fullscreen ? 60 : 68) - drift / 2);
        c.drawString("Z", fullscreen ? 278 : 268, (fullscreen ? 42 : 52) - drift / 2);
    } else if (emo == Emotion::WORRIED) {
        int sy = ey - 18 + static_cast<int>((in.now_ms / 38U) % 34U);
        c.fillCircle(262, sy + 5, 6, p.sweat);
        c.fillTriangle(262, sy - 6, 256, sy + 4, 268, sy + 4, p.sweat);
    } else if (in.is_recording) {
        if (((in.now_ms / 350U) & 1U) != 0U) {
            c.fillCircle(286, fullscreen ? 24 : 48, 6, p.err);
            c.setFont(&fonts::Font2);
            c.setTextColor(p.err);
            c.drawRightString("REC", 274, fullscreen ? 17 : 41);
        }
    }

    // 全屏沉浸屏保模式：隐藏全部文字徽章与操作胶囊，纯净 Stack-chan 机器人脸！
    if (fullscreen) {
        return;
    }

    // 4. 左上角极简状态徽章 (EMO + 温度)
    uint16_t badge_c = (emo == Emotion::DIZZY)   ? p.err
                     : (emo == Emotion::WORRIED) ? p.warn
                     : (emo == Emotion::HAPPY)   ? p.ok
                     : (emo == Emotion::FOCUS)   ? p.accent
                     : p.muted;
    c.setFont(&fonts::Font2);
    c.setTextColor(badge_c);
    char badge[32];
    if (in.link_online) {
        snprintf(badge, sizeof(badge), "%s  %uC", emotion_label(emo), (unsigned)in.temp_max_c);
    } else {
        snprintf(badge, sizeof(badge), "%s  OFF", emotion_label(emo));
    }
    c.drawString(badge, 12, 36);

    // 5. 底部两个紧凑可控胶囊 (光标 0: 表情模式, 光标 1: 视线源)
    char lbl0[24], lbl1[24];
    snprintf(lbl0, sizeof(lbl0), "FACE: %s", override_label(in.face_override));
    snprintf(lbl1, sizeof(lbl1), "GAZE: %s", gaze_label(in.gaze_mode));

    c.setFont(&fonts::Font2);
    if (cursor == 0) {
        c.fillRoundRect(16, 184, 136, 24, 6, p.accent);
        c.setTextColor(p.bg);
    } else {
        c.drawRoundRect(16, 184, 136, 24, 6, p.muted);
        c.setTextColor(p.face_fg);
    }
    c.drawCentreString(lbl0, 84, 188);

    if (cursor == 1) {
        c.fillRoundRect(168, 184, 136, 24, 6, p.accent);
        c.setTextColor(p.bg);
    } else {
        c.drawRoundRect(168, 184, 136, 24, 6, p.muted);
        c.setTextColor(p.face_fg);
    }
    c.drawCentreString(lbl1, 236, 188);
}

}  // namespace avatar

#endif  // DM_POCKET_TEACH_STACKCHAN_AVATAR_HPP
