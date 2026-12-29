#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <esp_now.h>
#include <esp_mac.h>
#include <LovyanGFX.hpp>
#include <cmath>
#include <cstring>
#include <algorithm>
#include "pins_s3.h"
#include "arm_config.h"
#include "espnow_packets.h"
#include "kinematics_clik.h"
#include "teach_types.h"
#include "stackchan_avatar.hpp"

// ============================================================
// DM-PocketTeach v1.4 — 手持示教端 (ESP32-S3-DevKitC-1 N16R8)
// 多核并发安全架构（无死锁四自旋锁 + 纯读 UI 快照）：
//   * GPIO ISR    -> g_enc_mux   -> Core 1 loop()
//   * WiFi Core 0 -> g_telem_mux -> Core 1 loop()
//   * Core 1 loop -> g_scope_mux -> Core 0 ui_render_task (仅 200点单通道拷贝)
//   * Core 1 loop -> g_ui_mux    -> Core 0 ui_render_task (原子 UiSnapshot 快照)
//   * 4 把自旋锁绝不嵌套，临界区内仅做 RAM memcpy (<5us)；
//     LittleFS / NVS / ESP-NOW TX 严格归属 Core 1，SPI 推屏 & RGB LED 严格归属 Core 0！
// ============================================================

// ============================================================
// 1. 屏幕驱动（实机校准：invert=false，横屏 Rotation=1 旋钮与 K0 在右）
// ============================================================
class LGFX_Handheld : public lgfx::LGFX_Device {
    lgfx::Panel_ST7789  _panel;
    lgfx::Bus_SPI       _bus;
    lgfx::Light_PWM     _light;
public:
    LGFX_Handheld() {
        {
            auto cfg = _bus.config();
            cfg.spi_host = SPI2_HOST; cfg.spi_mode = 0;
            cfg.freq_write = 40000000; cfg.freq_read = 16000000;
            cfg.spi_3wire = true; cfg.use_lock = true;
            cfg.dma_channel = SPI_DMA_CH_AUTO;
            cfg.pin_sclk = PIN_TFT_SCLK; cfg.pin_mosi = PIN_TFT_MOSI;
            cfg.pin_miso = -1; cfg.pin_dc = PIN_TFT_DC;
            _bus.config(cfg); _panel.setBus(&_bus);
        }
        {
            auto cfg = _panel.config();
            cfg.pin_cs = PIN_TFT_CS; cfg.pin_rst = PIN_TFT_RST; cfg.pin_busy = -1;
            cfg.panel_width = 240; cfg.panel_height = 320;
            cfg.offset_x = 0; cfg.offset_y = 0;
            cfg.invert = false;
            cfg.rgb_order = false;
            _panel.config(cfg);
        }
        {
            auto cfg = _light.config();
            cfg.pin_bl = PIN_TFT_BLK; cfg.invert = false;
            cfg.freq = 44100; cfg.pwm_channel = 7;
            _light.config(cfg); _panel.setLight(&_light);
        }
        setPanel(&_panel);
    }
};

static LGFX_Handheld tft;
static LGFX_Sprite   canvas(&tft);

// ============================================================
// 2. 双精密仪表主题（Obsidian Cyan + Braun Studio，NVS 持久化）
// ============================================================
static constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return static_cast<uint16_t>(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

struct Theme {
    const char* name;
    uint16_t bg;
    uint16_t panel;
    uint16_t panel_hi;
    uint16_t header;
    uint16_t border;
    uint16_t track;
    uint16_t text;
    uint16_t muted;
    uint16_t accent;
    uint16_t edit;
    uint16_t ok;
    uint16_t warn;
    uint16_t err;
    uint16_t on_pill;
};

static const Theme THEMES[2] = {
    { // 0: Obsidian Cyan
        "Obsidian Cyan",
        rgb565(11, 15, 20),     rgb565(20, 27, 36),     rgb565(29, 43, 59),
        rgb565(15, 22, 32),     rgb565(40, 55, 74),     rgb565(32, 43, 58),
        rgb565(242, 246, 250),  rgb565(126, 146, 168),  rgb565(34, 211, 238),
        rgb565(245, 158, 11),   rgb565(16, 185, 129),   rgb565(245, 158, 11),
        rgb565(239, 68, 68),    rgb565(10, 14, 18)
    },
    { // 1: Braun Studio
        "Braun Studio",
        rgb565(234, 231, 224),  rgb565(247, 245, 240),  rgb565(223, 219, 209),
        rgb565(218, 214, 204),  rgb565(184, 179, 168),  rgb565(206, 201, 190),
        rgb565(24, 26, 28),     rgb565(106, 110, 114),  rgb565(234, 88, 12),
        rgb565(217, 119, 6),    rgb565(5, 150, 105),    rgb565(217, 119, 6),
        rgb565(220, 38, 38),    rgb565(255, 255, 255)
    }
};
static uint8_t g_theme_idx = 0;
static const Theme& theme_of(uint8_t idx) { return THEMES[idx & 1]; }

// ============================================================
// 3. 页面枚举与 PSRAM 轨迹 / 路点序列 / 示波器状态（Core 1 独占写入）
// ============================================================
constexpr uint8_t PAGE_MON   = 0;
constexpr uint8_t PAGE_CTRL  = 1;
constexpr uint8_t PAGE_JOG   = 2;
constexpr uint8_t PAGE_CART  = 3;
constexpr uint8_t PAGE_TEACH = 4;
constexpr uint8_t PAGE_SCOPE = 5;
constexpr uint8_t PAGE_FACE  = 6;
constexpr uint8_t PAGE_SYS   = 7;
constexpr uint8_t NUM_PAGES  = 8;

constexpr size_t REC_BUF_CAP = 6000;
struct TrajPoint {
    uint32_t t_ms;
    float    q[NUM_JOINTS];
    float    tau_ext[NUM_ARM_JOINTS];
};
static TrajPoint* g_rec_buf        = nullptr;
static size_t     g_rec_count      = 0;
static bool       g_ram_has_rec    = false;
static bool       g_ram_unsaved    = false;
static bool       g_is_recording   = false;
static uint32_t   g_rec_start_ms   = 0;
static uint32_t   g_last_rec_ms    = 0;
static uint8_t    g_active_slot    = 1;      // 1..16
static uint16_t   g_slot_mask      = 0;      // 连续轨迹 /traj_XX.csv 占用掩码
static uint16_t   g_slot_pts[16]   = {};
static float      g_slot_dur_s[16] = {};
static uint16_t   g_wpt_mask       = 0;      // 路点序列 /wpt_XX.csv 占用掩码
static uint8_t    g_wpt_slot_cnt[16] = {};
static uint32_t   g_del_arm_until  = 0;
static uint32_t   g_ovw_arm_until  = 0;

// 非阻塞分片 CSV 存盘（Core 1 独占）
static bool   g_is_saving   = false;
static size_t g_save_idx    = 0;
static File   g_save_file;

// 统一回放控制选项（同时支持 TRAJ 连续轨迹与 WPT 路点序列）
static constexpr float   PLAY_SPEEDS[3] = {0.5f, 1.0f, 1.5f};
static constexpr uint8_t LOOP_PRESETS[4] = {1, 3, 5, 0};  // 0 = INF 无限循环
static uint8_t g_play_spd_idx = 1;     // 默认 1.0x
static bool    g_play_reverse = false; // false=FWD, true=REV 原路倒放
static uint8_t g_play_loop_idx = 0;    // 默认 1x (0->1, 1->3, 2->5, 3->INF)
static uint16_t g_play_loop_cur = 1;

// 连续轨迹回放状态
enum class PlayState : uint8_t { IDLE = 0, APPROACH, RUNNING, WPT_MOVE, WPT_GRIP };
static PlayState g_play_state              = PlayState::IDLE;
static size_t    g_play_count              = 0;
static uint32_t  g_play_t0_ms              = 0;
static float     g_play_q0[NUM_ARM_JOINTS] = {};
static uint32_t  g_play_idx_hint           = 0;
static uint32_t  g_play_total_ms           = 0;

// 关键路点编排状态（WPT 模式，最多 16 个关键姿态）
static bool     g_teach_is_wpt    = false;
static Waypoint g_wpt_buf[MAX_WAYPOINTS]{};
static uint8_t  g_wpt_count       = 0;
static bool     g_wpt_unsaved     = false;
static uint8_t  g_wpt_loaded_slot = 0;
static uint8_t  g_wpt_exec_ord    = 0;
static float    g_wpt_seg_dur_s   = 2.0f;
static float    g_wpt_p0[3]       = {};
static float    g_wpt_R0[9]       = {};
static float    g_wpt_p1[3]       = {};
static float    g_wpt_R1[9]       = {};
static uint32_t g_wpt_grip_t0_ms  = 0;

// 掌上示波器环形缓存（Core 1 写入，Core 0 锁内快照单通道）
static portMUX_TYPE g_scope_mux   = portMUX_INITIALIZER_UNLOCKED;
static ScopeRing    g_scope_ring;
static uint8_t      g_scope_joint = 1;  // 默认看 J2（主承重轴最有代表性）
static ScopeChan    g_scope_chan  = ScopeChan::POS_DUAL;
static bool         g_scope_freeze = false;

// ============================================================
// 4. 线程安全 ESP-NOW 通信、安全防撞盒与负载参数
// ============================================================
static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static uint8_t  g_base_mac[6]   = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static bool     g_base_paired   = false;
static char     g_my_mac_str[20] = "00:00:00:00:00:00";

static portMUX_TYPE    g_telem_mux       = portMUX_INITIALIZER_UNLOCKED;
static TelemetryPacket g_rx_telem_isr{};
static uint8_t         g_rx_src_mac[6]   = {};
static uint32_t        g_rx_telem_ms_isr = 0;
static bool            g_rx_telem_new    = false;

static TelemetryPacket g_rx_telem{};
static uint32_t        g_last_rx_ms       = 0;
static uint16_t        g_cmd_seq          = 0;
static uint16_t        g_cfg_seq          = 0;
static uint16_t        g_pending_flags    = 0;
static uint8_t         g_pending_preset   = 0;
static uint8_t         g_pending_sjoint   = 0;
static BaseMode        g_req_mode         = BaseMode::LISTEN_ONLY;
static float           g_drag_scale       = DEFAULT_TEACH_SCALE;
static float           g_imp_scale        = 1.6f;   // 0.5..3.0 (50%..300%, NVS)
static uint8_t         g_ctrl_slider_mode = 0;      // 0=ZERO-G, 1=IMP+G, 2=PAYLOAD
static float           g_q_jog[NUM_ARM_JOINTS]  = {};
static float           g_v_jog[NUM_ARM_JOINTS]  = {};
static float           g_grip_target      = GRIPPER_COMMON_OPEN_RAD;
static bool            g_arm_synced       = false;
static bool            g_grip_synced      = false;

// 末端临时负载质量（双向同步底座 + NVS 持久）
static uint16_t g_payload_g = 0;      // 0..500 g

// Web Studio 配置镜像（默认对齐封板 M3 Frozen 精确 10 维重力基投影）
static float   g_cfg_grav10[10] = {
    -0.845501f, -0.031013f,  0.511336f,  0.141781f,  0.014100f,
     0.000861f, -0.004964f,  0.007345f,  0.000039f,  0.157143f
};
static float   g_cfg_coll_scale    = 1.0f;
static float   g_cfg_fold_pose[6]  = {
    POSE_TAUGHT_HOME[0], POSE_TAUGHT_HOME[1], POSE_TAUGHT_HOME[2],
    POSE_TAUGHT_HOME[3], POSE_TAUGHT_HOME[4], POSE_TAUGHT_HOME[5]
};
static bool    g_cfg_auto_posvel   = false;
static uint8_t g_cfg_sync_retries  = 0;
static uint32_t g_last_cfg_sync_ms = 0;

// 笛卡尔步长挡位：0=FINE (2mm/1°), 1=MID (5mm/2.5°), 2=FAST (10mm/5°)
static uint8_t g_cart_step_idx = 1;
static constexpr float CART_POS_STEPS_M[3]   = {0.002f, 0.005f, 0.010f};
static constexpr float CART_ROT_STEPS_RAD[3] = {0.01745f, 0.04363f, 0.08727f};

static Preferences g_prefs;
static WebServer   g_web(80);
static bool        g_webap_mode = false;
static bool        g_show_blackbox = false;

// ============================================================
// 5. 硬件输入（独立自旋锁保护 ISR 编码器计数器，杜绝跨核/中断撕裂）
// ============================================================
static portMUX_TYPE g_enc_mux   = portMUX_INITIALIZER_UNLOCKED;
static int32_t      g_enc_raw   = 0;
static uint8_t      g_enc_state = 0;
static const int8_t QEM_TABLE[16] = {0,-1,+1,0,+1,0,0,-1,-1,0,0,+1,0,+1,-1,0};

void IRAM_ATTR on_enc_isr() {
    uint8_t ab = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
    portENTER_CRITICAL_ISR(&g_enc_mux);
    g_enc_raw  += QEM_TABLE[((g_enc_state & 0x03) << 2) | ab];
    g_enc_state = ab;
    portEXIT_CRITICAL_ISR(&g_enc_mux);
}

static int32_t read_enc_raw_safe() {
    portENTER_CRITICAL(&g_enc_mux);
    int32_t v = g_enc_raw;
    portEXIT_CRITICAL(&g_enc_mux);
    return v;
}

struct DebouncedBtn {
    int      pin;
    bool     stable     = false;
    bool     last_raw   = false;
    uint32_t change_ms  = 0;
    uint32_t press_ms   = 0;
    bool     long_fired = false;
    uint32_t last_click = 0;
    uint8_t  clicks     = 0;
};
static DebouncedBtn g_btn_push{PIN_ENC_PUSH};
static DebouncedBtn g_btn_k0{PIN_KEY_K0};

enum class BtnEvent : uint8_t { NONE, SHORT, LONG, DOUBLE };

static BtnEvent poll_button(DebouncedBtn& b, uint32_t now, bool enable_double, uint32_t long_ms = 750) {
    bool raw = (digitalRead(b.pin) == LOW);
    if (raw != b.last_raw) { b.last_raw = raw; b.change_ms = now; }
    if ((now - b.change_ms) >= 28 && raw != b.stable) {
        b.stable = raw;
        if (b.stable) {
            b.press_ms   = now;
            b.long_fired = false;
        } else if (!b.long_fired) {
            if (!enable_double) return BtnEvent::SHORT;
            if (now - b.last_click < 240) {
                b.clicks = 0;
                return BtnEvent::DOUBLE;
            }
            b.last_click = now;
            b.clicks = 1;
        }
    }
    if (b.stable && !b.long_fired && (now - b.press_ms >= long_ms)) {
        b.long_fired = true;
        b.clicks = 0;
        return BtnEvent::LONG;
    }
    if (enable_double && !b.stable && b.clicks == 1 && (now - b.last_click >= 240)) {
        b.clicks = 0;
        return BtnEvent::SHORT;
    }
    return BtnEvent::NONE;
}

// ============================================================
// 6. 页面与光标状态 + Core 1 -> Core 0 原子 UI 快照
// ============================================================
static uint8_t  g_page             = PAGE_MON;
static int      g_cursor           = 0;
static bool     g_editing          = false;
constexpr uint32_t IDLE_FACE_TIMEOUT_MS = 30000;  // 空闲 30 秒自动切全屏纯表情屏保
static avatar::FaceOverride g_face_override  = avatar::FaceOverride::LIVE;
static avatar::GazeMode     g_gaze_mode      = avatar::GazeMode::AUTO;
static bool                 g_face_screensaver = false;
static uint32_t             g_last_input_ms  = 0;
static int32_t  g_enc_prev         = 0;
static uint32_t g_last_cmd_tx_ms   = 0;
static uint32_t g_last_jog_step_ms = 0;
static char     g_toast[48]        = "";
static uint32_t g_toast_until      = 0;
static bool     g_toast_is_warn    = false;

struct UiSnapshot {
    uint8_t         theme_idx;
    uint8_t         page;
    int             cursor;
    bool            editing;
    bool            show_blackbox;
    uint32_t        last_rx_ms;
    TelemetryPacket telem;
    BaseMode        req_mode;
    float           drag_scale;
    float           imp_scale;
    uint8_t         ctrl_slider_mode;
    uint16_t        payload_g;
    float           q_jog[NUM_ARM_JOINTS];
    float           grip_target;
    uint8_t         cart_step_idx;
    bool            cfg_auto_posvel;
    float           cfg_coll_scale;
    char            my_mac_str[20];
    char            toast[48];
    uint32_t        toast_until;
    bool            toast_is_warn;

    // TEACH / WPT 状态镜像
    bool            teach_is_wpt;
    uint8_t         active_slot;
    uint16_t        slot_mask;
    uint16_t        slot_pts[16];
    float           slot_dur_s[16];
    uint16_t        wpt_mask;
    uint8_t         wpt_slot_cnt[16];
    bool            is_recording;
    uint32_t        rec_start_ms;
    uint32_t        rec_count;
    bool            ram_has_rec;
    bool            ram_unsaved;
    bool            is_saving;
    uint32_t        save_idx;
    PlayState       play_state;
    uint32_t        play_count;
    uint32_t        play_idx_hint;
    uint8_t         play_spd_idx;
    bool            play_reverse;
    uint8_t         play_loop_idx;
    uint16_t        play_loop_cur;
    uint32_t        del_arm_until;
    uint32_t        ovw_arm_until;
    uint8_t         wpt_count;
    bool            wpt_unsaved;
    uint8_t         wpt_exec_ord;
    WptGripAct      wpt_last_grip;
    WptSegType      wpt_last_seg;

    // SCOPE 状态镜像
    uint8_t         scope_joint;
    ScopeChan       scope_chan;
    bool            scope_freeze;

    // FACE (Stack-chan 表情页 & 30s 空闲全屏屏保) 状态镜像
    avatar::FaceOverride face_override;
    avatar::GazeMode     gaze_mode;
    bool                 face_screensaver;
};

static portMUX_TYPE g_ui_mux = portMUX_INITIALIZER_UNLOCKED;
static UiSnapshot   g_ui_shared{};
static uint32_t     g_last_ui_pub_ms = 0;

static void publish_ui_snapshot(uint32_t now) {
    UiSnapshot snap{};
    snap.theme_idx        = g_theme_idx;
    snap.page             = g_page;
    snap.cursor           = g_cursor;
    snap.editing          = g_editing;
    snap.show_blackbox    = g_show_blackbox;
    snap.last_rx_ms       = g_last_rx_ms;
    snap.telem            = g_rx_telem;
    snap.req_mode         = g_req_mode;
    snap.drag_scale       = g_drag_scale;
    snap.imp_scale        = g_imp_scale;
    snap.ctrl_slider_mode = g_ctrl_slider_mode;
    snap.payload_g        = g_payload_g;
    for (int i = 0; i < NUM_ARM_JOINTS; ++i) snap.q_jog[i] = g_q_jog[i];
    snap.grip_target      = g_grip_target;
    snap.cart_step_idx    = g_cart_step_idx;
    snap.cfg_auto_posvel  = g_cfg_auto_posvel;
    snap.cfg_coll_scale   = g_cfg_coll_scale;
    memcpy(snap.my_mac_str, g_my_mac_str, sizeof(snap.my_mac_str));
    memcpy(snap.toast, g_toast, sizeof(snap.toast));
    snap.toast_until      = g_toast_until;
    snap.toast_is_warn    = g_toast_is_warn;

    snap.teach_is_wpt     = g_teach_is_wpt;
    snap.active_slot      = g_active_slot;
    snap.slot_mask        = g_slot_mask;
    memcpy(snap.slot_pts, g_slot_pts, sizeof(snap.slot_pts));
    memcpy(snap.slot_dur_s, g_slot_dur_s, sizeof(snap.slot_dur_s));
    snap.wpt_mask         = g_wpt_mask;
    memcpy(snap.wpt_slot_cnt, g_wpt_slot_cnt, sizeof(snap.wpt_slot_cnt));
    snap.is_recording     = g_is_recording;
    snap.rec_start_ms     = g_rec_start_ms;
    snap.rec_count        = static_cast<uint32_t>(g_rec_count);
    snap.ram_has_rec      = g_ram_has_rec;
    snap.ram_unsaved      = g_ram_unsaved;
    snap.is_saving        = g_is_saving;
    snap.save_idx         = static_cast<uint32_t>(g_save_idx);
    snap.play_state       = g_play_state;
    snap.play_count       = static_cast<uint32_t>(g_play_count);
    snap.play_idx_hint    = g_play_idx_hint;
    snap.play_spd_idx     = g_play_spd_idx;
    snap.play_reverse     = g_play_reverse;
    snap.play_loop_idx    = g_play_loop_idx;
    snap.play_loop_cur    = g_play_loop_cur;
    snap.del_arm_until    = g_del_arm_until;
    snap.ovw_arm_until    = g_ovw_arm_until;
    snap.wpt_count        = g_wpt_count;
    snap.wpt_unsaved      = g_wpt_unsaved;
    snap.wpt_exec_ord     = g_wpt_exec_ord;
    snap.wpt_last_grip    = (g_wpt_count > 0) ? g_wpt_buf[g_wpt_count - 1].grip_act : WptGripAct::KEEP;
    snap.wpt_last_seg     = (g_wpt_count > 0) ? g_wpt_buf[g_wpt_count - 1].seg_type : WptSegType::JOINT_ZVD;

    snap.scope_joint      = g_scope_joint;
    snap.scope_chan       = g_scope_chan;
    snap.scope_freeze     = g_scope_freeze;

    snap.face_override    = g_face_override;
    snap.gaze_mode        = g_gaze_mode;
    snap.face_screensaver = g_face_screensaver;

    portENTER_CRITICAL(&g_ui_mux);
    g_ui_shared = snap;
    portEXIT_CRITICAL(&g_ui_mux);
}

static void show_toast(const char* msg, uint32_t dur_ms = 1400, bool warn = false) {
    snprintf(g_toast, sizeof(g_toast), "%s", msg);
    g_toast_until   = millis() + dur_ms;
    g_toast_is_warn = warn;
}

static bool is_link_online_snap(const UiSnapshot& s, uint32_t now) {
    return s.last_rx_ms != 0 && (now - s.last_rx_ms) < 800;
}

static bool is_arm_enabled_telem(const TelemetryPacket& t) {
    for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
        if (!(t.online_mask & (1U << i)) || t.err_code[i] != 0x1) return false;
    }
    return true;
}

static bool is_arm_enabled() {
    return is_arm_enabled_telem(g_rx_telem);
}

static void sync_arm_to_actual() {
    for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
        g_q_jog[i] = g_rx_telem.q_model[i];
        g_v_jog[i] = 0.0f;
    }
    kin::clamp_model_joints(g_q_jog, 0.02f);
    g_arm_synced = true;
}

static void sync_grip_to_actual() {
    g_grip_target = constrain(g_rx_telem.q_model[6], 0.0f, GRIPPER_MAX_OPEN_RAD);
    g_grip_synced = true;
}

static void register_peer(const uint8_t mac[6]) {
    if (esp_now_is_peer_exist(mac)) return;
    esp_now_peer_info_t peer{};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = 0;
    peer.encrypt = false;
    esp_now_add_peer(&peer);
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void on_espnow_recv(const esp_now_recv_info* info, const uint8_t* data, int len) {
    const uint8_t* mac = info->src_addr;
#else
void on_espnow_recv(const uint8_t* mac, const uint8_t* data, int len) {
#endif
    if (len == sizeof(TelemetryPacket) && data[0] == PKT_MAGIC_TELEM) {
        portENTER_CRITICAL(&g_telem_mux);
        memcpy(&g_rx_telem_isr, data, sizeof(TelemetryPacket));
        memcpy(g_rx_src_mac, mac, 6);
        g_rx_telem_ms_isr = millis();
        g_rx_telem_new = true;
        portEXIT_CRITICAL(&g_telem_mux);
    }
}

static void send_cmd_now(bool include_arm, bool include_grip) {
    CommandPacket cmd{};
    cmd.magic               = PKT_MAGIC_CMD;
    cmd.req_mode            = static_cast<uint8_t>(g_req_mode);
    cmd.seq                 = g_cmd_seq++;
    cmd.flags               = g_pending_flags;
    cmd.preset_id           = g_pending_preset;
    cmd.single_joint_idx    = g_pending_sjoint;
    cmd.drag_scale          = g_drag_scale;
    cmd.imp_scale           = g_imp_scale;
    cmd.gripper_target_open = g_grip_target;
    cmd.gripper_torque_lim  = 0.0f;
    cmd.payload_g           = g_payload_g;

    if ((cmd.flags & CMD_FLAG_DISABLE) && !(cmd.flags & CMD_FLAG_SINGLE_JOINT) && g_cfg_auto_posvel) {
        cmd.flags |= CMD_FLAG_RESTORE_POSVEL;
    }
    if (include_arm && g_arm_synced) {
        cmd.flags |= CMD_FLAG_USE_ARM_TGT;
        for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
            cmd.q_target_model[i] = g_q_jog[i];
            cmd.v_target_model[i] = g_v_jog[i];
        }
    }
    if (include_grip && g_grip_synced) {
        cmd.flags |= CMD_FLAG_USE_GRIP_TGT;
        cmd.gripper_target_open = g_grip_target;
    }

    const uint8_t* dst = g_base_paired ? g_base_mac : BROADCAST_MAC;
    esp_now_send(dst, reinterpret_cast<const uint8_t*>(&cmd), sizeof(cmd));
    g_pending_flags  = 0;
    g_pending_preset = 0;
    g_pending_sjoint = 0;
}

static void send_config_to_base() {
    ConfigPacket cfg{};
    cfg.magic               = PKT_MAGIC_CONFIG;
    cfg.seq                 = g_cfg_seq++;
    cfg.update_mask         = 0x1F;  // grav10 + coll + fold + autopv + payload
    cfg.collision_scale     = g_cfg_coll_scale;
    cfg.auto_restore_posvel = g_cfg_auto_posvel ? 1U : 0U;
    for (int i = 0; i < 10; ++i) cfg.grav_params[i] = g_cfg_grav10[i];
    for (int i = 0; i < NUM_ARM_JOINTS; ++i) cfg.fold_pose_model[i] = g_cfg_fold_pose[i];
    cfg.payload_g           = g_payload_g;

    const uint8_t* dst = g_base_paired ? g_base_mac : BROADCAST_MAC;
    esp_now_send(dst, reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg));
}

static void save_payload_nvs() {
    g_prefs.begin("dm_hh", false);
    g_prefs.putUShort("pay_g", g_payload_g);
    g_prefs.end();
    g_pending_flags |= CMD_FLAG_SYNC_PAYLOAD;
    g_cfg_sync_retries = 3;
}

// ============================================================
// 7. LittleFS 分片存盘、连续轨迹 & 路点序列读写（Core 1 独占）
// ============================================================
static String slot_path(uint8_t slot) {
    char buf[24];
    snprintf(buf, sizeof(buf), "/traj_%02u.csv", slot);
    return String(buf);
}

static String wpt_path(uint8_t slot) {
    char buf[24];
    snprintf(buf, sizeof(buf), "/wpt_%02u.csv", slot);
    return String(buf);
}

static void scan_single_slot(uint8_t slot) {
    if (slot < 1 || slot > 16) return;
    int idx = slot - 1;

    // 1) 扫描连续示教轨迹 /traj_XX.csv
    String p = slot_path(slot);
    if (!LittleFS.exists(p)) {
        g_slot_mask &= ~static_cast<uint16_t>(1U << idx);
        g_slot_pts[idx]   = 0;
        g_slot_dur_s[idx] = 0.0f;
    } else {
        File f = LittleFS.open(p, "r");
        if (f) {
            g_slot_mask |= static_cast<uint16_t>(1U << idx);
            uint16_t pts = 0;
            unsigned long last_t = 0;
            f.readStringUntil('\n');
            while (f.available()) {
                String line = f.readStringUntil('\n');
                if (line.length() < 10) continue;
                unsigned long t = 0;
                if (sscanf(line.c_str(), "%lu,", &t) == 1) {
                    last_t = t;
                    pts++;
                }
            }
            f.close();
            g_slot_pts[idx]   = pts;
            g_slot_dur_s[idx] = static_cast<float>(last_t) * 0.001f;
        }
    }

    // 2) 扫描路点序列 /wpt_XX.csv
    String wp = wpt_path(slot);
    if (!LittleFS.exists(wp)) {
        g_wpt_mask &= ~static_cast<uint16_t>(1U << idx);
        g_wpt_slot_cnt[idx] = 0;
    } else {
        File f = LittleFS.open(wp, "r");
        if (f) {
            uint8_t cnt = 0;
            f.readStringUntil('\n');
            while (f.available() && cnt < MAX_WAYPOINTS) {
                String line = f.readStringUntil('\n');
                if (line.length() >= 10) cnt++;
            }
            f.close();
            if (cnt > 0) {
                g_wpt_mask |= static_cast<uint16_t>(1U << idx);
                g_wpt_slot_cnt[idx] = cnt;
            } else {
                g_wpt_mask &= ~static_cast<uint16_t>(1U << idx);
                g_wpt_slot_cnt[idx] = 0;
            }
        }
    }
}

static void refresh_slot_mask() {
    for (uint8_t s = 1; s <= 16; ++s) scan_single_slot(s);
}

static void start_async_save() {
    if (g_rec_count < 2 || !g_rec_buf) {
        show_toast("NOTHING TO SAVE", 1200, true);
        return;
    }
    String path = slot_path(g_active_slot);
    g_save_file = LittleFS.open(path, "w");
    if (!g_save_file) {
        show_toast("FS OPEN ERR", 1800, true);
        return;
    }
    g_save_file.println("t_ms,j1,j2,j3,j4,j5,j6,grip,tx1,tx2,tx3,tx4,tx5,tx6");
    g_save_idx  = 0;
    g_is_saving = true;
    show_toast("SAVING CSV...");
}

static void step_async_save() {
    if (!g_is_saving) return;
    char line[160];
    for (int k = 0; k < 12 && g_save_idx < g_rec_count; ++k, ++g_save_idx) {
        const auto& pt = g_rec_buf[g_save_idx];
        snprintf(line, sizeof(line),
                 "%lu,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                 (unsigned long)pt.t_ms,
                 pt.q[0], pt.q[1], pt.q[2], pt.q[3], pt.q[4], pt.q[5], pt.q[6],
                 pt.tau_ext[0], pt.tau_ext[1], pt.tau_ext[2],
                 pt.tau_ext[3], pt.tau_ext[4], pt.tau_ext[5]);
        g_save_file.print(line);
    }
    if (g_save_idx >= g_rec_count) {
        g_save_file.close();
        g_is_saving   = false;
        g_ram_unsaved = false;
        scan_single_slot(g_active_slot);
        char msg[36];
        snprintf(msg, sizeof(msg), "SAVED S%02u (%u PTS)", g_active_slot, (unsigned)g_rec_count);
        show_toast(msg, 2000);
    }
}

static bool save_wpt_slot(uint8_t slot) {
    if (g_wpt_count == 0) return false;
    File f = LittleFS.open(wpt_path(slot), "w");
    if (!f) return false;
    f.println("idx,j1,j2,j3,j4,j5,j6,grip,act,seg");
    char line[128];
    for (uint8_t i = 0; i < g_wpt_count; ++i) {
        const auto& w = g_wpt_buf[i];
        snprintf(line, sizeof(line), "%u,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%u,%u\n",
                 (unsigned)i,
                 w.q[0], w.q[1], w.q[2], w.q[3], w.q[4], w.q[5],
                 w.grip_open,
                 static_cast<unsigned>(w.grip_act),
                 static_cast<unsigned>(w.seg_type));
        f.print(line);
    }
    f.close();
    g_wpt_unsaved     = false;
    g_wpt_loaded_slot = slot;
    scan_single_slot(slot);
    return true;
}

static bool load_wpt_slot(uint8_t slot) {
    File f = LittleFS.open(wpt_path(slot), "r");
    if (!f) return false;
    g_wpt_count = 0;
    f.readStringUntil('\n');
    while (f.available() && g_wpt_count < MAX_WAYPOINTS) {
        String s = f.readStringUntil('\n');
        if (s.length() < 10) continue;
        Waypoint w{};
        unsigned idx = 0, act = 0, seg = 0;
        int n = sscanf(s.c_str(), "%u,%f,%f,%f,%f,%f,%f,%f,%u,%u",
                       &idx,
                       &w.q[0], &w.q[1], &w.q[2], &w.q[3], &w.q[4], &w.q[5],
                       &w.grip_open, &act, &seg);
        if (n >= 8) {
            bool ok = true;
            for (int j = 0; j < NUM_ARM_JOINTS; ++j) if (!std::isfinite(w.q[j])) ok = false;
            if (!ok) continue;
            kin::clamp_model_joints(w.q, 0.02f);
            w.grip_open = constrain(w.grip_open, 0.0f, GRIPPER_MAX_OPEN_RAD);
            w.grip_act  = static_cast<WptGripAct>(std::min<unsigned>(act, 3U));
            w.seg_type  = static_cast<WptSegType>(std::min<unsigned>(seg, 1U));
            g_wpt_buf[g_wpt_count++] = w;
        }
    }
    f.close();
    g_wpt_unsaved     = false;
    g_wpt_loaded_slot = slot;
    return g_wpt_count >= 1;
}

// 零相位三遍高斯平滑 [0.25, 0.5, 0.25]：剥离 20Hz/30Hz 采样拍频台阶与手抖，同时严格锁死起止点
static void smooth_recorded_traj(TrajPoint* buf, size_t count) {
    if (!buf || count < 4) return;
    for (int pass = 0; pass < 3; ++pass) {
        float prev_q[NUM_ARM_JOINTS];
        for (int j = 0; j < NUM_ARM_JOINTS; ++j) prev_q[j] = buf[0].q[j];
        for (size_t i = 1; i + 1 < count; ++i) {
            for (int j = 0; j < NUM_ARM_JOINTS; ++j) {
                float cur = buf[i].q[j];
                buf[i].q[j] = 0.25f * prev_q[j] + 0.50f * cur + 0.25f * buf[i + 1].q[j];
                prev_q[j] = cur;
            }
        }
    }
}

static bool load_slot_into_psram(uint8_t slot) {
    if (!g_rec_buf) return false;
    File f = LittleFS.open(slot_path(slot), "r");
    if (!f) return false;
    g_play_count = 0;
    uint32_t prev_t = 0;
    f.readStringUntil('\n');
    while (f.available() && g_play_count < REC_BUF_CAP) {
        String s = f.readStringUntil('\n');
        if (s.length() < 10) continue;
        TrajPoint pt{};
        unsigned long t = 0;
        int n = sscanf(s.c_str(), "%lu,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f",
                       &t,
                       &pt.q[0], &pt.q[1], &pt.q[2], &pt.q[3], &pt.q[4], &pt.q[5], &pt.q[6],
                       &pt.tau_ext[0], &pt.tau_ext[1], &pt.tau_ext[2],
                       &pt.tau_ext[3], &pt.tau_ext[4], &pt.tau_ext[5]);
        if (n >= 8) {
            bool ok = true;
            for (int j = 0; j < NUM_JOINTS; ++j) {
                if (!std::isfinite(pt.q[j])) { ok = false; break; }
            }
            if (!ok) continue;
            uint32_t cur_t = static_cast<uint32_t>(t);
            if (g_play_count > 0 && cur_t < prev_t) cur_t = prev_t + 50;
            prev_t = cur_t;
            pt.t_ms = cur_t;
            kin::clamp_model_joints(pt.q, 0.02f);
            pt.q[6] = constrain(pt.q[6], 0.0f, GRIPPER_MAX_OPEN_RAD);
            g_rec_buf[g_play_count++] = pt;
        }
    }
    f.close();
    if (g_play_count >= 4) smooth_recorded_traj(g_rec_buf, g_play_count);
    return g_play_count >= 2;
}

static float min_jerk_s(float u) {
    u = constrain(u, 0.0f, 1.0f);
    float u2 = u * u, u3 = u2 * u;
    return u3 * (10.0f - 15.0f * u + 6.0f * u2);
}

static float min_jerk_ds(float u, float T) {
    u = constrain(u, 0.0f, 1.0f);
    float u2 = u * u, u3 = u2 * u, u4 = u3 * u;
    return (30.0f * u2 - 60.0f * u3 + 30.0f * u4) / std::max(0.1f, T);
}

// Catmull-Rom C1 三次样条插值：消除 50ms 路点边界速度跳变，丝滑无卡顿
static void catmull_rom_eval(float p0, float p1, float p2, float p3,
                             float u, float& out_p, float& out_dp_du) {
    float u2 = u * u;
    float u3 = u2 * u;
    float a0 = 2.0f * p1;
    float a1 = -p0 + p2;
    float a2 = 2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3;
    float a3 = -p0 + 3.0f * p1 - 3.0f * p2 + p3;
    out_p     = 0.5f * (a0 + a1 * u + a2 * u2 + a3 * u3);
    out_dp_du = 0.5f * (a1 + 2.0f * a2 * u + 3.0f * a3 * u2);
}

static uint8_t wpt_index_for_ord(uint8_t ord) {
    if (g_wpt_count == 0) return 0;
    return g_play_reverse ? static_cast<uint8_t>(g_wpt_count - 1U - ord) : ord;
}

static void start_wpt_segment(uint8_t ord, uint32_t now) {
    uint8_t idx = wpt_index_for_ord(ord);
    const Waypoint& dst = g_wpt_buf[idx];
    float speed = PLAY_SPEEDS[g_play_spd_idx];

    for (int i = 0; i < NUM_ARM_JOINTS; ++i) g_play_q0[i] = g_q_jog[i];
    kin::fk_pose_mat(g_play_q0, g_wpt_p0, g_wpt_R0);
    kin::fk_pose_mat(dst.q,     g_wpt_p1, g_wpt_R1);

    float max_dq = 0.0f;
    for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
        max_dq = std::max(max_dq, fabsf(dst.q[i] - g_play_q0[i]));
    }
    if (dst.seg_type == WptSegType::CART_SE3) {
        float dx = g_wpt_p1[0] - g_wpt_p0[0];
        float dy = g_wpt_p1[1] - g_wpt_p0[1];
        float dz = g_wpt_p1[2] - g_wpt_p0[2];
        float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
        float ang  = kin::se3_geodesic_angle(g_wpt_R0, g_wpt_R1);
        float base_t = std::max(dist / 0.11f, ang / 0.65f) + 0.65f;
        g_wpt_seg_dur_s = constrain(base_t / speed, 0.8f, 6.0f);
    } else {
        float base_t = max_dq / 0.48f + 0.70f;
        g_wpt_seg_dur_s = constrain(base_t / speed, 0.8f, 6.0f);
    }
    g_wpt_exec_ord = ord;
    g_play_t0_ms   = now;
    g_play_state   = PlayState::WPT_MOVE;
}

// 统一回放步进器：支持倍速 (0.5/1.0/1.5x)、原路倒放 (REV)、N 次循环 (1/3/5/INF) 与 WPT 路点序列
static void step_safe_replay(uint32_t now) {
    if (g_play_state == PlayState::IDLE) return;
    if (!is_arm_enabled() || g_rx_telem.safety_trip != 0) {
        g_play_state = PlayState::IDLE;
        g_req_mode   = BaseMode::HOLD_POS;
        return;
    }

    const float   speed    = PLAY_SPEEDS[g_play_spd_idx];
    const uint8_t loop_lim = LOOP_PRESETS[g_play_loop_idx];  // 0 = INF

    // --- 分支 A：连续轨迹回放 (APPROACH -> RUNNING) ---
    if (g_play_state == PlayState::APPROACH) {
        const size_t start_i = g_play_reverse ? (g_play_count - 1) : 0;
        const float approach_dur = 2.8f;
        float u  = (now - g_play_t0_ms) / (approach_dur * 1000.0f);
        float s  = min_jerk_s(u);
        float ds = min_jerk_ds(u, approach_dur);

        float max_dq = 0.0f;
        for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
            float dq = g_rec_buf[start_i].q[i] - g_play_q0[i];
            if (fabsf(dq) > max_dq) max_dq = fabsf(dq);
            g_q_jog[i] = g_play_q0[i] + dq * s;
            g_v_jog[i] = dq * ds;
        }
        // 低空桌面安全自动抬臂封装（对齐 m3_fast_feedforward.py: build_safe_lifted_waypoints）
        if (g_play_q0[1] > 1.80f && g_rec_buf[start_i].q[1] > 1.80f && max_dq > 0.15f) {
            float lift = std::min(0.26f, std::max(0.0f, std::min(g_play_q0[1], g_rec_buf[start_i].q[1]) - 0.60f));
            g_q_jog[1] -= lift * 4.0f * s * (1.0f - s);
            g_v_jog[1] -= lift * 4.0f * (1.0f - 2.0f * s) * ds;
        }
        kin::clamp_model_joints(g_q_jog, 0.02f);
        g_grip_target = constrain(g_rec_buf[start_i].q[6], 0.0f, GRIPPER_MAX_OPEN_RAD);
        g_arm_synced  = true;
        g_grip_synced = true;
        if (u >= 1.0f) {
            g_play_state    = PlayState::RUNNING;
            g_play_t0_ms    = now;
            g_play_total_ms = g_rec_buf[g_play_count - 1].t_ms;
            g_play_idx_hint = g_play_reverse ? static_cast<uint32_t>(g_play_count - 1) : 0U;
        }
        return;
    }

    if (g_play_state == PlayState::RUNNING) {
        float el_scaled = static_cast<float>(now - g_play_t0_ms) * speed;
        bool finished = (el_scaled >= static_cast<float>(g_play_total_ms));

        if (!finished) {
            float t_query = g_play_reverse ? std::max(0.0f, static_cast<float>(g_play_total_ms) - el_scaled)
                                           : el_scaled;
            if (!g_play_reverse) {
                while (g_play_idx_hint + 1 < g_play_count &&
                       static_cast<float>(g_rec_buf[g_play_idx_hint + 1].t_ms) <= t_query) {
                    g_play_idx_hint++;
                }
            } else {
                while (g_play_idx_hint > 1 &&
                       static_cast<float>(g_rec_buf[g_play_idx_hint - 1].t_ms) >= t_query) {
                    g_play_idx_hint--;
                }
            }
            size_t i1 = g_play_reverse ? (g_play_idx_hint > 0 ? g_play_idx_hint - 1 : 0) : g_play_idx_hint;
            size_t i2 = std::min(g_play_count - 1, i1 + 1);
            size_t i0 = (i1 > 0) ? (i1 - 1) : 0;
            size_t i3 = std::min(g_play_count - 1, i2 + 1);
            const auto& p0 = g_rec_buf[i0];
            const auto& p1 = g_rec_buf[i1];
            const auto& p2 = g_rec_buf[i2];
            const auto& p3 = g_rec_buf[i3];

            float dt_ms = std::max(1.0f, static_cast<float>(p2.t_ms - p1.t_ms));
            float dt_s  = dt_ms * 0.001f;
            float u     = constrain((t_query - static_cast<float>(p1.t_ms)) / dt_ms, 0.0f, 1.0f);
            float dir_v = g_play_reverse ? -speed : +speed;

            for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
                float q_val, dq_du;
                catmull_rom_eval(p0.q[i], p1.q[i], p2.q[i], p3.q[i], u, q_val, dq_du);
                g_q_jog[i] = q_val;
                g_v_jog[i] = (dq_du / dt_s) * dir_v;
            }
            kin::clamp_model_joints(g_q_jog, 0.02f);
            g_grip_target = constrain(p1.q[6] + (p2.q[6] - p1.q[6]) * u, 0.0f, GRIPPER_MAX_OPEN_RAD);
            return;
        }

        // 当前一轮连续回放结束：检查循环次数与二级温保
        size_t end_i = g_play_reverse ? 0 : (g_play_count - 1);
        for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
            g_q_jog[i] = g_rec_buf[end_i].q[i];
            g_v_jog[i] = 0.0f;
        }
        g_grip_target = constrain(g_rec_buf[end_i].q[6], 0.0f, GRIPPER_MAX_OPEN_RAD);

        bool next_loop = (loop_lim == 0 || g_play_loop_cur < loop_lim);
        if (next_loop) {
            if (g_rx_telem.status_flags & TELEM_FLAG_TEMP_PAUSE) {
                g_play_state = PlayState::IDLE;
                g_req_mode   = BaseMode::HOLD_POS;
                show_toast("HOT >=125C! LOOP STOP", 2000, true);
                return;
            }
            g_play_loop_cur++;
            for (int i = 0; i < NUM_ARM_JOINTS; ++i) g_play_q0[i] = g_q_jog[i];
            g_play_t0_ms = now;
            g_play_state = PlayState::APPROACH;
            char msg[32];
            snprintf(msg, sizeof(msg), "LOOP #%u APPROACH", (unsigned)g_play_loop_cur);
            show_toast(msg, 1200);
        } else {
            g_play_state = PlayState::IDLE;
            g_req_mode   = BaseMode::HOLD_POS;
            show_toast("REPLAY COMPLETE");
        }
        return;
    }

    // --- 分支 B：关键路点序列执行 (WPT_MOVE -> WPT_GRIP) ---
    if (g_play_state == PlayState::WPT_MOVE) {
        uint8_t idx = wpt_index_for_ord(g_wpt_exec_ord);
        const Waypoint& dst = g_wpt_buf[idx];
        float el_s = (now - g_play_t0_ms) * 0.001f;
        float s = 0.0f, ds = 0.0f;

        float q_cand[NUM_ARM_JOINTS];
        if (dst.seg_type == WptSegType::CART_SE3) {
            float u = constrain(el_s / std::max(0.2f, g_wpt_seg_dur_s), 0.0f, 1.0f);
            s  = min_jerk_s(u);
            ds = min_jerk_ds(u, g_wpt_seg_dur_s);
            if (!kin::se3_geodesic_track_step(g_q_jog, g_wpt_p0, g_wpt_R0, g_wpt_p1, g_wpt_R1, s, q_cand, 0.07f)) {
                // 奇异区优雅降级为关节插值，不卡死
                for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
                    q_cand[i] = g_play_q0[i] + (dst.q[i] - g_play_q0[i]) * s;
                }
            }
            for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
                g_v_jog[i] = (dst.q[i] - g_play_q0[i]) * ds;
            }
        } else {
            kin::scurve_zvd_eval(el_s, g_wpt_seg_dur_s, s, ds);
            float max_dq = 0.0f;
            for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
                float dq = dst.q[i] - g_play_q0[i];
                if (fabsf(dq) > max_dq) max_dq = fabsf(dq);
                q_cand[i]  = g_play_q0[i] + dq * s;
                g_v_jog[i] = dq * ds;
            }
            // 低空桌面安全自动抬臂封装（J2 > 1.80 rad 且跨距 > 0.15 rad 时中段抬升 ~15°）
            if (g_play_q0[1] > 1.80f && dst.q[1] > 1.80f && max_dq > 0.15f) {
                float lift = std::min(0.26f, std::max(0.0f, std::min(g_play_q0[1], dst.q[1]) - 0.60f));
                q_cand[1]  -= lift * 4.0f * s * (1.0f - s);
                g_v_jog[1] -= lift * 4.0f * (1.0f - 2.0f * s) * ds;
            }
        }
        kin::clamp_model_joints(q_cand, 0.02f);
        for (int i = 0; i < NUM_ARM_JOINTS; ++i) g_q_jog[i] = q_cand[i];
        g_arm_synced = true;

        if (el_s >= g_wpt_seg_dur_s) {
            for (int i = 0; i < NUM_ARM_JOINTS; ++i) g_v_jog[i] = 0.0f;
            g_play_state     = PlayState::WPT_GRIP;
            g_wpt_grip_t0_ms = now;
            if (dst.grip_act == WptGripAct::OPEN)          g_pending_flags |= CMD_FLAG_GRIP_OPEN;
            else if (dst.grip_act == WptGripAct::GRASP)    g_pending_flags |= CMD_FLAG_GRIP_GRASP;
            else if (dst.grip_act == WptGripAct::SOFT_REL) g_pending_flags |= CMD_FLAG_SOFT_REL;
        }
        return;
    }

    if (g_play_state == PlayState::WPT_GRIP) {
        uint8_t idx = wpt_index_for_ord(g_wpt_exec_ord);
        const Waypoint& dst = g_wpt_buf[idx];
        uint32_t wait_ms = now - g_wpt_grip_t0_ms;

        bool grip_done = false;
        if (dst.grip_act == WptGripAct::KEEP) {
            grip_done = (wait_ms >= 150);
        } else if (dst.grip_act == WptGripAct::OPEN) {
            grip_done = (wait_ms >= 1300) || (wait_ms >= 250 && g_rx_telem.q_model[6] >= 5.15f);
        } else if (dst.grip_act == WptGripAct::GRASP) {
            bool holding = (g_rx_telem.status_flags & TELEM_FLAG_GRIP_HOLDING) != 0;
            grip_done = (wait_ms >= 1500) || (wait_ms >= 300 && holding);
        } else {
            grip_done = (wait_ms >= 1250);
        }

        if (!grip_done) return;

        if (g_wpt_exec_ord + 1 < g_wpt_count) {
            start_wpt_segment(static_cast<uint8_t>(g_wpt_exec_ord + 1), now);
        } else {
            bool next_loop = (loop_lim == 0 || g_play_loop_cur < loop_lim);
            if (next_loop) {
                if (g_rx_telem.status_flags & TELEM_FLAG_TEMP_PAUSE) {
                    g_play_state = PlayState::IDLE;
                    g_req_mode   = BaseMode::HOLD_POS;
                    show_toast("HOT >=125C! LOOP STOP", 2000, true);
                    return;
                }
                g_play_loop_cur++;
                start_wpt_segment(0, now);
                char msg[32];
                snprintf(msg, sizeof(msg), "WPT LOOP #%u", (unsigned)g_play_loop_cur);
                show_toast(msg, 1200);
            } else {
                g_play_state = PlayState::IDLE;
                g_req_mode   = BaseMode::HOLD_POS;
                show_toast("WPT SEQ COMPLETE");
            }
        }
    }
}

// ============================================================
// 8. NVS 加载 & 双语 Web Studio（CSV + WPT + 安全盒/负载/重力/折叠位 + 浏览器 OTA）
// ============================================================
static void load_handheld_cfg_nvs() {
    g_prefs.begin("dm_hh", true);
    g_theme_idx       = g_prefs.getUChar("theme", 0) & 1;
    g_webap_mode      = g_prefs.getBool("ap", false);
    g_cfg_coll_scale  = g_prefs.getFloat("coll_sc", 1.0f);
    g_imp_scale       = constrain(g_prefs.getFloat("imp_sc", 1.6f), 0.5f, 3.0f);
    g_cfg_auto_posvel = g_prefs.getBool("auto_pv", false);
    g_payload_g       = std::min<uint16_t>(MAX_PAYLOAD_GRAMS, g_prefs.getUShort("pay_g", 0));
    if (g_prefs.isKey("grav10_m3")) g_prefs.getBytes("grav10_m3", g_cfg_grav10, sizeof(g_cfg_grav10));
    if (g_prefs.isKey("fold6"))   g_prefs.getBytes("fold6", g_cfg_fold_pose, sizeof(g_cfg_fold_pose));
    bool dirty = g_prefs.getBool("cfg_dirty", false);
    g_prefs.end();

    if (g_webap_mode) {
        g_prefs.begin("dm_hh", false);
        g_prefs.putBool("ap", false);
        g_prefs.end();
    }
    if (dirty && !g_webap_mode) {
        g_cfg_sync_retries = 4;
        g_prefs.begin("dm_hh", false);
        g_prefs.putBool("cfg_dirty", false);
        g_prefs.end();
    }
}

static void run_webap_mode() {
    WiFi.mode(WIFI_AP);
    WiFi.softAP("DM-PocketTeach", "12345678");
    IPAddress ip = WiFi.softAPIP();

    g_web.on("/", HTTP_GET, []() {
        String fold_str, grav_str;
        for (int i = 0; i < 6; ++i)  fold_str += String(g_cfg_fold_pose[i], 4) + (i < 5 ? "," : "");
        for (int i = 0; i < 10; ++i) grav_str += String(g_cfg_grav10[i], 6) + (i < 9 ? "," : "");

        String html =
            "<!doctype html><html><head><meta charset='utf-8'>"
            "<meta name='viewport' content='width=device-width,initial-scale=1'>"
            "<title>DM-PocketTeach v1.4 Studio</title>"
            "<style>body{font-family:system-ui,-apple-system,sans-serif;background:#0b0f14;color:#f2f6fa;max-width:740px;margin:auto;padding:16px;line-height:1.5;}"
            ".top{display:flex;justify-content:space-between;align-items:center;gap:12px;}"
            "h2,h3{color:#22d3ee;margin:10px 0;}section{background:#141b24;border:1px solid #263445;border-radius:10px;padding:14px;margin:14px 0;}"
            "a{color:#22d3ee;text-decoration:none;font-weight:600;}li{margin:8px 0;}.hint{font-size:13px;color:#94a3b8;margin:4px 0 10px;}"
            "input[type=text],input[type=number]{width:100%;box-sizing:border-box;background:#0b0f14;color:#f2f6fa;border:1px solid #35475e;border-radius:6px;padding:7px;margin:4px 0 10px;}"
            ".grid2{display:grid;grid-template-columns:1fr 1fr;gap:10px;}"
            "button{background:#22d3ee;color:#0b0f14;border:none;border-radius:6px;padding:9px 14px;font-weight:700;cursor:pointer;}"
            ".lang-btn{background:#1d2b3b;color:#22d3ee;border:1px solid #22d3ee;padding:6px 12px;}"
            ".warn{color:#f59e0b;}.exit{display:inline-block;margin-top:8px;padding:10px 16px;background:#1d2b3b;border:1px solid #35475e;border-radius:8px;}</style></head><body>"
            "<div class='top'><h2>DM-PocketTeach v1.4</h2>"
            "<button class='lang-btn' onclick='toggleLang()' id='lbtn'>EN / 中文</button></div>";

        // 1. 连续示教轨迹 + 关键路点序列导出
        html += "<section><h3 data-zh='1. 示教轨迹 &amp; 关键路点序列 (CSV 导出)' data-en='1. Recorded Trajectories &amp; Waypoints (CSV Export)'>1. 示教轨迹 &amp; 关键路点序列 (CSV 导出)</h3><ul>";
        int found = 0;
        for (uint8_t s = 1; s <= 16; ++s) {
            String p = slot_path(s);
            if (LittleFS.exists(p)) {
                File f = LittleFS.open(p, "r");
                size_t sz = f ? f.size() : 0;
                if (f) f.close();
                html += "<li>[TRAJ] <span data-zh='槽位 ' data-en='Slot '>槽位 </span>" + String(s) + " (" + String(sz) + " B) &mdash; "
                        "<a href='/traj?slot=" + String(s) + "' download='traj_s" + String(s) + ".csv' data-zh='下载 CSV' data-en='Download CSV'>下载 CSV</a> | "
                        "<a class='warn' href='/del?type=traj&slot=" + String(s) + "' data-zh='删除' data-en='Delete'>删除</a></li>";
                found++;
            }
            String wp = wpt_path(s);
            if (LittleFS.exists(wp)) {
                File f = LittleFS.open(wp, "r");
                size_t sz = f ? f.size() : 0;
                if (f) f.close();
                html += "<li>[WPT] <span data-zh='槽位 ' data-en='Slot '>槽位 </span>" + String(s) + " (" + String(sz) + " B) &mdash; "
                        "<a href='/wpt?slot=" + String(s) + "' download='wpt_s" + String(s) + ".csv' data-zh='下载 WPT' data-en='Download WPT'>下载 WPT</a> | "
                        "<a class='warn' href='/del?type=wpt&slot=" + String(s) + "' data-zh='删除' data-en='Delete'>删除</a></li>";
                found++;
            }
        }
        if (found == 0) {
            html += "<li data-zh='暂无已保存的轨迹或路点（请先在手持端 TEACH 页录制并保存）。' data-en='No recorded trajectories or waypoints yet.'>暂无已保存的轨迹或路点（请先在手持端 TEACH 页录制并保存）。</li>";
        }
        html += "</ul></section>";

        // 2. 底座负载、动力学与折叠位参数
        html += "<section><h3 data-zh='2. 末端负载、动力学与折叠位配置（自动同步到底座）' data-en='2. Payload, Dynamics &amp; Base Config (Auto-sync)'>2. 末端负载、动力学与折叠位配置（自动同步到底座）</h3>"
                "<form method='POST' action='/save_cfg'>"
                "<div class='grid2'><div><label data-zh='末端临时负载质量 (g, 0..500)：' data-en='Temporary TCP Payload Mass (g, 0..500):'>末端临时负载质量 (g, 0..500)：</label>"
                "<input type='number' step='10' name='pay_g' value='" + String(g_payload_g) + "'></div>"
                "<div><label data-zh='碰撞检测灵敏度倍率 (0.3~3.0，默认 1.0)：' data-en='Collision Scale (0.3-3.0, default 1.0):'>碰撞检测灵敏度倍率 (0.3~3.0，默认 1.0)：</label>"
                "<input type='number' step='0.05' name='coll' value='" + String(g_cfg_coll_scale, 2) + "'></div></div>"
                "<label><input type='checkbox' name='autopv' value='1'" + String(g_cfg_auto_posvel ? " checked" : "") + "> "
                "<span data-zh='失能后自动将 J1~J6 临时 RAM 恢复为 POS_VEL(2)（方便无缝切回电脑 ROS/面板）' data-en='Auto-restore J1-J6 RAM to POS_VEL(2) on Disable'>失能后自动将 J1~J6 临时 RAM 恢复为 POS_VEL(2)（方便无缝切回电脑 ROS/面板）</span></label><br><br>"
                "<label data-zh='自定义 FOLD 折叠收纳位 (J1..J6 弧度，逗号分隔)：' data-en='Custom FOLD Pose (J1..J6 rad, comma-separated):'>自定义 FOLD 折叠收纳位 (J1..J6 弧度，逗号分隔)：</label>"
                "<input type='text' name='fold' value='" + fold_str + "'>"
                "<label data-zh='10 个实机重力基参数 (逗号分隔，来自 real_gravity_base.json)：' data-en='10 Gravity Base Params (comma-separated):'>10 个实机重力基参数 (逗号分隔，来自 real_gravity_base.json)：</label>"
                "<input type='text' name='grav' value='" + grav_str + "'>"
                "<button type='submit' data-zh='保存并重启（自动同步至底座）' data-en='Save &amp; Reboot to Sync Base'>保存并重启（自动同步至底座）</button></form></section>";

        // 3. 手持端无线 OTA 升级
        html += "<section><h3 data-zh='3. 手持端无线固件升级 (OTA)' data-en='3. Handheld Wireless Firmware Update (OTA)'>3. 手持端无线固件升级 (OTA)</h3>"
                "<div class='hint' data-zh='用途：装好外壳后免插 USB，直接上传 firmware_handheld/.pio/build/handheld_esp32_s3/firmware.bin 无线升级手持端界面固件（不影响底座和电机）。' "
                "data-en='Purpose: Wirelessly update handheld ESP32-S3 UI firmware without USB. Upload firmware_handheld/.pio/build/handheld_esp32_s3/firmware.bin.'>"
                "用途：装好外壳后免插 USB，直接上传 firmware_handheld/.pio/build/handheld_esp32_s3/firmware.bin 无线升级手持端界面固件（不影响底座和电机）。</div>"
                "<form method='POST' action='/ota' enctype='multipart/form-data'>"
                "<input type='file' name='firmware' accept='.bin' required><br><br>"
                "<button type='submit' data-zh='上传并无线刷写手持端 firmware.bin' data-en='Upload &amp; Flash Handheld firmware.bin'>上传并无线刷写手持端 firmware.bin</button></form></section>"
                "<p><a class='exit' href='/exit' data-zh='退出网页工作台并重启回遥控模式' data-en='Exit Web Studio &amp; Reboot to Control Mode'>退出网页工作台并重启回遥控模式</a></p>"
                "<script>"
                "var lang=localStorage.getItem('dm_lang')||'zh';"
                "function applyLang(){document.querySelectorAll('[data-zh]').forEach(function(e){e.textContent=e.getAttribute(lang==='zh'?'data-zh':'data-en');});"
                "document.getElementById('lbtn').textContent=(lang==='zh'?'Switch to English':'切换到中文');}"
                "function toggleLang(){lang=(lang==='zh'?'en':'zh');localStorage.setItem('dm_lang',lang);applyLang();}"
                "applyLang();</script></body></html>";
        g_web.send(200, "text/html", html);
    });

    g_web.on("/traj", HTTP_GET, []() {
        uint8_t s = g_web.hasArg("slot") ? static_cast<uint8_t>(g_web.arg("slot").toInt()) : 1;
        String p = slot_path(constrain(s, 1, 16));
        if (!LittleFS.exists(p)) { g_web.send(404, "text/plain", "Slot empty"); return; }
        File f = LittleFS.open(p, "r");
        g_web.streamFile(f, "text/csv");
        f.close();
    });

    g_web.on("/wpt", HTTP_GET, []() {
        uint8_t s = g_web.hasArg("slot") ? static_cast<uint8_t>(g_web.arg("slot").toInt()) : 1;
        String p = wpt_path(constrain(s, 1, 16));
        if (!LittleFS.exists(p)) { g_web.send(404, "text/plain", "WPT empty"); return; }
        File f = LittleFS.open(p, "r");
        g_web.streamFile(f, "text/csv");
        f.close();
    });

    g_web.on("/del", HTTP_GET, []() {
        uint8_t s = g_web.hasArg("slot") ? static_cast<uint8_t>(g_web.arg("slot").toInt()) : 1;
        String tp = g_web.hasArg("type") ? g_web.arg("type") : "traj";
        if (tp == "wpt") LittleFS.remove(wpt_path(constrain(s, 1, 16)));
        else             LittleFS.remove(slot_path(constrain(s, 1, 16)));
        g_web.sendHeader("Location", "/");
        g_web.send(302, "text/plain", "Deleted");
    });

    g_web.on("/save_cfg", HTTP_POST, []() {
        if (g_web.hasArg("pay_g")) {
            int pg = constrain(g_web.arg("pay_g").toInt(), 0, static_cast<int>(MAX_PAYLOAD_GRAMS));
            g_payload_g = static_cast<uint16_t>(pg);
        }
        if (g_web.hasArg("coll")) {
            g_cfg_coll_scale = constrain(g_web.arg("coll").toFloat(), 0.3f, 3.0f);
        }
        g_cfg_auto_posvel = g_web.hasArg("autopv");

        if (g_web.hasArg("fold")) {
            float tmp[6];
            if (sscanf(g_web.arg("fold").c_str(), "%f,%f,%f,%f,%f,%f",
                       &tmp[0], &tmp[1], &tmp[2], &tmp[3], &tmp[4], &tmp[5]) == 6) {
                for (int i = 0; i < 6; ++i) g_cfg_fold_pose[i] = tmp[i];
            }
        }
        if (g_web.hasArg("grav")) {
            float tmp[10];
            if (sscanf(g_web.arg("grav").c_str(), "%f,%f,%f,%f,%f,%f,%f,%f,%f,%f",
                       &tmp[0], &tmp[1], &tmp[2], &tmp[3], &tmp[4],
                       &tmp[5], &tmp[6], &tmp[7], &tmp[8], &tmp[9]) == 10) {
                for (int i = 0; i < 10; ++i) g_cfg_grav10[i] = tmp[i];
            }
        }

        g_prefs.begin("dm_hh", false);
        g_prefs.putUShort("pay_g", g_payload_g);
        g_prefs.putFloat("coll_sc", g_cfg_coll_scale);
        g_prefs.putBool("auto_pv", g_cfg_auto_posvel);
        g_prefs.putBytes("fold6", g_cfg_fold_pose, sizeof(g_cfg_fold_pose));
        g_prefs.putBytes("grav10_m3", g_cfg_grav10, sizeof(g_cfg_grav10));
        g_prefs.putBool("cfg_dirty", true);
        g_prefs.end();

        g_web.send(200, "text/plain", "Saved! Rebooting to Control Mode and syncing to Base...");
        delay(400);
        ESP.restart();
    });

    g_web.on("/ota", HTTP_POST,
        []() {
            bool ok = !Update.hasError();
            g_web.send(200, "text/plain", ok ? "OTA OK! Rebooting..." : "OTA FAILED!");
            delay(400);
            if (ok) ESP.restart();
        },
        []() {
            HTTPUpload& up = g_web.upload();
            if (up.status == UPLOAD_FILE_START) {
                Update.begin(UPDATE_SIZE_UNKNOWN);
            } else if (up.status == UPLOAD_FILE_WRITE) {
                Update.write(up.buf, up.currentSize);
            } else if (up.status == UPLOAD_FILE_END) {
                Update.end(true);
            }
        }
    );

    g_web.on("/exit", HTTP_GET, []() {
        g_web.send(200, "text/plain", "Rebooting to ESP-NOW Control Mode...");
        delay(300);
        ESP.restart();
    });

    g_web.begin();

    const Theme& t = theme_of(g_theme_idx);
    canvas.fillScreen(t.bg);
    canvas.fillRect(0, 0, 320, 28, t.header);
    canvas.drawFastHLine(0, 28, 320, t.border);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(t.accent);
    canvas.drawString("WEB STUDIO v1.4 (CSV/WPT/OTA)", 10, 6);

    canvas.fillRoundRect(12, 42, 296, 134, 6, t.panel);
    canvas.drawRoundRect(12, 42, 296, 134, 6, t.border);
    canvas.setTextColor(t.muted);  canvas.drawString("SSID", 26, 56);
    canvas.setTextColor(t.text);   canvas.drawString("DM-PocketTeach", 92, 56);
    canvas.setTextColor(t.muted);  canvas.drawString("PASS", 26, 86);
    canvas.setTextColor(t.text);   canvas.drawString("12345678", 92, 86);
    canvas.setTextColor(t.muted);  canvas.drawString("URL",  26, 116);
    canvas.setTextColor(t.ok);     canvas.drawString("http://" + ip.toString(), 92, 116);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(t.muted);  canvas.drawString("CSV/WPT Export + Payload/Fold Config + OTA", 26, 152);

    canvas.fillRect(0, 216, 320, 24, t.header);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(t.muted);
    canvas.drawCentreString("PRESS K0 OR PUSH TO EXIT & REBOOT", 160, 224);
    canvas.pushSprite(0, 0);

    rgbLedWrite(48, 0, 35, 35);
    while (true) {
        g_web.handleClient();
        uint32_t now = millis();
        if (poll_button(g_btn_k0, now, false) != BtnEvent::NONE ||
            poll_button(g_btn_push, now, false) != BtnEvent::NONE) {
            ESP.restart();
        }
        delay(5);
    }
}

// ============================================================
// 9. 精密工业仪表 UI 渲染引擎（Core 0 纯只读快照渲染，零数据竞争）
// ============================================================
static const char* PAGE_TAGS[NUM_PAGES] = {"MON", "CTRL", "JOG", "CART", "TEACH", "SCOPE", "FACE", "SYS"};

static const char* mode_label(uint8_t m) {
    switch (static_cast<BaseMode>(m)) {
        case BaseMode::LISTEN_ONLY:   return "LISTEN";
        case BaseMode::HOLD_POS:      return "HOLD";
        case BaseMode::ZERO_G_DRAG:   return "ZERO-G";
        case BaseMode::TRAJ_PLAY:     return "PLAY";
        case BaseMode::SOFT_ESTOP:    return "E-STOP";
        case BaseMode::IMP_COMPLIANT: return "IMP+G";
        default:                      return "?";
    }
}

static const char* trip_label(uint8_t code) {
    switch (static_cast<SafetyTrip>(code)) {
        case SafetyTrip::MOTOR_HW_FAULT:     return "HW FAULT";
        case SafetyTrip::TEMP_OVER_ESTOP:    return "OVERTEMP";
        case SafetyTrip::VEL_WATCHDOG:       return "OVERSPEED";
        case SafetyTrip::TRACK_ERR_WATCHDOG: return "TRACK ERR";
        case SafetyTrip::WIRELESS_TIMEOUT:   return "LINK LOST";
        case SafetyTrip::COLLISION_DETECTED: return "COLLISION";
        case SafetyTrip::USER_ESTOP:         return "USER ESTOP";
        case SafetyTrip::HARD_LIMIT_PUSH:    return "HARD LIMIT";
        default:                             return "TRIP";
    }
}

static const char* grip_mode_label(uint8_t m) {
    switch (m) {
        case 0: return "IDLE";
        case 1: return "JOG";
        case 2: return "OPEN";
        case 3: return "GRASP";
        case 4: return "UNLD";
        case 5: return "CREEP";
        case 6: return "REL";
        default: return "?";
    }
}

static float joint_norm_01(uint8_t idx, float q_model) {
    float lo, hi;
    kin::model_joint_bounds(idx, 0.0f, lo, hi);
    if (hi - lo < 1e-3f) return 0.5f;
    return constrain((q_model - lo) / (hi - lo), 0.0f, 1.0f);
}

static void draw_header(const UiSnapshot& s, const Theme& t, uint32_t now) {
    canvas.fillRect(0, 0, 320, 28, t.header);
    canvas.drawFastHLine(0, 28, 320, t.border);

    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(t.accent);
    canvas.drawString(PAGE_TAGS[s.page % NUM_PAGES], 8, 6);

    int dot_x = 68;
    for (int p = 0; p < NUM_PAGES; ++p) {
        if (p == s.page) {
            canvas.fillRoundRect(dot_x, 11, 14, 6, 3, t.accent);
            dot_x += 18;
        } else {
            canvas.fillCircle(dot_x + 3, 14, 2, t.border);
            dot_x += 10;
        }
    }

    bool online = is_link_online_snap(s, now);
    char pill_buf[8] = "OFF";
    uint16_t pill_c  = t.muted;
    if (online) {
        if (s.telem.safety_trip != 0)                          { strcpy(pill_buf, "ERR"); pill_c = t.err; }
        else if (s.telem.status_flags & TELEM_FLAG_TEMP_PAUSE) { snprintf(pill_buf, sizeof(pill_buf), "%uC", s.telem.temp_max_c); pill_c = t.err; }
        else if (s.telem.status_flags & TELEM_FLAG_TEMP_WARN)  { snprintf(pill_buf, sizeof(pill_buf), "%uC", s.telem.temp_max_c); pill_c = t.warn; }
        else if (s.telem.status_flags & TELEM_FLAG_PC_ACTIVE)  { strcpy(pill_buf, "PC");  pill_c = t.accent; }
        else if (is_arm_enabled_telem(s.telem))                { strcpy(pill_buf, "EN");  pill_c = t.ok;  }
        else                                                   { strcpy(pill_buf, "DIS"); pill_c = t.warn; }
    }
    canvas.fillRoundRect(268, 4, 44, 20, 4, pill_c);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(t.on_pill);
    canvas.drawCentreString(pill_buf, 290, 6);

    uint8_t m = s.telem.mode;
    uint16_t mode_c = (m == static_cast<uint8_t>(BaseMode::SOFT_ESTOP))    ? t.err
                    : (m == static_cast<uint8_t>(BaseMode::HOLD_POS))      ? t.ok
                    : (m == static_cast<uint8_t>(BaseMode::IMP_COMPLIANT)) ? t.ok
                    : (m == static_cast<uint8_t>(BaseMode::ZERO_G_DRAG))   ? t.accent
                    : t.text;
    canvas.setTextColor(mode_c);
    canvas.drawRightString(mode_label(m), 260, 6);
}

static void draw_footer(const UiSnapshot& s, const Theme& t, uint32_t now, const char* hint) {
    char buf[56];
    if (now < s.toast_until) {
        uint16_t bg = s.toast_is_warn ? t.warn : t.accent;
        canvas.fillRect(0, 216, 320, 24, bg);
        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(t.on_pill);
        canvas.drawCentreString(s.toast, 160, 220);
        return;
    }
    if (s.telem.safety_trip != 0) {
        bool flash = ((now / 350) & 1) != 0;
        canvas.fillRect(0, 216, 320, 24, flash ? t.err : rgb565(140, 26, 26));
        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(0xFFFF);
        if (s.telem.fault_joint >= 0 && s.telem.fault_joint < NUM_JOINTS) {
            snprintf(buf, sizeof(buf), "! %s (J%d)  CTRL->RESET",
                     trip_label(s.telem.safety_trip), s.telem.fault_joint + 1);
        } else {
            snprintf(buf, sizeof(buf), "! %s  CTRL->RESET", trip_label(s.telem.safety_trip));
        }
        canvas.drawCentreString(buf, 160, 220);
        return;
    }
    if (s.telem.status_flags & TELEM_FLAG_TEMP_PAUSE) {
        bool flash = ((now / 400) & 1) != 0;
        canvas.fillRect(0, 216, 320, 24, flash ? t.err : t.warn);
        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(t.on_pill);
        snprintf(buf, sizeof(buf), "HOT J%d %uC! PAUSED - FOLD ARM",
                 s.telem.temp_max_joint + 1, s.telem.temp_max_c);
        canvas.drawCentreString(buf, 160, 220);
        return;
    }
    if (s.telem.status_flags & TELEM_FLAG_TEMP_WARN) {
        canvas.fillRect(0, 216, 320, 24, t.warn);
        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(t.on_pill);
        snprintf(buf, sizeof(buf), "TEMP WARN J%d: %uC (>=110C)",
                 s.telem.temp_max_joint + 1, s.telem.temp_max_c);
        canvas.drawCentreString(buf, 160, 220);
        return;
    }
    if (s.editing) {
        canvas.fillRect(0, 216, 320, 24, t.edit);
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(t.on_pill);
        canvas.drawCentreString("LIVE EDIT   TURN:ADJUST   PUSH/K0:EXIT   2xK0:ESTOP", 160, 224);
        return;
    }
    canvas.fillRect(0, 216, 320, 24, t.header);
    canvas.drawFastHLine(0, 216, 320, t.border);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(t.muted);
    canvas.drawCentreString(hint, 160, 224);
}

static void draw_bar(const Theme& t, int x, int y, int w, int h, float frac, uint16_t fill_c, bool marker_mode = false) {
    frac = constrain(frac, 0.0f, 1.0f);
    canvas.fillRoundRect(x, y, w, h, h / 2, t.track);
    if (marker_mode) {
        int px = x + static_cast<int>(frac * (w - 6));
        canvas.fillRoundRect(px, y - 1, 6, h + 2, 2, fill_c);
    } else {
        int fw = static_cast<int>(frac * w);
        if (fw > 2) canvas.fillRoundRect(x, y, fw, h, h / 2, fill_c);
    }
}

static void draw_tile(const Theme& t, int x, int y, int w, int h, const char* title, const char* sub,
                      bool sel, bool active, uint16_t active_c, bool danger = false) {
    uint16_t bg = sel ? t.panel_hi : t.panel;
    canvas.fillRoundRect(x, y, w, h, 6, bg);
    uint16_t bdr = sel ? (danger ? t.err : t.accent)
                 : active ? active_c : t.border;
    canvas.drawRoundRect(x, y, w, h, 6, bdr);
    if (sel) canvas.fillRoundRect(x + 2, y + 6, 3, h - 12, 1, danger ? t.err : t.accent);
    if (active) canvas.fillCircle(x + w - 9, y + 9, 3, active_c);

    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(danger ? t.err : (active ? active_c : (sel ? t.text : t.muted)));
    if (sub && sub[0] != '\0') {
        canvas.drawCentreString(title, x + w / 2, y + 6);
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(sel ? t.text : t.muted);
        canvas.drawCentreString(sub, x + w / 2, y + h - 13);
    } else {
        canvas.drawCentreString(title, x + w / 2, y + (h - 16) / 2);
    }
}

// ============================================================
// 页面 0: MON
// ============================================================
static void draw_page_monitor(const UiSnapshot& s, const Theme& t) {
    char buf[48];
    for (int i = 0; i < 6; ++i) {
        int col = i % 2, row = i / 2;
        int x = 8 + col * 156;
        int y = 34 + row * 47;
        bool sel   = (s.cursor == i);
        bool j_on  = (s.telem.online_mask & (1U << i)) && s.telem.err_code[i] == 1;
        bool j_err = s.telem.err_code[i] >= 8;

        canvas.fillRoundRect(x, y, 148, 43, 5, sel ? t.panel_hi : t.panel);
        canvas.drawRoundRect(x, y, 148, 43, 5, sel ? t.accent : (j_err ? t.err : t.border));
        if (sel) canvas.fillRoundRect(x + 2, y + 5, 3, 33, 1, t.accent);

        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(sel ? t.accent : t.muted);
        snprintf(buf, sizeof(buf), "J%d", i + 1);
        canvas.drawString(buf, x + 9, y + 4);

        canvas.setTextColor(t.text);
        snprintf(buf, sizeof(buf), "%+.2fr", s.telem.q_model[i]);
        canvas.drawCentreString(buf, x + 76, y + 4);

        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(j_err ? t.err : (j_on ? t.ok : t.warn));
        snprintf(buf, sizeof(buf), "%uC", s.telem.temp_rotor[i]);
        canvas.drawRightString(buf, x + 142, y + 8);

        float norm = joint_norm_01(static_cast<uint8_t>(i), s.telem.q_model[i]);
        bool near_lim = (i != 5) && (norm < 0.08f || norm > 0.92f);
        draw_bar(t, x + 9, y + 28, 132, 6, norm, near_lim ? t.warn : (j_on ? t.accent : t.muted), true);
    }

    bool grip_sel = (s.cursor == 6);
    canvas.fillRoundRect(8, 176, 304, 36, 5, grip_sel ? t.panel_hi : t.panel);
    canvas.drawRoundRect(8, 176, 304, 36, 5, grip_sel ? t.accent : t.border);

    if (s.cursor < 6) {
        int i = s.cursor;
        bool j_on = (s.telem.online_mask & (1U << i)) && s.telem.err_code[i] == 1;
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(j_on ? t.ok : t.warn);
        snprintf(buf, sizeof(buf), "J%d [%s] Z:%+.0fmm", i + 1, j_on ? "ON" : "DIS", s.telem.tcp_z_m * 1000.0f);
        canvas.drawString(buf, 16, 182);
        canvas.setTextColor(t.text);
        snprintf(buf, sizeof(buf), "TAU:%+.2fNm EXT:%+.2fNm",
                 s.telem.tau_raw[i], s.telem.tau_ext[i]);
        canvas.drawString(buf, 16, 197);
    } else {
        bool g_on = (s.telem.online_mask & (1U << 6)) && s.telem.err_code[6] == 1;
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(g_on ? t.ok : t.warn);
        snprintf(buf, sizeof(buf), "J7 GRIP [%s]", g_on ? "ON" : "DIS");
        canvas.drawString(buf, 16, 182);
        canvas.setTextColor(t.text);
        snprintf(buf, sizeof(buf), "OPEN:%.2fr MODE:%s",
                 s.telem.q_model[6], grip_mode_label(s.telem.gripper_mode));
        canvas.drawString(buf, 16, 197);
    }

    float g_frac = constrain(s.telem.q_model[6] / GRIPPER_MAX_OPEN_RAD, 0.0f, 1.0f);
    float g_mm   = g_frac * 47.0f;
    bool holding = (s.telem.status_flags & TELEM_FLAG_GRIP_HOLDING) != 0;
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(holding ? t.ok : t.muted);
    snprintf(buf, sizeof(buf), "G:%2.0fmm%s", g_mm, holding ? " HLD" : "");
    canvas.drawRightString(buf, 304, 182);
    draw_bar(t, 204, 196, 100, 8, g_frac, holding ? t.ok : t.accent, false);
}

// ============================================================
// 页面 1: CTRL — 2x4 工业磁贴 + 3 模热调滑条 (ZERO-G / IMP+G / PAYLOAD)
// ============================================================
static void draw_page_control(const UiSnapshot& s, const Theme& t) {
    bool en   = is_arm_enabled_telem(s.telem);
    bool hold = (s.req_mode == BaseMode::HOLD_POS);
    bool imp  = (s.req_mode == BaseMode::IMP_COMPLIANT);
    bool zgd  = (s.req_mode == BaseMode::ZERO_G_DRAG);
    bool trip = (s.telem.safety_trip != 0);
    bool fset = (s.telem.status_flags & TELEM_FLAG_FOLD_SAVED) != 0;

    draw_tile(t,   8, 35, 72, 48, "ENABLE",  "ALL 7",                         s.cursor == 0, en,   t.ok);
    draw_tile(t,  85, 35, 72, 48, "DISABLE", s.cfg_auto_posvel ? "TO PV" : "CUT", s.cursor == 1, !en, t.warn);
    draw_tile(t, 162, 35, 72, 48, "HOLD",    "STIFF",                         s.cursor == 2, hold, t.ok);
    draw_tile(t, 239, 35, 73, 48, "ZERO-G",  "DRAG",                          s.cursor == 3, zgd,  t.accent);

    draw_tile(t,   8, 90, 72, 48, "IMP+G",   "SOFT",                          s.cursor == 4, imp,  t.ok);
    draw_tile(t,  85, 90, 72, 48, "OBS",     "PARK",                          s.cursor == 5, false, t.accent);
    draw_tile(t, 162, 90, 72, 48, "FOLD",    fset ? "HOLD:SET" : "DEFAULT",   s.cursor == 6, fset, t.ok);
    draw_tile(t, 239, 90, 73, 48, "RESET",   "FAULT",                         s.cursor == 7, trip, t.err, trip);

    bool sel = (s.cursor == 8);
    bool ed  = (sel && s.editing);
    canvas.fillRoundRect(8, 148, 304, 62, 6, sel ? t.panel_hi : t.panel);
    canvas.drawRoundRect(8, 148, 304, 62, 6, ed ? t.edit : (sel ? t.accent : t.border));
    if (sel) canvas.fillRoundRect(10, 154, 3, 50, 1, ed ? t.edit : t.accent);

    char buf[36];
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(sel ? t.text : t.muted);
    if (s.ctrl_slider_mode == 1) {
        canvas.drawString("IMP+G STIFFNESS", 20, 156);
        canvas.setTextColor(ed ? t.edit : t.ok);
        snprintf(buf, sizeof(buf), "%u%%", static_cast<unsigned>(std::lround(s.imp_scale * 100.0f)));
        canvas.drawRightString(buf, 300, 156);
        float frac = constrain((s.imp_scale - 0.5f) / 2.5f, 0.0f, 1.0f);
        draw_bar(t, 20, 184, 280, 10, frac, ed ? t.edit : t.ok, false);
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(t.muted);
        canvas.drawString("50% SOFT", 20, 198);
        canvas.drawCentreString("HOLD-PUSH:PAYLOAD", 160, 198);
        canvas.drawRightString("300% FIRM", 300, 198);
    } else if (s.ctrl_slider_mode == 2) {
        canvas.drawString("TCP PAYLOAD MASS", 20, 156);
        canvas.setTextColor(ed ? t.edit : (s.payload_g > 0 ? t.warn : t.accent));
        snprintf(buf, sizeof(buf), "%u g", (unsigned)s.payload_g);
        canvas.drawRightString(buf, 300, 156);
        float frac = constrain(static_cast<float>(s.payload_g) / MAX_PAYLOAD_GRAMS, 0.0f, 1.0f);
        draw_bar(t, 20, 184, 280, 10, frac, ed ? t.edit : t.warn, false);
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(t.muted);
        canvas.drawString("0 g", 20, 198);
        canvas.drawCentreString("HOLD-PUSH:ZERO-G", 160, 198);
        canvas.drawRightString("MAX 500 g", 300, 198);
    } else {
        canvas.drawString("ZERO-G GRAVITY COMP", 20, 156);
        canvas.setTextColor(ed ? t.edit : t.accent);
        snprintf(buf, sizeof(buf), "%u%%", static_cast<unsigned>(std::lround(s.drag_scale * 100.0f)));
        canvas.drawRightString(buf, 300, 156);
        float frac = constrain(s.drag_scale / MAX_ALLOWED_GRAV_SCALE, 0.0f, 1.0f);
        draw_bar(t, 20, 184, 280, 10, frac, ed ? t.edit : t.accent, false);
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(t.muted);
        canvas.drawString("0%", 20, 198);
        canvas.drawCentreString("HOLD-PUSH:IMP STIFF", 160, 198);
        canvas.drawRightString("MAX 95%", 300, 198);
    }
}

// ============================================================
// 页面 2: JOG — 左 6 轴点动 + 右 7 号夹爪专用台
// ============================================================
static void draw_page_jog(const UiSnapshot& s, const Theme& t) {
    char buf[32];
    for (int i = 0; i < 6; ++i) {
        int y = 34 + i * 29;
        bool sel = (s.cursor == i);
        bool ed  = (sel && s.editing);
        canvas.fillRoundRect(8, y, 152, 27, 4, sel ? t.panel_hi : t.panel);
        canvas.drawRoundRect(8, y, 152, 27, 4, ed ? t.edit : (sel ? t.accent : t.border));
        if (sel) canvas.fillRoundRect(10, y + 4, 3, 19, 1, ed ? t.edit : t.accent);

        float q_show = ed ? s.q_jog[i] : s.telem.q_model[i];
        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(ed ? t.edit : (sel ? t.accent : t.muted));
        snprintf(buf, sizeof(buf), "J%d", i + 1);
        canvas.drawString(buf, 17, y + 3);

        canvas.setTextColor(ed ? t.edit : t.text);
        snprintf(buf, sizeof(buf), "%+.3f", q_show);
        canvas.drawRightString(buf, 153, y + 3);

        float norm = joint_norm_01(static_cast<uint8_t>(i), q_show);
        draw_bar(t, 17, y + 21, 136, 3, norm, ed ? t.edit : t.accent, true);
    }

    float g_show = (s.cursor == 6 && s.editing) ? s.grip_target : s.telem.q_model[6];
    float g_frac = constrain(g_show / GRIPPER_MAX_OPEN_RAD, 0.0f, 1.0f);
    float g_mm   = g_frac * 47.0f;
    bool holding = (s.telem.status_flags & TELEM_FLAG_GRIP_HOLDING) != 0;

    canvas.fillRoundRect(168, 34, 144, 54, 5, t.panel);
    canvas.drawRoundRect(168, 34, 144, 54, 5, holding ? t.ok : t.border);

    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(holding ? t.ok : t.muted);
    canvas.drawString(holding ? "GRIPPER [HOLD]" : "GRIPPER J7", 176, 40);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(t.text);
    snprintf(buf, sizeof(buf), "%.0fmm", g_mm);
    canvas.drawRightString(buf, 304, 38);

    int cx = 240;
    int half_gap = 6 + static_cast<int>(g_frac * 42.0f);
    canvas.drawFastHLine(184, 72, 112, t.track);
    canvas.fillRoundRect(cx - half_gap - 8, 60, 8, 20, 2, holding ? t.ok : t.accent);
    canvas.fillRoundRect(cx + half_gap,     60, 8, 20, 2, holding ? t.ok : t.accent);

    const char* glabels[4] = {"GRIP JOG", "FULL OPEN", "GRASP", "SOFT REL"};
    const char* gsubs[4]   = {"", "5.45r", "0.35Nm", "3-STAGE"};
    snprintf(buf, sizeof(buf), "%.2fr", g_show);
    for (int k = 0; k < 4; ++k) {
        int idx = 6 + k;
        int y = 93 + k * 29;
        bool sel = (s.cursor == idx);
        bool ed  = (sel && idx == 6 && s.editing);
        canvas.fillRoundRect(168, y, 144, 26, 4, sel ? t.panel_hi : t.panel);
        canvas.drawRoundRect(168, y, 144, 26, 4, ed ? t.edit : (sel ? t.accent : t.border));
        if (sel) canvas.fillRoundRect(170, y + 4, 3, 18, 1, ed ? t.edit : t.accent);

        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(ed ? t.edit : (sel ? t.text : t.muted));
        canvas.drawString(glabels[k], 178, y + 5);
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(ed ? t.edit : t.accent);
        canvas.drawRightString(k == 0 ? buf : gsubs[k], 306, y + 9);
    }
}

// ============================================================
// 页面 3: CART — 6-DOF 加权 SE(3) CLIK 工作台
// ============================================================
static void draw_page_cartesian(const UiSnapshot& s, const Theme& t) {
    float xyz[3]{}, rpy[3]{};
    const float* q_src = (s.editing && s.cursor < 6) ? s.q_jog : s.telem.q_model;
    kin::fk_pose(q_src, xyz, rpy);

    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(t.muted);
    canvas.drawString("SE(3) WEIGHTED CLIK (168.2mm TCP)", 10, 37);
    canvas.setTextColor(s.editing ? t.edit : t.ok);
    canvas.drawRightString(s.editing ? "CLIK LIVE" : "READY", 310, 37);

    static const char* AX_NAME[6] = {"X", "Y", "Z", "Rx", "Ry", "Rz"};
    char buf[28];
    for (int i = 0; i < 6; ++i) {
        int col = (i < 3) ? 0 : 1;
        int row = i % 3;
        int x = 8 + col * 156;
        int y = 52 + row * 40;
        bool sel = (s.cursor == i);
        bool ed  = (sel && s.editing);

        canvas.fillRoundRect(x, y, 148, 36, 5, sel ? t.panel_hi : t.panel);
        canvas.drawRoundRect(x, y, 148, 36, 5, ed ? t.edit : (sel ? t.accent : t.border));
        if (sel) canvas.fillRoundRect(x + 2, y + 5, 3, 26, 1, ed ? t.edit : t.accent);

        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(ed ? t.edit : (sel ? t.accent : t.muted));
        canvas.drawString(AX_NAME[i], x + 10, y + 10);

        canvas.setTextColor(ed ? t.edit : t.text);
        if (i < 3) snprintf(buf, sizeof(buf), "%+.1f mm", xyz[i] * 1000.0f);
        else       snprintf(buf, sizeof(buf), "%+.1f deg", rpy[i - 3] * 57.29578f);
        canvas.drawRightString(buf, x + 140, y + 10);
    }

    bool step_sel = (s.cursor == 6);
    canvas.fillRoundRect(8, 176, 304, 34, 5, t.panel);
    canvas.drawRoundRect(8, 176, 304, 34, 5, step_sel ? t.accent : t.border);

    static const char* SEG[3] = {"FINE 2mm", "MID 5mm", "FAST 10mm"};
    for (int k = 0; k < 3; ++k) {
        int sx = 12 + k * 99;
        bool cur = (s.cart_step_idx == k);
        if (cur) canvas.fillRoundRect(sx, 180, 96, 26, 4, step_sel ? t.accent : t.panel_hi);
        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(cur ? (step_sel ? t.on_pill : t.accent) : t.muted);
        canvas.drawCentreString(SEG[k], sx + 48, 185);
    }
}

// ============================================================
// 页面 4: TEACH — 连续示教 TRAJ + 关键路点 WPT + 倍速/倒放/循环
// ============================================================
static void draw_page_teach(const UiSnapshot& s, const Theme& t, uint32_t now) {
    char buf[48];
    int  sidx = s.active_slot - 1;
    bool used_traj = (s.slot_mask & (1U << sidx)) != 0;
    bool used_wpt  = (s.wpt_mask  & (1U << sidx)) != 0;

    // 顶卡 (y=34..86, h=52)
    bool slot_sel = (s.cursor == 0);
    bool slot_ed  = (slot_sel && s.editing);
    canvas.fillRoundRect(8, 34, 304, 52, 6, slot_sel ? t.panel_hi : t.panel);
    canvas.drawRoundRect(8, 34, 304, 52, 6, slot_ed ? t.edit : (slot_sel ? t.accent : t.border));
    if (slot_sel) canvas.fillRoundRect(10, 39, 3, 42, 1, slot_ed ? t.edit : t.accent);

    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(slot_ed ? t.edit : t.text);
    snprintf(buf, sizeof(buf), "S%02u", s.active_slot);
    canvas.drawString(buf, 18, 40);

    canvas.fillRoundRect(54, 40, 44, 16, 3, s.teach_is_wpt ? t.accent : t.ok);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(t.on_pill);
    canvas.drawCentreString(s.teach_is_wpt ? "WPT" : "TRAJ", 76, 44);

    bool playing = (s.play_state != PlayState::IDLE);
    if (s.is_recording) {
        if ((now / 300) & 1) canvas.fillCircle(198, 48, 4, t.err);
        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(t.err);
        snprintf(buf, sizeof(buf), "REC %.1fs", (now - s.rec_start_ms) * 0.001f);
        canvas.drawRightString(buf, 302, 40);
    } else if (s.is_saving) {
        unsigned pct = s.rec_count > 0 ? (unsigned)(s.save_idx * 100 / s.rec_count) : 100;
        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(t.warn);
        snprintf(buf, sizeof(buf), "SAVE %u%%", pct);
        canvas.drawRightString(buf, 302, 40);
    } else if (playing) {
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(t.ok);
        if (s.play_state == PlayState::WPT_MOVE || s.play_state == PlayState::WPT_GRIP) {
            snprintf(buf, sizeof(buf), "WPT %u/%u L%u",
                     (unsigned)(s.wpt_exec_ord + 1), (unsigned)s.wpt_count, (unsigned)s.play_loop_cur);
        } else if (s.play_state == PlayState::APPROACH) {
            snprintf(buf, sizeof(buf), "APPROACH L%u", (unsigned)s.play_loop_cur);
        } else {
            unsigned pct = s.play_count > 1 ? (unsigned)(s.play_idx_hint * 100 / (s.play_count - 1)) : 100;
            snprintf(buf, sizeof(buf), "PLAY %u%% L%u", pct, (unsigned)s.play_loop_cur);
        }
        canvas.drawRightString(buf, 302, 44);
    } else if (s.teach_is_wpt) {
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(s.wpt_unsaved ? t.warn : (used_wpt ? t.text : t.muted));
        if (s.wpt_unsaved) snprintf(buf, sizeof(buf), "RAM %u PTS (UNSAVED)", (unsigned)s.wpt_count);
        else if (used_wpt) snprintf(buf, sizeof(buf), "SAVED %u WAYPOINTS", (unsigned)s.wpt_slot_cnt[sidx]);
        else               snprintf(buf, sizeof(buf), "HOLD-S%02u:TRAJ MODE", s.active_slot);
        canvas.drawRightString(buf, 302, 44);
    } else if (used_traj) {
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(t.text);
        snprintf(buf, sizeof(buf), "%.1fs  %u PTS", s.slot_dur_s[sidx], (unsigned)s.slot_pts[sidx]);
        canvas.drawRightString(buf, 302, 44);
    } else if (s.ram_unsaved) {
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(t.warn);
        snprintf(buf, sizeof(buf), "RAM UNSAVED (%u)", (unsigned)s.rec_count);
        canvas.drawRightString(buf, 302, 44);
    } else {
        canvas.setFont(&fonts::Font0);
        canvas.setTextColor(t.muted);
        snprintf(buf, sizeof(buf), "HOLD-S%02u:WPT MODE", s.active_slot);
        canvas.drawRightString(buf, 302, 44);
    }

    if (s.is_recording) {
        draw_bar(t, 18, 68, 284, 9, static_cast<float>(s.rec_count) / REC_BUF_CAP, t.err, false);
    } else if (s.is_saving) {
        float f = s.rec_count > 0 ? static_cast<float>(s.save_idx) / s.rec_count : 1.0f;
        draw_bar(t, 18, 68, 284, 9, f, t.warn, false);
    } else if (s.play_state == PlayState::RUNNING && s.play_count > 1) {
        float f = static_cast<float>(s.play_idx_hint) / (s.play_count - 1);
        draw_bar(t, 18, 68, 284, 9, f, t.ok, false);
    } else if ((s.play_state == PlayState::WPT_MOVE || s.play_state == PlayState::WPT_GRIP) && s.wpt_count > 0) {
        float f = static_cast<float>(s.wpt_exec_ord + 1) / s.wpt_count;
        draw_bar(t, 18, 68, 284, 9, f, t.accent, false);
    } else {
        for (int k = 0; k < 16; ++k) {
            int sx = 20 + k * 17;
            bool ht = (s.slot_mask & (1U << k)) != 0;
            bool hw = (s.wpt_mask  & (1U << k)) != 0;
            bool cur = (k + 1 == s.active_slot);
            uint16_t c = cur ? (slot_ed ? t.edit : t.accent)
                       : (ht && hw) ? t.warn : (hw ? t.accent : (ht ? t.ok : t.track));
            canvas.fillRoundRect(sx, cur ? 65 : 68, 13, cur ? 13 : 9, 2, c);
        }
    }

    // 中间回放选项条：倍速 / 倒放 / 循环 (y=91..116, h=25, cursor 1..3)
    char opt_str[3][16];
    snprintf(opt_str[0], sizeof(opt_str[0]), "SPD %.1fx", PLAY_SPEEDS[s.play_spd_idx % 3]);
    snprintf(opt_str[1], sizeof(opt_str[1]), "%s", s.play_reverse ? "DIR REV" : "DIR FWD");
    uint8_t lp = LOOP_PRESETS[s.play_loop_idx % 4];
    if (lp == 0) snprintf(opt_str[2], sizeof(opt_str[2]), "LOOP INF");
    else         snprintf(opt_str[2], sizeof(opt_str[2]), "LOOP %ux", (unsigned)lp);

    for (int k = 0; k < 3; ++k) {
        int bx = 8 + k * 103;
        bool sel = (s.cursor == 1 + k);
        bool hi  = (k == 0 && s.play_spd_idx != 1) || (k == 1 && s.play_reverse) || (k == 2 && s.play_loop_idx != 0);
        canvas.fillRoundRect(bx, 91, 98, 25, 4, sel ? t.panel_hi : t.panel);
        canvas.drawRoundRect(bx, 91, 98, 25, 4, sel ? t.accent : (hi ? t.warn : t.border));
        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(sel ? t.accent : (hi ? t.warn : t.text));
        canvas.drawCentreString(opt_str[k], bx + 49, 96);
    }

    // 下方 2x2 动作磁贴 (y=121..162 & y=167..208, h=41, cursor 4..7)
    bool ovw_armed = (now < s.ovw_arm_until);
    bool del_armed = (now < s.del_arm_until);

    if (!s.teach_is_wpt) {
        draw_tile(t,   8, 121, 148, 41,
                  s.is_recording ? "STOP REC" : "RECORD",
                  s.is_recording ? "HOLD IN RAM" : "AUTO ZERO-G",
                  s.cursor == 4, s.is_recording, t.err, s.is_recording);

        draw_tile(t, 164, 121, 148, 41,
                  ovw_armed ? "OVERWRITE!" : "SAVE RAM",
                  s.ram_unsaved ? (used_traj ? "SLOT USED" : "WRITE CSV") : (s.ram_has_rec ? "SAVED" : "NO RAM REC"),
                  s.cursor == 5, s.ram_unsaved || ovw_armed, ovw_armed ? t.err : t.warn, ovw_armed);

        draw_tile(t,   8, 167, 148, 41,
                  playing ? "STOP PLAY" : "SAFE REPLAY",
                  playing ? "TAP TO HOLD" : (s.ram_unsaved ? "FROM RAM" : "FROM SLOT"),
                  s.cursor == 6, playing, t.ok);

        draw_tile(t, 164, 167, 148, 41,
                  del_armed ? "CONFIRM DEL" : "DELETE SLOT",
                  used_traj ? (del_armed ? "PRESS AGAIN!" : "ERASE CSV") : "EMPTY",
                  s.cursor == 7, del_armed, t.err, del_armed);
    } else {
        char sub_add[24], sub_act[24];
        snprintf(sub_add, sizeof(sub_add), "CUR #%u/%u", (unsigned)s.wpt_count, (unsigned)MAX_WAYPOINTS);
        if (s.wpt_count > 0) {
            snprintf(sub_act, sizeof(sub_act), "#%u %s|%s",
                     (unsigned)s.wpt_count, wpt_grip_label(s.wpt_last_grip), wpt_seg_label(s.wpt_last_seg));
        } else {
            snprintf(sub_act, sizeof(sub_act), "ADD POSE FIRST");
        }

        draw_tile(t,   8, 121, 148, 41,
                  "ADD POSE", sub_add,
                  s.cursor == 4, s.wpt_count > 0, t.accent);

        draw_tile(t, 164, 121, 148, 41,
                  "PT ACTION", sub_act,
                  s.cursor == 5, s.wpt_count > 0, t.ok);

        draw_tile(t,   8, 167, 148, 41,
                  playing ? "STOP SEQ" : "RUN SEQ",
                  playing ? "TAP TO HOLD" : (s.wpt_unsaved ? "FROM RAM" : "FROM SLOT"),
                  s.cursor == 6, playing, t.ok);

        draw_tile(t, 164, 167, 148, 41,
                  ovw_armed ? "OVERWRITE!" : (del_armed ? "DEL WPT?" : "SAVE WPT"),
                  "HOLD:POP / DEL",
                  s.cursor == 7, s.wpt_unsaved || ovw_armed || del_armed,
                  (ovw_armed || del_armed) ? t.err : t.warn, ovw_armed || del_armed);
    }
}

// ============================================================
// 页面 5: SCOPE — 掌上实时 30 Hz 双核无锁示波器
// ============================================================
static void draw_page_scope(const UiSnapshot& s, const Theme& t,
                            const float* tr_a, const float* tr_b, uint16_t n_pts) {
    char buf[52];
    const uint8_t j = s.scope_joint % NUM_ARM_JOINTS;

    // 顶部 3 个控制胶囊 (y=33..56, cursor 0..2)
    snprintf(buf, sizeof(buf), "AXIS J%u", (unsigned)(j + 1));
    bool c0 = (s.cursor == 0);
    canvas.fillRoundRect(8, 33, 88, 23, 4, c0 ? t.panel_hi : t.panel);
    canvas.drawRoundRect(8, 33, 88, 23, 4, c0 ? t.accent : t.border);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(c0 ? t.accent : t.text);
    canvas.drawCentreString(buf, 52, 37);

    const char* ch_name = (s.scope_chan == ScopeChan::POS_DUAL) ? "POS DES/ACT"
                        : (s.scope_chan == ScopeChan::ERR_MRAD) ? "ERR (mrad)"
                                                                : "TAU_EXT (Nm)";
    bool c1 = (s.cursor == 1);
    canvas.fillRoundRect(102, 33, 126, 23, 4, c1 ? t.panel_hi : t.panel);
    canvas.drawRoundRect(102, 33, 126, 23, 4, c1 ? t.accent : t.border);
    canvas.setTextColor(c1 ? t.accent : t.text);
    canvas.drawCentreString(ch_name, 165, 37);

    bool c2 = (s.cursor == 2);
    canvas.fillRoundRect(234, 33, 78, 23, 4, c2 ? t.panel_hi : t.panel);
    canvas.drawRoundRect(234, 33, 78, 23, 4, c2 ? t.accent : (s.scope_freeze ? t.warn : t.ok));
    canvas.setTextColor(s.scope_freeze ? t.warn : t.ok);
    canvas.drawCentreString(s.scope_freeze ? "FREEZE" : "LIVE", 273, 37);

    // 主波形窗口 (x=8..312, y=60..186, 304x126)
    const int gx = 8, gy = 60, gw = 304, gh = 126;
    canvas.fillRoundRect(gx, gy, gw, gh, 5, t.panel);
    canvas.drawRoundRect(gx, gy, gw, gh, 5, t.border);

    // 网格线
    for (int k = 1; k <= 3; ++k) {
        int yy = gy + (gh * k) / 4;
        canvas.drawFastHLine(gx + 2, yy, gw - 4, t.track);
    }
    for (int k = 1; k <= 5; ++k) {
        int xx = gx + (gw * k) / 6;
        canvas.drawFastVLine(xx, gy + 2, gh - 4, t.track);
    }

    // 计算自动量程（带合理最小跨度防止噪声铺满全屏）
    float vmin = 0.0f, vmax = 0.0f;
    if (s.scope_chan == ScopeChan::POS_DUAL) {
        vmin = (n_pts > 0) ? tr_a[0] : -0.1f;
        vmax = vmin;
        for (uint16_t i = 0; i < n_pts; ++i) {
            vmin = std::min(vmin, std::min(tr_a[i], tr_b[i]));
            vmax = std::max(vmax, std::max(tr_a[i], tr_b[i]));
        }
        float mid = 0.5f * (vmin + vmax);
        float half = std::max(0.05f, 0.58f * (vmax - vmin));
        vmin = mid - half;
        vmax = mid + half;
    } else if (s.scope_chan == ScopeChan::ERR_MRAD) {
        float peak = 25.0f;  // 最小 ±25 mrad
        for (uint16_t i = 0; i < n_pts; ++i) peak = std::max(peak, fabsf(tr_a[i]) * 1.15f);
        vmin = -peak; vmax = +peak;
    } else {
        float coll = ARM_JOINTS[j].collision_tau_nm * s.cfg_coll_scale;
        float peak = std::max(1.5f, coll * 1.15f);
        for (uint16_t i = 0; i < n_pts; ++i) peak = std::max(peak, fabsf(tr_a[i]) * 1.15f);
        vmin = -peak; vmax = +peak;
    }

    auto val_to_y = [&](float v) -> int {
        float f = constrain((v - vmin) / std::max(1e-5f, vmax - vmin), 0.0f, 1.0f);
        return (gy + gh - 6) - static_cast<int>(f * (gh - 12));
    };

    // 零基准线（ERR / TAU_EXT 模式）及碰撞阈值参考线
    if (s.scope_chan != ScopeChan::POS_DUAL) {
        canvas.drawFastHLine(gx + 2, val_to_y(0.0f), gw - 4, t.border);
    }
    if (s.scope_chan == ScopeChan::TAU_EXT) {
        float coll = ARM_JOINTS[j].collision_tau_nm * s.cfg_coll_scale;
        int y_hi = val_to_y(+coll), y_lo = val_to_y(-coll);
        for (int x = gx + 4; x < gx + gw - 4; x += 8) {
            canvas.drawFastHLine(x, y_hi, 4, t.err);
            canvas.drawFastHLine(x, y_lo, 4, t.err);
        }
    }

    // 绘制曲线
    if (n_pts >= 2) {
        const int x0 = gx + 6;
        const int pw = gw - 12;
        if (s.scope_chan == ScopeChan::POS_DUAL) {
            for (uint16_t i = 1; i < n_pts; ++i) {
                int xa = x0 + ((i - 1) * pw) / (SCOPE_CAP - 1);
                int xb = x0 + (i * pw) / (SCOPE_CAP - 1);
                canvas.drawLine(xa, val_to_y(tr_b[i - 1]), xb, val_to_y(tr_b[i]), t.edit);  // q_des 琥珀线
            }
        }
        uint16_t main_c = (s.scope_chan == ScopeChan::TAU_EXT) ? t.warn
                        : (s.scope_chan == ScopeChan::ERR_MRAD) ? t.ok
                                                                : t.accent;
        for (uint16_t i = 1; i < n_pts; ++i) {
            int xa = x0 + ((i - 1) * pw) / (SCOPE_CAP - 1);
            int xb = x0 + (i * pw) / (SCOPE_CAP - 1);
            canvas.drawLine(xa, val_to_y(tr_a[i - 1]), xb, val_to_y(tr_a[i]), main_c);
        }
    }

    // 左上/左下量程标注 + 图例
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(t.muted);
    snprintf(buf, sizeof(buf), "%+.2f", vmax);
    canvas.drawString(buf, gx + 5, gy + 4);
    snprintf(buf, sizeof(buf), "%+.2f", vmin);
    canvas.drawString(buf, gx + 5, gy + gh - 11);
    if (s.scope_chan == ScopeChan::POS_DUAL) {
        canvas.setTextColor(t.accent); canvas.drawRightString("ACT", gx + gw - 32, gy + 4);
        canvas.setTextColor(t.edit);   canvas.drawRightString("DES", gx + gw - 6,  gy + 4);
    }

    // 底部实时数值条 (y=190..211, h=21)
    canvas.fillRoundRect(8, 190, 304, 21, 4, t.panel);
    canvas.drawRoundRect(8, 190, 304, 21, 4, t.border);
    float q_act = s.telem.q_model[j];
    float q_des = s.telem.q_des_model[j];
    float err_mr = (q_des - q_act) * 1000.0f;
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(t.text);
    snprintf(buf, sizeof(buf), "ACT:%+.3f DES:%+.3f ERR:%+.1fmR EXT:%+.2fNm",
             q_act, q_des, err_mr, s.telem.tau_ext[j]);
    canvas.drawCentreString(buf, 160, 197);
}

// ============================================================
// 页面 6: SYS — 实时诊断 + 5 项直达系统设置
// ============================================================
static void draw_page_system(const UiSnapshot& s, const Theme& t) {
    char buf[44];

    if (s.show_blackbox) {
        canvas.fillRoundRect(8, 34, 304, 176, 6, t.panel);
        canvas.drawRoundRect(8, 34, 304, 176, 6, t.accent);
        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(t.accent);
        canvas.drawString("FAULT BLACKBOX (LAST 4)", 18, 42);
        canvas.drawFastHLine(16, 63, 288, t.border);

        if (s.telem.fault_hist_count == 0) {
            canvas.setTextColor(t.ok);
            canvas.drawCentreString("NO FAULTS RECORDED", 160, 120);
        } else {
            int n = std::min<int>(FAULT_HIST_CAP, s.telem.fault_hist_count);
            for (int i = 0; i < n; ++i) {
                int y = 72 + i * 32;
                canvas.setFont(&fonts::Font2);
                canvas.setTextColor(i == 0 ? t.err : t.text);
                if (s.telem.fault_hist_joint[i] >= 0) {
                    snprintf(buf, sizeof(buf), "#%d %s (J%d)", i + 1,
                             trip_label(s.telem.fault_hist_code[i]),
                             s.telem.fault_hist_joint[i] + 1);
                } else {
                    snprintf(buf, sizeof(buf), "#%d %s", i + 1,
                             trip_label(s.telem.fault_hist_code[i]));
                }
                canvas.drawString(buf, 20, y);
                canvas.setFont(&fonts::Font0);
                canvas.setTextColor(t.muted);
                snprintf(buf, sizeof(buf), "%us ago", (unsigned)s.telem.fault_hist_age_s[i]);
                canvas.drawRightString(buf, 298, y + 4);
            }
        }
        return;
    }

    // 顶部诊断卡 (y=34..92, h=58)
    canvas.fillRoundRect(8, 34, 304, 58, 6, t.panel);
    canvas.drawRoundRect(8, 34, 304, 58, 6, t.border);

    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(t.accent); canvas.drawString("DIAGNOSTICS v2.0 M3", 18, 40);
    canvas.setTextColor(t.muted);  canvas.drawRightString(s.my_mac_str, 302, 40);
    canvas.drawFastHLine(16, 51, 288, t.border);

    canvas.setTextColor(t.muted);  canvas.drawString("CTRL/CAN", 18, 58);
    canvas.setTextColor(t.ok);     snprintf(buf, sizeof(buf), "%u/%uHz", s.telem.ctrl_hz, s.telem.can_rx_hz);
    canvas.drawString(buf, 76, 58);

    canvas.setTextColor(t.muted);  canvas.drawString("MAX T", 18, 75);
    canvas.setTextColor(s.telem.temp_max_c >= TEMP_WARN_C ? t.warn : t.text);
    snprintf(buf, sizeof(buf), "%uC (J%d)", s.telem.temp_max_c, s.telem.temp_max_joint + 1);
    canvas.drawString(buf, 76, 75);

    canvas.setTextColor(t.muted);  canvas.drawString("TCP Z", 170, 58);
    canvas.setTextColor(t.text);   snprintf(buf, sizeof(buf), "%+.0fmm k=%+d", s.telem.tcp_z_m * 1000.0f, (int)s.telem.j4_wrap_k);
    canvas.drawString(buf, 214, 58);

    canvas.setTextColor(t.muted);  canvas.drawString("PAYLD", 170, 75);
    canvas.setTextColor(s.payload_g > 0 ? t.warn : t.accent);
    snprintf(buf, sizeof(buf), "%ug %s", (unsigned)s.payload_g, grip_mode_label(s.telem.gripper_mode));
    canvas.drawString(buf, 214, 75);

    // 4 张宽敞直达设置卡 (y=97, 126, 155, 184, h=26 -> 底边 210，绝不碰底栏 216)
    char log_r[16];
    snprintf(log_r, sizeof(log_r), "%u REC", (unsigned)s.telem.fault_hist_count);

    const char* lefts[4]  = {"UI THEME", "DIS -> POS_VEL", "FAULT BLACKBOX", "WEB STUDIO (OTA)"};
    const char* rights[4] = {t.name, s.cfg_auto_posvel ? "ON" : "OFF", log_r, "DIS + AP"};
    for (int i = 0; i < 4; ++i) {
        int y = 97 + i * 29;
        bool sel = (s.cursor == i);
        canvas.fillRoundRect(8, y, 304, 26, 5, sel ? t.panel_hi : t.panel);
        canvas.drawRoundRect(8, y, 304, 26, 5, sel ? t.accent : t.border);
        if (sel) canvas.fillRoundRect(10, y + 4, 3, 18, 1, t.accent);
        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(sel ? t.text : t.muted);
        canvas.drawString(lefts[i], 20, y + 5);
        canvas.setTextColor(sel ? t.accent : t.text);
        canvas.drawRightString(rights[i], 300, y + 5);
    }
}

static void draw_page_face(const UiSnapshot& s, const Theme& t, uint32_t now, bool fullscreen = false) {
    float tau_max = 0.0f;
    for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
        float a = fabsf(s.telem.tau_ext[i]);
        if (a > tau_max) tau_max = a;
    }
    avatar::AvatarInput in{};
    in.now_ms        = now;
    in.link_online   = is_link_online_snap(s, now);
    in.mode          = s.telem.mode;
    in.safety_trip   = s.telem.safety_trip;
    in.status_flags  = s.telem.status_flags;
    in.temp_max_c    = s.telem.temp_max_c;
    in.q_j1          = s.telem.q_model[0];
    in.q_j5          = s.telem.q_model[4];
    in.tau_max_abs   = tau_max;
    in.is_recording  = s.is_recording;
    in.is_playing    = (s.play_state != PlayState::IDLE);
    in.face_override = s.face_override;
    in.gaze_mode     = s.gaze_mode;

    avatar::AvatarPalette pal{};
    pal.bg         = t.bg;
    pal.face_fg    = t.text;
    pal.accent     = t.accent;
    pal.ok         = t.ok;
    pal.warn       = t.warn;
    pal.err        = t.err;
    pal.muted      = t.muted;
    pal.cheek_soft = rgb565(244, 114, 146);
    pal.sweat      = rgb565(56, 189, 248);

    avatar::draw_avatar_page(canvas, in, pal, s.cursor, fullscreen);
}

static void update_rgb_led(const UiSnapshot& s, uint32_t now) {
    bool blink = ((now / 250) & 1) != 0;
    if (s.telem.safety_trip != 0) {
        rgbLedWrite(48, blink ? 50 : 0, 0, 0);
    } else if (s.telem.status_flags & TELEM_FLAG_TEMP_PAUSE) {
        rgbLedWrite(48, blink ? 45 : 15, blink ? 10 : 0, 0);
    } else if (s.is_recording) {
        rgbLedWrite(48, blink ? 45 : 8, blink ? 35 : 5, 0);
    } else if (s.play_state != PlayState::IDLE) {
        rgbLedWrite(48, 0, 0, blink ? 35 : 0);
    } else if (s.req_mode == BaseMode::ZERO_G_DRAG) {
        rgbLedWrite(48, 0, 35, 35);
    } else if (s.req_mode == BaseMode::IMP_COMPLIANT) {
        rgbLedWrite(48, 25, 0, 35);
    } else if (is_arm_enabled_telem(s.telem)) {
        rgbLedWrite(48, 0, 40, 0);
    } else {
        rgbLedWrite(48, 0, 10, 35);
    }
}

// Core 0 独立 15 Hz 渲染任务：仅从独占静态快照 s_snap 与示波器局部拷贝绘图，零竞态！
static void ui_render_task(void* /*arg*/) {
    static UiSnapshot s_snap{};
    static float      s_tr_a[SCOPE_CAP]{};
    static float      s_tr_b[SCOPE_CAP]{};
    static uint16_t   s_tr_n = 0;

    for (;;) {
        uint32_t now = millis();

        // 1. ~4 us 原子拷贝 UI 快照
        portENTER_CRITICAL(&g_ui_mux);
        s_snap = g_ui_shared;
        portEXIT_CRITICAL(&g_ui_mux);

        // 2. 仅在 SCOPE 页且未冻结时拷贝单轴 200 点波形 (~2 us)
        if (s_snap.page == PAGE_SCOPE && !s_snap.scope_freeze) {
            portENTER_CRITICAL(&g_scope_mux);
            s_tr_n = g_scope_ring.extract(s_snap.scope_joint, s_snap.scope_chan, s_tr_a, s_tr_b);
            portEXIT_CRITICAL(&g_scope_mux);
        }

        const Theme& t = theme_of(s_snap.theme_idx);
        canvas.fillScreen(t.bg);

        if (s_snap.face_screensaver) {
            // 空闲 30 秒全屏纯表情屏保（隐藏顶栏/底栏/操作胶囊）
            draw_page_face(s_snap, t, now, true);
            canvas.pushSprite(0, 0);
            update_rgb_led(s_snap, now);
            vTaskDelay(pdMS_TO_TICKS(66));
            continue;
        }

        draw_header(s_snap, t, now);

        const char* hint = "TURN:SEL   PUSH:OK   K0:PAGE   2xK0:ESTOP";
        switch (s_snap.page) {
            case PAGE_MON:
                draw_page_monitor(s_snap, t);
                hint = "PUSH:JOG   HOLD-PUSH:1-AXIS EN/DIS   K0:PAGE";
                break;
            case PAGE_CTRL:
                draw_page_control(s_snap, t);
                hint = "PUSH:EXEC   HOLD-FOLD:SAVE   HOLD-BAR:MODE";
                break;
            case PAGE_JOG:
                draw_page_jog(s_snap, t);
                hint = "PUSH:JOG   HOLD-PUSH:ARM/GRIP   K0:PAGE";
                break;
            case PAGE_CART:
                draw_page_cartesian(s_snap, t);
                hint = "TURN:AXIS   PUSH:SE3 CLIK   K0:PAGE   2xK0:STOP";
                break;
            case PAGE_TEACH:
                draw_page_teach(s_snap, t, now);
                hint = s_snap.teach_is_wpt
                     ? "HOLD-S:TRAJ  HOLD-ACT:JNT/LIN  HOLD-SAVE:POP"
                     : "HOLD-S:WPT   REC->SAVE->PLAY   HOLD:ZERO-G";
                break;
            case PAGE_SCOPE:
                draw_page_scope(s_snap, t, s_tr_a, s_tr_b, s_tr_n);
                hint = "TURN:SEL   PUSH:AXIS/CH/FREEZE   K0:PAGE";
                break;
            case PAGE_FACE:
                draw_page_face(s_snap, t, now);
                hint = "TURN:SEL   PUSH:FACE/GAZE   2xK0:ESTOP";
                break;
            default:
                draw_page_system(s_snap, t);
                hint = s_snap.show_blackbox ? "PRESS PUSH OR K0 TO CLOSE BLACKBOX"
                                            : "TURN:ITEM   PUSH:EXEC   HOLD-PUSH:0xFB";
                break;
        }

        draw_footer(s_snap, t, now, hint);
        canvas.pushSprite(0, 0);
        update_rgb_led(s_snap, now);

        vTaskDelay(pdMS_TO_TICKS(66));
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(PIN_ENC_A, INPUT_PULLUP);
    pinMode(PIN_ENC_B, INPUT_PULLUP);
    pinMode(PIN_ENC_PUSH, INPUT_PULLUP);
    pinMode(PIN_KEY_K0, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), on_enc_isr, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), on_enc_isr, CHANGE);

    LittleFS.begin(true);
    refresh_slot_mask();
    load_handheld_cfg_nvs();

    tft.init();
    tft.setRotation(1);
    tft.setBrightness(220);
    canvas.setColorDepth(16);
    canvas.createSprite(320, 240);

    if (g_webap_mode) {
        run_webap_mode();
        return;
    }

    g_rec_buf = static_cast<TrajPoint*>(ps_malloc(sizeof(TrajPoint) * REC_BUF_CAP));

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(g_my_mac_str, sizeof(g_my_mac_str), "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    if (esp_now_init() == ESP_OK) {
        esp_now_register_recv_cb(on_espnow_recv);
        register_peer(BROADCAST_MAC);
    }

    g_last_input_ms = millis();
    publish_ui_snapshot(g_last_input_ms);
    xTaskCreatePinnedToCore(ui_render_task, "ui_task", 8192, nullptr, 1, nullptr, 0);
}

void loop() {
    uint32_t now = millis();
    bool ui_dirty = false;

    // 0. 线程安全消费 ESP-NOW 遥测包并喂入示波器环形缓存
    bool has_telem = false;
    uint8_t src_mac[6] = {};
    portENTER_CRITICAL(&g_telem_mux);
    if (g_rx_telem_new) {
        g_rx_telem     = g_rx_telem_isr;
        g_last_rx_ms   = g_rx_telem_ms_isr;
        memcpy(src_mac, g_rx_src_mac, 6);
        g_rx_telem_new = false;
        has_telem      = true;
    }
    portEXIT_CRITICAL(&g_telem_mux);

    if (has_telem) {
        if (!g_base_paired) {
            memcpy(g_base_mac, src_mac, 6);
            register_peer(g_base_mac);
            g_base_paired = true;
            g_pending_flags |= CMD_FLAG_SYNC_PAYLOAD;
        }
        portENTER_CRITICAL(&g_scope_mux);
        g_scope_ring.push(g_rx_telem.q_model, g_rx_telem.q_des_model, g_rx_telem.tau_ext);
        portEXIT_CRITICAL(&g_scope_mux);
    }

    // 若有待同步的 ConfigPacket，连上底座后自动连发确保落地
    if (g_base_paired && g_cfg_sync_retries > 0 && (now - g_last_cfg_sync_ms >= 180)) {
        g_last_cfg_sync_ms = now;
        send_config_to_base();
        if (--g_cfg_sync_retries == 0) {
            show_toast("CFG SYNCED TO BASE", 1400);
            ui_dirty = true;
        }
    }

    // 1. 编码器与按键（安全读取 ISR 计数器 + 算术右移消除过零死区）
    int32_t enc_now = (read_enc_raw_safe() >> 2);
    int32_t delta   = enc_now - g_enc_prev;
    g_enc_prev = enc_now;
    bool jog_moved = false;

    BtnEvent ev_push = poll_button(g_btn_push, now, false, 550);
    BtnEvent ev_k0   = poll_button(g_btn_k0, now, true, 750);

    bool any_user_input = (delta != 0) || (ev_push != BtnEvent::NONE) || (ev_k0 != BtnEvent::NONE);
    if (any_user_input) {
        g_last_input_ms = now;
    }

    // 真实安全告警（急停/故障/超温）立即退出全屏屏保，绝不漏报！
    bool safety_alert = (g_rx_telem.safety_trip != 0) ||
                        (g_rx_telem.mode == static_cast<uint8_t>(BaseMode::SOFT_ESTOP)) ||
                        ((g_rx_telem.status_flags & (TELEM_FLAG_TEMP_PAUSE | TELEM_FLAG_TEMP_WARN)) != 0);
    if (g_face_screensaver && safety_alert) {
        g_face_screensaver = false;
        g_last_input_ms    = now;
        ui_dirty           = true;
    }

    // 屏保唤醒规则：双击/长按 K0 仍直通真机急停；其余任意操作仅唤醒不误触发！
    bool wake_consumed = false;
    if (g_face_screensaver && any_user_input &&
        ev_k0 != BtnEvent::DOUBLE && ev_k0 != BtnEvent::LONG) {
        g_face_screensaver = false;
        delta              = 0;
        ev_push            = BtnEvent::NONE;
        ev_k0              = BtnEvent::NONE;
        wake_consumed      = true;
        ui_dirty           = true;
    }

    // 空闲 30 秒且处于安全静止态时自动进入全屏纯表情屏保
    bool can_screensaver = !g_is_recording &&
                           (g_play_state == PlayState::IDLE) &&
                           !g_editing &&
                           !g_show_blackbox &&
                           !safety_alert;
    if (!g_face_screensaver && !wake_consumed && can_screensaver &&
        (now - g_last_input_ms >= IDLE_FACE_TIMEOUT_MS)) {
        g_face_screensaver = true;
        ui_dirty           = true;
    }

    // K0 双击或长按 -> 全局急停
    if (ev_k0 == BtnEvent::DOUBLE || ev_k0 == BtnEvent::LONG) {
        g_face_screensaver = false;
        g_pending_flags |= CMD_FLAG_ESTOP;
        g_req_mode       = BaseMode::SOFT_ESTOP;
        g_play_state     = PlayState::IDLE;
        g_is_recording   = false;
        g_editing        = false;
        g_show_blackbox  = false;
        show_toast("E-STOP SENT!", 1800, true);
        ui_dirty = true;
    } else if (ev_k0 == BtnEvent::SHORT) {
        ui_dirty = true;
        if (g_show_blackbox) {
            g_show_blackbox = false;
        } else if (g_editing) {
            if (g_page == PAGE_CTRL && g_cursor == 8) {
                if (g_ctrl_slider_mode == 1) {
                    g_prefs.begin("dm_hh", false); g_prefs.putFloat("imp_sc", g_imp_scale); g_prefs.end();
                } else if (g_ctrl_slider_mode == 2) {
                    save_payload_nvs();
                }
            }
            g_editing = false;
        } else {
            g_page = (g_page + 1) % NUM_PAGES;
            g_cursor = 0;
            g_del_arm_until = 0;
            g_ovw_arm_until = 0;
            if (g_page == PAGE_CTRL && g_rx_telem.safety_trip != 0) g_cursor = 7;
            if (g_page == PAGE_JOG)  { sync_arm_to_actual(); sync_grip_to_actual(); }
            if (g_page == PAGE_CART) { sync_arm_to_actual(); }
        }
    }

    // 旋钮转动
    if (delta != 0 && !g_show_blackbox) {
        ui_dirty = true;
        if (!g_editing) {
            int max_c = (g_page == PAGE_MON)   ? 6
                      : (g_page == PAGE_CTRL)  ? 8
                      : (g_page == PAGE_JOG)   ? 9
                      : (g_page == PAGE_CART)  ? 6
                      : (g_page == PAGE_TEACH) ? 7
                      : (g_page == PAGE_SCOPE) ? 2
                      : (g_page == PAGE_FACE)  ? 1
                                               : 3;
            g_cursor = constrain(g_cursor + static_cast<int>(delta), 0, max_c);
        } else {
            if (g_page == PAGE_CTRL && g_cursor == 8) {
                if (g_ctrl_slider_mode == 1) {
                    g_imp_scale = constrain(g_imp_scale + delta * 0.10f, 0.5f, 3.0f);
                } else if (g_ctrl_slider_mode == 2) {
                    int next_g = constrain(static_cast<int>(g_payload_g) + static_cast<int>(delta) * 10,
                                           0, static_cast<int>(MAX_PAYLOAD_GRAMS));
                    g_payload_g = static_cast<uint16_t>(next_g);
                    g_pending_flags |= CMD_FLAG_SYNC_PAYLOAD;
                } else {
                    g_drag_scale = constrain(g_drag_scale + delta * 0.02f, 0.0f, MAX_ALLOWED_GRAV_SCALE);
                }
            } else if (g_page == PAGE_JOG && g_cursor < 6) {
                uint32_t dt_click = now - g_last_jog_step_ms;
                g_last_jog_step_ms = now;
                float step = (dt_click < 50) ? 0.085f : (dt_click < 110) ? 0.050f : 0.025f;
                g_q_jog[g_cursor] += delta * step;
                g_v_jog[g_cursor]  = 0.0f;
                kin::clamp_model_joints(g_q_jog, 0.025f);
                jog_moved = true;
            } else if (g_page == PAGE_JOG && g_cursor == 6) {
                uint32_t dt_click = now - g_last_jog_step_ms;
                g_last_jog_step_ms = now;
                float gstep = (dt_click < 55) ? 0.36f : (dt_click < 120) ? 0.24f : 0.14f;
                g_grip_target = constrain(g_grip_target + delta * gstep, 0.0f, GRIPPER_MAX_OPEN_RAD);
                jog_moved = true;
            } else if (g_page == PAGE_CART && g_cursor < 6) {
                int steps = std::min(4, std::max(1, abs(static_cast<int>(delta)) * (g_cart_step_idx == 2 ? 3 : 2)));
                float total_p = (g_cursor < 3) ? (delta * CART_POS_STEPS_M[g_cart_step_idx]) : 0.0f;
                float total_r = (g_cursor >= 3) ? (delta * CART_ROT_STEPS_RAD[g_cart_step_idx]) : 0.0f;
                float dp[3] = {0, 0, 0}, dr[3] = {0, 0, 0};
                if (g_cursor < 3) dp[g_cursor] = total_p / steps;
                else              dr[g_cursor - 3] = total_r / steps;

                float q_work[NUM_ARM_JOINTS];
                for (int i = 0; i < NUM_ARM_JOINTS; ++i) q_work[i] = g_q_jog[i];
                bool ok = true;
                for (int s = 0; s < steps; ++s) {
                    float q_next[NUM_ARM_JOINTS];
                    if (!kin::clik_delta_step(q_work, dp, dr, q_next)) { ok = false; break; }
                    for (int i = 0; i < NUM_ARM_JOINTS; ++i) q_work[i] = q_next[i];
                }
                if (ok) {
                    for (int i = 0; i < NUM_ARM_JOINTS; ++i) { g_q_jog[i] = q_work[i]; g_v_jog[i] = 0.0f; }
                    jog_moved = true;
                } else {
                    show_toast("LIMIT / SINGULAR", 900, true);
                }
            } else if (g_page == PAGE_TEACH && g_cursor == 0) {
                g_active_slot = static_cast<uint8_t>(constrain(static_cast<int>(g_active_slot) + delta, 1, 16));
                g_del_arm_until = 0;
                g_ovw_arm_until = 0;
            }
        }
    }

    // 旋钮长按 (0.55 s) 快捷操作
    if (ev_push == BtnEvent::LONG) {
        ui_dirty = true;
        if (g_page == PAGE_MON && g_cursor < NUM_JOINTS) {
            bool is_on = (g_rx_telem.online_mask & (1U << g_cursor)) && g_rx_telem.err_code[g_cursor] == 1;
            g_pending_sjoint = static_cast<uint8_t>(g_cursor);
            g_pending_flags |= CMD_FLAG_SINGLE_JOINT | (is_on ? CMD_FLAG_DISABLE : CMD_FLAG_ENABLE);
            char msg[28];
            snprintf(msg, sizeof(msg), "J%d %s", g_cursor + 1, is_on ? "DISABLED" : "ENABLED");
            show_toast(msg, 1200);
        } else if (g_page == PAGE_CTRL && g_cursor == 6) {
            g_pending_flags |= CMD_FLAG_SAVE_FOLD;
            for (int i = 0; i < NUM_ARM_JOINTS; ++i) g_cfg_fold_pose[i] = g_rx_telem.q_model[i];
            g_prefs.begin("dm_hh", false);
            g_prefs.putBytes("fold6", g_cfg_fold_pose, sizeof(g_cfg_fold_pose));
            g_prefs.end();
            show_toast("FOLD POSE SAVED!", 1800);
        } else if (g_page == PAGE_CTRL && g_cursor == 8) {
            g_editing = false;
            g_ctrl_slider_mode = (g_ctrl_slider_mode + 1) % 3;
            const char* sn[3] = {"SLIDER: ZERO-G COMP", "SLIDER: IMP STIFF", "SLIDER: TCP PAYLOAD"};
            show_toast(sn[g_ctrl_slider_mode], 1000);
        } else if (g_page == PAGE_JOG) {
            g_editing = false;
            g_cursor = (g_cursor < 6) ? 6 : 0;
            show_toast(g_cursor == 6 ? "FOCUS: GRIPPER" : "FOCUS: ARM J1", 900);
        } else if (g_page == PAGE_TEACH && g_cursor == 0) {
            // 长按槽位卡：切换 TRAJ 连续轨迹 <-> WPT 关键路点编排！
            g_editing       = false;
            g_teach_is_wpt  = !g_teach_is_wpt;
            g_del_arm_until = 0;
            g_ovw_arm_until = 0;
            show_toast(g_teach_is_wpt ? "MODE: WAYPOINT SEQ" : "MODE: CONTINUOUS TRAJ", 1200);
        } else if (g_page == PAGE_TEACH && g_teach_is_wpt && g_cursor == 5) {
            // WPT 长按 PT ACTION：切换最后路点的路径类型 (JOINT ZVD <-> CART SE3 LIN)
            if (g_wpt_count == 0) {
                show_toast("ADD POSE FIRST", 1000, true);
            } else {
                auto& w = g_wpt_buf[g_wpt_count - 1];
                w.seg_type = (w.seg_type == WptSegType::JOINT_ZVD) ? WptSegType::CART_SE3 : WptSegType::JOINT_ZVD;
                g_wpt_unsaved = true;
                char msg[32];
                snprintf(msg, sizeof(msg), "#%u PATH: %s", (unsigned)g_wpt_count,
                         (w.seg_type == WptSegType::CART_SE3) ? "SE(3) LIN" : "JOINT ZVD");
                show_toast(msg, 1200);
            }
        } else if (g_page == PAGE_TEACH && g_teach_is_wpt && g_cursor == 7) {
            // WPT 长按 SAVE WPT：若 RAM 有点则弹出最后一个点；否则删除当前槽位 WPT 文件
            if (g_wpt_count > 0) {
                g_wpt_count--;
                g_wpt_unsaved = (g_wpt_count > 0);
                char msg[28];
                snprintf(msg, sizeof(msg), "POPPED -> %u PTS", (unsigned)g_wpt_count);
                show_toast(msg, 1200);
            } else if ((g_wpt_mask & (1U << (g_active_slot - 1))) != 0) {
                LittleFS.remove(wpt_path(g_active_slot));
                scan_single_slot(g_active_slot);
                show_toast("SLOT WPT DELETED", 1200);
            } else {
                show_toast("WPT EMPTY", 1000, true);
            }
        } else if (g_page == PAGE_TEACH) {
            // TEACH 其余区域长按：一键开关 ZERO-G 拖动（方便手推摆路点！）
            if (!is_arm_enabled()) show_toast("ENABLE ARM FIRST", 1200, true);
            else {
                g_req_mode = (g_req_mode == BaseMode::ZERO_G_DRAG) ? BaseMode::HOLD_POS : BaseMode::ZERO_G_DRAG;
                show_toast(g_req_mode == BaseMode::ZERO_G_DRAG ? "ZERO-G ON" : "HOLD POSE");
            }
        } else if (g_page == PAGE_SYS) {
            g_pending_flags |= CMD_FLAG_CLEAR_ERR;
            show_toast("CLEAR ERR 0xFB SENT");
        }
    }

    // 旋钮短按确认
    if (ev_push == BtnEvent::SHORT) {
        ui_dirty = true;
        if (g_show_blackbox) {
            g_show_blackbox = false;
        } else if (g_page == PAGE_MON) {
            int target_c = g_cursor;
            g_page   = PAGE_JOG;
            g_cursor = target_c;
            sync_arm_to_actual();
            sync_grip_to_actual();
            show_toast(target_c == 6 ? "JUMP -> GRIP JOG" : "JUMP -> JOINT JOG", 900);
        } else if (g_page == PAGE_CTRL) {
            if (g_cursor == 0)      { g_pending_flags |= CMD_FLAG_ENABLE;  g_req_mode = BaseMode::LISTEN_ONLY; show_toast("ENABLE ALL"); }
            else if (g_cursor == 1) { g_pending_flags |= CMD_FLAG_DISABLE; g_req_mode = BaseMode::LISTEN_ONLY; g_editing = false; show_toast(g_cfg_auto_posvel ? "DISABLE -> POS_VEL" : "DISABLE ALL"); }
            else if (g_cursor == 2) {
                if (!is_arm_enabled()) show_toast("ENABLE ARM FIRST", 1200, true);
                else { sync_arm_to_actual(); sync_grip_to_actual(); g_req_mode = BaseMode::HOLD_POS; show_toast("HOLD POSE (STIFF)"); }
            } else if (g_cursor == 3) {
                if (!is_arm_enabled()) show_toast("ENABLE ARM FIRST", 1200, true);
                else { g_req_mode = BaseMode::ZERO_G_DRAG; g_ctrl_slider_mode = 0; show_toast("ZERO-G DRAG"); }
            } else if (g_cursor == 4) {
                if (!is_arm_enabled()) show_toast("ENABLE ARM FIRST", 1200, true);
                else { sync_arm_to_actual(); g_req_mode = BaseMode::IMP_COMPLIANT; g_ctrl_slider_mode = 1; show_toast("IMP + GRAV (SOFT)"); }
            } else if (g_cursor == 5) {
                if (!is_arm_enabled()) show_toast("ENABLE ARM FIRST", 1200, true);
                else if (g_rx_telem.status_flags & TELEM_FLAG_TEMP_PAUSE) show_toast("HOT >=125C! USE FOLD", 1500, true);
                else { g_pending_preset = 1; g_req_mode = BaseMode::TRAJ_PLAY; show_toast("MOVING -> OBS"); }
            } else if (g_cursor == 6) {
                if (!is_arm_enabled()) show_toast("ENABLE ARM FIRST", 1200, true);
                else { g_pending_preset = 4; g_req_mode = BaseMode::TRAJ_PLAY; show_toast("FOLDING ARM..."); }
            } else if (g_cursor == 7) {
                g_pending_flags |= (CMD_FLAG_CLEAR_ERR | CMD_FLAG_RESET_ESTOP);
                g_req_mode = BaseMode::LISTEN_ONLY;
                show_toast("ESTOP RESET OK");
            } else if (g_cursor == 8) {
                if (g_editing) {
                    if (g_ctrl_slider_mode == 1) {
                        g_prefs.begin("dm_hh", false); g_prefs.putFloat("imp_sc", g_imp_scale); g_prefs.end();
                    } else if (g_ctrl_slider_mode == 2) {
                        save_payload_nvs();
                    }
                }
                g_editing = !g_editing;
            }
        } else if (g_page == PAGE_JOG) {
            if (g_cursor < 6) {
                if (!g_editing) {
                    if (!is_arm_enabled()) show_toast("ENABLE ARM FIRST", 1200, true);
                    else { sync_arm_to_actual(); g_req_mode = BaseMode::HOLD_POS; g_editing = true; }
                } else g_editing = false;
            } else if (g_cursor == 6) {
                if (!g_editing) {
                    if (!is_arm_enabled()) show_toast("ENABLE ARM FIRST", 1200, true);
                    else { sync_grip_to_actual(); g_req_mode = BaseMode::HOLD_POS; g_editing = true; }
                } else g_editing = false;
            } else if (g_cursor == 7) {
                if (!is_arm_enabled()) show_toast("ENABLE ARM FIRST", 1200, true);
                else { g_req_mode = BaseMode::HOLD_POS; g_pending_flags |= CMD_FLAG_GRIP_OPEN; show_toast("GRIP OPENING"); }
            } else if (g_cursor == 8) {
                if (!is_arm_enabled()) show_toast("ENABLE ARM FIRST", 1200, true);
                else { g_req_mode = BaseMode::HOLD_POS; g_pending_flags |= CMD_FLAG_GRIP_GRASP; show_toast("GRIP GRASPING"); }
            } else if (g_cursor == 9) {
                if (!is_arm_enabled()) show_toast("ENABLE ARM FIRST", 1200, true);
                else { g_req_mode = BaseMode::HOLD_POS; g_pending_flags |= CMD_FLAG_SOFT_REL; show_toast("SOFT RELEASE"); }
            }
        } else if (g_page == PAGE_CART) {
            if (g_cursor < 6) {
                if (!g_editing) {
                    if (!is_arm_enabled()) show_toast("ENABLE ARM FIRST", 1200, true);
                    else { sync_arm_to_actual(); g_req_mode = BaseMode::HOLD_POS; g_editing = true; }
                } else g_editing = false;
            } else if (g_cursor == 6) {
                g_cart_step_idx = (g_cart_step_idx + 1) % 3;
                static const char* N[3] = {"STEP: FINE 2mm", "STEP: MID 5mm", "STEP: FAST 10mm"};
                show_toast(N[g_cart_step_idx], 1000);
            }
        } else if (g_page == PAGE_TEACH) {
            bool used_traj = (g_slot_mask & (1U << (g_active_slot - 1))) != 0;
            bool used_wpt  = (g_wpt_mask  & (1U << (g_active_slot - 1))) != 0;

            if (g_cursor == 0) {
                g_editing = !g_editing;
            } else if (g_cursor == 1) {
                g_play_spd_idx = (g_play_spd_idx + 1) % 3;
                char msg[24];
                snprintf(msg, sizeof(msg), "SPEED: %.1fx", PLAY_SPEEDS[g_play_spd_idx]);
                show_toast(msg, 900);
            } else if (g_cursor == 2) {
                g_play_reverse = !g_play_reverse;
                show_toast(g_play_reverse ? "DIR: REVERSE" : "DIR: FORWARD", 900);
            } else if (g_cursor == 3) {
                g_play_loop_idx = (g_play_loop_idx + 1) % 4;
                uint8_t lp = LOOP_PRESETS[g_play_loop_idx];
                char msg[24];
                if (lp == 0) snprintf(msg, sizeof(msg), "LOOP: INFINITE");
                else         snprintf(msg, sizeof(msg), "LOOP: %ux", (unsigned)lp);
                show_toast(msg, 900);
            } else if (!g_teach_is_wpt) {
                // --- TRAJ 连续录制 / 保存 / 回放 / 删除 ---
                if (g_cursor == 4) {
                    if (!g_is_recording && !g_is_saving) {
                        if (!is_arm_enabled()) show_toast("ENABLE ARM FIRST", 1200, true);
                        else if (g_rx_telem.status_flags & TELEM_FLAG_TEMP_PAUSE) show_toast("HOT >=125C!", 1500, true);
                        else {
                            g_rec_count    = 0;
                            g_rec_start_ms = now;
                            g_last_rec_ms  = now;
                            g_is_recording = true;
                            g_ram_has_rec  = false;
                            g_ram_unsaved  = false;
                            g_req_mode     = BaseMode::ZERO_G_DRAG;
                            show_toast("REC STARTED (ZERO-G)");
                        }
                    } else if (g_is_recording) {
                        g_is_recording = false;
                        g_req_mode     = BaseMode::HOLD_POS;
                        if (g_rec_count >= 2) {
                            smooth_recorded_traj(g_rec_buf, g_rec_count);
                            g_ram_has_rec = true;
                            g_ram_unsaved = true;
                            show_toast("IN RAM: SAVE OR PLAY", 1800);
                        } else show_toast("REC TOO SHORT", 1200, true);
                    }
                } else if (g_cursor == 5) {
                    if (!g_ram_has_rec || g_rec_count < 2) show_toast("RECORD FIRST", 1200, true);
                    else if (used_traj && now >= g_ovw_arm_until) {
                        g_ovw_arm_until = now + 2600;
                        show_toast("PRESS AGAIN TO OVERWRITE", 2000, true);
                    } else {
                        g_ovw_arm_until = 0;
                        start_async_save();
                    }
                } else if (g_cursor == 6) {
                    if (g_play_state == PlayState::IDLE) {
                        if (!is_arm_enabled()) show_toast("ENABLE ARM FIRST", 1200, true);
                        else if (g_rx_telem.status_flags & TELEM_FLAG_TEMP_PAUSE) show_toast("HOT >=125C!", 1500, true);
                        else {
                            bool ready = (g_ram_unsaved && g_rec_count >= 2) ? (g_play_count = g_rec_count, true)
                                                                             : load_slot_into_psram(g_active_slot);
                            if (ready) {
                                for (int i = 0; i < NUM_ARM_JOINTS; ++i) g_play_q0[i] = g_rx_telem.q_model[i];
                                sync_arm_to_actual();
                                g_play_loop_cur = 1;
                                g_play_t0_ms    = now;
                                g_play_state    = PlayState::APPROACH;
                                g_req_mode      = BaseMode::TRAJ_PLAY;
                                show_toast(g_play_reverse ? "APPROACH END (REV)..." : "APPROACH START...");
                            } else show_toast("SLOT EMPTY", 1200, true);
                        }
                    } else {
                        g_play_state = PlayState::IDLE;
                        g_req_mode   = BaseMode::HOLD_POS;
                        show_toast("REPLAY STOPPED");
                    }
                } else if (g_cursor == 7) {
                    if (!used_traj) show_toast("SLOT EMPTY", 1000, true);
                    else if (now < g_del_arm_until) {
                        LittleFS.remove(slot_path(g_active_slot));
                        scan_single_slot(g_active_slot);
                        g_del_arm_until = 0;
                        show_toast("SLOT DELETED");
                    } else {
                        g_del_arm_until = now + 2500;
                        show_toast("PRESS AGAIN TO DEL", 2000, true);
                    }
                }
            } else {
                // --- WPT 关键路点添加 / 动作配置 / 运行 / 保存 ---
                if (g_cursor == 4) {
                    if (g_wpt_count >= MAX_WAYPOINTS) {
                        show_toast("MAX 16 WAYPOINTS", 1200, true);
                    } else {
                        Waypoint w{};
                        for (int i = 0; i < NUM_ARM_JOINTS; ++i) w.q[i] = g_rx_telem.q_model[i];
                        kin::clamp_model_joints(w.q, 0.02f);
                        w.grip_open = constrain(g_rx_telem.q_model[6], 0.0f, GRIPPER_MAX_OPEN_RAD);
                        w.grip_act  = WptGripAct::KEEP;
                        w.seg_type  = WptSegType::JOINT_ZVD;
                        g_wpt_buf[g_wpt_count++] = w;
                        g_wpt_unsaved = true;
                        char msg[32];
                        snprintf(msg, sizeof(msg), "ADDED PT #%u", (unsigned)g_wpt_count);
                        show_toast(msg, 1200);
                    }
                } else if (g_cursor == 5) {
                    if (g_wpt_count == 0) {
                        show_toast("ADD POSE FIRST", 1000, true);
                    } else {
                        auto& w = g_wpt_buf[g_wpt_count - 1];
                        w.grip_act = static_cast<WptGripAct>((static_cast<uint8_t>(w.grip_act) + 1) % 4);
                        g_wpt_unsaved = true;
                        char msg[36];
                        snprintf(msg, sizeof(msg), "#%u GRIP: %s", (unsigned)g_wpt_count, wpt_grip_label(w.grip_act));
                        show_toast(msg, 1100);
                    }
                } else if (g_cursor == 6) {
                    if (g_play_state == PlayState::IDLE) {
                        if (!is_arm_enabled()) show_toast("ENABLE ARM FIRST", 1200, true);
                        else if (g_rx_telem.status_flags & TELEM_FLAG_TEMP_PAUSE) show_toast("HOT >=125C!", 1500, true);
                        else {
                            bool ready = (g_wpt_unsaved && g_wpt_count >= 1) ||
                                         (g_wpt_count >= 1 && g_wpt_loaded_slot == g_active_slot);
                            if (!ready) ready = load_wpt_slot(g_active_slot);
                            if (ready && g_wpt_count >= 1) {
                                sync_arm_to_actual();
                                g_play_loop_cur = 1;
                                g_req_mode      = BaseMode::TRAJ_PLAY;
                                start_wpt_segment(0, now);
                                show_toast("RUNNING WPT SEQ...");
                            } else show_toast("NO WAYPOINTS", 1200, true);
                        }
                    } else {
                        g_play_state = PlayState::IDLE;
                        g_req_mode   = BaseMode::HOLD_POS;
                        show_toast("SEQ STOPPED");
                    }
                } else if (g_cursor == 7) {
                    if (g_wpt_count == 0) show_toast("ADD POSE FIRST", 1200, true);
                    else if (used_wpt && now >= g_ovw_arm_until) {
                        g_ovw_arm_until = now + 2600;
                        show_toast("PRESS AGAIN TO OVERWRITE", 2000, true);
                    } else {
                        g_ovw_arm_until = 0;
                        if (save_wpt_slot(g_active_slot)) {
                            char msg[32];
                            snprintf(msg, sizeof(msg), "SAVED WPT S%02u (%u)", g_active_slot, (unsigned)g_wpt_count);
                            show_toast(msg, 1800);
                        } else show_toast("WPT SAVE ERR", 1600, true);
                    }
                }
            }
        } else if (g_page == PAGE_SCOPE) {
            if (g_cursor == 0) {
                g_scope_joint = (g_scope_joint + 1) % NUM_ARM_JOINTS;
            } else if (g_cursor == 1) {
                g_scope_chan = static_cast<ScopeChan>((static_cast<uint8_t>(g_scope_chan) + 1) % 3);
            } else if (g_cursor == 2) {
                g_scope_freeze = !g_scope_freeze;
                show_toast(g_scope_freeze ? "SCOPE FROZEN" : "SCOPE LIVE", 900);
            }
        } else if (g_page == PAGE_FACE) {
            if (g_cursor == 0) {
                g_face_override = static_cast<avatar::FaceOverride>(
                    (static_cast<uint8_t>(g_face_override) + 1) % 4);
                char msg[24];
                snprintf(msg, sizeof(msg), "FACE: %s", avatar::override_label(g_face_override));
                show_toast(msg, 900);
            } else {
                g_gaze_mode = static_cast<avatar::GazeMode>(
                    (static_cast<uint8_t>(g_gaze_mode) + 1) % 3);
                char msg[24];
                snprintf(msg, sizeof(msg), "GAZE: %s", avatar::gaze_label(g_gaze_mode));
                show_toast(msg, 900);
            }
        } else if (g_page == PAGE_SYS) {
            if (g_cursor == 0) {
                g_theme_idx ^= 1;
                g_prefs.begin("dm_hh", false); g_prefs.putUChar("theme", g_theme_idx); g_prefs.end();
                show_toast(theme_of(g_theme_idx).name);
            } else if (g_cursor == 1) {
                g_cfg_auto_posvel = !g_cfg_auto_posvel;
                g_prefs.begin("dm_hh", false); g_prefs.putBool("auto_pv", g_cfg_auto_posvel); g_prefs.end();
                g_cfg_sync_retries = 3;
                show_toast(g_cfg_auto_posvel ? "DIS->POS_VEL: ON" : "DIS->POS_VEL: OFF");
            } else if (g_cursor == 2) {
                g_show_blackbox = true;
            } else if (g_cursor == 3) {
                g_req_mode = BaseMode::LISTEN_ONLY;
                for (int k = 0; k < 3; ++k) {
                    g_pending_flags = CMD_FLAG_DISABLE;
                    send_cmd_now(false, false);
                    delay(20);
                }
                g_prefs.begin("dm_hh", false); g_prefs.putBool("ap", true); g_prefs.end();
                delay(40);
                ESP.restart();
            }
        }
    }

    // 2. 20 Hz PSRAM 录制、非阻塞存盘与回放/路点状态机
    if (g_is_recording && g_rec_buf && (now - g_last_rec_ms >= 50)) {
        g_last_rec_ms = now;
        if (g_rec_count < REC_BUF_CAP) {
            TrajPoint& pt = g_rec_buf[g_rec_count++];
            pt.t_ms = now - g_rec_start_ms;
            for (int i = 0; i < NUM_JOINTS; ++i) pt.q[i] = g_rx_telem.q_model[i];
            for (int i = 0; i < NUM_ARM_JOINTS; ++i) pt.tau_ext[i] = g_rx_telem.tau_ext[i];
        } else {
            g_is_recording = false;
            smooth_recorded_traj(g_rec_buf, g_rec_count);
            g_ram_has_rec  = true;
            g_ram_unsaved  = true;
            g_req_mode     = BaseMode::HOLD_POS;
            show_toast("5 MIN FULL -> SAVE RAM", 2200, true);
            ui_dirty = true;
        }
    }
    step_async_save();
    step_safe_replay(now);

    // 3. 零抖动无线发包（WPT 路点模式下仅发离散夹爪动作标志，不发连续开度以免覆盖 GRASP/SOFT_REL！）
    bool is_traj_play  = (g_play_state == PlayState::APPROACH || g_play_state == PlayState::RUNNING);
    bool is_wpt_play   = (g_play_state == PlayState::WPT_MOVE || g_play_state == PlayState::WPT_GRIP);
    bool send_arm_tgt  = (g_page == PAGE_JOG  && g_editing && g_cursor < 6) ||
                         (g_page == PAGE_CART && g_editing && g_cursor < 6) ||
                         is_traj_play || is_wpt_play;
    bool send_grip_tgt = (g_page == PAGE_JOG  && g_editing && g_cursor == 6) ||
                         is_traj_play;
    bool urgent        = (g_pending_flags != 0 || g_pending_preset != 0);
    bool jog_burst     = jog_moved && (now - g_last_cmd_tx_ms >= 12);
    uint32_t tx_period = (send_arm_tgt || send_grip_tgt) ? 20 : 33;

    if (urgent || jog_burst || (now - g_last_cmd_tx_ms >= tx_period)) {
        g_last_cmd_tx_ms = now;
        send_cmd_now(send_arm_tgt, send_grip_tgt);
    }

    // 4. 定期或事件驱动发布 Core 1 -> Core 0 原子 UI 快照 (~30 Hz)
    if (ui_dirty || (now - g_last_ui_pub_ms >= 33)) {
        g_last_ui_pub_ms = now;
        publish_ui_snapshot(now);
    }

    delay(1);
}
