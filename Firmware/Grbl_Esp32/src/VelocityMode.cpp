#include "VelocityMode.h"
#include <math.h>
#include <string.h>
#include "Grbl.h"
#include "esp_timer.h"

// NOTE: These are set by gcode execution (M900/M901/M902)
static volatile bool s_enabled = false;
static volatile bool s_paused = false;
static volatile float s_vx = 0.0f; // mm/s
static volatile float s_vy = 0.0f; // mm/s

void velmode_set(float vx_mm_s, float vy_mm_s)
{
    grbl_msg_sendf(CLIENT_SERIAL, MsgLevel::Info,
                   "[VM] velmode_set vx=%.3f vy=%.3f state=%d",
                   (double)vx_mm_s, (double)vy_mm_s, (int)sys.state);
    s_vx = vx_mm_s;
    s_vy = vy_mm_s;
    s_enabled = true;
}

void velmode_stop()
{
    s_enabled = false;
    s_paused = false;
    s_vx = 0.0f;
    s_vy = 0.0f;
}

void velmode_pause(bool paused)
{
    s_paused = paused;
}

void velmode_init()
{
    static bool started = false;
    if (started)
        return;
    started = true;

    grbl_msg_sendf(CLIENT_SERIAL, MsgLevel::Info, "VelocityMode init");
}

// Helper: request motion start if we're idle
static inline void velmode_request_cycle_start()
{
    // If your fork uses a different bit name, adjust accordingly.
    sys_rt_exec_state.bit.cycleStart = true;
}

// This is the “engine”: enqueue tiny moves at the requested velocity.
// This is the “engine”: enqueue tiny moves at the requested velocity.
void velmode_service()
{
    // If you're actually using enable/pause, put these back:
    if (!s_enabled || s_paused)
        return;

    // Don’t attempt motion in alarm/sleep/etc.
    if (sys.state == State::Alarm || sys.state == State::Sleep || sys.state == State::CheckMode)
        return;

    // If your firmware can be in these states while you want velmode running,
    // remove them. Usually you *don't* want velmode fighting these states.
    if (sys.state == State::Homing || sys.state == State::Jog || sys.state == State::SafetyDoor)
        return;

    // ---- TUNABLES ----
    // Fixed segment time step. 0.01 = 10ms; 0.02 = 20ms.
    // 10ms is smoother but uses more CPU; 20ms is usually still smooth.
    constexpr float kSegDt = 0.01f;

    // Limit how many segments we will enqueue per call (prevents long stalls).
    constexpr int kMaxSegPerCall = 12;

    // Cap how much "catch-up time" we allow if the loop stalls.
    // Prevents generating a huge jump after a long delay.
    constexpr float kMaxCatchUp = 0.10f; // seconds
    // ------------------

    static int64_t last_us = 0;
    static float acc = 0.0f;

    int64_t now_us = esp_timer_get_time();
    if (last_us == 0)
    {
        last_us = now_us;
        return;
    }

    float dt = (now_us - last_us) * 1e-6f;
    last_us = now_us;

    // Clamp stall time
    if (dt > kMaxCatchUp)
        dt = kMaxCatchUp;
    if (dt < 0.0f)
        dt = 0.0f;

    acc += dt;

    // Current commanded velocity (mm/s)
    float vx = s_vx;
    float vy = s_vy;

    // deadband
    if (fabsf(vx) < 1e-6f && fabsf(vy) < 1e-6f)
    {
        // Don't let acc grow forever while stopped
        if (acc > kSegDt)
            acc = kSegDt;
        return;
    }

    // Convert to feed (mm/min)
    float v = hypotf(vx, vy); // mm/s
    float feed_mm_min = fmaxf(1.0f, v * 60.0f);

    // Keep enables on (once per service call is fine)
    motors_set_disable(false);

    // Enqueue enough fixed-dt segments to catch up, bounded per call and by planner space.
    int queued = 0;
    while (acc >= kSegDt && queued < kMaxSegPerCall)
    {
        // If planner is full, stop queuing this call.
        if (plan_check_full_buffer())
            break;

        float dx = vx * kSegDt; // mm
        float dy = vy * kSegDt; // mm

        float target[MAX_N_AXIS];
        const int n_axis = number_axis->get();
        memcpy(target, gc_state.position, sizeof(float) * n_axis);

        target[X_AXIS] += dx;
        target[Y_AXIS] += dy;

        plan_line_data_t pl;
        memset(&pl, 0, sizeof(pl));
        pl.feed_rate = feed_mm_min;
        pl.spindle = gc_state.modal.spindle;
        pl.spindle_speed = gc_state.spindle_speed;
        pl.coolant = gc_state.modal.coolant;

        if (mc_line(target, &pl))
        {
            memcpy(gc_state.position, target, sizeof(float) * n_axis);

            // Ensure motion actually runs
            protocol_auto_cycle_start();

            // If machine was idle, nudge it to start
            if (sys.state == State::Idle)
            {
                velmode_request_cycle_start();
            }

            queued++;
            acc -= kSegDt;
        }
        else
        {
            // If mc_line failed, don't spin generating more.
            break;
        }
    }

    // Optional: occasional heartbeat print to confirm it's alive without spamming
    // static int64_t last_print_us = 0;
    // if (now_us - last_print_us > 1000000) {
    //     last_print_us = now_us;
    //     grbl_msg_sendf(CLIENT_SERIAL, MsgLevel::Info,
    //         "[VM] vx=%.3f vy=%.3f v=%.3f feed=%.1f queued=%d acc=%.4f full=%d state=%d",
    //         (double)vx, (double)vy, (double)v, (double)feed_mm_min,
    //         queued, (double)acc, (int)plan_check_full_buffer(), (int)sys.state);
    // }
}
