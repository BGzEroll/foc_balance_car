#pragma once
// 5 ms 纵向 LQI 见 experiments/ground-20261227/gains.py，偏航沿用 lqi-tune-20261206。
namespace balance {
struct gains {
    float common[5] = {-17.1618932f, -11.2947138f, -19.6010846f, -1.56821531f, 6.20254694f};
    float differential[3] = {11.5096077f, 2.08049614f, -1.26071747f};
    float pitch_trim_rad = -0.001564208089f;
    float speed_reference_tau_s = 0.075f;
    float speed_reference_lead_s = 0.2f;
    float reference_accel_limit_m_s2 = 0.4f;
};
}
