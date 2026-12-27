#include "attitude.h"
#include "board.h"
#include <math.h>

namespace attitude
{
    namespace
    {
        constexpr float gravity_correction_rad_s = 5.0f * 0.01745329251994329577f;
        constexpr float wheel_factor = board::wheel_radius_m / board::track_m;

        namespace attitude_covariance
        {
            // 利用 F = I + E 的稀疏结构，只展开 E 中非零的 3×3 子块。
            inline void transform(float (&p)[6][6], const float (&e)[3][3], uint32_t offset)
            {
                float temp[6][6], next[6][6];
                for(uint32_t i = 0; i < 6; ++i)
                {
                    for(uint32_t j = 0; j < 6; ++j)
                    {
                        temp[i][j] = p[i][j];
                        if(i < 3)
                        {
                            for(uint32_t k = 0; k < 3; ++k)
                            {
                                temp[i][j] += e[i][k] * p[k + offset][j];
                            }
                        }
                    }
                }
                for(uint32_t i = 0; i < 6; ++i)
                {
                    for(uint32_t j = 0; j < 6; ++j)
                    {
                        next[i][j] = temp[i][j];
                        if(j < 3)
                        {
                            for(uint32_t k = 0; k < 3; ++k)
                            {
                                next[i][j] += temp[i][k + offset] * e[j][k];
                            }
                        }
                    }
                }
                for(uint32_t i = 0; i < 6; ++i)
                {
                    for(uint32_t j = 0; j < 6; ++j)
                    {
                        p[i][j] = next[i][j];
                    }
                }
            }
            // 展开 Joseph 形式，对投影和限幅后的增益仍成立。
            // S = H P H' + R，PH = P H'。此时不能简化为 (I-KH)P。
            inline void joseph(float (&p)[6][6], const float (&gain)[6][3], const float (&ph)[6][3],
                               const float (&s)[3][3])
            {
                float ks[6][3] = {};
                for(uint32_t i = 0; i < 6; ++i)
                {
                    for(uint32_t j = 0; j < 3; ++j)
                    {
                        for(uint32_t k = 0; k < 3; ++k)
                        {
                            ks[i][j] += gain[i][k] * s[k][j];
                        }
                    }
                }
                for(uint32_t i = 0; i < 6; ++i)
                {
                    for(uint32_t j = i; j < 6; ++j)
                    {
                        float value = .5f * (p[i][j] + p[j][i]);
                        for(uint32_t k = 0; k < 3; ++k)
                        {
                            value += ks[i][k] * gain[j][k] - gain[i][k] * ph[j][k] - ph[i][k] * gain[j][k];
                        }
                        p[i][j] = p[j][i] = value;
                    }
                }
            }
        } // namespace attitude_covariance
        // 误差状态为世界坐标姿态误差 XYZ 和机体系陀螺仪零偏 XYZ
        struct attitude_filter
        {
            float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
            float bias[3] = {};
            float covariance[6][6] = {};

            float gravity_norm = 1.0f;
            bool initialized = false;

            /**
             * @brief 计算 Hamilton 四元数乘积
             *
             * @param[in] a 左侧四元数
             * @param[in] b 右侧四元数
             * @param[out] out 四元数乘积，允许与输入共用缓冲区
             */
            static void multiply(const float a[4], const float b[4], float out[4])
            {
                const float result[4] = {a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
                                         a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
                                         a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
                                         a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};

                for(uint8_t i = 0; i < 4; ++i)
                {
                    out[i] = result[i];
                }
            }

            /**
             * @brief 将旋转向量转换为单位四元数
             *
             * @param[in] vector 旋转向量，单位 rad
             * @param[out] out 对应的四元数
             */
            static void rotation(const float vector[3], float out[4])
            {
                const float norm =
                    sqrtf(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]);

                const float scale = norm > 1.0e-7f ? sinf(0.5f * norm) / norm : 0.5f;

                out[0] = cosf(0.5f * norm);

                for(uint8_t i = 0; i < 3; ++i)
                {
                    out[i + 1] = scale * vector[i];
                }
            }

            /**
             * @brief 计算 3×3 矩阵逆矩阵
             *
             * @param[in] a 待求逆矩阵
             * @param[out] out 逆矩阵
             *
             * @return true 求逆成功
             * @return false 矩阵行列式非正
             */
            static bool invert(const float a[3][3], float out[3][3])
            {
                const float det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) -
                                  a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
                                  a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);

                if(!(det > 0.0f))
                {
                    return false;
                }

                out[0][0] = (a[1][1] * a[2][2] - a[1][2] * a[2][1]) / det;
                out[0][1] = (a[0][2] * a[2][1] - a[0][1] * a[2][2]) / det;
                out[0][2] = (a[0][1] * a[1][2] - a[0][2] * a[1][1]) / det;

                out[1][0] = (a[1][2] * a[2][0] - a[1][0] * a[2][2]) / det;
                out[1][1] = (a[0][0] * a[2][2] - a[0][2] * a[2][0]) / det;
                out[1][2] = (a[0][2] * a[1][0] - a[0][0] * a[1][2]) / det;

                out[2][0] = (a[1][0] * a[2][1] - a[1][1] * a[2][0]) / det;
                out[2][1] = (a[0][1] * a[2][0] - a[0][0] * a[2][1]) / det;
                out[2][2] = (a[0][0] * a[1][1] - a[0][1] * a[1][0]) / det;

                return true;
            }

            /**
             * @brief 将当前姿态四元数归一化
             */
            void normalize()
            {
                float norm = 0.0f;

                for(float value : q)
                {
                    norm += value * value;
                }

                const float scale = 1.0f / sqrtf(norm);

                for(float& value : q)
                {
                    value *= scale;
                }
            }

            /**
             * @brief 将当前姿态四元数转换为 XYZ 欧拉角
             *
             * @param[out] out 绕 X、Y、Z 轴的欧拉角，单位 rad
             */
            void euler(float out[3]) const
            {
                out[0] =
                    atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]));

                const float sine = fmaxf(-1.0f, fminf(1.0f, 2.0f * (q[0] * q[2] - q[3] * q[1])));

                out[1] = asinf(sine);

                out[2] =
                    atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]), 1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3]));
            }

            /**
             * @brief 获取机体系下的单位重力方向
             *
             * @param[out] out 机体系重力方向向量
             */
            void gravity(float out[3]) const
            {
                out[0] = 2.0f * (q[1] * q[3] - q[0] * q[2]);
                out[1] = 2.0f * (q[2] * q[3] + q[0] * q[1]);
                out[2] = 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]);
            }

            /**
             * @brief 计算从机体系到世界系的旋转矩阵
             *
             * @param[out] r 3×3 旋转矩阵
             */
            void matrix(float r[3][3]) const
            {
                const float w = q[0];
                const float x = q[1];
                const float y = q[2];
                const float z = q[3];

                r[0][0] = 1.0f - 2.0f * (y * y + z * z);
                r[0][1] = 2.0f * (x * y - w * z);
                r[0][2] = 2.0f * (x * z + w * y);

                r[1][0] = 2.0f * (x * y + w * z);
                r[1][1] = 1.0f - 2.0f * (x * x + z * z);
                r[1][2] = 2.0f * (y * z - w * x);

                r[2][0] = 2.0f * (x * z - w * y);
                r[2][1] = 2.0f * (y * z + w * x);
                r[2][2] = 1.0f - 2.0f * (x * x + y * y);
            }

            /**
             * @brief 根据重力方向初始化姿态与协方差
             *
             * @param[in] acc 三轴加速度，单位 g
             *
             * @return true 初始化成功
             * @return false 重力数据无效
             */
            bool initialize(const float acc[3])
            {
                gravity_norm = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);

                if(!(gravity_norm > 0.1f) || !isfinite(gravity_norm))
                {
                    return false;
                }

                const float roll = atan2f(acc[1], acc[2]);
                const float pitch = atan2f(-acc[0], hypotf(acc[1], acc[2]));

                const float cx = cosf(roll * 0.5f);
                const float sx = sinf(roll * 0.5f);
                const float cy = cosf(pitch * 0.5f);
                const float sy = sinf(pitch * 0.5f);

                q[0] = cy * cx;
                q[1] = cy * sx;
                q[2] = sy * cx;
                q[3] = -sy * sx;

                for(uint8_t i = 0; i < 6; ++i)
                {
                    covariance[i][i] = i < 3 ? 0.0009f : 7.615435e-7f;
                }

                initialized = true;
                return true;
            }

            /**
             * @brief 根据重力方向观测执行 ESKF 卡尔曼修正
             *
             * @param[in] h 三维观测雅可比矩阵
             * @param[in] residual 三维观测残差
             * @param[in] variance 观测噪声方差
             * @param[in] dt 本次采样间隔，单位 s
             *
             * @return true 修正成功
             * @return false 创新协方差无效
             */
            bool correct(const float h[3][6], const float residual[3], float variance, float dt)
            {
                float ph[6][3] = {};
                float s[3][3] = {};
                float inverse[3][3];
                float gain[6][3] = {};

                for(uint8_t i = 0; i < 6; ++i)
                {
                    for(uint8_t j = 0; j < 3; ++j)
                    {
                        for(uint8_t k = 0; k < 2; ++k)
                        {
                            ph[i][j] += covariance[i][k] * h[j][k];
                        }
                    }
                }

                for(uint8_t i = 0; i < 3; ++i)
                {
                    for(uint8_t j = 0; j < 3; ++j)
                    {
                        for(uint8_t k = 0; k < 2; ++k)
                        {
                            s[i][j] += h[i][k] * ph[k][j];
                        }

                        if(i == j)
                        {
                            s[i][j] += variance;
                        }
                    }
                }

                if(!invert(s, inverse))
                {
                    return false;
                }

                float nis = 0.0f;

                for(uint8_t i = 0; i < 3; ++i)
                {
                    for(uint8_t j = 0; j < 3; ++j)
                    {
                        nis += residual[i] * inverse[i][j] * residual[j];
                    }
                }

                if(nis > 9.21f)
                {
                    // 大残差降低权重而非永久拒绝，使倾角漂移仍能缓慢纠正。
                    const float extra = variance * (nis / 9.21f - 1.0f);
                    variance += extra;
                    for(uint8_t i = 0; i < 3; ++i)
                    {
                        s[i][i] += extra;
                    }

                    if(!invert(s, inverse))
                    {
                        return false;
                    }
                }

                for(uint8_t i = 0; i < 6; ++i)
                {
                    for(uint8_t j = 0; j < 3; ++j)
                    {
                        for(uint8_t k = 0; k < 3; ++k)
                        {
                            gain[i][j] += ph[i][k] * inverse[k][j];
                        }
                    }
                }

                // 重力仅约束倾斜方向，不直接修正世界坐标系 Yaw
                float g[3];
                gravity(g);

                for(uint8_t j = 0; j < 3; ++j)
                {
                    gain[2][j] = 0.0f;
                    float along = 0.0f;

                    for(uint8_t i = 0; i < 3; ++i)
                    {
                        along += g[i] * gain[i + 3][j];
                    }

                    for(uint8_t i = 0; i < 3; ++i)
                    {
                        gain[i + 3][j] -= g[i] * along;
                    }
                }

                // 将倾角恢复限制为每秒 5 度，同时缩放增益以保持协方差一致。
                float correction[3] = {};
                for(uint8_t i = 0; i < 3; ++i)
                {
                    for(uint8_t j = 0; j < 3; ++j)
                    {
                        correction[i] += gain[i][j] * residual[j];
                    }
                }
                const float norm = sqrtf(correction[0] * correction[0] + correction[1] * correction[1] +
                                         correction[2] * correction[2]);
                const float scale = norm > 0.0f ? fminf(1.0f, gravity_correction_rad_s * dt / norm) : 1.0f;
                for(uint8_t i = 0; i < 6; ++i)
                {
                    for(uint8_t j = 0; j < 3; ++j)
                    {
                        gain[i][j] *= scale;
                    }
                }

                float dx[6] = {};

                for(uint8_t i = 0; i < 6; ++i)
                {
                    for(uint8_t j = 0; j < 3; ++j)
                    {
                        dx[i] += gain[i][j] * residual[j];
                    }
                }

                attitude_covariance::joseph(covariance, gain, ph, s);

                float dq[4];
                rotation(dx, dq);
                multiply(dq, q, q);
                normalize();

                for(uint8_t i = 0; i < 3; ++i)
                {
                    bias[i] += dx[i + 3];
                }

                // 修正后的误差坐标重置
                const float reset[3][3] = {{0.0f, -0.5f * dx[2], 0.5f * dx[1]},
                                           {0.5f * dx[2], 0.0f, -0.5f * dx[0]},
                                           {-0.5f * dx[1], 0.5f * dx[0], 0.0f}};
                attitude_covariance::transform(covariance, reset, 0);
                return true;
            }

            /**
             * @brief 预测姿态并利用重力观测修正误差状态
             *
             * @param[in] acc 三轴加速度，单位 g
             * @param[in] gyro 三轴角速度，单位 rad/s
             * @param[in] dt 采样时间间隔，单位 s
             *
             * @return true 更新成功
             * @return false 重力数据初始化失败
             */
            bool update(const float acc[3], const float gyro[3], float dt)
            {
                if(!initialized)
                {
                    return initialize(acc);
                }

                float increment[3];

                for(uint8_t i = 0; i < 3; ++i)
                {
                    increment[i] = (gyro[i] - bias[i]) * dt;
                }

                float dq[4];
                rotation(increment, dq);
                multiply(q, dq, q);
                normalize();

                float r[3][3], propagation[3][3];
                matrix(r);
                for(uint32_t i = 0; i < 3; ++i)
                {
                    for(uint32_t j = 0; j < 3; ++j)
                    {
                        propagation[i][j] = -r[i][j] * dt;
                    }
                }
                attitude_covariance::transform(covariance, propagation, 3);

                for(uint8_t i = 0; i < 3; ++i)
                {
                    // 连续时间姿态模型噪声，包含振动和未建模运动；方差随 dt 累积。
                    covariance[i][i] += 0.003f * 0.003f * dt;
                    covariance[i + 3][i + 3] += 5.0e-6f * 5.0e-6f * dt;
                }

                const float norm = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);

                if(norm > 0.0f && fabsf(norm / gravity_norm - 1.0f) < 0.08f)
                {
                    float g[3];
                    float h[3][6] = {};
                    float residual[3];
                    gravity(g);

                    for(uint8_t i = 0; i < 3; ++i)
                    {
                        residual[i] = acc[i] / norm - g[i];
                        h[i][0] = r[1][i];
                        h[i][1] = -r[0][i];
                    }

                    correct(h, residual, 0.05f * 0.05f, dt);
                }

                return true;
            }
        };

        struct yaw_observer
        {
            float bias = 0.0f;

            float left = 0.0f;
            float right = 0.0f;
            float base_left = 0.0f;
            float base_right = 0.0f;
            float base_yaw = 0.0f;
            float encoder_yaw = 0.0f;

            float seconds = 0.0f;
            float gyro_integral = 0.0f;
            float travel = 0.0f;
            float window_angle = 0.0f;
            float minimum = 0.0f;
            float maximum = 0.0f;

            bool initialized = false;
            bool candidate = true;

            /**
             * @brief 开始新的编码器 Yaw 零偏辨识窗口
             */
            void begin_window()
            {
                seconds = 0.0f;
                gyro_integral = 0.0f;
                travel = 0.0f;
                window_angle = encoder_yaw;
                minimum = encoder_yaw;
                maximum = encoder_yaw;
                candidate = true;
            }

            /**
             * @brief 根据轮运动约束及陀螺仪角速度学习 Yaw 零偏
             *
             * @param[in] yaw 当前车体相对 Yaw 角，单位 rad
             * @param[in] rate 当前车体 Yaw 角速度，单位 rad/s
             * @param[in] wheel_left 左轮正方向累计角度，单位 rad
             * @param[in] wheel_right 右轮正方向累计角度，单位 rad
             * @param[in] dt 采样时间间隔，单位 s
             */
            void update(float yaw, float rate, float wheel_left, float wheel_right, float dt)
            {
                if(!initialized)
                {
                    initialized = true;
                    base_yaw = yaw;
                    encoder_yaw = yaw;
                    base_left = wheel_left;
                    base_right = wheel_right;
                    left = wheel_left;
                    right = wheel_right;
                    begin_window();
                    return;
                }

                const float dl = wheel_left - left;
                const float dr = wheel_right - right;
                left = wheel_left;
                right = wheel_right;

                encoder_yaw =
                    base_yaw + wheel_factor * ((wheel_right - base_right) - (wheel_left - base_left));

                seconds += dt;
                gyro_integral += rate * dt;
                travel += board::wheel_radius_m * (fabsf(dl) + fabsf(dr)) * 0.5f;
                minimum = fminf(minimum, encoder_yaw);
                maximum = fmaxf(maximum, encoder_yaw);
                candidate = candidate && fabsf(rate - bias) < 0.02f;

                if(seconds >= 1.0f)
                {
                    const float mean = gyro_integral / seconds;

                    if(candidate && fabsf(encoder_yaw - window_angle) < 0.00004712389f &&
                       maximum - minimum < 0.000872664626f && travel < 0.005f &&
                       fabsf(mean - bias) < 0.001745329252f)
                    {
                        bias += (1.0f - expf(-seconds / 15.0f)) * (mean - bias);
                    }

                    begin_window();
                }
            }
        };

        attitude_filter estimator;
        yaw_observer heading;
        uint64_t previous_attitude_us = 0;
    } // namespace

    /**
     * @brief 重新初始化姿态，保留已估计的陀螺仪零偏
     *
     * @note 仅允许姿态控制任务调用
     */
    void reset()
    {
        const float bias[3] = {estimator.bias[0], estimator.bias[1], estimator.bias[2]};

        estimator = attitude_filter{};

        for(uint8_t i = 0; i < 3; ++i)
        {
            estimator.bias[i] = bias[i];
        }

        heading.initialized = false;
        previous_attitude_us = 0;
    }

    /**
     * @brief 根据 IMU 与编码器观测更新姿态及陀螺仪零偏
     *
     * @param[in, out] imu IMU 快照，输出姿态角和修正角速度
     * @param[in] wheel_angle_rad 左右轮正方向累计角度，单位 rad
     * @param[in] grounded 轮地运动信息是否有效
     *
     * @return true 姿态更新成功
     * @return false IMU 数据无效、重复或姿态初始化失败
     *
     * @note 仅允许姿态控制任务调用
     */
    bool update(sensor::imu_data& imu, const float wheel_angle_rad[2], bool grounded)
    {
        if(imu.timestamp_us == 0 || imu.timestamp_us <= previous_attitude_us)
        {
            return false;
        }

        for(uint8_t i = 0; i < 3; ++i)
        {
            if(!isfinite(imu.acc[i]) || !isfinite(imu.gyro[i]))
            {
                return false;
            }
        }

        if(grounded && (!isfinite(wheel_angle_rad[0]) || !isfinite(wheel_angle_rad[1])))
        {
            return false;
        }

        const float dt = previous_attitude_us
                             ? static_cast<float>(imu.timestamp_us - previous_attitude_us) * 1.0e-6f
                             : sensor::imu_period_us * 1.0e-6f;

        if(!(dt > 0.0f) || !isfinite(dt))
        {
            return false;
        }

        previous_attitude_us = imu.timestamp_us;

        const bool first_sample = !estimator.initialized;

        if(first_sample && !estimator.initialize(imu.acc))
        {
            return false;
        }

        float angle[3];
        float gravity[3];
        float corrected_gyro[3];

        estimator.euler(angle);
        estimator.gravity(gravity);

        for(uint8_t i = 0; i < 3; ++i)
        {
            corrected_gyro[i] = imu.gyro[i] - estimator.bias[i];
        }

        if(grounded)
        {
            const float sx = sinf(angle[0]);
            const float cx = cosf(angle[0]);
            const float sy = sinf(angle[1]);
            const float cy = cosf(angle[1]);

            const float roll = atan2f(sy, cy * cx);
            const float pitch = atan2f(-cy * sx, hypotf(cx, sy * sx));
            const float yaw = angle[2] + atan2f(-sy * sx, cx);

            const float rate =
                (-sinf(roll) * corrected_gyro[0] + cosf(roll) * corrected_gyro[2]) / fmaxf(0.2f, cosf(pitch));

            heading.update(yaw, rate, wheel_angle_rad[0], wheel_angle_rad[1], dt);
        }
        else
        {
            heading.initialized = false;
        }

        const float correction = grounded ? heading.bias : 0.0f;
        float gyro_input[3];

        for(uint8_t i = 0; i < 3; ++i)
        {
            gyro_input[i] = imu.gyro[i] - correction * gravity[i];
        }

        if(!first_sample)
        {
            estimator.update(imu.acc, gyro_input, dt);
        }

        estimator.euler(imu.angle);
        estimator.gravity(gravity);

        for(uint8_t i = 0; i < 3; ++i)
        {
            imu.gyro[i] -= estimator.bias[i] + correction * gravity[i];
        }

        return true;
    }
} // namespace attitude
