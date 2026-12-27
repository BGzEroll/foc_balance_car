"""导出无遥测、由 Xbox 操作的单策略源码副本。仓库 firmware 继续使用修复后的 LQI。"""

import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np

here = Path(__file__).resolve().parent
root = here.parents[1]
out = Path(sys.argv[1]).resolve()
if out.exists():
    raise SystemExit("请选择新的导出目录")
shutil.copytree(
    root / "firmware",
    out,
    ignore=shutil.ignore_patterns("build", "sdkconfig", "sdkconfig.old"),
)
p = out / "main"
shutil.copyfile(here / "policy.h", p / "policy.h")
w = np.load(here / "policy555.npy")
assert w.shape == (1130,)
(p / "weights.h").write_text(
    "#pragma once\nnamespace policy { constexpr float weights[]={"
    + ",".join(f"{v:.9e}f" for v in w)
    + "}; }\n"
)


def edit(name, a, b):
    f = p / name
    s = f.read_text()
    assert s.count(a) == 1, a
    f.write_text(s.replace(a, b))


edit(
    "motor.h",
    "    bool init();",
    """    struct feedback
    {
        float iq_a[2],bus_v;
    };
    feedback read_feedback();
    bool init();""",
)
edit(
    "motor.cpp",
    "        float requests_a[2]{};",
    """        float requests_a[2]{};
        feedback measured{};""",
)
edit(
    "motor.cpp",
    "sensor::set_motor_current(index, direction * measured_q_a);",
    """sensor::set_motor_current(index, direction * measured_q_a);
                portENTER_CRITICAL(&command_lock);
                measured.iq_a[index]=board::forward_sign[index]*measured_q_a;
                measured.bus_v=adc::voltage(sample.raw_bus);
                portEXIT_CRITICAL(&command_lock);""",
)
edit(
    "motor.cpp",
    "} // namespace motor",
    """    /**
     * @brief 读取上一采样周期的执行器反馈。
     * @return 两轮实测 Iq（A，前进为正）和母线电压（V）。
     */
    feedback read_feedback()
    {
        portENTER_CRITICAL(&command_lock);
        auto value=measured;
        portEXIT_CRITICAL(&command_lock);
        return value;
    }
} // namespace motor""",
)
f = p / "balance.cpp"
s = f.read_text()


def cut(a, b, x=""):
    global s
    i = s.index(a)
    j = s.index(b, i + 1)
    s = s[:i] + x + s[j:]


s = '#include "weights.h"\n#include "policy.h"\n' + s
cut("        struct reference", "        struct output")
cut("        // 状态依次为", "        constexpr float arm_pitch")
cut(
    "        /**\n         * @brief 将输入限制",
    "        /**\n         * @brief 将传感器",
)
cut("        // 先算双轮", "        /**\n         * @brief 检查微秒")
cut(
    "            state controller",
    "            output held_command",
    "            policy::memory history{};\n",
)
cut("            bool manual_control", "            bool recovering")
cut("            bool capture_braking", "        };")
cut(
    "            control.capture_braking = false;",
    "            control.held_command",
    """            control.recovery_start_us=0;
            control.arm_samples=0;
            control.history={};
""",
)
cut("            control.controller = state{};", "        }\n")
cut("        // 接管时清空积分", "        // 倾角退出后", "")
s = s.replace(
    "            begin_balance(control, measured);",
    "            control.active=true;\n            control.recovering=false;",
)
cut(
    "        void lift_from_support",
    "        /**\n         * @brief 在 Core 0 按 IMU",
    """        // 起立阶段只检查原有的退出条件和轮地约束切换，不产生电流指令。
        void check_support(session& control,const observation& m,uint64_t now_us)
        {
            const float tilt=fabsf(m.pitch_rad);
            if(!control.recovery_start_us)
            {
                control.recovery_start_us=now_us;
                control.recovery_start_pitch=tilt;
            }
            auto elapsed=now_us-control.recovery_start_us;
            if(tilt<0.21f && fabsf(m.pitch_rate_rad_s)<3.5f)
            {
                control.recovering=false;
                control.active=true;
            }
            else if(tilt>1.25f||elapsed>1100000||(elapsed>450000&&tilt>control.recovery_start_pitch-0.10f))
            {
                standby(control);
                control.output_enabled=false;
            }
        }

""",
)
cut(
    "                const float dt_s =",
    "            }\n        }\n    } // namespace",
    """                const float upright_cos=cosf(sensors.imu.angle[0])*cosf(sensors.imu.angle[1]);
                if(control.recovering&&!control.stopped)
                    check_support(control,measured,now_us);
                if(!control.recovering && upright_cos<cosf(max_tilt_rad))
                {
                    standby(control);
                    continue;
                }
                if(!control.output_enabled || control.stopped)
                {
                    if(control.command_started&&!control.stopped)send_current(control,output{});
                    continue;
                }
                gamepad::state pad{};
                gamepad::get_state(pad);
                if(!control.active&&!control.recovering&&!arm(control,measured,pad,upright_cos,now_us))continue;
                bool valid_input=pad.connected&&pad.neutral_seen&&fresh(pad.received_us,now_us,gamepad_timeout_us);
                auto current=motor::read_feedback();
                policy::state state{measured.pitch_rad,measured.pitch_rate_rad_s,sensors.imu.angle[1],
                    sensors.imu.gyro[1],measured.yaw_rad,measured.yaw_rate_rad_s,measured.wheel_position_m,
                    measured.speed_m_s,wheel_speed_rad_s[0],wheel_speed_rad_s[1],current.iq_a[0],current.iq_a[1],
                    0,0,current.bus_v};
                float obs[19];
                control.history.observe(state,valid_input?pad.forward*manual_speed_m_s:0.f,
                    valid_input?pad.turn*manual_yaw_rate_rad_s:0.f,19,obs);
                output command{};
                policy::act(policy::weights,19,24,true,false,obs,command.current_a);
                if(send_current(control,command))
                {
                    control.held_command=command;
                    control.last_control_us=now_us;
                    for(uint8_t j=0;j<2;++j)control.history.last[j]=command.current_a[j];
                }
""",
)
s = s.replace("        constexpr float capture_speed_limit_m_s = 0.35f;", "")
f.write_text(s)
subprocess.run(
    ["clang-format", "-i", p / "balance.cpp", p / "motor.cpp", p / "motor.h"],
    check=True,
)
