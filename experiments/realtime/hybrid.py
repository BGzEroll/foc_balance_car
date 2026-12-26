"""在实验提交的临时导出目录中生成方案 C 的 sensor.cpp，仅用于对照。"""

import subprocess
import sys
from pathlib import Path

target = "esp32/balance_car/user_lib/hw/sensor.cpp"
s = subprocess.check_output(["git", "show", "575c823:" + target]).decode()
s = s.replace(
    "    uint32_t retained_pointer",
    "    unsigned completed;\n    uint32_t retained_pointer",
)
a = s.index("            BaseType_t task_woken")
b = s.index("        void enable_async", a)
s = (
    s[:a]
    + """            __atomic_fetch_or(&completed,ctx->notify_bit,__ATOMIC_RELEASE);
            return false;
        }

"""
    + s[b:]
)
s = s.replace(
    "    bool init()\n    {\n        TaskHandle_t current_task",
    "    bool init()\n    {\n        TaskHandle_t current_task",
)
a = s.index("        i2c::init(owner_task);")
b = s.index("        initialized = true;", a)
s = (
    s[:a]
    + """        // 仅初始配置与 IDF 中断注册固定在 Core 0。
        static unsigned ready;
        auto configure=[](void *) {
            auto setup=[]() -> bool {
"""
    + s[a:b]
    + """                return true;
            };
            __atomic_store_n(&ready,setup()?1U:2U,__ATOMIC_RELEASE);
            vTaskDelete(nullptr);
        };
        xTaskCreatePinnedToCore(configure,"hybrid",6144,nullptr,5,nullptr,0);
        while(!__atomic_load_n(&ready,__ATOMIC_ACQUIRE))vTaskDelay(1);
        if(ready!=1)return false;
"""
    + s[b:]
)
s = s.replace(
    "    void poll(uint32_t notifications, bool allow_recovery)\n    {",
    """    void poll(bool allow_recovery)
    {
        auto notifications=__atomic_exchange_n(&i2c::completed,0U,__ATOMIC_ACQUIRE);""",
)
Path(sys.argv[1]).write_text(s)
