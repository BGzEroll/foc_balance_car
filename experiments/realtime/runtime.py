"""将计时探针插入独立导出树，保留正式构建的调度与内存配置。"""

import subprocess
import sys
import tarfile
from io import BytesIO
from pathlib import Path

dst = Path(sys.argv[1]).resolve()
dst.mkdir()
with tarfile.open(
    fileobj=BytesIO(
        subprocess.check_output(["git", "archive", "fc7a924", "esp32/balance_car"])
    )
) as archive:
    archive.extractall(dst, filter="data")
src = dst / "esp32/balance_car/user_lib"
p = src / "app.cpp"
s = '#include "esp_heap_caps.h"\n#include <cstdio>\n' + p.read_text()
p.write_text(
    s.replace(
        "    if(gamepad::init() && motor::init())",
        """    constexpr auto caps=MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT;
    auto before=heap_caps_get_free_size(caps);
    if(!gamepad::init())return;
    printf("BLE_HEAP %u %u\\n",before,heap_caps_get_free_size(caps));
    if(motor::init())""",
    )
)
p = src / "console.cpp"
p.write_text(
    p.read_text()
    .replace(
        "                esp_intr_dump(stdout);",
        """                TaskStatus_t tasks[24];
                uint32_t total;
                auto count=uxTaskGetSystemState(tasks,24,&total);
                printf("TASKS %lu %u\\n",(unsigned long)total,unsigned(count));
                for(unsigned i=0;i<count;++i) {
                    auto &t=tasks[i];
                    printf("TASK %s %d %u %u %u\\n",t.pcTaskName,int(t.xCoreID),
                        unsigned(t.uxCurrentPriority),unsigned(t.ulRunTimeCounter),unsigned(t.usStackHighWaterMark));
                }
                esp_intr_dump(stdout);""",
    )
    .replace('"balance_console", 4096', '"balance_console", 6144')
)
config = Path("experiments/lqi-tune-20261206/build-sdkconfig").read_text()
for key in [
    "FREERTOS_USE_TRACE_FACILITY",
    "FREERTOS_GENERATE_RUN_TIME_STATS",
    "FREERTOS_VTASKLIST_INCLUDE_COREID",
]:
    config = (
        config.replace(f"# CONFIG_{key} is not set\n", "") + "\nCONFIG_" + key + "=y\n"
    )
(dst / "sdkconfig").write_text(config)
