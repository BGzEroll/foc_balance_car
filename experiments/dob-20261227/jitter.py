"""在独立导出目录标记 Core 1 临界区，按 ISR 进入位置记录延迟与最慢调用。"""

import subprocess
import sys
import tarfile
from io import BytesIO
from pathlib import Path

dst = Path(sys.argv[1]).resolve()
dst.mkdir()
with tarfile.open(
    fileobj=BytesIO(subprocess.check_output(["git", "archive", "af1de67", "esp32/balance_car"]))
) as f:
    f.extractall(dst, filter="data")
u = dst / "esp32/balance_car/user_lib"
p = u / "timing.h"
s = p.read_text().replace(
    "    enum Metric",
    """    inline volatile unsigned mark;
    inline unsigned gaps[8],max_delay[8],outside[8];
    struct Scope {
        unsigned site,start;
        explicit Scope(unsigned id):site(id),start(esp_cpu_get_cycle_count()){mark=site;}
        ~Scope(){
            mark=0;
            unsigned ticks=esp_cpu_get_cycle_count()-start;
            if(ticks>outside[site])outside[site]=ticks;
        }
    };
    enum Metric""",
)
p.write_text(s)
p = u / "hw/sensor.cpp"
s = p.read_text().replace(
    "                xTaskNotifyGive(task);",
    "                timing::Scope section(1); xTaskNotifyGive(task);",
)
for n in [2, 3, 4]:
    s = s.replace(
        "            portENTER_CRITICAL(&package_lock);",
        f"            timing::Scope section({n});portENTER_CRITICAL(&package_lock);",
        1,
    )
p.write_text(s)
p = u / "hw/motor.cpp"
s = p.read_text()
for n in [5, 6]:
    s = s.replace(
        "            portENTER_CRITICAL(&info_lock);",
        f"            timing::Scope section({n});portENTER_CRITICAL(&info_lock);",
        1,
    )
s = s.replace(
    "        const auto level = portSET_INTERRUPT_MASK_FROM_ISR();",
    "        timing::Scope section(7);const auto level = portSET_INTERRUPT_MASK_FROM_ISR();",
    1,
)
s = s.replace(
    "            timing::adc_core = xPortGetCoreID();",
    """            unsigned id=timing::mark;
            const unsigned lag=out.a_start-d.planned;
            if(lag>640)++timing::gaps[id];
            if(lag>timing::max_delay[id])timing::max_delay[id]=lag;
            timing::adc_core = xPortGetCoreID();""",
)
p.write_text(s)
p = u / "dynamic_test.h"
s = p.read_text().replace(
    "        using namespace timing;",
    """        using namespace timing;
        for(unsigned i=0;i<8;++i){
            printf("EVAL %u %u %u %u\\n",i,gaps[i],max_delay[i],outside[i]);
            gaps[i]=max_delay[i]=outside[i]=0;
        }""",
    1,
)
p.write_text(s)
