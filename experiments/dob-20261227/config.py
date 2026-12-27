"""将临时 sdkconfig 的 UART0 改为台架采集速率，引脚不变。"""

import re
import sys
from pathlib import Path

cfg = Path(sys.argv[1])
s = cfg.read_text()
for prefix in ["ESP_", ""]:
    for k, v in [("DEFAULT", None), ("CUSTOM", "y"), ("BAUDRATE", 1500000)]:
        key = f"CONFIG_{prefix}CONSOLE_UART_{k}"
        s = re.sub(
            r"(?m)^(?:# default:\n)?(?:# )?" + key + r"(?:=.*| is not set)$",
            f"{key}={v}" if v else f"# {key} is not set",
            s,
        )
s += "\nCONFIG_ESP_CONSOLE_UART_TX_GPIO=43\nCONFIG_ESP_CONSOLE_UART_RX_GPIO=44\n"
cfg.write_text(s)
