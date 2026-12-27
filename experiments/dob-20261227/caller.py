"""在独立临时导出目录添加最小调用方，无 FOC_BENCH 宏。"""
from pathlib import Path
import subprocess,sys,tarfile
from io import BytesIO
dst=Path(sys.argv[1]).resolve()
dst.mkdir()
with tarfile.open(fileobj=BytesIO(subprocess.check_output(['git','archive','f7181ba','esp32/balance_car']))) as f:
    f.extractall(dst,filter='data')
p=dst/'esp32/balance_car/user_lib/console.cpp'
s=p.read_text()
anchor='            if(!strcmp(line,"RES"))'
assert anchor in s
p.write_text(s.replace(anchor,Path(__file__).with_name('caller.inc').read_text()+anchor))
