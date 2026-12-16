"""Own the read-only Windows relay and the project's STM32 input bridge."""
import os, re, signal, subprocess, sys, tempfile, time
from pathlib import Path
from ament_index_python.packages import get_package_prefix

ROOT = Path(__file__).resolve().parents[2]
DETECT = r"""
$ErrorActionPreference='Stop'
$devices = @(Get-PnpDevice -PresentOnly -Class Ports -ErrorAction SilentlyContinue |
  Where-Object { $_.Status -eq 'OK' -and $_.InstanceId -match '^USB\\VID_1209&PID_0001(?:&|\\)' })
foreach ($d in $devices) {
  $key = "HKLM:\SYSTEM\CurrentControlSet\Enum\$($d.InstanceId)\Device Parameters"
  Get-ItemPropertyValue -LiteralPath $key -Name PortName
}
"""
def port():
    output = subprocess.run(['powershell.exe','-NoProfile','-NonInteractive','-Command',DETECT],
        capture_output=True, timeout=15)
    ports = re.findall(r'(?im)^COM[1-9][0-9]{0,2}\s*$',output.stdout.decode(errors='ignore'))
    if output.returncode or len(ports)!=1:
        print('STM32 detection:',output.returncode,'matches:',len(ports),file=sys.stderr)
        return None
    return ports[0].strip().upper()

def main():
    running=True
    def stop(*_):
        nonlocal running
        running=False
    signal.signal(signal.SIGTERM,stop)
    signal.signal(signal.SIGINT,stop)
    children=[]
    parent=os.getppid()
    def alive():
        return running and os.getppid()==parent and all(p.poll() is None for p in children)
    def start(cmd):
        children.append(subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=sys.stderr))
    with tempfile.TemporaryDirectory(prefix='arm-stick-') as directory:
        try:
            if len(sys.argv)==3 and sys.argv[1]=='--test-pty':
                path=Path(sys.argv[2])
                if not re.fullmatch(r'/dev/pts/\d+',str(path)): raise ValueError('Expected a test PTY')
            else:
                com=port()
                if not com: return 3
                if not alive(): return 0
                print('STM32 input on',com,file=sys.stderr,flush=True)
                path=Path(directory)/'joystick.tty'
                start([sys.executable,str(ROOT/'scripts/wsl_serial_relay.py'),com,str(path)])
                end=time.monotonic()+30
                while alive() and not path.exists() and time.monotonic()<end:
                    time.sleep(.05)
                if not alive() or not path.exists(): return 4
            exe=Path(get_package_prefix('robot_arm_control'))/'lib/robot_arm_control/stm32_joystick_bridge'
            start([str(exe),'--ros-args','-p','port:='+str(path),'-p',
                   'invalidate_legacy_neutral:=true','-r','joy:=/stm32_joy'])
            while alive(): time.sleep(.10)
            return 5 if running else 0
        finally:
            for child in reversed(children):
                if child.poll() is None:
                    child.terminate()
                    try: child.wait(timeout=3)
                    except subprocess.TimeoutExpired: child.kill(); child.wait()
if __name__=='__main__':
    sys.exit(main())
