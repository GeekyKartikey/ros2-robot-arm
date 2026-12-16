"""Local Gazebo panel driver. No serial output or motor controller."""
import json, math, os, signal, subprocess, sys, time
from pathlib import Path
from xml.etree import ElementTree as ET
import rclpy, xacro
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from robot_arm_teleop.sim_joystick import SimJoystick, JOINTS, bounded_target, COMMAND_HORIZON

def parameters():
    model=Path(get_package_share_directory('robot_arm_description'))/'urdf/reference_arm.urdf.xacro'
    xml=ET.fromstring(xacro.process_file(str(model)).toxml())
    args=['--ros-args','-r','joy:=/stm32_joy','-r',
          '/sim_joystick/joint_trajectory:=/arm_trajectory_controller/joint_trajectory',
          '-p','paired:=true','--disable-stdout-logs']
    for joint in JOINTS:
        limit=xml.find(f"./joint[@name='{joint}']/limit")
        a,b,v=(float(limit.get(k)) for k in ['lower','upper','velocity'])
        args+=['-p','limits.'+joint+':='+json.dumps([a+.02,b-.02,a,b,v])]
    return args

class Manual(SimJoystick):
    def __init__(self, test_pty=None):
        super().__init__()
        self.pty=test_pty
        self.serial=None
        self.serial_state=''
        self.pair=0
        self.focus=False
        self.gui_at=-math.inf
        self.mask=0
        self.lock_keys=True
        self.moving=[0]*6
        self.raw=b''
        self.running=True
        self.reconnect=False
        self.status_at=0
        self.at_limit=False
        self.create_subscription(DiagnosticArray,'/stm32_joystick_bridge/status',self.link,1)
        self.create_timer(.012,self.input_tick)
        os.set_blocking(0,False)

    def link(self,msg):
        if self.serial and msg.status and self.pair:
            self.serial_state=msg.status[0].message

    def available(self):
        return self.feedback_ready(time.monotonic()) and self.publisher.get_subscription_count()>0

    def foreground(self):
        return self.focus and time.monotonic()-self.gui_at < .23

    def halt(self):
        self.lock_keys=True
        self.mask=0
        self.moving=[0]*6
        self.at_limit=False
        self.disarm()
        if self.motion is not None: self.motion.cancel_requested=True

    def on_joy(self,msg):
        if (self.pair and self.foreground() and self.serial
                and self.serial_state=='receiving' and not self.reconnect):
            super().on_joy(msg)
        else:
            self.disarm()

    def input_tick(self):
        try: incoming=os.read(0,65536)
        except BlockingIOError: incoming=None
        if incoming==b'':
            self.halt()
            self.running=False
            return
        if incoming:
            self.raw+=incoming
            while b'\n' in self.raw:
                line,self.raw=self.raw.split(b'\n',1)
                self.event(json.loads(line))
        if not self.foreground() or not self.available(): self.halt()
        now=time.monotonic()
        if now-self.status_at>.08:
            self.status_at=now
            self.monitor()
            self.report()

    def monitor(self):
        if self.serial:
            rc=self.serial.poll()
            if rc is not None:
                self.serial=None
                if self.pair:
                    self.halt()
                    self.serial_state='missing' if rc==3 else 'failed'
        if self.pair and self.reconnect and not self.serial:
            self.reconnect=False
            self.serial_state='connecting'
            cmd=[sys.executable,'-u',str(Path(__file__).with_name('serial_input.py'))]
            if self.pty: cmd+=['--test-pty',self.pty]
            self.serial=subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=sys.stderr)

    def select(self,n):
        self.halt()
        if n==0:
            self.pair=0
            self.reconnect=False
            if self.serial: self.serial.terminate()
            self.serial_state=''
            return
        if not 1<=n<=3: return
        result=self.set_parameters_atomically([Parameter('mode',value=n),Parameter('individual_joint',value=0)])
        if not result.successful: return
        if not self.serial or self.serial_state in ('fault_latched','failed','missing',''):
            if self.serial: self.serial.terminate()
            self.serial_state='connecting'
            self.reconnect=True
        self.pair=n

    def event(self,e):
        now=time.monotonic()
        if now-e['t']>.23: self.halt(); return
        if now-self.gui_at>.23: self.halt()
        op=e['op']
        self.focus=bool(e['focus']) and op!='blur'
        self.gui_at=e['t']
        if op=='stop':
            self.select(0)
            return
        if not self.focus:
            self.halt()
            return
        if op=='mode':
            self.select(e['arg'])
            return
        if self.pair or not self.available(): return
        new=e['mask'] & 4095
        if not new: self.lock_keys=False
        if self.lock_keys: return
        old=self.mask
        self.mask=new
        if old and not new: self.end_jog()
        if op=='down' and new!=old: self.publish_command()

    def publish_command(self):
        if not self.foreground() or not self.available(): self.halt()
        if self.pair or self.motion is not None:
            super().publish_command()
            self.moving=[0]*6
            if self.armed:
                for j,axis in zip(self.selection,self.directions):
                    self.moving[JOINTS.index(j)]=(axis>0)-(axis<0)
            return
        self.at_limit=False
        self.moving=[0]*6
        if not self.mask: return
        names=[]; targets=[]
        for j,name in enumerate(JOINTS):
            direction=((self.mask>>j)&1)-((self.mask>>(6+j))&1)
            if not direction: continue
            pos=self.positions[name]
            limit=self.limits[name]
            target=bounded_target(pos,direction*min(.6,limit.velocity)*COMMAND_HORIZON,limit.lower,limit.upper)
            if abs(target-pos)<.0001: self.at_limit=True; continue
            names.append(name); targets.append(target)
            self.moving[j]=direction
        if names:
            point=JointTrajectoryPoint(positions=targets)
            point.time_from_start.nanosec=round(COMMAND_HORIZON*1e9)
            self.publisher.publish(JointTrajectory(joint_names=names,points=[point]))
            self.last_command_at=self.clock_stamp
            self.jog_joints=tuple(names)

    def report(self):
        ok=self.available()
        issue=False
        if not ok: note='Waiting for joint feedback. If paused, press Play.'
        elif not self.foreground(): note='Click Gazebo to enable the controls.'
        elif not self.pair:
            note='Hold a letter key to move its joint. Release the key to stop.'
            if self.at_limit: note='Joint limit reached. Move in the opposite direction.'
        elif self.serial_state=='missing':
            note='Connect one STM32 via USB, then click STM32 joystick to retry.';issue=True
        elif self.serial_state in ('fault_latched','failed'):
            note='Link lost. Center and release, then click STM32 joystick to reconnect.';issue=True
        elif self.serial_state=='connecting': note='Looking for the STM32 on Windows…'
        elif self.armed: note='Joystick active. Release the stick button to stop.'
        elif self.released: note='Hold the stick button while centered, then tilt to move.'
        else: note='Center the stick and release the button before each new press.'
        record={'ready':ok,'mode':self.pair,'moving':self.moving,'note':note,'issue':issue}
        if self.positions: record['degrees']=[round(math.degrees(self.positions[j]),2) for j in JOINTS]
        print(json.dumps(record),flush=True)

def main():
    rclpy.init(args=parameters(),signal_handler_options=SignalHandlerOptions.NO)
    node=Manual(sys.argv[2] if len(sys.argv)==3 and sys.argv[1]=='--test-pty' else None)
    def stop(*_): node.running=False
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    try:
        while node.running and rclpy.ok(): rclpy.spin_once(node,timeout_sec=.05)
    except BrokenPipeError: pass
    finally:
        node.halt()
        if node.serial:
            node.serial.terminate()
            try: node.serial.wait(timeout=5)
            except subprocess.TimeoutExpired: node.serial.kill();node.serial.wait()
        node.destroy_node()
        rclpy.try_shutdown()
if __name__=='__main__': main()
