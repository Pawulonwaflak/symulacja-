import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

# SDK zawiera niezbędne do komunikacji z serwami pliki
from st3215.STservo_sdk.port_handler import PortHandler
from st3215.STservo_sdk.sms_sts import sms_sts 
from st3215.STservo_sdk.scservo_def import COMM_SUCCESS

#################### STAŁE ST3215 ####################
STEPS_PER_REV = 4096 #enkoder 12-bitowy
CENTER = 2047 #serwa sa tak skalibrowane
RAD_TO_STEPS = STEPS_PER_REV / (2.0 * math.pi) # 651.9 kroku / rad  (90 st = 1024 kroki)
REG_MIN = 0 
REG_MAX = 4095

ADDR_MODE = 33 # rejestr trybu pracy 0-pozycyjne, 1-praca ciagla
MODE_POSITION = 0 
ADDR_PRESENT_POSITION = 56 # aktualna pozycja (2 bajty, bit 15 = znak)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class DaneSerwo(Node):
    def __init__(self):
        super().__init__('DaneSerwo')

        self.rate = float(self.declare_parameter('rate', 50.0).value)

        ##################OGRANICZENIA#######################
        self.MAX_VELOCITY = int(self.declare_parameter('MAX_VELOCITY', 3000).value)  # kroki/s
        self.MIN_VELOCITY = int(self.declare_parameter('MIN_VELOCITY', 100).value)   # kroki/s, poniżej -> 0 (martwa strefa)
        self.MAX_STEER_DEG = float(self.declare_parameter('MAX_STEER_DEG', 90.0).value)
        self.MAX_STEER_DEG = float(self.declare_parameter('steer_limit_deg', 90.0).value)  # +/- st od CENTER
        self.MAX_STEER_RAD = math.radians(self.MAX_STEER_DEG)

        ##################RUCH SERW SKRĘTU####################
        self.STEER_SPEED = int(self.declare_parameter('STEER_SPEED', 2000).value)    # kroki/s przy dojeździe do pozycji
        self.ACC = int(self.declare_parameter('ACC', 50).value)                      # 0..254, jednostka 100 kroków/s^2
        self.center_on_start = bool(self.declare_parameter('center_on_start', False).value)

        ##################PARAMETRY TRANSMISJI################
        self.BAUDRATE = int(self.declare_parameter('BAUDRATE', 1000000).value)
        self.DEVICENAME = self.declare_parameter('DEVICENAME', '/dev/ttyACM0').value
        self.refresh_period = float(self.declare_parameter('refresh_period', 0.5).value)  # s, ponowny zapis wszystkich celów
        self.js_rate = float(self.declare_parameter('js_rate', 25.0).value)               # Hz, odczyt pozycji skrętu -> /joint_states

        ##################TOPICI##################
        self.angles_topic = self.declare_parameter('angles_topic', '/steer_position_controller/commands').value
        self.vel_topic = self.declare_parameter('vel_topic', '/wheel_velocity_controller/commands').value
        self.js_topic = self.declare_parameter('js_topic', '/joint_states').value

        ##################KONFIGURACJA SERW###################
        # Kolejność danych w topicach = kolejność z kinematyki: ['rl', 'rr', 'ml', 'mr', 'fl', 'fr']
        # ID (lewo/prawo patrząc na łazik od tyłu):
        # pozycyjne: RR=1, RL=2, MR=3, ML=4, FR=5, FL=6
        # napędowe:    RR=7, RL=8, MP=9, ML=10, FR=11, FL=12
        # ID = -1 -> serwo nie odpowiada
        self.names = list(self.declare_parameter('names', ['rl', 'rr', 'ml', 'mr', 'fl', 'fr']).value)
        self.steer_joints = list(self.declare_parameter(
            'steer_joints', ['rl_steer_joint', 'rr_steer_joint', 'ml_steer_joint',
                             'mr_steer_joint', 'fl_steer_joint', 'fr_steer_joint']).value)  # nazwy jak w kinematyce
        self.steer_ids = list(self.declare_parameter('steer_ids', [2, 1, 4, 3, 6, 5]).value)
        self.wheel_ids = list(self.declare_parameter('wheel_ids', [8, 7, 10, 9, 12, 11]).value)
        self.steer_offset = list(self.declare_parameter('steer_offset', [0, 0, 0, 0, 0, 0]).value) 
        ##naprawa odwrotnosci z symulacji
        self.steer_dir = list(self.declare_parameter('steer_dir', [-1, -1, -1, -1, -1, -1]).value)
        self.wheel_dir = list(self.declare_parameter('wheel_dir', [-1, -1, -1, -1, -1, -1]).value) 
        self.cmd_timeout = float(self.declare_parameter('cmd_timeout', 0.5).value)
        self.debug = bool(self.declare_parameter('debug', True).value)# log przeliczeń co 1 s

        self.n = len(self.names)
        self.check_config()

        ####################AKTUALNY STAN#####################
        self.cmd_angles = [0.0] * self.n if self.center_on_start else None   
        self.cmd_vel = [0.0] * self.n                                        
        self.last_vel_time = None                                             
        self.last_steer_reg = [None] * self.n                                 
        self.last_wheel_spd = [None] * self.n
        self.last_refresh = self.get_clock().now()

        ####################POŁĄCZENIE Z SERWAMI##############
        self.port = PortHandler(self.DEVICENAME)
        self.servo = sms_sts(self.port)
        if not self.port.openPort():
            raise RuntimeError(f'Nie można otworzyć portu {self.DEVICENAME}')
        if not self.port.setBaudRate(self.BAUDRATE):
            self.port.closePort()
            raise RuntimeError(f'Nie można ustawić baudrate {self.BAUDRATE}')

        self.ping_all()
        self.init_modes()

        ##################SUBSKRYPCJE#######################
        self.angle_sub = self.create_subscription(Float64MultiArray, self.angles_topic, self.angles_callback, 10)
        self.vel_sub = self.create_subscription(Float64MultiArray, self.vel_topic, self.vel_callback, 10)
        self.js_pub = self.create_publisher(JointState, self.js_topic, 10)
        
        self.timer = self.create_timer(1.0 / self.rate, self.tick)
        self.js_timer = self.create_timer(1.0 / self.js_rate, self.js_tick)

    ##################KONFIGURACJA#######################
    def check_config(self):
        lists = {'steer_joints': self.steer_joints, 'steer_ids': self.steer_ids, 'wheel_ids': self.wheel_ids,
                 'steer_offset': self.steer_offset, 'steer_dir': self.steer_dir, 'wheel_dir': self.wheel_dir}
        for name, lst in lists.items():
            if len(lst) != self.n:
                raise ValueError(f'Parametr {name} ma {len(lst)} elementów, a powinien {self.n} (jak names)')

        for name in ('steer_dir', 'wheel_dir'):
            if any(d not in (1, -1) for d in lists[name]):
                raise ValueError(f'Parametr {name} może zawierać tylko 1 lub -1: {lists[name]}')

        used = [i for i in self.steer_ids + self.wheel_ids if i >= 0]
        dup = sorted({i for i in used if used.count(i) > 1})
        if dup:
            raise ValueError(f'Zdublowane ID serw: {dup}')
        if any(not 0 <= i <= 253 for i in used):
            raise ValueError(f'ID serw poza zakresem 0..253: {used}')

        if not 0.0 < self.MAX_STEER_DEG <= 180.0:
            raise ValueError(f'MAX_STEER_DEG musi być w (0, 180], jest {self.MAX_STEER_DEG}')

        # tabela przypisań do sprawdzenia "na oko" przy starcie
        for nm, s, w in zip(self.names, self.steer_ids, self.wheel_ids):
            self.get_logger().info(f'{nm}: skręt ID {s if s >= 0 else "-"}, napęd ID {w if w >= 0 else "-"}')

    def ping_all(self):
        for kind, ids in (('skręt', self.steer_ids), ('napęd', self.wheel_ids)):
            for name, sid in zip(self.names, ids):
                if sid < 0:
                    continue
                model, res, err = self.servo.ping(sid)
                if res == COMM_SUCCESS:
                    self.get_logger().info(f'{name} {kind}: ID {sid} OK (model {model})')
                else:
                    self.get_logger().warn(f'{name} {kind}: ID {sid} NIE ODPOWIADA')

    def init_modes(self):
        # serwa skrętu: wymuś tryb pozycyjny
        for name, sid in zip(self.names, self.steer_ids):
            if sid >= 0:
                res, err = self.servo.write1ByteTxRx(sid, ADDR_MODE, MODE_POSITION)
                if res != COMM_SUCCESS:
                    self.get_logger().warn(f'{name} skręt: nie ustawiono trybu pozycyjnego (ID {sid})')
        # serwa napędu: tryb ciągłego obrotu i od razu prędkość 0
        for name, sid in zip(self.names, self.wheel_ids):
            if sid >= 0:
                res, err = self.servo.WheelMode(sid)
                if res != COMM_SUCCESS:
                    self.get_logger().warn(f'{name} napęd: nie ustawiono trybu ciągłego (ID {sid})')
                self.servo.WriteSpec(sid, 0, self.ACC)

    ##################CALLBACKI#######################
    def parse(self, msg, what):
        data = list(msg.data)
        if len(data) != self.n:
            self.get_logger().warn(f'{what}: {len(data)} elementów zamiast {self.n} - odrzucam',
                                   throttle_duration_sec=1.0)
            return None
        if not all(math.isfinite(x) for x in data):
            self.get_logger().warn(f'{what}: NaN/inf w danych - odrzucam', throttle_duration_sec=1.0)
            return None
        return data

    def angles_callback(self, msg):
        data = self.parse(msg, 'angles')
        if data is not None:
            self.cmd_angles = data

    def vel_callback(self, msg):
        data = self.parse(msg, 'velocities')
        if data is not None:
            self.cmd_vel = data
            self.last_vel_time = self.get_clock().now()

    ##################PRZELICZNIKI#######################
    def angle_to_reg(self, angle_rad, i):
        #kąt skrętu -> rejestr pozycji; 0 rad = CENTER, +/-90 st = CENTER +/- 1024 kroki
        angle = clamp(angle_rad, -self.MAX_STEER_RAD, self.MAX_STEER_RAD)
        reg = CENTER + self.steer_offset[i] + self.steer_dir[i] * angle * RAD_TO_STEPS
        return int(round(clamp(reg, REG_MIN, REG_MAX)))

    def reg_to_angle(self, reg, i):
        #rejestr na faktyczny kąt
        return self.steer_dir[i] * (reg - CENTER - self.steer_offset[i]) / RAD_TO_STEPS

    def vel_to_regs(self, omegas):
        steps = [self.wheel_dir[i] * omegas[i] * RAD_TO_STEPS for i in range(self.n)]
        active = [abs(s) for s, sid in zip(steps, self.wheel_ids) if sid >= 0]
        peak = max(active) if active else 0.0
        scale = self.MAX_VELOCITY / peak if peak > self.MAX_VELOCITY else 1.0

        out = []
        for s in steps:
            s *= scale
            if abs(s) < self.MIN_VELOCITY:
                out.append(0)
            else:
                out.append(int(round(clamp(s, -self.MAX_VELOCITY, self.MAX_VELOCITY))))
        return out

    ##################PĘTLA GŁÓWNA#######################
    def tick(self):
        try:
            self.update()
        except Exception as e:   # np. odłączony adapter USB - nie zabijaj node'a, loguj
            self.get_logger().error(f'Błąd w pętli sterowania: {e!r}', throttle_duration_sec=1.0)

    def update(self):
        now = self.get_clock().now()
        refresh = (now - self.last_refresh).nanoseconds * 1e-9 >= self.refresh_period
        if refresh:
            self.last_refresh = now

        dbg_steer, dbg_wheel = [], []

        # skręt - zapis tylko przy zmianie celu albo przy okresowym odświeżeniu
        if self.cmd_angles is not None:
            for i, sid in enumerate(self.steer_ids):
                if sid < 0:
                    continue
                pos = self.angle_to_reg(self.cmd_angles[i], i)
                dbg_steer.append(f'{self.names[i]} {math.degrees(self.cmd_angles[i]):+.1f}st->{pos}')
                if refresh or pos != self.last_steer_reg[i]:
                    res, err = self.servo.WritePosEx(sid, pos, self.STEER_SPEED, self.ACC)
                    if res == COMM_SUCCESS:
                        self.last_steer_reg[i] = pos
                    else:
                        self.last_steer_reg[i] = None   # ponów w następnym ticku
                        self.get_logger().warn(f'Błąd zapisu pozycji: {self.names[i]} (ID {sid})',
                                               throttle_duration_sec=1.0)

        # koła (watchdog: brak komend prędkości -> stop)
        if self.last_vel_time is None or \
                (now - self.last_vel_time).nanoseconds * 1e-9 > self.cmd_timeout:
            omegas = [0.0] * self.n
        else:
            omegas = self.cmd_vel

        speeds = self.vel_to_regs(omegas)
        for i, sid in enumerate(self.wheel_ids):
            if sid < 0:
                continue
            spd = speeds[i]
            dbg_wheel.append(f'{self.names[i]} {omegas[i]:+.2f}rad/s->{spd}')
            if refresh or spd != self.last_wheel_spd[i]:
                # SDK sam zamienia ujemną prędkość na bit kierunku (bit 15)
                res, err = self.servo.WriteSpec(sid, spd, self.ACC)
                if res == COMM_SUCCESS:
                    self.last_wheel_spd[i] = spd
                else:
                    self.last_wheel_spd[i] = None
                    self.get_logger().warn(f'Błąd zapisu prędkości: {self.names[i]} (ID {sid})',
                                           throttle_duration_sec=1.0)

        if self.debug and (dbg_steer or dbg_wheel):
            self.get_logger().info(f'POZ: {", ".join(dbg_steer)} | PRĘDK: {", ".join(dbg_wheel)}',
                                   throttle_duration_sec=1.0)

    ##################SPRZĘŻENIE ZWROTNE#################
    def js_tick(self):
        try:
            self.publish_joint_states()
        except Exception as e:
            self.get_logger().error(f'Błąd odczytu pozycji: {e!r}', throttle_duration_sec=1.0)

    def publish_joint_states(self):
        names, positions = [], []
        for i, sid in enumerate(self.steer_ids):
            if sid < 0:
                continue
            data, res, err = self.servo.read2ByteTxRx(sid, ADDR_PRESENT_POSITION)
            if res != COMM_SUCCESS:
                self.get_logger().warn(f'Brak odczytu pozycji: {self.names[i]} (ID {sid}) - nie publikuję /joint_states',
                                       throttle_duration_sec=1.0)
                return
            if err:
                self.get_logger().warn(f'{self.names[i]} skręt (ID {sid}): status błędu serwa = {err}',
                                       throttle_duration_sec=2.0)
            if data & 0x8000:                     # bit 15 = znak
                data = -(data & 0x7FFF)
            names.append(self.steer_joints[i])
            positions.append(self.reg_to_angle(data, i))

        if not names:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = names
        msg.position = positions
        self.js_pub.publish(msg)

    def stop(self):
        for sid in self.wheel_ids:
            if sid >= 0:
                try:
                    self.servo.WriteSpec(sid, 0, self.ACC)
                except Exception:
                    pass
        try:
            self.port.closePort()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DaneSerwo()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()