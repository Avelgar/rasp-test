# -*- coding: utf-8 -*-
import os
import time
import subprocess
import threading
import base64
import io

os.environ['PYGAME_HIDE_SUPPORT_PROMPT'] = "1"
os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
os.environ.setdefault('SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS', '1')
os.environ.setdefault('JACK_NO_START_SERVER', '1')
import pygame

try:
    from adafruit_servokit import ServoKit
except ImportError:
    ServoKit = None


# =========================================================================
# КОНФИГУРАЦИЯ БЕЗОПАСНОГО ТЕСТА ОДНОЙ ЛАПЫ (PCA9685)
# =========================================================================
# На выбранной плате PCA9685 подключены 3 сервопривода одной ноги:
#   индекс 0 (ch 0) -> coxa  (поворот в корпусе)
#   индекс 1 (ch 1) -> femur (бедро / подъем)
#   индекс 2 (ch 2) -> tibia (голень / стопа)
LEG_PCA_ADDRESS = 0x40
LEG_CHANNELS = (0, 1, 2)

# Стартовые углы при включении Raspberry Pi:
#   Серв 0 (coxa) встаёт в 45°.
#   Серв 1 (femur) и Серв 2 (tibia) — в безопасную середину 90° (подберите точные углы
#   стиками Xbox и нажмите X на геймпаде, затем впишите сюда).
LEG_INIT_ANGLES = [45, 90, 90]

# Насколько отклоняется нога при одном цикле "согнуть и разогнуть" (от LEG_INIT_ANGLES)
# Если сгибается в другую сторону — поменяйте знак (+ / -) у нужного сустава.
LEG_FLEX_DELTAS = [0, 22, -25]

# Жёсткие программные ограничения углов (защита от удара в упоры и сгорания MG90S)
LEG_ANGLE_LIMITS = [
    (15, 75),   # ch 0: coxa (центр 45° ± 30°)
    (40, 140),  # ch 1: femur
    (40, 140),  # ch 2: tibia / foot
]

# Скорость плавного хода серв (без резких бросков тока)
SMOOTH_STEP_DEG = 2
SMOOTH_DELAY_SEC = 0.015


# =========================================================================
# КОНТРОЛЛЕР НОГИ / СЕРВОПРИВОДОВ (2x PCA9685: 0x40 и 0x60)
# =========================================================================
class RobotController:
    def __init__(self):
        self.available = False
        self.lock = threading.Lock()
        self._motion_lock = threading.Lock()
        self.pca1 = None
        self.pca2 = None
        self.leg_servos = []  # [(kit, channel), ...] для 3 серв ноги на 0x60
        self.servos = []      # Совместимость со списком активных серв
        self.current_angles = list(LEG_INIT_ANGLES)
        self._float_angles = [float(a) for a in LEG_INIT_ANGLES]
        self._stop_motion_flag = False

        if ServoKit is None:
            print("⚠️ Библиотека adafruit_servokit не установлена. Моторы отключены.")
            return

        print("🤖 Инициализация плат PCA9685 (режим безопасного теста 1 ноги)...")

        # Вторая/свободная плата PCA9685 — инициализируем тихо без дёргания каналов
        other_addr = 0x60 if LEG_PCA_ADDRESS == 0x40 else 0x40
        try:
            self.pca1 = ServoKit(channels=16, address=other_addr)
            print(f"✅ Плата {hex(other_addr)} обнаружена (каналы в режиме ожидания).")
        except Exception as e:
            print(f"ℹ️ Плата {hex(other_addr)} не отвечает ({e}) — работаем только с {hex(LEG_PCA_ADDRESS)}.")

        # Плата PCA9685 ноги — сюда подключены 3 сервопривода ноги
        try:
            self.pca2 = ServoKit(channels=16, address=LEG_PCA_ADDRESS)
            for idx, ch in enumerate(LEG_CHANNELS):
                self.pca2.servo[ch].set_pulse_width_range(500, 2500)
                self.leg_servos.append((self.pca2, ch))
                self.servos.append((self.pca2, ch))
            print(
                f"✅ Плата {hex(LEG_PCA_ADDRESS)} подключена: "
                f"активны каналы {LEG_CHANNELS} (coxa, femur, tibia)."
            )
        except Exception as e:
            print(f"❌ Ошибка подключения второй платы PCA9685 ({hex(LEG_PCA_ADDRESS)}): {e}")

        if self.leg_servos:
            self.available = True
            self._init_safe_startup_pose()
        else:
            print("❌ Сервы ноги на второй плате не обнаружены. Проверьте I2C и питание.")

    @staticmethod
    def clamp_joint(joint_idx, angle):
        """Ограничивает угол безопасными механическими пределами конкретного сустава"""
        lo, hi = LEG_ANGLE_LIMITS[joint_idx]
        return max(lo, min(hi, int(round(angle))))

    def _write_joint(self, joint_idx, angle, update_float=True):
        if not self.available or joint_idx < 0 or joint_idx >= len(self.leg_servos):
            return
        safe_ang = self.clamp_joint(joint_idx, angle)
        kit, ch = self.leg_servos[joint_idx]
        try:
            kit.servo[ch].angle = safe_ang
            self.current_angles[joint_idx] = safe_ang
            if update_float:
                self._float_angles[joint_idx] = float(safe_ang)
        except Exception as e:
            print(f"⚠️ Ошибка записи на серв #{joint_idx} (ch={ch}): {e}")

    def _init_safe_startup_pose(self):
        """Безопасная постановка 3 серв при старте Raspberry Pi (без опасного startup_dance)"""
        with self.lock:
            for idx, init_ang in enumerate(LEG_INIT_ANGLES):
                self._write_joint(idx, init_ang)
        print(
            f"🦾 Стартовая поза ноги: coxa={self.current_angles[0]}°, "
            f"femur={self.current_angles[1]}°, tibia={self.current_angles[2]}° "
            f"(лимиты: {LEG_ANGLE_LIMITS})"
        )

    def stop(self, release=True):
        """Экстренная остановка движения; при release=True снимает ШИМ, чтобы сервы не грелись"""
        self._stop_motion_flag = True
        if release:
            self.release_servos()
        print("🛑 Экстренный СТОП движения.")

    def release_servos(self):
        """Снимает удерживающий ШИМ-сигнал с серв (убирает жужжание и нагрев)"""
        if not self.available:
            return
        with self.lock:
            for idx, (kit, ch) in enumerate(self.leg_servos):
                try:
                    kit.servo[ch].angle = None
                except Exception:
                    pass
        print("🔌 ШИМ снят: сервы расслаблены и не греются.")

    def set_servo_angle(self, index, angle):
        """Безопасная установка угла для конкретного сустава ноги (0=coxa, 1=femur, 2=tibia)"""
        if not self.available or index < 0 or index >= len(self.leg_servos):
            return
        with self.lock:
            self._write_joint(index, angle)

    def nudge_joint(self, index, delta):
        """Плавное смещение одного сустава от текущего угла на delta градусов"""
        if not self.available or index < 0 or index >= len(self.leg_servos):
            return self.current_angles[0] if self.current_angles else 90
        with self.lock:
            lo, hi = LEG_ANGLE_LIMITS[index]
            next_val = max(float(lo), min(float(hi), self._float_angles[index] + float(delta)))
            self._float_angles[index] = next_val
            self._write_joint(index, next_val, update_float=False)
            return self.current_angles[index]

    def set_leg_angles(self, coxa_deg, femur_deg, tibia_deg):
        """Мгновенная установка безопасных углов всех 3 серв ноги"""
        if not self.available:
            return
        with self.lock:
            self._write_joint(0, coxa_deg)
            self._write_joint(1, femur_deg)
            self._write_joint(2, tibia_deg)

    def smooth_move_leg(self, target_angles, step=SMOOTH_STEP_DEG, delay=SMOOTH_DELAY_SEC):
        """Плавная синхронная интерполяция 3 суставов до целевых углов без бросков тока"""
        if not self.available:
            return
        targets = [self.clamp_joint(i, target_angles[i]) for i in range(3)]
        starts = list(self.current_angles[:3])
        max_delta = max(abs(targets[i] - starts[i]) for i in range(3))
        if max_delta == 0:
            return

        steps_count = max(1, int((max_delta + step - 1) // step))
        for s in range(1, steps_count + 1):
            if self._stop_motion_flag:
                return
            t = s / float(steps_count)
            with self.lock:
                for i in range(3):
                    ang = starts[i] + (targets[i] - starts[i]) * t
                    self._write_joint(i, ang)
            time.sleep(delay)

    def center_all(self):
        """Плавный возврат ноги в исходную стартовую позу"""
        if not self.available:
            return
        if not self._motion_lock.acquire(blocking=False):
            return
        try:
            self._stop_motion_flag = False
            print(f"⚙️ Плавный возврат ноги в исходное положение {LEG_INIT_ANGLES}...")
            self.smooth_move_leg(LEG_INIT_ANGLES)
        finally:
            self._motion_lock.release()

    def set_all_angles(self, angle):
        """Совместимость: в режиме 1 ноги безопасно сдвигает только femur+tibia в пределах лимитов"""
        if not self.available:
            return
        self.set_leg_angles(LEG_INIT_ANGLES[0], angle, angle)

    def flex_and_extend_once(self):
        """Один плавный и безопасный цикл: согнуть ногу и разогнуть обратно в исходную позу"""
        if not self.available:
            return
        if not self._motion_lock.acquire(blocking=False):
            print("⏳ Нога уже выполняет движение, команда пропущена.")
            return
        try:
            self._stop_motion_flag = False
            flex_pose = [
                self.clamp_joint(i, LEG_INIT_ANGLES[i] + LEG_FLEX_DELTAS[i])
                for i in range(3)
            ]
            print(f"🦾 Сгибаю ногу -> {flex_pose} и разгибаю -> {LEG_INIT_ANGLES}...")
            self.smooth_move_leg(flex_pose, step=2, delay=0.015)
            if self._stop_motion_flag:
                return
            time.sleep(0.18)
            if self._stop_motion_flag:
                return
            self.smooth_move_leg(LEG_INIT_ANGLES, step=2, delay=0.015)
            print("✅ Цикл сгибания/разгибания завершён.")
        except Exception as e:
            print(f"❌ Ошибка при сгибании ноги: {e}")
        finally:
            self._motion_lock.release()

    def pull_step_once(self):
        """Один гребковый шаг одной ногой: поднять -> вынести вперёд -> опустить -> подтянуть корпус"""
        if not self.available:
            return
        if not self._motion_lock.acquire(blocking=False):
            return
        try:
            self._stop_motion_flag = False
            c0, f0, t0 = LEG_INIT_ANGLES
            lift_pose = [c0, f0 + 20, t0 - 20]
            reach_pose = [c0 + 22, f0 + 20, t0 - 20]
            plant_pose = [c0 + 22, f0, t0]
            pull_pose = [c0 - 15, f0, t0]

            print("🦾 Выполняю 1 гребковый цикл подтягивания...")
            for pose in (lift_pose, reach_pose, plant_pose, pull_pose, LEG_INIT_ANGLES):
                if self._stop_motion_flag:
                    break
                self.smooth_move_leg(pose, step=2, delay=0.014)
                time.sleep(0.08)
        finally:
            self._motion_lock.release()

    def swing_coxa_once(self, amplitude=20):
        """Плавное горизонтальное качание ноги (coxa) туда-сюда вокруг стартового угла"""
        if not self.available:
            return
        if not self._motion_lock.acquire(blocking=False):
            return
        try:
            self._stop_motion_flag = False
            c0, f0, t0 = LEG_INIT_ANGLES
            for target_c in (c0 - amplitude, c0 + amplitude, c0):
                if self._stop_motion_flag:
                    break
                self.smooth_move_leg([target_c, f0, t0], step=2, delay=0.015)
                time.sleep(0.1)
        finally:
            self._motion_lock.release()

    # Все команды движения от ИИ / джойстика вызывают безопасный цикл сгибания/разгибания
    def move_forward(self, steps=1):
        self.flex_and_extend_once()

    def move_backward(self, steps=1):
        self.flex_and_extend_once()

    def turn_left(self, steps=1):
        self.flex_and_extend_once()

    def turn_right(self, steps=1):
        self.flex_and_extend_once()

    def dance(self, cycles=1):
        self.flex_and_extend_once()


# =========================================================================
# КОНТРОЛЛЕР XBOX ДЖОЙСТИКА (БЕЗОПАСНОЕ УПРАВЛЕНИЕ 1 НОГОЙ)
# =========================================================================
class JoystickController:
    """
    Автономный контроллер Xbox геймпада для безопасного управления 3 сервами одной ноги.
    Никаких бросков в 0°/180° — только плавное инкрементальное управление в пределах лимитов.
    """
    def __init__(self, robot_controller):
        self.robot = robot_controller
        self.running = False
        self.thread = None
        self.joystick = None
        self.last_action_time = 0
        self.last_analog_time = 0
        self.deadzone = 0.25

    def start(self):
        if self.running:
            return
        self.running = True
        self.thread = threading.Thread(target=self._worker, daemon=True)
        self.thread.start()

    def stop(self):
        self.running = False

    def _worker(self):
        os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
        os.environ.setdefault('SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS', '1')
        try:
            pygame.display.init()
            pygame.display.set_mode((1, 1))
            pygame.joystick.init()
        except Exception as e:
            print(f"❌ Ошибка инициализации подсистемы джойстика Pygame: {e}")
            return

        print("🎮 Служба Xbox джойстика активна (безопасный режим 1 ноги).")
        print("🎮 Ожидание подключения USB-приемника / включения геймпада...")
        last_wait_log = 0

        while self.running:
            try:
                pygame.event.pump()
                count = pygame.joystick.get_count()

                if count == 0:
                    if self.joystick is not None:
                        print("⚠️ Xbox геймпад отключен или перешел в спящий режим.")
                        try:
                            self.joystick.quit()
                        except Exception:
                            pass
                        self.joystick = None
                    now_wait = time.time()
                    if now_wait - last_wait_log > 15:
                        last_wait_log = now_wait
                        has_js0 = os.path.exists('/dev/input/js0')
                        if has_js0:
                            print("⚠️ /dev/input/js0 найден, но Pygame вернул count=0 (переинициализация joystick)...")
                            try:
                                pygame.joystick.quit()
                                pygame.joystick.init()
                            except Exception as je:
                                print(f"⚠️ Ошибка переинициализации joystick: {je}")
                        else:
                            print("⏳ Жду геймпад: /dev/input/js0 отсутствует (геймпад не спарен со свистком или не загружен xpad).")
                    time.sleep(1.0)
                    continue

                if self.joystick is None:
                    try:
                        self.joystick = pygame.joystick.Joystick(0)
                        self.joystick.init()
                        name = self.joystick.get_name()
                        print("\n" + "=" * 56)
                        print(f"🎮 XBOX ДЖОЙСТИК ПОДКЛЮЧЕН: {name}")
                        print(f"🎮 Безопасное управление ногой (плата {hex(LEG_PCA_ADDRESS)}, ch {LEG_CHANNELS}):")
                        print("   🕹️ Левый стик (влево/вправо): Серв 0 (coxa)")
                        print("   🕹️ Левый стик (вверх/вниз):  Серв 1 (femur)")
                        print("   🕹️ Правый стик (вверх/вниз): Серв 2 (tibia/foot)")
                        print("   ➕ D-Pad Вверх / Вниз:       Согнуть и разогнуть ногу (1 раз)")
                        print("   ➕ D-Pad Влево / Вправо:     Поворот coxa (-10° / +10°)")
                        print("   🟢 A: Вернуться в стартовую позу [45, 90, 90]")
                        print("   🔴 B: Согнуть и разогнуть ногу (1 раз)")
                        print("   🔵 X: Показать текущие углы в консоли (для калибровки)")
                        print("   🟡 Y: Снять питание ШИМ (расслабить сервы)")
                        print("   🔘 LB / RB: Гребковый шаг / цикл сгибания")
                        print("   🛑 Back / Start: Экстренный СТОП + отключение ШИМ")
                        print("=" * 56 + "\n")
                    except Exception as e:
                        print(f"⚠️ Ошибка захвата геймпада: {e}")
                        self.joystick = None
                        time.sleep(1.0)
                        continue

                now = time.time()

                # Обработка кнопок и крестовины (D-Pad)
                for event in pygame.event.get():
                    if event.type == pygame.JOYBUTTONDOWN:
                        btn = event.button
                        if btn == 0:  # A
                            print("🎮 [A] -> Возврат в исходную позу")
                            threading.Thread(target=self.robot.center_all, daemon=True).start()
                        elif btn == 1:  # B
                            print("🎮 [B] -> Согнуть и разогнуть ногу (1 раз)")
                            threading.Thread(target=self.robot.flex_and_extend_once, daemon=True).start()
                        elif btn == 2:  # X
                            angs = self.robot.current_angles
                            print(f"📐 [КАЛИБРОВКА] Текущие углы -> LEG_INIT_ANGLES = {angs}")
                        elif btn == 3:  # Y
                            print("🎮 [Y] -> Расслабить сервы (снять ШИМ)")
                            self.robot.release_servos()
                        elif btn == 4:  # LB
                            print("🎮 [LB] -> Гребковый шаг 1 раз")
                            threading.Thread(target=self.robot.pull_step_once, daemon=True).start()
                        elif btn == 5:  # RB
                            print("🎮 [RB] -> Согнуть и разогнуть ногу (1 раз)")
                            threading.Thread(target=self.robot.flex_and_extend_once, daemon=True).start()
                        elif btn in [6, 7]:  # Back / Start
                            print("🎮 [Back/Start] -> Экстренный СТОП и снятие ШИМ")
                            self.robot.stop(release=True)

                    elif event.type == pygame.JOYHATMOTION:
                        hat_x, hat_y = event.value
                        if hat_y != 0 and (now - self.last_action_time > 0.35):
                            self.last_action_time = now
                            print("🎮 [D-Pad] -> Согнуть и разогнуть ногу (1 раз)")
                            threading.Thread(target=self.robot.flex_and_extend_once, daemon=True).start()
                        elif hat_x != 0:
                            ang = self.robot.nudge_joint(0, hat_x * 10)
                            print(f"🎮 [D-Pad] coxa -> {ang}°")

                # Плавное инкрементальное управление стиками (при отпускании стика нога замирает на месте)
                num_axes = self.joystick.get_numaxes()
                if now - self.last_analog_time > 0.04:
                    self.last_analog_time = now
                    moved = False

                    if num_axes >= 2:
                        lx = self.joystick.get_axis(0)
                        ly = self.joystick.get_axis(1)
                        if abs(lx) > self.deadzone:
                            self.robot.nudge_joint(0, lx * 2.5)
                            moved = True
                        if abs(ly) > self.deadzone:
                            # Вверх на стике (-ly) -> увеличивает угол femur
                            self.robot.nudge_joint(1, -ly * 2.5)
                            moved = True

                    ry_axis = 4 if num_axes >= 5 else (3 if num_axes >= 4 else None)
                    if ry_axis is not None:
                        ry = self.joystick.get_axis(ry_axis)
                        if abs(ry) > self.deadzone:
                            self.robot.nudge_joint(2, -ry * 2.5)
                            moved = True

                    if moved:
                        a = self.robot.current_angles
                        print(f"🕹️ Углы: coxa={a[0]}° | femur={a[1]}° | tibia={a[2]}°")

                time.sleep(0.02)

            except Exception as e:
                print(f"⚠️ Ошибка в потоке Xbox джойстика: {e}")
                time.sleep(1.0)


# =========================================================================
# МУЗЫКАЛЬНЫЙ ПЛЕЕР
# =========================================================================
class MusicPlayer:
    def __init__(self, folder):
        self.folder = folder
        self.files = []
        self.current_index = 0
        self.is_playing = False
        self.volume = 1.0
        try:
            pygame.mixer.init(frequency=44100, size=-16, channels=2, buffer=4096)
            print("🎵 Музыкальный плеер инициализирован")
        except Exception:
            pass
        self.update_playlist()

    def update_playlist(self):
        if not os.path.exists(self.folder):
            try:
                os.makedirs(self.folder)
            except Exception:
                pass
        self.files = [f for f in os.listdir(self.folder) if f.lower().endswith('.mp3')]
        self.files.sort()

    def play(self, index=None):
        if not self.files:
            return
        if index is not None:
            self.current_index = index
        if self.current_index >= len(self.files):
            self.current_index = 0
        if self.current_index < 0:
            self.current_index = len(self.files) - 1

        attempts = 0
        total = len(self.files)
        while attempts < total:
            track_path = os.path.join(self.folder, self.files[self.current_index])
            try:
                pygame.mixer.music.load(track_path)
                pygame.mixer.music.set_volume(self.volume)
                pygame.mixer.music.play()
                self.is_playing = True
                print(f"▶️ Играет: {self.files[self.current_index]}")
                return
            except Exception:
                self.current_index = (self.current_index + 1) % total
                attempts += 1
        self.is_playing = False

    def stop(self):
        try:
            pygame.mixer.music.stop()
        except Exception:
            pass
        self.is_playing = False

    def next_track(self):
        self.current_index += 1
        self.play()

    def prev_track(self):
        self.current_index -= 1
        self.play()

    def set_volume(self, val):
        self.volume = max(0.0, min(1.0, float(val)))
        if self.is_playing:
            try:
                pygame.mixer.music.set_volume(self.volume)
            except Exception:
                pass

    def set_volume_low(self):
        if self.is_playing:
            try:
                pygame.mixer.music.set_volume(max(0.0, self.volume * 0.2))
            except Exception:
                pass

    def set_volume_high(self):
        if self.is_playing:
            try:
                pygame.mixer.music.set_volume(self.volume)
            except Exception:
                pass


# =========================================================================
# МЕНЕДЖЕР КАМЕРЫ НА PICAMERA2 (ОФИЦИАЛЬНЫЙ СТАНДАРТ RASPBERRY PI)
# =========================================================================
class CameraManager:
    def __init__(self):
        self.picam2 = None
        self.lock = threading.Lock()
        self._init_camera()

    def _init_camera(self):
        print("📷 Инициализация камеры через Picamera2 (Unicam)...")
        try:
            from picamera2 import Picamera2
            self.picam2 = Picamera2()
            config = self.picam2.create_preview_configuration(main={"size": (640, 480)})
            self.picam2.configure(config)
            self.picam2.start()
            time.sleep(0.5)
            print("✅ Камера (Picamera2) успешно запущена и готова к съемке!")
        except Exception as e:
            print(f"❌ Ошибка инициализации Picamera2: {e}")
            self.picam2 = None

    def capture_base64(self):
        """Мгновенно захватывает 1 кадр в формате JPEG через GPU"""
        if not self.picam2:
            return None
        with self.lock:
            try:
                stream = io.BytesIO()
                self.picam2.capture_file(stream, format="jpeg")
                return base64.b64encode(stream.getvalue()).decode('utf-8')
            except Exception as ex:
                print(f"❌ Ошибка захвата кадра: {ex}")
                return None

    def stop(self):
        if self.picam2:
            try:
                self.picam2.stop()
                self.picam2.close()
            except Exception:
                pass
            self.picam2 = None
