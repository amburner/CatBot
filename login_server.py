from flask import Flask, render_template, jsonify, request, Response, redirect, url_for
from flask_sock import Sock
from flask_login import UserMixin, LoginManager, login_user, login_required, logout_user, current_user
from flask_sqlalchemy import SQLAlchemy
from flask_wtf import FlaskForm
from wtforms import StringField, PasswordField, SubmitField
from wtforms.validators import InputRequired, Length, ValidationError
from flask_bcrypt import Bcrypt
import subprocess
import threading
import time
import requests
import os
import signal
import socket
import atexit
import numpy as np
import serial
import struct
import RPi.GPIO as GPIO
from adafruit_pca9685 import PCA9685
from adafruit_extended_bus import ExtendedI2C  # allows i2c0, i2c1, etc.
import json, os

CONFIG_FILE = "registration_config.json"

# =========================
# Hardware init (unchanged)
# =========================

ser = serial.Serial('/dev/serial0', 921600, timeout=0.1)

def parse_frame(frame):
    # Frame must be exactly 16 bytes
    if len(frame) != 16:
        return None

    # Unpack fixed-size fields
    frame_header     = frame[0]
    function_mark    = frame[1]
    reserved         = frame[2]
    frame_id         = frame[3]

    # uint32 (little endian)
    system_time = struct.unpack_from('<I', frame, 4)[0]

    # uint24 (little endian)
    distance_1000 = frame[8] | (frame[9] << 8) | (frame[10] << 16)
    distance_m = distance_1000 / 1000.0      # Convert to meters

    distance_status = frame[11]

    # uint16 (little endian)
    signal_strength = struct.unpack_from('<H', frame, 12)[0]

    range_precision = frame[14]
    checksum        = frame[15]

    return {
        "frame_header": frame_header,
        "function_mark": function_mark,
        "reserved": reserved,
        "id": frame_id,
        "system_time_ms": system_time,
        "distance_raw": distance_1000,
        "distance_m": distance_m,
        "distance_status": distance_status,
        "signal_strength": signal_strength,
        "range_precision_cm": range_precision,
        "checksum": checksum
    }

i2c = ExtendedI2C(0)
pca = PCA9685(i2c, address=0x40)
pca.frequency = 50

servo_settings = {
    "vertical": {"speed": 0.5, "reverse": False},
    "horizontal": {"speed": 0.5, "reverse": False}
}

servo_channel1 = 1  # Vertical
servo_channel2 = 0  # Horizontal
min_pulse = 500
max_pulse = 2500
global_speed = 10
angle_limits = {servo_channel1: [0, 180], servo_channel2: [0, 180]}
servo_angles = {servo_channel1: 90, servo_channel2: 90}
toggle_random = False

def angle_to_pwm(angle):
    pulse_us = min_pulse + (max_pulse - min_pulse) * (angle / 180.0)
    duty_cycle = int((pulse_us / 1_000_000.0) * pca.frequency * 65535)
    return max(0, min(65535, duty_cycle))

def set_servo_angle(channel, angle):
    mn, mx = angle_limits[channel]
    angle = max(min(angle, mx), mn)
    servo_angles[channel] = angle
    pca.channels[channel].duty_cycle = angle_to_pwm(angle)
'''
def random_walk():
    global toggle_random
    base_walk_updates = 5.
    delta_walk_updates = 10.
    base_angle = 2.
    delta_angle = 1.
    wait_time = 0.2
    delta_wait_time = 0.1
    if toggle_random == True:
        for t in range(int(base_walk_updates + np.round(delta_walk_updates*np.random.rand(),0))):
            direction_x = 1 if np.random.rand() > 0.5 else -1
            direction_y = 1 if np.random.rand() > 0.5 else -1
            x_walk = 0.
            y_walk = 0.
            if np.random.rand() > 0.75:
                x_walk = (base_angle + delta_angle*np.random.rand()) * direction_x
            if np.random.rand() > 0.75:
                y_walk = (base_angle + delta_angle*np.random.rand()) * direction_y
            mn_x, mx_x = angle_limits[0]
            mn_y, mx_y = angle_limits[1]
            current_angle_x, current_angle_y = servo_angles[0], servo_angles[1]
            new_angle_x = max(min(current_angle_x + x_walk, mx_x), mn_x)
            new_angle_y = max(min(current_angle_y + y_walk, mx_y), mn_y)
            servo_angles[0] = new_angle_x
            servo_angles[1] = new_angle_y
            pca.channels[0].duty_cycle = angle_to_pwm(new_angle_x)
            pca.channels[1].duty_cycle = angle_to_pwm(new_angle_y)
            time.sleep(wait_time + delta_wait_time*np.random.rand())
'''

def get_servo_angle(channel):
    return servo_angles[channel]

def check_speed():
    global global_speed
    return global_speed

def move_slowly_angle(channel, angle, n=10):
    speed = check_speed()
    mn, mx = angle_limits[channel]
    angle = max(min(angle, mx), mn)
    current_angle = get_servo_angle(channel)
    travel_time = np.abs(angle - current_angle) / max(speed, 0.1)
    a0, a1 = current_angle, angle
    for i in range(n):
        a = a0 + (i / float(n)) * (a1 - a0)
        pca.channels[channel].duty_cycle = angle_to_pwm(a)
        time.sleep(travel_time / n)
    pca.channels[channel].duty_cycle = angle_to_pwm(angle)
    servo_angles[channel] = angle

# Laser pin
pin1 = 17
GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)
GPIO.setup(pin1, GPIO.OUT)
GPIO.output(pin1, GPIO.LOW)

# =========================
# Streaming config
# =========================
# We will publish H.264 to MediaMTX over RTSP at rtsp://127.0.0.1:8554/cam
CAM_DEVICE     = os.environ.get("CAM_DEVICE", "/dev/video0")
FPS            = int(os.environ.get("FPS", "30"))
WIDTH          = os.environ.get("WIDTH")   # e.g. "1280"
HEIGHT         = os.environ.get("HEIGHT")  # e.g. "720"

proc_gst   = None
proc_mtx   = None
ngrok_url  = None

# ------------------------
# Utilities
# ------------------------
def gst_has(plugin):
    try:
        r = subprocess.run(["gst-inspect-1.0", plugin], stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL, check=False)
        return r.returncode == 0
    except Exception:
        return False

def start_mjpeg_tcp():
    """Runs gst-launch-1.0 in a loop – restarts automatically if the camera drops."""
    global proc_gst

    def _runner():
        global proc_gst
        cmd = [
            "gst-launch-1.0", "-q", "-e", "-v",               # -e = graceful EOF handling
            "v4l2src", f"device={CAM_DEVICE}",
            "!", "video/x-raw,width=640,height=360,framerate=25/1",
            "!", "jpegenc", "quality=50",
            "!", "multipartmux", "boundary=frame",
            "!", "tcpserversink", "host=0.0.0.0", "port=8080", "sync=false"
        ]

        while True:
            print("[MJPEG] Starting pipeline …")
            proc_gst = subprocess.Popen(
                cmd,
                stdout=None,
                stderr=None,
            )
            # Wait for it to finish (or be killed)
            proc_gst.wait()
            code = proc_gst.returncode
            print(f"[MJPEG] Pipeline died (code {code}). Re-spawning in 2 s …")
            time.sleep(2)          # give the USB bus a moment to settle

    threading.Thread(target=_runner, daemon=True).start()

app  = Flask(__name__)
app.config['SQLALCHEMY_DATABASE_URI'] = 'sqlite:///database.db'
app.config['SECRET_KEY'] = 'LeviticusDidThis!'
app.config['REGISTRATION_OPEN'] = True

if os.path.exists(CONFIG_FILE):
    with open(CONFIG_FILE) as f:
        config_data = json.load(f)
        app.config['REGISTRATION_OPEN'] = config_data.get('REGISTRATION_OPEN', True)

def toggle_registration():
    """Flip the registration state in JSON and update app.config."""
    current_state = True
    if os.path.exists(CONFIG_FILE):
        with open(CONFIG_FILE, "r") as f:
            data = json.load(f)
            current_state = data.get("REGISTRATION_OPEN", True)
    new_state = not current_state
    with open(CONFIG_FILE, "w") as f:
        json.dump({"REGISTRATION_OPEN": new_state}, f)
    app.config['REGISTRATION_OPEN'] = new_state
    print(f"[CONFIG] Registration {'enabled' if new_state else 'disabled'}")
    return new_state


db = SQLAlchemy(app)
bcrypt = Bcrypt(app)
sock = Sock(app)

login_manager = LoginManager()
login_manager.init_app(app)
login_manager.login_view = 'login'

@login_manager.user_loader
def load_user(user_id):
    return User.query.get(int(user_id))

class User(db.Model, UserMixin):
    id = db.Column(db.Integer, primary_key=True)
    username = db.Column(db.String(20), nullable=False, unique=True)
    password = db.Column(db.String(80), nullable=False)

class RegisterForm(FlaskForm):
    username = StringField(validators=[InputRequired(), Length(
        min=4, max=20)], render_kw={'placeholder': 'Username'})
    password = PasswordField(validators=[InputRequired(), Length(
        min=4, max=20)], render_kw={'placeholder': 'Password'})
    submit = SubmitField('Register')

    def validate_username(self, username):
        existing_user_username = User.query.filter_by(
            username=username.data).first()
        if existing_user_username:
            raise ValidationError(
                'That Username Already Exists.'
            )
        
class LoginForm(FlaskForm):
    username = StringField(validators=[InputRequired(), Length(
        min=4, max=20)], render_kw={'placeholder': 'Username'})
    password = PasswordField(validators=[InputRequired(), Length(
        min=4, max=20)], render_kw={'placeholder': 'Password'})
    submit = SubmitField('Login')

@app.route("/")
def index():
    if current_user.is_authenticated:
        return render_template("index.html")
    else:
        return redirect(url_for("login")) 

@app.route('/login', methods=['GET', 'POST'])
def login():
    form = LoginForm()
    if form.validate_on_submit():
        user = User.query.filter_by(username=form.username.data).first()
        if user:
            if bcrypt.check_password_hash(user.password, form.password.data):
                login_user(user)
                return redirect(url_for('index'))
    return render_template('login.html', form=form)

@app.route('/dashboard', methods=['GET', 'POST'])
@login_required
def dashboard():
    return render_template('dashboard.html')

@app.route('/register', methods=['GET', 'POST'])
def register():
    # Reload from JSON every time in case it changed
    if os.path.exists(CONFIG_FILE):
        with open(CONFIG_FILE) as f:
            app.config['REGISTRATION_OPEN'] = json.load(f).get('REGISTRATION_OPEN', True)

    if not app.config.get('REGISTRATION_OPEN', True):
        return "Registration is currently closed.", 403

    form = RegisterForm()
    if form.validate_on_submit():
        hashed_password = bcrypt.generate_password_hash(form.password.data)
        new_user = User(username=form.username.data, password=hashed_password)
        db.session.add(new_user)
        db.session.commit()
        return redirect(url_for('login'))

    return render_template('register.html', form=form)

@app.route('/logout', methods=(['GET', 'POST']))
@login_required
def logout():
    logout_user()
    return redirect(url_for('login'))

@app.route("/stream")
def stream():
    def generate():
        print("[STREAM] Client connected")
        boundary = b"--frame\r\n"
        buffer = b""

        while True:
            s = None
            try:
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.settimeout(5)                     # <-- never hang forever
                s.connect(("127.0.0.1", 8080))
                f = s.makefile("rb")

                while True:
                    data = f.read(8192)
                    if not data:                    # EOF → camera died
                        print("[STREAM] EOF – reconnecting …")
                        break
                    buffer += data

                    # Emit every complete JPEG we find
                    while boundary in buffer:
                        frame, buffer = buffer.split(boundary, 1)
                        if not frame:
                            continue
                        if b"\r\n\r\n" not in frame:
                            continue
                        header, jpeg = frame.split(b"\r\n\r\n", 1)
                        yield (b'--frame\r\n'
                               b'Content-Type: image/jpeg\r\n'
                               b'Content-Length: ' + str(len(jpeg)).encode() + b'\r\n\r\n'
                               + jpeg + b'\r\n')
                        print(f"[STREAM] Sent frame: {len(jpeg)} bytes")

            except (socket.timeout, ConnectionRefusedError, BrokenPipeError, OSError) as e:
                print(f"[STREAM] Socket error ({e.__class__.__name__}) – retrying …")
            finally:
                if s:
                    try:
                        s.close()
                    except Exception:
                        pass
                # short pause before the next attempt
                time.sleep(0.5)

    return Response(generate(), mimetype="multipart/x-mixed-replace; boundary=frame")

# === WebSocket handling ===
@sock.route("/ws")
@login_required
def websocket(ws):
    if not current_user.is_authenticated:
        ws.close()
        return
    while True:
        data = ws.receive()
        if data is None:
            break
        print(f"[WS] {data}")
        handle_command(ws,data)

@app.before_request
def require_login():
    # Routes allowed without login
    allowed = {'login', 'register', 'static'}

    if request.endpoint not in allowed and not current_user.is_authenticated:
        return redirect(url_for('login'))


def toggle_laser():
    current = GPIO.input(pin1)
    new_state = GPIO.LOW if current == GPIO.HIGH else GPIO.HIGH
    GPIO.output(pin1, new_state)
    print(f"[GPIO] Laser {'ON' if new_state == GPIO.HIGH else 'OFF'}")

def handle_command(ws,cmd):
    if cmd == "on":
        toggle_laser()
        return
    
    if cmd == 'lidarRead':
        frame = ser.read(16)
        result = parse_frame(frame)
        distance = result['distance_m']
        ws.send(f"Distance: {distance}")
        return

    if cmd.startswith("speed:"):
        try:
            _, v = cmd.split(":", 1)
            new_speed = float(v)
            if new_speed <= 0:
                new_speed = 0.1  # avoid divide-by-zero
            global global_speed
            global_speed = new_speed
            print(f"[SPEED] Set to {global_speed} deg/s")
        except Exception as e:
            print(f"[ERROR] Speed command: {e}")
        return

    if cmd.startswith("position:"):
        try:
            _, x_str, y_str = cmd.split(":")
            x_angle = int(x_str)
            y_angle = int(y_str)
            set_servo_angle(servo_channel2, x_angle)  # Horizontal
            set_servo_angle(servo_channel1, y_angle)  # Vertical
            print(f"[POSITION] Horizontal={x_angle}°, Vertical={y_angle}°")
        except Exception as e:
            print(f"[ERROR] Position command: {e}")
        return

    print(f"[DEBUG] Unknown command: {cmd}")
'''
# === Ngrok launching (binary) ===
def start_ngrok():
    global ngrok_url
    port = 5000
    ngrok_path = "ngrok"
    print("🚀 Launching ngrok...")

    subprocess.Popen([ngrok_path, "http", str(port)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    # Wait for ngrok tunnel to be ready
    for _ in range(40):
        try:
            r = requests.get("http://localhost:4040/api/tunnels", timeout=0.5)
            tunnels = r.json().get("tunnels", [])
            # Prefer https tunnel
            https_tunnels = [t for t in tunnels if t.get("proto") == "https"]
            chosen = https_tunnels[0] if https_tunnels else (tunnels[0] if tunnels else None)
            if chosen:
                ngrok_url = chosen["public_url"]
                print(f"🌍 ngrok public URL: {ngrok_url}")
                return
        except Exception:
            pass
        time.sleep(0.5)

    print("❌ Failed to retrieve ngrok URL after retries.")
'''
# ------------------------
# Cleanup
# ------------------------
def _cleanup(*_args):
    print("[CLEANUP] Shutting down…")
    try:
        GPIO.output(pin1, GPIO.LOW)
        GPIO.cleanup()
    except Exception:
        pass
    try:
        pca.deinit()
    except Exception:
        pass
    for p in (proc_gst, proc_mtx):
        if p and p.poll() is None:
            try:
                p.terminate(); p.wait(timeout=2)
            except Exception:
                p.kill()
    os._exit(0)

atexit.register(_cleanup)
signal.signal(signal.SIGINT, _cleanup)
signal.signal(signal.SIGTERM, _cleanup)

# ------------------------
# Main
# ------------------------
if __name__ == "__main__":
    threading.Thread(target=start_mjpeg_tcp, daemon=True).start()
    time.sleep(3)                     # give the pipeline a moment to bind
    app.run(host="0.0.0.0", port=5000, threaded=True)