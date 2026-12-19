"""Novarix Robotics promo video: titles + Blender CAD turntable + MuJoCo simulation of every move + music.

uv run tools/make_music.py --seconds 75 --drop 10
uv run tools/make_video.py [--turntable <folder of 0001.png...>] [--preview]
    -> renders/video/Novarix_Robotics_Presents.mp4   (1920x1080, 30 fps, H.264 + AAC)

The simulation runs once, continuously, through all moves with the same smooth blend as the robot
(MovePlayer), so every transition in the video is what the real robot would do.
"""
import argparse, math, os, subprocess, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np
import mujoco
from PIL import Image, ImageDraw, ImageFont, ImageFilter
import spider_sim as s

HERE = s.HERE
OUT_DIR = os.path.join(HERE, "renders", "video")
W, H, FPS = 1920, 1080, 30
FONT_B = "C:/Windows/Fonts/bahnschrift.ttf"
FONT_UI = "C:/Windows/Fonts/segoeui.ttf"
FONT_UIB = "C:/Windows/Fonts/seguisb.ttf"
ACCENT = (0, 200, 255)

# ------------------------------------------------------------------ timeline (seconds)
INTRO_END = 4.0          # black + "Novarix Robotics presents"
TURN_END = 10.0          # CAD turntable + title  (music drop here)
CLIPS = [  # move, seconds, caption, sub-caption, camera (distance, elevation, az0, az1)
    ("walk",    6.0, "WALK",       "trained trot gait  ·  ~15 cm/s",          (0.42, -14, 120, 160)),
    ("back",    4.0, "WALK BACK",  "same gait, reversed",                      (0.40, -18, 60, 30)),
    ("left",    4.0, "TURN LEFT",  "on the spot  ·  ~80°/s",                   (0.36, -30, 90, 90)),
    ("right",   4.0, "TURN RIGHT", "on the spot",                              (0.36, -30, 90, 90)),
    ("hi",      5.0, "HI",         "balances on 3 feet and waves",             (0.34, -12, 105, 85)),
    ("dance",   6.0, "DANCE",      "120 BPM  ·  sway, bounce, wiggle",         (0.40, -16, 130, 60)),
    ("float",   5.0, "FLOAT",      "a wave travels around the body",           (0.38, -10, 200, 250)),
    ("pushup",  4.0, "PUSH-UPS",   "front knees dip and rise",                 (0.34, -8, 30, 10)),
    ("wiggle",  3.5, "WIGGLE",     "fast hip shimmy",                          (0.36, -25, 150, 120)),
    ("bow",     3.5, "BOW",        "",                                          (0.34, -8, 75, 95)),
    ("stretch", 4.5, "STRETCH",    "",                                          (0.40, -12, 160, 190)),
    ("sit",     3.5, "SIT",        "",                                          (0.36, -10, 20, 0)),
    ("nap",     4.0, "NAP",        "body down on the floor",                   (0.38, -18, 110, 130)),
]
OUTRO = 5.5                                 # stand + end card

# ------------------------------------------------------------------ studio scene for the video
def video_model():
    xml = open(s.MODEL).read()
    xml = xml.replace('<global offwidth="1280" offheight="960"/>',
                      f'<global offwidth="{W}" offheight="{H}"/><quality shadowsize="8192" offsamples="8"/><map znear="0.002" zfar="20"/>')
    xml = xml.replace('<headlight ambient="0.45 0.45 0.45" diffuse="0.6 0.6 0.6"/>',
                      '<headlight ambient="0.18 0.19 0.22" diffuse="0.25 0.25 0.27" specular="0.05 0.05 0.05"/>')
    xml = xml.replace('<texture name="grid" type="2d" builtin="checker" rgb1="0.82 0.82 0.82" rgb2="0.72 0.72 0.72" width="512" height="512"/>',
                      '<texture name="sky" type="skybox" builtin="gradient" rgb1="0.06 0.08 0.12" rgb2="0.0 0.0 0.0" width="512" height="512"/>'
                      '<texture name="grid" type="2d" builtin="checker" rgb1="0.075 0.08 0.09" rgb2="0.055 0.06 0.068" width="512" height="512" mark="edge" markrgb="0.12 0.16 0.2"/>')
    xml = xml.replace('<material name="floor" texture="grid" texrepeat="40 40" reflectance="0.05"/>',
                      '<material name="floor" texture="grid" texrepeat="60 60" reflectance="0.22"/>')
    for name, spec in (("pla_black", "0.08 0.08 0.09 1\" specular=\"0.45\" shininess=\"0.55"),
                       ("servo_blue", "0.10 0.30 0.95 1\" specular=\"0.7\" shininess=\"0.8")):
        xml = xml.replace(f'name="{name}"   rgba=', f'name="{name}" rgba=').replace(f'name="{name}"  rgba=', f'name="{name}" rgba=')
        import re
        xml = re.sub(rf'<material name="{name}"\s+rgba="[^"]*"/>', f'<material name="{name}" rgba="{spec}"/>', xml)
    xml = xml.replace('<light pos="0.3 -0.4 0.9" dir="-0.3 0.4 -0.9" diffuse="0.7 0.7 0.7"/>',
                      '<light name="key" pos="0.5 0.7 1.2" dir="-0.4 -0.6 -1" diffuse="0.85 0.82 0.78" castshadow="true" mode="targetbodycom" target="body"/>'
                      '<light name="rim" pos="-0.6 -0.5 0.5" dir="0.6 0.5 -0.45" diffuse="0.25 0.45 0.8" specular="0.4 0.6 1" castshadow="false"/>'
                      '<light name="fill" pos="-0.7 0.6 0.4" dir="0.7 -0.6 -0.4" diffuse="0.25 0.25 0.28" castshadow="false"/>')
    xml = xml.replace('<geom name="floor" type="plane" size="4 4 0.05" material="floor"/>',
                      '<geom name="floor" type="plane" size="20 20 0.05" material="floor"/>')
    path = os.path.join(HERE, "_video_scene.xml")
    open(path, "w").write(xml)
    try:
        m = mujoco.MjModel.from_xml_path(path)
    finally:
        os.remove(path)
    return m

# ------------------------------------------------------------------ 2D graphics
def font(path, size, bold=False):
    f = ImageFont.truetype(path, size)
    if bold:
        try: f.set_variation_by_name("Bold")
        except Exception: pass
    return f

F_HUGE = font(FONT_B, 190, True); F_TITLE = font(FONT_B, 108, True); F_SUB = font(FONT_UI, 38)
F_CAP = font(FONT_B, 72, True); F_CAP2 = font(FONT_UI, 34); F_SMALL = font(FONT_UIB, 26); F_PRES = font(FONT_UI, 46); F_BRAND = font(FONT_B, 118, True)

def ease(x): x = min(max(x, 0.0), 1.0); return x * x * (3 - 2 * x)
def fade_in_out(t, t0, t1, fin=0.5, fout=0.5):
    return ease((t - t0) / fin) * ease((t1 - t) / fout)

def text_center(draw, y, txt, f, fill, spacing=0):
    if spacing:
        widths = [draw.textlength(c, font=f) for c in txt]; total = sum(widths) + spacing * (len(txt) - 1)
        x = (W - total) / 2
        for c, w in zip(txt, widths):
            draw.text((x, y), c, font=f, fill=fill); x += w + spacing
    else:
        draw.text(((W - draw.textlength(txt, font=f)) / 2, y), txt, font=f, fill=fill)

VIG = None
def vignette(img):
    global VIG
    if VIG is None:
        yy, xx = np.mgrid[0:H, 0:W]
        r = np.sqrt(((xx - W / 2) / (W / 2)) ** 2 + ((yy - H / 2) / (H / 2)) ** 2)
        VIG = np.clip(1.0 - 0.38 * np.clip(r - 0.55, 0, None) ** 1.5, 0, 1)[..., None].astype(np.float32)
    return (img.astype(np.float32) * VIG).astype(np.uint8)

def overlay(frame, t, layers):
    """Draw all text layers active at time t on an RGB uint8 frame."""
    img = Image.fromarray(frame).convert("RGBA")
    ov = Image.new("RGBA", (W, H), (0, 0, 0, 0)); d = ImageDraw.Draw(ov)
    for fn in layers:
        fn(d, t)
    return np.asarray(Image.alpha_composite(img, ov).convert("RGB"))

def L_intro(d, t):
    a = fade_in_out(t, 0.4, 3.7, 0.9, 0.5)
    if a <= 0: return
    text_center(d, 380, "NOVARIX ROBOTICS", F_BRAND, (255, 255, 255, int(255 * a)), spacing=16)
    w = 520 * ease((t - 0.8) / 0.9)
    d.rectangle([(W - w) / 2, 592, (W + w) / 2, 597], fill=ACCENT + (int(255 * a),))
    b = fade_in_out(t, 1.4, 3.7, 0.7, 0.5)
    text_center(d, 625, "P R E S E N T S", F_PRES, (200, 210, 225, int(255 * b)))

def L_title(d, t):
    a = fade_in_out(t, INTRO_END + 0.6, TURN_END - 0.3, 0.8, 0.6)
    if a <= 0: return
    y = 700 + 30 * (1 - ease((t - INTRO_END - 0.6) / 0.8))
    d.rectangle([0, y - 40, W, y + 230], fill=(0, 0, 0, int(110 * a)))
    text_center(d, y - 10, "8-SERVO SPIDER ROBOT", F_TITLE, (255, 255, 255, int(255 * a)), spacing=6)
    text_center(d, y + 128, "Designed in Blender  ·  Simulated in MuJoCo  ·  Gaits trained in simulation", F_SUB, (170, 220, 255, int(255 * a)))

def make_caption(t0, t1, title, sub):
    def L(d, t):
        a = fade_in_out(t, t0 + 0.25, t1, 0.35, 0.35)
        if a <= 0: return
        x = 110 - 60 * (1 - ease((t - t0 - 0.25) / 0.45)); y = 850
        d.rectangle([x - 24, y - 6, x - 14, y + (150 if sub else 88)], fill=ACCENT + (int(255 * a),))
        d.text((x, y - 18), title, font=F_CAP, fill=(255, 255, 255, int(255 * a)))
        if sub: d.text((x + 2, y + 78), sub, font=F_CAP2, fill=(185, 205, 225, int(240 * a)))
    return L

def L_bug(d, t):
    a = ease((t - TURN_END - 0.3) / 0.8) * ease((total_seconds() - OUTRO + 1.0 - t) / 0.6)
    if a <= 0: return
    d.text((70, 52), "NOVARIX ROBOTICS", font=F_SMALL, fill=(255, 255, 255, int(220 * a)))
    tag = "MuJoCo physics  ·  real-time PID servo model"
    d.text((W - 70 - d.textlength(tag, font=F_SMALL), 52), tag, font=F_SMALL, fill=(170, 200, 230, int(200 * a)))

def L_end(d, t):
    t0 = total_seconds() - OUTRO + 1.2
    a = fade_in_out(t, t0, total_seconds() + 1, 0.8, 0.1)
    if a <= 0: return
    d.rectangle([0, 0, W, H], fill=(0, 0, 0, int(200 * a)))
    text_center(d, 350, "NOVARIX ROBOTICS", F_BRAND, (255, 255, 255, int(255 * a)), spacing=16)
    d.rectangle([W / 2 - 260, 562, W / 2 + 260, 567], fill=ACCENT + (int(255 * a),))
    text_center(d, 600, "SPIDER ROBOT", F_PRES, (220, 230, 240, int(255 * a)))
    text_center(d, 680, "8 × MG90S   ·   ESP32   ·   PCA9685   ·   OLED   ·   2 × 18650", F_SUB, (150, 190, 225, int(230 * a)))
    text_center(d, 740, "Designed · Simulated · Trained · Built", F_SUB, (120, 150, 180, int(230 * a)))

def total_seconds():
    return TURN_END + sum(c[1] for c in CLIPS) + OUTRO

# ------------------------------------------------------------------ main render
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--turntable", default="")
    ap.add_argument("--preview", action="store_true", help="every 10th frame to PNG only, no video")
    a = ap.parse_args()
    os.makedirs(OUT_DIR, exist_ok=True)
    T = total_seconds()
    music = os.path.join(OUT_DIR, "music.wav")
    out = os.path.join(OUT_DIR, "Novarix_Robotics_Presents.mp4")
    print(f"video length {T:.1f} s")

    ff = None
    if not a.preview:
        cmd = ["ffmpeg", "-y", "-hide_banner", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
               "-r", str(FPS), "-i", "-"]
        if os.path.exists(music): cmd += ["-i", music, "-c:a", "aac", "-b:a", "256k", "-shortest"]
        cmd += ["-c:v", "libx264", "-preset", "medium", "-crf", "19", "-pix_fmt", "yuv420p", "-movflags", "+faststart", out]
        ff = subprocess.Popen(cmd, stdin=subprocess.PIPE)

    def emit(frame, idx):
        if ff: ff.stdin.write(frame.tobytes())
        elif idx % 30 == 0: Image.fromarray(frame).save(os.path.join(OUT_DIR, f"preview_{idx:05d}.jpg"), quality=85)

    idx = 0
    # 1) intro on black
    black = np.zeros((H, W, 3), np.uint8)
    for k in range(int(INTRO_END * FPS)):
        t = k / FPS; emit(overlay(black, t, [L_intro]), idx); idx += 1

    # 2) CAD turntable (Blender frames) with the title
    tt = sorted(f for f in os.listdir(a.turntable) if f.endswith((".png", ".jpg"))) if a.turntable and os.path.isdir(a.turntable) else []
    n_tt = int((TURN_END - INTRO_END) * FPS)
    for k in range(n_tt):
        t = INTRO_END + k / FPS
        if tt:
            src = Image.open(os.path.join(a.turntable, tt[min(int(k * len(tt) / n_tt), len(tt) - 1)])).convert("RGB")
            frame = np.asarray(src.resize((W, H)) if src.size != (W, H) else src)
        else:
            frame = black
        fade = ease(k / 15)                                   # fade up from black
        frame = (vignette(frame).astype(np.float32) * fade).astype(np.uint8)
        emit(overlay(frame, t, [L_title]), idx); idx += 1

    # 3) MuJoCo clips, one continuous simulation
    r = s.Robot(); r.m = video_model(); r.d = mujoco.MjData(r.m); r.reset()
    dt = r.m.opt.timestep; steps = int(round(1 / FPS / dt))
    ren = mujoco.Renderer(r.m, height=H, width=W)
    opt = mujoco.MjvOption(); opt.geomgroup[:] = [1, 1, 1, 0, 0, 0]     # hide collision shapes
    cam = mujoco.MjvCamera()
    player = s.MovePlayer(); moves = s.make_moves(1.0)
    for _ in range(int(0.6 / dt)): r.step(player(r.d.time))           # settle into the X stance
    look = r.pos().copy()
    t = TURN_END
    layers_static = [L_bug]
    timeline = []
    for mv, dur, cap, sub, camspec in CLIPS:
        timeline.append((t, t + dur, mv, cap, sub, camspec)); t += dur
    timeline.append((t, t + OUTRO, "stand", "", "", (0.55, -14, 100, 140)))
    for (t0, t1, mv, cap, sub, (dist, elev, az0, az1)) in timeline:
        player.set(moves[mv], r.d.time)
        layers = layers_static + ([make_caption(t0, t1, cap, sub)] if cap else []) + ([L_end] if mv == "stand" else [])
        n = int(round((t1 - t0) * FPS))
        for k in range(n):
            for _ in range(steps): r.step(player(r.d.time))
            u = ease(k / max(n - 1, 1))
            look += (r.pos() + np.array([0, 0, 0.045]) - look) * 0.12        # smooth follow
            cam.lookat[:] = look; cam.distance = dist; cam.elevation = elev; cam.azimuth = az0 + (az1 - az0) * u
            ren.update_scene(r.d, camera=cam, scene_option=opt)
            frame = vignette(ren.render())
            if k < 4:                                                       # quick dip at each cut
                frame = (frame.astype(np.float32) * (0.55 + 0.45 * k / 4)).astype(np.uint8)
            emit(overlay(frame, t0 + k / FPS, layers), idx); idx += 1
        print(f"  {mv:8s} done  ({t1:5.1f} s)")
    if ff:
        ff.stdin.close(); ff.wait()
        print("wrote", out)
    else:
        print("preview PNGs in", OUT_DIR)

if __name__ == "__main__":
    main()
