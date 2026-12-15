"""Three SO-101 arms in MuJoCo (docs/so101_three_arms.gif): real log played back, stock model, calibrated model.

    python docs/make_video.py path/to/so101_new_calib.xml [out_dir]    (writes so101_three_arms.mp4)

GIF for the README:
    ffmpeg -i so101_three_arms.mp4 -vf "fps=15,scale=960:-1:flags=lanczos,split[a][b];[a]palettegen[p];[b][p]paletteuse" so101_three_arms.gif

Same run, value file and replay code as docs/make_figures.py (docs/so101_replay.gif):
hardware/logs_teleop/so101_teleop2.csv (in no fit), hardware/results/so101_calibrated_mixed.toml,
hardware/replay_mujoco.replay. The physics replay uses the untouched model; the render model
only adds a floor, lights and materials, and is posed kinematically from the replayed angles.
"""
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

REPO = Path(__file__).resolve().parents[1]
XML = sys.argv[1]
OUT = Path(sys.argv[2] if len(sys.argv) > 2 else "video_out")
OUT.mkdir(exist_ok=True)
sys.path.insert(0, str(REPO / "hardware"))
from replay_mujoco import NAMES, load_model, replay  # noqa: E402

LOG = REPO / "hardware/logs_teleop/so101_teleop2.csv"
FITTED = REPO / "hardware/results/so101_calibrated_mixed.toml"
ZERO = np.array([2048, 2048, 2048, 2048, 2048, 1426])
POSE = np.array([2047, 1400, 2500, 2047, 2047, 2047])
START, SECONDS, FPS, HOLD = 18.0, 12.0, 30, 2.5  # 18 s is where the README GIF window starts
W, H, PW, PH, TOP = 1920, 1080, 640, 660, 215  # frame, render panel, render top (labels sit above it)
SS = 2  # supersampling: render at SS x size, then downsample
AZIMUTH, ELEVATION, FILL = 150, -26, 0.80  # view angle; share of the panel the arm may use
BG = (11, 11, 15)
TEXT, DIM = (236, 237, 240), (140, 144, 152)
ARMS = [("Real arm", "recorded, played back", (0.78, 0.80, 0.83)),  # aluminium
        ("Stock model", "official MuJoCo values", (0.88, 0.62, 0.16)),  # brushed gold
        ("Calibrated", "ActuatorID.jl values", (0.08, 0.70, 0.40))]  # emerald
SERVO = (0.06, 0.06, 0.07)
GHOST_ALPHA = 0.35


def simulate():
    log = np.genfromtxt(LOG, delimiter=",", names=True)
    offset = (POSE - ZERO) * 2 * np.pi / 4096
    t = log["t"]
    commands = np.column_stack([log[f"command_{n}"] for n in NAMES]) + offset
    angles = np.column_stack([log[f"angle_{n}"] for n in NAMES]) + offset
    stock = replay(*load_model(XML), t, commands, angles[0])
    model, delay = load_model(XML, str(FITTED))
    calibrated = replay(model, delay, t, commands, angles[0])
    return t, angles, stock, calibrated


def render_model():
    spec = mujoco.MjSpec.from_file(XML)
    g = spec.visual.global_
    g.offwidth, g.offheight = PW * SS, PH * SS
    spec.visual.quality.shadowsize = 8192
    spec.visual.quality.offsamples = 8  # MSAA
    # MuJoCo 4.1's offscreen renderer here shades only with the headlight: model lights (any type,
    # any intensity) and their shadows had no visible effect, so the headlight is the key light
    spec.visual.headlight.ambient = [0.16, 0.16, 0.17]
    spec.visual.headlight.diffuse = [0.72, 0.72, 0.72]
    spec.visual.headlight.specular = [0.7, 0.7, 0.7]
    bg = [c / 255 for c in BG]
    spec.visual.rgba.haze = [*bg, 1]
    spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT,
                     rgb1=bg, rgb2=bg, width=64, height=64)
    spec.add_material(name="floor", rgba=[0.055, 0.055, 0.065, 1], reflectance=0.18, specular=0.3, shininess=0.4)
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05], material="floor", contype=0, conaffinity=0)
    # key, fill and rim lights, kept in case a renderer honours them (this one did not, see above)
    for pos, direction, diffuse, specular, shadow in [
            ([0.6, -0.5, 1.0], [-0.6, 0.5, -1.0], 0.75, 0.5, True),
            ([0.5, 0.7, 0.5], [-0.5, -0.7, -0.5], 0.28, 0.1, False),
            ([-0.8, -0.2, 0.6], [0.8, 0.2, -0.4], 0.55, 0.7, False)]:
        light = spec.worldbody.add_light(pos=pos, dir=direction, diffuse=[diffuse] * 3, specular=[specular] * 3,
                                         castshadow=shadow)
        light.type = mujoco.mjtLightType.mjLIGHT_DIRECTIONAL  # a spot light left the arm black here
    for name, rgb, _ in [(a[0], a[2], None) for a in ARMS]:
        spec.add_material(name=name, rgba=[*rgb, 1], specular=1.0, shininess=0.55, reflectance=0.25)  # metal
    spec.add_material(name="servo", rgba=[*SERVO, 1], specular=0.08, shininess=0.1)
    model = spec.compile()
    visual = [g for g in range(model.ngeom) if model.geom_group[g] == 2]
    servo = {g for g in visual if model.mesh(model.geom_dataid[g]).name.startswith("sts3215")}
    return model, visual, servo


def vertices(model, data, visual, step=4):
    """World positions of (every `step`-th) mesh vertex of the arm's visual geoms."""
    out = []
    for g in visual:
        m = model.geom_dataid[g]
        v = model.mesh_vert[model.mesh_vertadr[m]:model.mesh_vertadr[m] + model.mesh_vertnum[m]:step]
        out.append(data.geom_xpos[g] + v @ data.geom_xmat[g].reshape(3, 3).T)
    return np.concatenate(out)


def view(renderer, data, cam):
    """Position, forward, up and right of the camera as MuJoCo sets them up."""
    renderer.update_scene(data, camera=cam)
    c = renderer.scene.camera  # two eyes a small distance apart; the image is drawn from their midpoint
    pos = (np.array(c[0].pos) + np.array(c[1].pos)) / 2
    forward, up = np.array(c[0].forward), np.array(c[0].up)
    return pos, forward, up, np.cross(forward, up)


def project(points, frame, fovy):
    """Normalised image coordinates (-1..1, y up) of world points."""
    pos, forward, up, right = frame
    v = points - pos
    depth = v @ forward
    half = np.tan(np.radians(fovy) / 2)
    return np.column_stack([(v @ right) / (depth * half * PW / PH), (v @ up) / (depth * half)])


def camera(clouds, fovy, renderer, data):
    """A fixed camera that keeps every pose inside FILL of the panel. Across, it centres the arm's
    typical position (median of the per-pose centres), so a brief reach to one side does not push
    the arm off-centre for the rest of the clip; up and down, it centres the whole range."""
    sizes = np.cumsum([0] + [len(c) for c in clouds])
    points = np.concatenate(clouds)
    cam = mujoco.MjvCamera()
    cam.azimuth, cam.elevation = AZIMUTH, ELEVATION
    cam.lookat[:] = (points.min(0) + points.max(0)) / 2
    cam.distance = 0.7
    for _ in range(30):
        frame = view(renderer, data, cam)
        xy = project(points, frame, fovy)
        lo, hi = xy.min(0), xy.max(0)
        mid = [(xy[a:b, 0].min() + xy[a:b, 0].max()) / 2 for a, b in zip(sizes[:-1], sizes[1:])]
        centre = np.array([np.median(mid), (lo[1] + hi[1]) / 2])
        size = max(np.max(np.abs(xy[:, 0] - centre[0])), (hi[1] - lo[1]) / 2)
        scale = cam.distance * np.tan(np.radians(fovy) / 2)
        cam.lookat[:] = cam.lookat + frame[3] * centre[0] * scale * PW / PH + frame[2] * centre[1] * scale
        cam.distance *= size / FILL
    xy = project(points, view(renderer, data, cam), fovy)
    print(f"arm spans x {xy[:, 0].min():.2f}..{xy[:, 0].max():.2f}, y {xy[:, 1].min():.2f}..{xy[:, 1].max():.2f} of -1..1")
    return cam


def font(size, weight="Regular"):
    f = ImageFont.truetype("/System/Library/Fonts/SFNS.ttf", size)
    f.set_variation_by_name(weight)
    return f


def main():
    t, angles, stock, calibrated = simulate()
    window = (t >= START) & (t <= START + SECONDS)
    for name, q in [("stock", stock), ("calibrated", calibrated)]:
        e = 1000 * (q - angles)
        print(f"{name}: whole run {np.sqrt(np.mean(e**2)):.1f} mrad, window {np.sqrt(np.mean(e[window]**2)):.1f} mrad")

    model, visual, servo = render_model()
    adr = [model.jnt_qposadr[model.joint(n).id] for n in NAMES]
    tip = model.site("gripperframe").id
    datas = [mujoco.MjData(model) for _ in ARMS]
    renderer = mujoco.Renderer(model, PH * SS, PW * SS)
    opt = mujoco.MjvOption()
    times = START + np.arange(int(SECONDS * FPS) + 1) / FPS
    series = [angles, stock, calibrated]
    # frame the camera on every pose of all three arms in the window, and find the highest pose
    clouds, top = [], np.zeros(len(times))
    for k, now in enumerate(times):
        for d, q in zip(datas, series):
            d.qpos[adr] = [np.interp(now, t, q[:, j]) for j in range(len(NAMES))]
            mujoco.mj_kinematics(model, d)
            pts = vertices(model, d, visual, step=8)
            top[k] = max(top[k], pts[:, 2].max())
            if k % 3 == 0:
                clouds.append(pts)
    cam = camera(clouds, model.vis.global_.fovy, renderer, datas[0])
    highest = int(np.argmax(top))
    print(f"camera lookat {np.round(cam.lookat, 3)}, distance {cam.distance:.3f}; highest pose at t = {times[highest] - START:.2f} s")
    materials = [model.material(a[0]).id for a in ARMS]
    servo_mat = model.material("servo").id

    f_title, f_head, f_sub = font(40, "Semibold"), font(36, "Semibold"), font(22)
    f_num, f_unit, f_small, f_cap = font(46, "Semibold"), font(22, "Medium"), font(20), font(20)
    ffmpeg = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                               "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-preset", "slow",
                               "-pix_fmt", "yuv420p", "-crf", "18", "-movflags", "+faststart",
                               str(OUT / "so101_three_arms.mp4")], stdin=subprocess.PIPE)
    seg = mujoco.Renderer(model, PH * SS, PW * SS)
    seg.enable_segmentation_rendering()
    arm_geoms = np.array(visual)

    def shot(i, d):
        """Arm i rendered in pose d, and the pixels its own geoms cover."""
        for g in visual:
            model.geom_matid[g] = servo_mat if g in servo else materials[i]
            model.geom_rgba[g] = (*SERVO, 1) if g in servo else (*ARMS[i][2], 1)
        renderer.update_scene(d, camera=cam)
        img = renderer.render().astype(float)
        seg.update_scene(d, camera=cam)
        ids = seg.render()
        return img, (ids[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM)) & np.isin(ids[..., 0], arm_geoms)

    renderer.update_scene(datas[0], camera=cam)
    bg = tuple(int(v) for v in renderer.render()[2, 2])  # match the page to the rendered background
    worst = np.zeros(2)  # largest gripper gap so far, mm
    sq = [np.zeros(2), 0]  # running sum of squared joint errors (rad^2) for stock, calibrated; sample count
    frames = list(times) + [times[-1]] * int(HOLD * FPS)
    for k, now in enumerate(frames):
        for d, q in zip(datas, series):
            d.qpos[adr] = [np.interp(now, t, q[:, j]) for j in range(len(NAMES))]
            mujoco.mj_kinematics(model, d)
        if k < len(times):
            for i in (1, 2):
                sq[0][i - 1] += np.sum((datas[i].qpos[adr] - datas[0].qpos[adr]) ** 2)
            sq[1] += len(NAMES)
        canvas = Image.new("RGB", (W, H), bg)
        draw = ImageDraw.Draw(canvas)
        draw.text((W // 2, 34), "Real SO-101 vs its MuJoCo model, same commands", font=f_title, fill=TEXT, anchor="mt")
        ghost_img, ghost_mask = shot(0, datas[0])
        for i, ((label, sub, rgb), d) in enumerate(zip(ARMS, datas)):
            if i == 0:
                img, mask = ghost_img, ghost_mask
            else:
                img, mask = shot(i, d)
                # the ghost goes under the coloured arm: it only shows where the real arm sticks out
                ghost = (ghost_mask & ~mask)[..., None]
                tint = 0.5 * ghost_img + 0.5 * 225
                img = np.where(ghost, (1 - GHOST_ALPHA) * img + GHOST_ALPHA * tint, img)
            img = Image.fromarray(np.clip(img, 0, 255).astype(np.uint8)).resize((PW, PH), Image.LANCZOS)
            canvas.paste(img, (i * PW, TOP))
            cx = i * PW + PW // 2
            draw.text((cx, 118), label, font=f_head, fill=tuple(int(255 * c) for c in rgb), anchor="mt")
            draw.text((cx, 164), sub, font=f_sub, fill=DIM, anchor="mt")
            if i:
                gap = 1000 * np.linalg.norm(d.site_xpos[tip] - datas[0].site_xpos[tip])
                if k < len(times):
                    worst[i - 1] = max(worst[i - 1], gap)
                rms = np.degrees(np.sqrt(sq[0][i - 1] / max(sq[1], 1)))
                y = TOP + PH + 8
                number = f"{gap:.0f} mm"
                wn = draw.textlength(number, font=f_num)
                wu = draw.textlength("  gripper error", font=f_unit)
                x0 = cx - (wn + wu) / 2
                draw.text((x0, y + 46), number, font=f_num, fill=TEXT, anchor="ls")
                draw.text((x0 + wn, y + 46), "  gripper error", font=f_unit, fill=DIM, anchor="ls")
                draw.text((cx, y + 62), f"worst {worst[i - 1]:.0f} mm    joint error {rms:.1f}° RMS",
                          font=f_small, fill=DIM, anchor="mt")
        draw.text((W // 2, H - 44), "One real run, kept out of every fit.  Ghost = real arm.  "
                                    f"{min(now, times[-1]) - START:4.1f} / {SECONDS:.0f} s",
                  font=f_cap, fill=DIM, anchor="mt")
        ffmpeg.stdin.write(canvas.tobytes())
        if k == highest:
            canvas.save(OUT / "highest_frame.png")
        if k == int(5.8 * FPS):
            canvas.save(OUT / "frame_t5.8.png")
        if k == int(9.8 * FPS):
            canvas.save(OUT / "frame_t9.8.png")
    ffmpeg.stdin.close()
    ffmpeg.wait()
    rms = np.degrees(np.sqrt(sq[0] / sq[1]))
    print(f"window joint RMS: stock {rms[0]:.2f} deg, calibrated {rms[1]:.2f} deg; worst gripper gap {worst.round(1)} mm")
    canvas.save(OUT / "last_frame.png")


if __name__ == "__main__":
    main()
