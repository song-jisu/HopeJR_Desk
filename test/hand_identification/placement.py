"""Show the palm-only CAD outline at the target camera position, then save setup."""
from __future__ import annotations

import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import signal
import threading
import time

import cv2
import numpy as np

from mesh_track import Finger, apply, project, transform
from observe import camera_matrix, dump
from palm import ROS_SRC, URDF, align_patch, load_mesh, sample_patch, visible_patch
from sim_discovery import camera_pose
from rgbd_calibration import ColorGeometry


PAGE = """<!doctype html><html lang="ko"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>HopeJR 카메라 배치</title>
<style>
body{margin:0;background:#101a24;color:#edf4f8;font:16px system-ui}
main{max-width:1080px;margin:2rem auto;padding:0 1rem}
.viewport{overflow:hidden;background:#162531;border-radius:.5rem}
img{width:100%;height:auto;display:block}
.zoomed img{transform:scale(2.5);transform-origin:var(--focus-x,50%) var(--focus-y,50%)}
button{margin-top:1rem;padding:.7rem 1.1rem;color:#172127;background:#ffea65;
border:0;border-radius:.4rem;font:inherit;font-weight:700}
.controls{display:grid;grid-template-columns:repeat(auto-fit,minmax(155px,1fr));gap:.6rem;margin-top:1rem}
.controls label{display:grid;gap:.25rem}.controls input{width:100%}
</style>
<main><h1>HopeJR 카메라 배치</h1>
<p>카메라를 고정한 뒤 아래 조절기로 노란 윤곽을 실제 부품에 맞춘다.</p>
<p id="reference"></p>
<div class="viewport zoomed"><img id="live" alt="노란 윤곽이 겹쳐진 실시간 카메라 화면"></div>
<div class="controls" id="controls"></div>
<button id="zoom" type="button" aria-pressed="true">전체 화면 보기</button>
<button id="save" type="button">깊이로 확인하고 저장</button>
<button id="outline" type="button" hidden>윤곽으로만 저장</button><p id="status" role="status"></p></main>
<script>
const image=document.querySelector('#live'), button=document.querySelector('#save');
const status=document.querySelector('#status');
const viewport=image.parentElement, zoom=document.querySelector('#zoom');
const outline=document.querySelector('#outline');
const fields=[['azimuth','방위각',-180,180,1],['elevation','고도',-80,80,1],
 ['distance','거리 (cm)',22,120,.5],['roll','화면 회전',-180,180,1],
 ['horizontal','화면 좌우 (cm)',-30,30,.2],['vertical','화면 상하 (cm)',-30,30,.2]];
let controls, timer;
function sendAdjustment(){
 return fetch('adjust',{method:'POST',headers:{'Content-Type':'application/json'},
   body:JSON.stringify(Object.fromEntries(Object.entries(controls).map(([k,v])=>[k,+v.value])))});
}
function configure(state) {
 if(controls) return;
 controls=Object.fromEntries(fields.map(([key,name,min,max,step])=>{
   const label=document.createElement('label'), caption=document.createElement('span');
   const slider=document.createElement('input');
   slider.type='range'; Object.assign(slider,{min,max,step,value:state.adjustment[key]});
   slider.oninput=()=>{
     caption.textContent=name+' '+slider.value;
     clearTimeout(timer);
     timer=setTimeout(sendAdjustment,65);
   };
   caption.textContent=name+' '+slider.value;
   label.append(caption,slider); document.querySelector('#controls').append(label);
   return [key,slider];
 }));
}
zoom.onclick=()=>{
  const enlarged=viewport.classList.toggle('zoomed');
  zoom.textContent=enlarged?'전체 화면 보기':'플레이트 2.5배 확대';
  zoom.setAttribute('aria-pressed',String(enlarged));
};
let finished=false;
async function refresh(){
  try {
    const state=await (await fetch('state', {cache:'no-store'})).json();
    configure(state);
    const fmt=p=>p[0].toFixed(0)+'° / '+p[1].toFixed(0)+'° / '+p[2].toFixed(1)+' cm';
    document.querySelector('#reference').textContent='초기 기준 '+fmt(state.reference)+
      '  ·  현재 추정 '+fmt(state.estimate);
    status.textContent=state.status;
    viewport.style.setProperty('--focus-x',state.focus[0]+'%');
    viewport.style.setProperty('--focus-y',state.focus[1]+'%');
    finished=state.saved;
    if(!finished) image.src='frame.jpg?'+Date.now();
    if(finished) button.disabled=true;
    outline.hidden=!state.can_save_outline || finished;
  } catch { if(!finished) status.textContent='카메라 서버 연결이 종료됐다.'; }
  if(!finished) setTimeout(refresh,120);
}
async function save(path){
 if(!controls) return;
 clearTimeout(timer);
 if((await sendAdjustment()).ok) await fetch(path,{method:'POST'});
}
button.onclick=()=>save('save');
outline.onclick=()=>save('save-outline');
window.addEventListener('keydown',e=>{
  if(e.key==='Enter' && !e.target.closest?.('button') && !finished) button.click();
});
refresh();
</script></html>"""


class Preview:
    def __init__(self, port, adjustment=None):
        self.focus = (50, 50)
        self.adjustment = adjustment or dict(azimuth=35, elevation=0, distance=65,
                                             roll=0, horizontal=0, vertical=0)
        self.reference = [self.adjustment[key] for key in ("azimuth", "elevation", "distance")]
        self.estimate = self.reference
        self.can_save_outline = False
        self.outline_requested = False
        self.frame = b""
        self.status = "카메라 준비 중"
        self.saved = False
        self.save = threading.Event()
        preview = self

        class Handler(BaseHTTPRequestHandler):
            def respond(self, status, body, kind):
                self.send_response(status)
                self.send_header("Content-Type", kind)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def do_GET(self):
                path = self.path.partition("?")[0]
                if path == "/":
                    self.respond(200, PAGE.encode(), "text/html; charset=utf-8")
                elif path == "/state":
                    body = json.dumps({"status": preview.status, "saved": preview.saved,
                                       "focus": preview.focus, "adjustment": preview.adjustment,
                                       "reference": preview.reference, "estimate": preview.estimate,
                                       "can_save_outline": preview.can_save_outline}).encode()
                    self.respond(200, body, "application/json")
                elif path == "/frame.jpg" and preview.frame:
                    self.respond(200, preview.frame, "image/jpeg")
                else:
                    self.respond(404, b"", "text/plain")

            def do_POST(self):
                if self.path == "/adjust" and not preview.saved:
                    bounds = {"azimuth": (-180, 180), "elevation": (-80, 80),
                              "distance": (22, 120), "roll": (-180, 180),
                              "horizontal": (-30, 30), "vertical": (-30, 30)}
                    try:
                        size = int(self.headers["Content-Length"])
                        if not 0 < size <= 1024:
                            raise ValueError
                        values = json.loads(self.rfile.read(size))
                        if set(values) != set(bounds):
                            raise ValueError
                        new = {key: float(values[key]) for key in bounds}
                        if not all(lo <= new[key] <= hi for key, (lo, hi) in bounds.items()):
                            raise ValueError
                        preview.adjustment = new
                    except (ValueError, TypeError, KeyError):
                        self.respond(400, b"", "text/plain")
                    else:
                        self.respond(202, b"", "text/plain")
                elif not preview.saved and (self.path == "/save" or
                     (self.path == "/save-outline" and preview.can_save_outline)):
                    preview.outline_requested = self.path == "/save-outline"
                    preview.save.set()
                    self.respond(202, b"", "text/plain")
                else:
                    self.respond(404, b"", "text/plain")

            def log_message(self, *_):
                pass

        self.server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()


def silhouette(mesh, pose, matrix, distortion, shape):
    points = apply(mesh.reshape(-1, 3), pose)
    if (points[:, 2] <= 0).any():
        raise ValueError("target palm is behind the camera")
    projected = np.rint(project(points, matrix, distortion)).astype(np.int32).reshape(-1, 3, 2)
    mask = np.zeros(shape, np.uint8)
    for triangle in projected:
        cv2.fillConvexPoly(mask, triangle, 255, lineType=cv2.LINE_8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        raise ValueError("palm outline is out of frame")
    return mask, contours


def palm_plate(mesh):
    # The palm-side plate is a separate shell inside hand.stl, in body coordinates.
    vertices, inverse = np.unique(np.round(mesh.reshape(-1, 3), 7), axis=0, return_inverse=True)
    faces = inverse.reshape(-1, 3)
    parent = list(range(len(vertices)))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for a, b, c in faces.tolist():
        parent[root(b)] = root(a)
        parent[root(c)] = root(a)
    labels = np.array([root(i) for i in range(len(vertices))])
    candidates = []
    for label in np.unique(labels):
        points = vertices[labels == label]
        size = np.ptp(points, axis=0)
        if points[:, 0].min() > .015 and size[0] < .020 and min(size[1:]) > .050:
            candidates.append(label)
    if len(candidates) != 1:
        raise ValueError("Could not identify the thin palm shell in hand.stl; try --part housing.")
    return mesh[labels[faces[:, 0]] == candidates[0]]


def workspace(pose, matrix, distortion, shape):
    finger = Finger("middle")
    cloud = np.concatenate([finger.points([mcp, spread, pip, dip], pose)
                            for mcp in (0, 25, 50) for spread in (-8, 8)
                            for pip in (0, 35, 70, 105) for dip in (0, 35, 70, 105)])
    pixels = project(cloud, matrix, distortion)
    limit = np.array(shape[::-1]) - 1
    x0, y0 = np.clip(np.floor(pixels.min(axis=0) - 12), 0, limit).astype(int)
    x1, y1 = np.clip(np.ceil(pixels.max(axis=0) + 12), 0, limit).astype(int)
    return [[int(x0), int(y0)], [int(x1), int(y0)], [int(x1), int(y1)], [int(x0), int(y1)]]


def refine(mesh, target, mask, depth, matrix, distortion):
    target_r, target_t = target[:3, :3], target[:3, 3]
    model = sample_patch(mesh, (mesh.min(axis=(0, 1)), mesh.max(axis=(0, 1))), 1500)
    model = visible_patch(model, target_r, target_t, matrix, distortion)
    camera_model = apply(model, target)
    xz = camera_model[:, 2]
    # Interior mask avoids mixing foreground tubes and background at the shell edge.
    inner = cv2.erode(mask, np.ones((5, 5), np.uint8)) > 0
    valid = inner & (depth > 0)
    count, total = int(valid.sum()), int(inner.sum())
    if count < 45:
        return None, f"윤곽 안 유효 깊이 {count}/{total}픽셀 (최소 45). 플레이트의 깊이가 거의 잡히지 않는다."
    expected = float(np.median(xz))
    measured = float(np.median(depth[valid]))
    offset = measured - expected
    if abs(offset) <= .06:
        target_t = target_t + np.array([0., 0., offset])
        xz = xz + offset
    eligible = valid & (depth >= xz.min() - .035) & (depth <= xz.max() + .035)
    y, x = np.where(eligible)
    stride = max(1, (len(y) + 2999) // 3000)
    y, x = y[::stride], x[::stride]
    if len(y) < 45:
        return None, (f"유효 깊이 {count}/{total}픽셀. 플레이트 예상 깊이 {expected*100:.1f} cm, "
                      f"윤곽 안 측정 중앙값 {measured*100:.1f} cm. 거리와 배경 겹침을 확인한다.")
    rays = cv2.undistortPoints(np.column_stack((x, y)).astype(float), matrix, distortion).reshape(-1, 2)
    z = depth[y, x]
    cloud = np.column_stack((rays * z[:, None], z))
    fit = align_patch(model, cloud, target_r, target_t, .012, 45, .45)
    if fit is not None and np.linalg.norm(fit[1] - target[:3, 3]) > .07:
        fit = None
    return fit, (f"유효 깊이 {count}/{total}픽셀 중 정합 후보 {int(eligible.sum())}픽셀. "
                 "깊이는 잡혔지만 플레이트의 모양이나 방향을 맞추지 못했다.")


def combine_depth(frames):
    # Ignore missing returns while requiring two measurements per retained pixel.
    depth = np.stack(frames)
    valid = depth > 0
    count = valid.sum(axis=0)
    ordered = np.sort(np.where(valid, depth, np.inf), axis=0)
    middle = ((count - 1).clip(min=0) // 2)[None, ...]
    return np.where(count >= 2, np.take_along_axis(ordered, middle, axis=0)[0], 0)


def annotated(image, contours, status):
    result = image.copy()
    cv2.drawContours(result, contours, -1, (0, 10, 10), 6, cv2.LINE_AA)
    cv2.drawContours(result, contours, -1, (101, 234, 255), 2, cv2.LINE_AA)
    cv2.putText(result, status, (14, 28), cv2.FONT_HERSHEY_SIMPLEX, .57,
                (101, 234, 255), 2, cv2.LINE_AA)
    return result


def adjusted_pose(adjustment):
    distance = adjustment["distance"] / 100
    pose, camera = camera_pose(adjustment["azimuth"], adjustment["elevation"], distance)
    look_at = np.asarray(camera) + distance * pose[2, :3]
    roll = cv2.Rodrigues(np.array([0., 0., np.radians(adjustment["roll"])]))[0]
    offset = np.array([adjustment["horizontal"], adjustment["vertical"], 0.]) / 100
    return transform(roll @ pose[:3, :3], roll @ pose[:3, 3] + offset), look_at


def camera_location(rotation, translation, look_at):
    camera = -rotation.T @ translation
    x, y, z = camera - look_at
    return camera.tolist(), float(np.degrees(np.arctan2(x, -y))), float(
        np.degrees(np.arctan2(z, np.hypot(x, y)))), float(np.linalg.norm([x, y, z]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path, nargs="?", help="new setup JSON; defaults to runs/")
    parser.add_argument("--view", default="A")
    parser.add_argument("--azimuth", type=float, default=35)
    parser.add_argument("--elevation", type=float, default=0)
    parser.add_argument("--distance", type=float, default=.65)
    parser.add_argument("--rgb-hd", action="store_true")
    parser.add_argument("--part", choices=("plate", "housing"), default="plate")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--outline-only", action="store_true",
                        help="save the visually aligned target pose as an unverified seed")
    parser.add_argument("--preview", type=Path, help="write an offline outline PNG and exit")
    args = parser.parse_args()
    if args.out is None:
        args.out = Path(__file__).resolve().parent / "runs" / f"placement_{time.time_ns()}.json"
    if not np.isfinite([args.azimuth, args.elevation, args.distance]).all() or args.distance <= 0 or abs(args.elevation) >= 89:
        parser.error("use finite camera parameters, positive distance and elevation inside ±89 degrees")
    adjustment = dict(azimuth=args.azimuth, elevation=args.elevation, distance=args.distance * 100,
                      roll=0, horizontal=0, vertical=0)
    target, look_at = adjusted_pose(adjustment)
    mesh = load_mesh(URDF, ROS_SRC, "hand_hand", .001)
    if args.part == "plate":
        mesh = palm_plate(mesh)
    width, height = (1280, 720) if args.rgb_hd else (848, 480)
    if args.preview:
        matrix = np.array([[590, 0, width/2], [0, 590, height/2], [0, 0, 1.]])
        _, contours = silhouette(mesh, target, matrix, np.zeros(5), (height, width))
        image = annotated(np.full((height, width, 3), (40, 29, 21), np.uint8), contours,
                          f"OFFLINE PREVIEW | palm {args.part} | illustrative intrinsics")
        args.preview.parent.mkdir(parents=True, exist_ok=True)
        if not cv2.imwrite(str(args.preview), image):
            parser.error("could not save preview")
        return
    if args.out.exists():
        parser.error(f"setup file already exists: {args.out}")
    try:
        import pyrealsense2 as rs
    except ImportError:
        parser.exit(1, "Install pyrealsense2 on the camera host.\n")
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_stream(rs.stream.depth, 848, 480, rs.format.z16, 30)
    cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, 30)
    profile = pipe.start(cfg)
    preview = None
    try:
        scale = profile.get_device().first_depth_sensor().get_depth_scale()
        intr = profile.get_stream(rs.stream.color).as_video_stream_profile().intrinsics
        geometry = ColorGeometry(rs, intr)
        matrix, coeffs = camera_matrix(geometry.metadata)
        mask, contours = silhouette(mesh, target, matrix, coeffs, (height, width))
        align = rs.align(rs.stream.color)
        preview = Preview(args.port, adjustment)
        x, y, w, h = cv2.boundingRect(np.concatenate(contours))
        preview.focus = (100 * (x + w / 2) / width, 100 * (y + h / 2) / height)
        preview.status = "윤곽을 조절한 뒤 깊이로 확인하고 저장한다."
        preview.can_save_outline = args.outline_only
        recent_depth = deque(maxlen=7)
        rendered = None
        print(f"Open http://127.0.0.1:{preview.server.server_port} on the camera host.", flush=True)
        while True:
            frames = align.process(pipe.wait_for_frames())
            color, depth = frames.get_color_frame(), frames.get_depth_frame()
            if not color or not depth:
                continue
            image = geometry.rectify(np.asanyarray(color.get_data()))
            change = preview.adjustment
            if rendered is not change:
                new_target, look_at = adjusted_pose(change)
                try:
                    mask, contours = silhouette(mesh, new_target, matrix, coeffs, (height, width))
                except ValueError:
                    mask, contours = None, []
                target = new_target
                rendered = change
                _, az, el, dist = camera_location(target[:3, :3], target[:3, 3], look_at)
                preview.estimate = (az, el, dist * 100)
                preview.status = "윤곽을 조절한 뒤 깊이로 확인하고 저장한다."
            if not args.outline_only:
                depth_image = geometry.rectify(np.asanyarray(depth.get_data()), depth=True)
                recent_depth.append(depth_image.copy())
            ok, jpg = cv2.imencode(".jpg", annotated(image, contours, "HopeJR | PALM PLACEMENT"))
            if ok:
                preview.frame = jpg.tobytes()
            if not preview.save.is_set() or rendered is not preview.adjustment:
                continue
            preview.save.clear()
            if mask is None:
                preview.status = "윤곽이 화면 밖에 있다. 좌우와 상하 위치를 조절한다."
                continue
            outline_only = args.outline_only or preview.outline_requested
            if outline_only:
                rotation, translation = target[:3, :3], target[:3, 3]
                fraction, residual = None, None
            else:
                preview.status = "최근 깊이 프레임으로 플레이트를 정합하는 중이다."
                fit, reason = refine(mesh, target, mask, combine_depth(recent_depth) * scale, matrix, coeffs)
                if fit is None:
                    preview.status = reason
                    preview.can_save_outline = True
                    print(reason, flush=True)
                    continue
                rotation, translation, fraction, residual = fit
            pose = transform(rotation, translation)
            xyz, azimuth, elevation, distance = camera_location(rotation, translation, look_at)
            preview.estimate = (azimuth, elevation, distance * 100)
            args.out.parent.mkdir(parents=True, exist_ok=True)
            config = {"views": {args.view: {
                "body_rvec": cv2.Rodrigues(rotation)[0][:, 0].tolist(),
                "body_translation_m": translation.tolist(),
                "workspace_px": workspace(pose, matrix, coeffs, (height, width)),
                "initial_angles_deg": [0, 0, 5, 5],
                "camera_setup": {"azimuth_deg": azimuth, "elevation_deg": elevation,
                                 "distance_m": distance, "rgb_hd": args.rgb_hd,
                                 "reference_placement": {"azimuth_deg": args.azimuth,
                                                         "elevation_deg": args.elevation,
                                                         "distance_m": args.distance},
                                 "outline_part": args.part,
                                 "palm_inlier_fraction": fraction,
                                 "pose_source": "outline_only" if outline_only else "depth_fit",
                                 "palm_rmse_mm": None if residual is None else residual * 1000,
                                 "actual_camera_xyz_body_m": xyz}}}}
            with args.out.open("x") as handle:
                json.dump(config, handle, indent=2)
            preview.saved = True
            preview.status = "카메라 배치를 저장했다. 이제 중지의 시작 자세를 맞춘다."
            quality = "outline only, unverified pose" if residual is None else f"{residual * 1000:.1f} mm palm residual"
            print(f"Saved {args.out} ({quality}). Set the finger start pose now.")
            threading.Event().wait(.7)
            return
    finally:
        try:
            if preview is not None:
                preview.close()
        finally:
            pipe.stop()


if __name__ == "__main__":
    if hasattr(signal, "SIGBREAK"):
        signal.signal(signal.SIGBREAK, signal.default_int_handler)
    main()
