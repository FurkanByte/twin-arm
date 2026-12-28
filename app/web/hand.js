// TwinArm-5 hand control: the camera tracks one hand (MediaPipe Hand Landmarker, runs in the
// browser) and the arm follows it.
//
// Relative ("clutch") control: when the hand is first seen, its position is tied to where the arm's
// gripper is now; from then on the hand's motion moves the gripper. If the hand leaves the picture
// the arm holds, and it re-anchors when the hand comes back, so moving the hand back to the middle
// of the picture never makes the arm jump.
//
//   hand left / right (mirror view)  ->  arm turns left / right
//   hand up / down                   ->  gripper up / down
//   hand toward / away from camera   ->  gripper forward / back (from the hand's apparent size)
//   hand rotation (like a dial)      ->  wrist roll
//   thumb-index pinch                ->  gripper closes (open hand: gripper open)
//
// The server turns the gripper target into joint angles (IK) and moves the arm through the torque
// limiter, so the same safety rules apply as for any other command.

const MP_VERSION = '1.4.0';
const CDN = `https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@${MP_VERSION}`;
const CDN_MODEL = 'https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task';
const LOCAL = '/static/vendor/mediapipe';

const GAIN = { x: 0.35, y: 0.45, z: 0.40 };    // m per unit: depth ratio, image width, image height
const ROLL_SIGN = 1;                           // hand turned clockwise (as you see it) -> jaws turn clockwise from above
const PINCH = [0.25, 0.85];                    // thumb-index gap / palm size: closed .. open
const SEND_MS = 50;                            // 20 Hz to the server
const STABLE_MS = 500;                         // hand must be seen this long before it takes control
const LOST_MS = 250;                           // hand missing this long -> arm holds

const LINKS = [[0, 1], [1, 2], [2, 3], [3, 4], [0, 5], [5, 6], [6, 7], [7, 8], [5, 9], [9, 10], [10, 11],
  [11, 12], [9, 13], [13, 14], [14, 15], [15, 16], [13, 17], [0, 17], [17, 18], [18, 19], [19, 20]];

// One-Euro filter: smooth when the hand is still, responsive when it moves.
class OneEuro {
  constructor(minCutoff = 1.2, beta = 0.02, dCutoff = 1.0) {
    Object.assign(this, { minCutoff, beta, dCutoff, x: null, dx: 0, t: 0 });
  }
  static a(cut, dt) { const r = 2 * Math.PI * cut * dt; return r / (r + 1); }
  reset() { this.x = null; }
  f(v, t) {
    if (this.x === null) { this.x = v; this.t = t; return v; }
    const dt = Math.max(1e-3, (t - this.t) / 1000);
    this.t = t;
    const dv = (v - this.x) / dt;
    this.dx += OneEuro.a(this.dCutoff, dt) * (dv - this.dx);
    const cut = this.minCutoff + this.beta * Math.abs(this.dx);
    this.x += OneEuro.a(cut, dt) * (v - this.x);
    return this.x;
  }
}

export function setupHand({ send, state }) {
  const $ = (s) => document.querySelector(s);
  const btn = $('#handBtn'), box = $('#handCam'), video = $('#handVideo'), cv = $('#handCanvas');
  const status = $('#handStatus'), info = $('#handInfo');
  const g = cv.getContext('2d');
  let landmarker = null, stream = null, running = false, phase = 'off';
  let seenSince = 0, lastSeen = 0, lastSend = 0, lastVideoTime = -1, anchor = null, gripNow = null;
  const filt = { u: new OneEuro(), v: new OneEuro(), s: new OneEuro(0.8, 0.01), roll: new OneEuro(), grip: new OneEuro(2, 0.05) };

  function show(text, cls = '') {
    status.textContent = text;
    status.className = `hand-status ${cls}`;
    info.textContent = text;
  }

  async function loadLandmarker() {
    let local = false;
    try { local = (await (await fetch('/api/hand')).json()).local; } catch {}
    const base = local ? LOCAL : CDN;
    const { FilesetResolver, HandLandmarker } = await import(`${base}/vision_bundle.mjs`);
    const files = await FilesetResolver.forVisionTasks(`${base}/wasm`);
    const opts = (delegate) => ({
      baseOptions: { modelAssetPath: local ? `${LOCAL}/hand_landmarker.task` : CDN_MODEL, delegate },
      runningMode: 'VIDEO', numHands: 1,
      minHandDetectionConfidence: 0.6, minHandPresenceConfidence: 0.6, minTrackingConfidence: 0.5,
    });
    try { return await HandLandmarker.createFromOptions(files, opts('GPU')); }
    catch { return await HandLandmarker.createFromOptions(files, opts('CPU')); }
  }

  async function start() {
    if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
      box.hidden = false;
      show('Camera needs this page on the computer (localhost) or over HTTPS', 'bad');
      return;
    }
    running = true;
    btn.classList.add('playing');
    btn.textContent = '■ Stop hand control';
    box.hidden = false;
    show('Loading hand tracking…');
    try {
      stream = await navigator.mediaDevices.getUserMedia({ video: { width: 640, height: 480, facingMode: 'user' }, audio: false });
      video.srcObject = stream;
      await video.play();
      if (!landmarker) landmarker = await loadLandmarker();
    } catch (e) {
      show(`Could not start: ${e.message || e}`, 'bad');
      stop();
      box.hidden = false;
      return;
    }
    if (!running) return;
    phase = 'search';
    show('Show your open hand to the camera');
    requestAnimationFrame(tick);
  }

  function stop() {
    running = false;
    phase = 'off';
    anchor = null;
    send({ cmd: 'hand', off: true });
    if (stream) stream.getTracks().forEach((t) => t.stop());
    stream = null;
    btn.classList.remove('playing');
    btn.textContent = '✋ Hand control';
    box.hidden = true;
  }

  btn.onclick = () => (running ? stop() : start());

  function features(lm, aspect) {
    const P = (i) => ({ x: (1 - lm[i].x) * aspect, y: lm[i].y });      // mirrored, square units
    const d = (a, b) => Math.hypot(P(a).x - P(b).x, P(a).y - P(b).y);
    const palm = [0, 5, 9, 13, 17];
    const u = palm.reduce((s, i) => s + (1 - lm[i].x), 0) / palm.length;
    const v = palm.reduce((s, i) => s + lm[i].y, 0) / palm.length;
    const size = (d(0, 5) + d(0, 17) + d(5, 17) + d(0, 9)) / 4;
    const a = P(5), b = P(17);
    const roll = Math.atan2(b.y - a.y, b.x - a.x) * 180 / Math.PI;
    const pinch = d(4, 8) / size;
    const grip = Math.min(1, Math.max(0, (pinch - PINCH[0]) / (PINCH[1] - PINCH[0])));
    return { u, v, size, roll, grip };
  }

  function draw(lm, color) {
    const w = cv.width = video.videoWidth || 640, h = cv.height = video.videoHeight || 480;
    g.clearRect(0, 0, w, h);
    if (!lm) return;
    g.lineWidth = 3; g.strokeStyle = color; g.fillStyle = '#fff';
    g.beginPath();
    for (const [a, b] of LINKS) { g.moveTo((1 - lm[a].x) * w, lm[a].y * h); g.lineTo((1 - lm[b].x) * w, lm[b].y * h); }
    g.stroke();
    for (const p of lm) { g.beginPath(); g.arc((1 - p.x) * w, p.y * h, 3.5, 0, 2 * Math.PI); g.fill(); }
  }

  function unwrap(a, ref) { while (a - ref > 180) a -= 360; while (a - ref < -180) a += 360; return a; }

  function tick() {
    if (!running) return;
    requestAnimationFrame(tick);
    if (video.readyState < 2 || video.currentTime === lastVideoTime) return;
    lastVideoTime = video.currentTime;
    const now = performance.now();
    const res = landmarker.detectForVideo(video, now);
    const lm = res.landmarks && res.landmarks[0];
    const st = state();
    if (!lm) {
      draw(null);
      if (phase === 'track' && now - lastSeen > LOST_MS) {
        phase = 'search'; anchor = null;
        Object.values(filt).forEach((f) => f.reset());
      }
      if (phase === 'search') { seenSince = 0; show('No hand: the arm holds. Show your open hand to the camera'); }
      return;
    }
    lastSeen = now;
    const aspect = (video.videoWidth || 640) / (video.videoHeight || 480);
    const raw = features(lm, aspect);
    const f = {
      u: filt.u.f(raw.u, now), v: filt.v.f(raw.v, now), size: filt.s.f(raw.size, now),
      roll: filt.roll.f(anchor ? unwrap(raw.roll, anchor.roll) : raw.roll, now), grip: filt.grip.f(raw.grip, now),
    };
    if (st && st.stopped) {
      draw(lm, '#e5322b');
      show('STOP is active: press RESUME to use hand control', 'bad');
      anchor = null; phase = 'search'; seenSince = 0;
      return;
    }
    if (phase === 'search') {
      draw(lm, '#f5b81c');
      if (!seenSince) seenSince = now;
      const left = Math.max(0, STABLE_MS - (now - seenSince));
      show(left > 0 ? 'Hand found: hold still…' : 'Hand found');
      if (left > 0) return;
      anchor = { ...f };
      gripNow = f.grip;
      phase = 'track';
      send({ cmd: 'hand', anchor: true, d: [0, 0, 0], roll: 0, grip: f.grip });
      lastSend = now;
      return;
    }
    // tracking
    const hs = st && st.hand;
    const warn = hs && (hs.clamped || hs.err > 3);
    draw(lm, warn ? '#f5b81c' : '#2fb34d');
    gripNow = f.grip;
    show(`Tracking · gripper ${Math.round(gripNow * 100)}% open${warn ? ' · at the edge of reach' : ''}`, warn ? 'warn' : 'ok');
    if (now - lastSend < SEND_MS) return;
    lastSend = now;
    const d = [
      GAIN.x * (1 - anchor.size / f.size),     // bigger hand = closer to the camera = reach forward
      -GAIN.y * (f.u - anchor.u),              // mirror view: hand to your right = arm to its right (-y)
      -GAIN.z * (f.v - anchor.v),              // image y grows downward
    ];
    send({ cmd: 'hand', d, roll: ROLL_SIGN * (f.roll - anchor.roll), grip: f.grip });
  }

  window.addEventListener('beforeunload', () => { if (running) send({ cmd: 'hand', off: true }); });
}
