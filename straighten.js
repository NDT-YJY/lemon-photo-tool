// 수직·수평 자동 맞춤 (Upright)
// 선 검출·소실점 계산은 cafe-construction-poster의 photo-level.js / photo-geometry.js
// (LightCraft upright.rs · transform.rs · homography.rs 이식본)을 바탕으로 수정했다.
// Copyright (c) 2026 ArtCraft Team and the LightCraft contributors
// MIT — third-party/lightcraft/LICENSE-MIT.txt
//
// 바뀐 점 (더 자동으로 잘 잡도록)
//  - 수직선 두 개(짝)가 아니라 같은 소실점에 모이는 수직선 전체로 소실점을 다시 계산 → 흔들림 감소
//  - 기울기(roll)와 세로 원근(pitch)을 분리해서 계산 → 기울기는 항상 완전히, 원근은 강도 조절 가능
//  - 많이 잘리는 사진은 원근 강도를 자동으로 줄여서라도 맞춤 (실패 대신 부분 보정)
//  - 수직선이 부족하면 수직 회전 → 수평 회전 순으로 대체, 분석 해상도 두 단계
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.Straighten = factory();
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';
  const F = 1.45;              // 가상 초점거리 (긴 변 절반 단위, 폰 기본 카메라 ≈ 26mm)
  const D = Math.PI / 180;
  const MIN_KEEP = 0.62;       // 자동 보정 후 최소로 남길 화면 면적
  const MAX_ROLL = 15, MAX_PITCH = 42;   // 큰 원근은 autoStrength가 강도를 줄여서 적용
  const ID = [1, 0, 0, 0, 1, 0, 0, 0, 1];

  /* ---------- 행렬 ---------- */
  function mul(a, b) {
    const r = Array(9).fill(0);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) for (let k = 0; k < 3; k++) r[i * 3 + j] += a[i * 3 + k] * b[k * 3 + j];
    return r;
  }
  function apply(m, x, y) { const w = m[6] * x + m[7] * y + m[8]; return [(m[0] * x + m[1] * y + m[2]) / w, (m[3] * x + m[4] * y + m[5]) / w]; }
  function inverse(m) {
    const c0 = m[4] * m[8] - m[5] * m[7], c1 = m[5] * m[6] - m[3] * m[8], c2 = m[3] * m[7] - m[4] * m[6];
    const det = m[0] * c0 + m[1] * c1 + m[2] * c2;
    if (!Number.isFinite(det) || Math.abs(det) < 1e-12) throw new Error('singular');
    return [c0, m[2] * m[7] - m[1] * m[8], m[1] * m[5] - m[2] * m[4], c1, m[0] * m[8] - m[2] * m[6], m[2] * m[3] - m[0] * m[5], c2, m[1] * m[6] - m[0] * m[7], m[0] * m[4] - m[1] * m[3]].map(x => x / det);
  }
  // 사진 중심이 중심에 남고 중심 부근 배율이 1이 되도록 정규화
  function recentre(h) {
    const o = apply(h, 0, 0), t = mul([1, 0, -o[0], 0, 1, -o[1], 0, 0, 1], h);
    const e = 1e-4, px = apply(t, e, 0), py = apply(t, 0, e);
    const det = Math.abs((px[0] * py[1] - px[1] * py[0]) / (e * e));
    const s = det > 1e-12 ? 1 / Math.sqrt(det) : 1;
    return mul([s, 0, 0, 0, s, 0, 0, 0, 1], t);
  }
  const rotZ = a => { const c = Math.cos(a), s = Math.sin(a); return [c, -s, 0, s, c, 0, 0, 0, 1]; };
  const rotX = a => { const c = Math.cos(a), s = Math.sin(a); return [1, 0, 0, 0, c, -s, 0, s, c]; };
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const len = s => Math.hypot(s.b[0] - s.a[0], s.b[1] - s.a[1]);
  function lineOf(s) { const l = cross([s.a[0], s.a[1], 1], [s.b[0], s.b[1], 1]), n = Math.hypot(l[0], l[1]); return l.map(x => x / n); }

  /* ---------- 선 검출 (LightCraft detect_segments 이식본) ---------- */
  function luminance(data, width, height, limit) {
    const scale = Math.min(1, limit / Math.max(width, height));
    const w = Math.max(1, Math.round(width * scale)), h = Math.max(1, Math.round(height * scale));
    const lum = new Float32Array(w * h), temp = new Float32Array(w * h), out = new Float32Array(w * h);
    for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
      const p = (Math.min(height - 1, Math.floor((y + 0.5) * height / h)) * width + Math.min(width - 1, Math.floor((x + 0.5) * width / w))) * 4;
      lum[y * w + x] = (data[p] * 0.2126 + data[p + 1] * 0.7152 + data[p + 2] * 0.0722) / 255;
    }
    let kernel = [], sum = 0;
    for (let k = -3; k <= 3; k++) { const v = Math.exp(-k * k / (2 * 0.8 * 0.8)); kernel.push(v); sum += v; }
    kernel = kernel.map(v => v / sum);
    for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
      let v = 0; for (let d = -3; d <= 3; d++) v += lum[y * w + Math.max(0, Math.min(w - 1, x + d))] * kernel[d + 3];
      temp[y * w + x] = v;
    }
    for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
      let v = 0; for (let d = -3; d <= 3; d++) v += temp[Math.max(0, Math.min(h - 1, y + d)) * w + x] * kernel[d + 3];
      out[y * w + x] = v;
    }
    return { data: out, width: w, height: h };
  }
  function segments(image) {
    const w = image.width, h = image.height, img = image.data, n = w * h;
    if (w < 16 || h < 16) return [];
    const mag = new Float32Array(n), ang = new Float32Array(n), sorted = [];
    const at = (x, y) => img[y * w + x];
    for (let y = 1; y < h - 1; y++) for (let x = 1; x < w - 1; x++) {
      const gx = at(x + 1, y - 1) + 2 * at(x + 1, y) + at(x + 1, y + 1) - at(x - 1, y - 1) - 2 * at(x - 1, y) - at(x - 1, y + 1);
      const gy = at(x - 1, y + 1) + 2 * at(x, y + 1) + at(x + 1, y + 1) - at(x - 1, y - 1) - 2 * at(x, y - 1) - at(x + 1, y - 1);
      const i = y * w + x, m = Math.hypot(gx, gy) / 8;
      mag[i] = m; ang[i] = ((Math.atan2(gy, gx) + Math.PI / 2) % Math.PI + Math.PI) % Math.PI;
      if (m > 1e-4) sorted.push(m);
    }
    if (sorted.length < 32) return [];
    sorted.sort((a, b) => a - b);
    const threshold = Math.max(0.008, sorted[Math.floor(sorted.length * 0.9)] * 0.35), order = [];
    for (let j = 0; j < n; j++) if (mag[j] > threshold) order.push(j);
    order.sort((a, b) => mag[b] - mag[a]);
    const used = new Uint8Array(n), out = [], tolerance = Math.PI / 8, minLength = 0.035 * Math.max(w, h);
    for (const seed of order) {
      if (used[seed]) continue;
      used[seed] = 1;
      const stack = [seed], region = [seed];
      let sc = Math.cos(2 * ang[seed]), ss = Math.sin(2 * ang[seed]);
      while (stack.length) {
        const index = stack.pop(), x = index % w, y = (index / w) | 0, angle = Math.atan2(ss, sc) / 2;
        for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
          if (!dx && !dy) continue;
          const nx = x + dx, ny = y + dy;
          if (nx < 1 || ny < 1 || nx >= w - 1 || ny >= h - 1) continue;
          const k = ny * w + nx;
          if (used[k] || mag[k] <= threshold) continue;
          let delta = Math.abs(ang[k] - angle) % Math.PI;
          if (delta > Math.PI / 2) delta = Math.PI - delta;
          if (delta > tolerance) continue;
          used[k] = 1; region.push(k); stack.push(k); sc += Math.cos(2 * ang[k]); ss += Math.sin(2 * ang[k]);
        }
      }
      if (region.length < 12) continue;
      let sw = 0, mx = 0, my = 0, sxx = 0, syy = 0, sxy = 0;
      for (const i of region) { const wt = mag[i]; sw += wt; mx += wt * (i % w); my += wt * ((i / w) | 0); }
      mx /= sw; my /= sw;
      for (const i of region) { const wt = mag[i], dx = i % w - mx, dy = ((i / w) | 0) - my; sxx += wt * dx * dx; syy += wt * dy * dy; sxy += wt * dx * dy; }
      const theta = 0.5 * Math.atan2(2 * sxy, sxx - syy), ux = Math.cos(theta), uy = Math.sin(theta);
      let lo = Infinity, hi = -Infinity, wlo = Infinity, whi = -Infinity;
      for (const i of region) {
        const dx = i % w - mx, dy = ((i / w) | 0) - my, t = dx * ux + dy * uy, s = -dx * uy + dy * ux;
        lo = Math.min(lo, t); hi = Math.max(hi, t); wlo = Math.min(wlo, s); whi = Math.max(whi, s);
      }
      if (hi - lo < minLength || (hi - lo) / Math.max(1, whi - wlo) < 5) continue;
      out.push({ a: [mx + 0.5 + ux * lo, my + 0.5 + uy * lo], b: [mx + 0.5 + ux * hi, my + 0.5 + uy * hi] });
    }
    return out;
  }

  /* ---------- 소실점 ---------- */
  // 길이 가중 최소제곱 (LightCraft refine_vp / smallest_eigvec 이식본, Jacobi 고유값)
  function vanishingPoint(segs) {
    const a = Array(9).fill(0), v = ID.slice();
    for (const s of segs) { const l = lineOf(s), w = len(s); for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) a[i * 3 + j] += w * l[i] * l[j]; }
    for (let step = 0; step < 60; step++) {
      let p = 0, q = 1;
      for (const [pp, qq] of [[0, 2], [1, 2]]) if (Math.abs(a[pp * 3 + qq]) > Math.abs(a[p * 3 + q])) { p = pp; q = qq; }
      if (Math.abs(a[p * 3 + q]) < 1e-14) break;
      const theta = (a[q * 3 + q] - a[p * 3 + p]) / (2 * a[p * 3 + q]);
      const t = theta === 0 ? 1 : Math.sign(theta) / (Math.abs(theta) + Math.sqrt(theta * theta + 1)), c = 1 / Math.sqrt(1 + t * t), sn = t * c;
      for (let k = 0; k < 3; k++) { const ap = a[k * 3 + p], aq = a[k * 3 + q]; a[k * 3 + p] = c * ap - sn * aq; a[k * 3 + q] = sn * ap + c * aq; }
      for (let m = 0; m < 3; m++) { const bp = a[p * 3 + m], bq = a[q * 3 + m]; a[p * 3 + m] = c * bp - sn * bq; a[q * 3 + m] = sn * bp + c * bq; }
      for (let k = 0; k < 3; k++) { const vp = v[k * 3 + p], vq = v[k * 3 + q]; v[k * 3 + p] = c * vp - sn * vq; v[k * 3 + q] = sn * vp + c * vq; }
    }
    const idx = [0, 1, 2].sort((i, j) => a[i * 3 + i] - a[j * 3 + j])[0];
    const r = [v[idx], v[3 + idx], v[6 + idx]], n = Math.hypot(...r);
    return r.map(x => x / n);
  }
  // 선분의 방향과 (선분 중점 → 소실점) 방향 사이 각도
  function vpError(s, v) {
    const mx = (s.a[0] + s.b[0]) / 2, my = (s.a[1] + s.b[1]) / 2, dx = v[0] - mx * v[2], dy = v[1] - my * v[2];
    return Math.acos(Math.min(1, Math.abs((dx * (s.b[0] - s.a[0]) + dy * (s.b[1] - s.a[1])) / (Math.hypot(dx, dy) * len(s) || 1))));
  }
  // 같은 모서리를 이루는 겹친 선(문틀 양쪽 테두리 등)은 하나로 센다
  function distinct(lines) {
    const out = [];
    for (const s of lines.slice().sort((a, b) => len(b) - len(a))) {
      const mid = [(s.a[0] + s.b[0]) / 2, (s.a[1] + s.b[1]) / 2], l = lineOf(s);
      if (!out.some(t => { const o = lineOf(t); return Math.abs(l[0] * o[0] + l[1] * o[1]) > Math.cos(1.5 * D) && Math.abs(o[0] * mid[0] + o[1] * mid[1] + o[2]) < 0.03; })) out.push(s);
    }
    return out;
  }
  function verticalConsensus(lines, rx) {
    const set = lines.filter(s => Math.atan2(Math.abs(s.b[0] - s.a[0]), Math.abs(s.b[1] - s.a[1])) < 30 * D)
      .sort((a, b) => len(b) - len(a)).slice(0, 120);
    if (set.length < 3) return null;
    const thr = 1.5 * D, top = Math.min(50, set.length);
    let best = null, score = -1;
    for (let i = 0; i < top; i++) for (let j = i + 1; j < top; j++) {
      const v = cross(lineOf(set[i]), lineOf(set[j]));
      if (Math.hypot(...v) < 1e-8) continue;
      let sc = 0; for (const s of set) if (vpError(s, v) < thr) sc += len(s);
      if (sc > score) { score = sc; best = v; }
    }
    if (!best) return null;
    let inl = set.filter(s => vpError(s, best) < thr * 1.5), vp = best;
    for (let k = 0; k < 3 && inl.length >= 2; k++) {          // 모든 지지선으로 다시 계산
      vp = vanishingPoint(inl);
      inl = set.filter(s => vpError(s, vp) < thr * 1.5);
    }
    if (inl.length < 2) return null;
    const total = inl.reduce((t, s) => t + len(s), 0), all = set.reduce((t, s) => t + len(s), 0);
    const xs = inl.map(s => (s.a[0] + s.b[0]) / 2);
    const spread = Math.max(...xs) - Math.min(...xs);
    const far = Math.abs(vp[2]) < 1e-9 || Math.hypot(vp[0] / vp[2], vp[1] / vp[2]) >= 1.6;
    const nDistinct = distinct(inl).length;
    const reliable = nDistinct >= 3 && total >= 0.45 && total >= all * 0.5 && spread >= 0.4 * rx && far;
    return { vp, inliers: inl, distinct: nDistinct, total, support: all ? total / all : 0, spread, reliable };
  }
  // 회전만으로 맞출 때: 길이 가중 중앙값 각도 (LightCraft level_angle 이식본)
  function median(values) {
    const s = values.slice().sort((a, b) => a.angle - b.angle), total = s.reduce((t, v) => t + v.weight, 0);
    let acc = 0; for (const v of s) { acc += v.weight; if (acc >= total / 2) return v.angle; }
    return 0;
  }
  function family(lines, vertical, width, height, maxAngle) {
    const values = [];
    for (const s of lines) {
      const dx = s.b[0] - s.a[0], dy = s.b[1] - s.a[1];
      let angle = Math.atan2(dy, dx) / D;
      if (vertical) angle -= 90;
      while (angle > 90) angle -= 180; while (angle < -90) angle += 180;
      if (Math.abs(angle) > maxAngle) continue;
      values.push({ angle, weight: Math.hypot(dx, dy), across: vertical ? (s.a[0] + s.b[0]) / 2 : (s.a[1] + s.b[1]) / 2 });
    }
    if (values.length < 3) return null;
    const m = median(values), inl = values.filter(v => Math.abs(v.angle - m) <= 1.5);
    const weight = inl.reduce((t, v) => t + v.weight, 0), total = values.reduce((t, v) => t + v.weight, 0);
    const span = Math.max(...inl.map(v => v.across)) - Math.min(...inl.map(v => v.across));
    if (inl.length < 3 || weight < Math.max(width, height) * 0.45 || weight < total * 0.55 || span < (vertical ? width : height) * 0.2) return null;
    return { roll: -median(inl), count: inl.length };
  }

  /* ---------- 분석 ---------- */
  function analyzeAt(data, width, height, limit) {
    const image = luminance(data, width, height, limit), segs = segments(image);
    const iw = image.width, ih = image.height, half = Math.max(iw, ih) / 2, rx = iw / 2 / half;
    const centred = segs.map(s => ({ a: [(s.a[0] - iw / 2) / half, (s.a[1] - ih / 2) / half], b: [(s.b[0] - iw / 2) / half, (s.b[1] - ih / 2) / half] }));
    const V = verticalConsensus(centred, rx);
    if (V && V.reliable) {
      let d = [V.vp[0] / F, V.vp[1] / F, V.vp[2]];
      const n = Math.hypot(...d); d = d.map(x => x / n);
      if (d[1] < 0) d = d.map(x => -x);
      const roll = Math.atan2(d[0], d[1]) / D, pitch = Math.atan2(-d[2], Math.hypot(d[0], d[1])) / D;
      if (Math.abs(roll) <= MAX_ROLL && Math.abs(pitch) <= MAX_PITCH)
        return { ok: true, mode: 'upright', roll, pitch, lines: V.distinct, resolution: limit };
    }
    const fv = family(segs, true, iw, ih, 15), fh = fv ? null : family(segs, false, iw, ih, 10);
    const f = fv || fh;
    if (f && Math.abs(f.roll) <= MAX_ROLL) return { ok: true, mode: fv ? 'rotate-v' : 'rotate-h', roll: f.roll, pitch: 0, lines: f.count, resolution: limit };
    return { ok: false, mode: 'none', roll: 0, pitch: 0, lines: segs.length, resolution: limit };
  }
  // data: RGBA (ImageData.data). 반환 결과는 JSON으로 저장 가능.
  function analyze(data, width, height) {
    let r = analyzeAt(data, width, height, 900);
    if (!r.ok || r.mode !== 'upright') {
      const r2 = analyzeAt(data, width, height, 1300);
      if (r2.ok && (!r.ok || r2.mode === 'upright')) r = r2;
    }
    if (r.ok && Math.abs(r.roll) < 0.2 && Math.abs(r.pitch) < 0.6) r.already = true;
    r.strength = r.ok ? autoStrength(r, width, height) : 0;
    return r;
  }

  /* ---------- 변환 ---------- */
  // 원본(중심 좌표, 긴 변 절반 = 1) → 결과 좌표
  function matrix(res, strength, fine) {
    const K = [F, 0, 0, 0, F, 0, 0, 0, 1], Ki = [1 / F, 0, 0, 0, 1 / F, 0, 0, 0, 1];
    const roll = (res && res.ok ? res.roll : 0) * D, pitch = (res && res.ok ? res.pitch : 0) * D * (strength == null ? 1 : strength);
    let h = recentre(mul(K, mul(rotX(pitch), mul(rotZ(roll), Ki))));
    if (fine) h = mul(rotZ(fine * D), h);
    return h;
  }
  // 원본 비율을 유지하며 빈 여백 없이 들어가는 확대 배율
  function framing(h, width, height) {
    const inv = inverse(h), long = Math.max(width, height), rx = width / long, ry = height / long;
    const corners = [[-rx, -ry], [rx, -ry], [rx, ry], [-rx, ry]];
    if (corners.some(p => h[6] * p[0] + h[7] * p[1] + h[8] <= 0.1)) return { zoom: Infinity, retained: 0 };
    const fits = z => corners.every(p => {
      const x = p[0] / z, y = p[1] / z;
      if (inv[6] * x + inv[7] * y + inv[8] <= 1e-8) return false;
      const q = apply(inv, x, y);
      return Math.abs(q[0]) <= rx + 1e-9 && Math.abs(q[1]) <= ry + 1e-9;
    });
    let lo = 1, hi = 1;
    while (!fits(hi) && hi < 16) hi *= 2;
    if (!fits(hi)) return { zoom: Infinity, retained: 0 };
    if (hi !== 1) for (let i = 0; i < 30; i++) { const mid = (lo + hi) / 2; if (fits(mid)) hi = mid; else lo = mid; }
    return { zoom: hi, retained: 1 / (hi * hi) };
  }
  // 많이 잘리면 원근 강도를 줄인다 (기울기는 그대로)
  function autoStrength(res, width, height, minKeep) {
    const keep = minKeep || MIN_KEEP;
    if (!res.ok || !res.pitch) return 1;
    if (framing(matrix(res, 1, 0), width, height).retained >= keep) return 1;
    let lo = 0, hi = 1;
    for (let i = 0; i < 12; i++) { const m = (lo + hi) / 2; if (framing(matrix(res, m, 0), width, height).retained >= keep) lo = m; else hi = m; }
    return Math.round(lo * 100) / 100;
  }
  // 사람이 그린 기준선으로 계산. guides: [{a:[x,y], b:[x,y]}] (사진 기준 0~1 좌표)
  //  - 세로선 2개: 기울기 + 세로 원근 / 세로선 1개: 기울기만 / 가로선 1개(세로선 없음): 기울기만
  function fromGuides(guides, width, height) {
    const half = Math.max(width, height) / 2;
    const segs = (guides || []).map(g => ({
      a: [(g.a[0] - 0.5) * width / half, (g.a[1] - 0.5) * height / half],
      b: [(g.b[0] - 0.5) * width / half, (g.b[1] - 0.5) * height / half]
    })).filter(s => len(s) > 0.02);
    const isV = s => Math.abs(s.b[1] - s.a[1]) >= Math.abs(s.b[0] - s.a[0]);
    const vs = segs.filter(isV), hs = segs.filter(s => !isV(s));
    const out = { ok: false, mode: 'manual', roll: 0, pitch: 0, guides: (guides || []).map(g => ({ a: g.a.slice(), b: g.b.slice() })), lines: segs.length };
    const rollOf = s => { let dx = s.b[0] - s.a[0], dy = s.b[1] - s.a[1]; if (dy < 0) { dx = -dx; dy = -dy; } return Math.atan2(dx, dy) / D; };
    if (vs.length >= 2) {
      const v = cross(lineOf(vs[0]), lineOf(vs[1]));
      if (Math.hypot(...v) > 1e-9) {
        let d = [v[0] / F, v[1] / F, v[2]];
        const n = Math.hypot(...d); d = d.map(x => x / n);
        if (d[1] < 0) d = d.map(x => -x);
        Object.assign(out, { ok: true, roll: Math.atan2(d[0], d[1]) / D, pitch: Math.atan2(-d[2], Math.hypot(d[0], d[1])) / D });
      }
    }
    if (!out.ok && vs.length) Object.assign(out, { ok: true, roll: vs.reduce((t, s) => t + rollOf(s), 0) / vs.length });
    else if (!out.ok && hs.length) {
      let dx = hs[0].b[0] - hs[0].a[0], dy = hs[0].b[1] - hs[0].a[1]; if (dx < 0) { dx = -dx; dy = -dy; }
      Object.assign(out, { ok: true, roll: -Math.atan2(dy, dx) / D });
    }
    out.roll = Math.max(-25, Math.min(25, out.roll)); out.pitch = Math.max(-40, Math.min(40, out.pitch));
    out.strength = out.ok ? autoStrength(out, width, height, 0.4) : 0;
    return out;
  }
  // 픽셀 좌표용 행렬 (OpenCV warpPerspective: 원본 → 결과)
  function pixelMatrix(h, zoom, width, height) {
    const half = Math.max(width, height) / 2;
    const tin = [1 / half, 0, (0.5 - width / 2) / half, 0, 1 / half, (0.5 - height / 2) / half, 0, 0, 1];
    const tout = [zoom * half, 0, width / 2 - 0.5, 0, zoom * half, height / 2 - 0.5, 0, 0, 1];
    return mul(tout, mul(h, tin));
  }
  function plan(res, strength, fine, width, height) {
    const h = matrix(res, strength, fine), fr = framing(h, width, height);
    if (!Number.isFinite(fr.zoom)) return null;
    return { h, zoom: fr.zoom, retained: fr.retained, px: pixelMatrix(h, fr.zoom, width, height) };
  }
  function isIdentity(res, strength, fine) {
    return (!res || !res.ok || res.already || (Math.abs(res.roll) < 1e-6 && Math.abs(res.pitch * (strength ?? 1)) < 1e-6)) && !fine;
  }
  return { analyze, fromGuides, matrix, framing, plan, pixelMatrix, isIdentity, apply, inverse, mul, _internal: { segments, luminance, verticalConsensus, family, vanishingPoint } };
});
