// 움직이는 GIF 만들기 (외부 라이브러리 없이 동작)
//  - 프레임마다 256색 팔레트(median cut) + Floyd–Steinberg 디더링
//  - LZW 압축 (GIF89a), 무한 반복
//  사용: GifEncoder.encode([{ data: RGBA, delay: 100 /* 1/100초 */ }, ...], width, height) → Uint8Array
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.GifEncoder = factory();
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';

  /* ---------- 팔레트: 5비트 히스토그램 median cut ---------- */
  function palette(rgba, maxColors) {
    const hist = new Uint32Array(32768);
    for (let i = 0; i < rgba.length; i += 4) hist[((rgba[i] >> 3) << 10) | ((rgba[i + 1] >> 3) << 5) | (rgba[i + 2] >> 3)]++;
    const bins = [];
    for (let k = 0; k < 32768; k++) if (hist[k]) bins.push(k);
    const comp = (k, c) => c === 0 ? k >> 10 : c === 1 ? (k >> 5) & 31 : k & 31;
    const mkBox = list => {
      let n = 0; const lo = [31, 31, 31], hi = [0, 0, 0];
      for (const k of list) { n += hist[k]; for (let c = 0; c < 3; c++) { const v = comp(k, c); if (v < lo[c]) lo[c] = v; if (v > hi[c]) hi[c] = v; } }
      return { list, n, lo, hi };
    };
    const boxes = [mkBox(bins)];
    while (boxes.length < maxColors) {
      // 픽셀 수 × 가장 긴 변 길이가 큰 상자부터 나눔
      let bi = -1, best = 0;
      boxes.forEach((b, i) => {
        if (b.list.length < 2) return;
        const r = Math.max(b.hi[0] - b.lo[0], b.hi[1] - b.lo[1], b.hi[2] - b.lo[2]);
        const s = b.n * (r + 1);
        if (r > 0 && s > best) { best = s; bi = i; }
      });
      if (bi < 0) break;
      const b = boxes[bi];
      const ranges = [0, 1, 2].map(c => b.hi[c] - b.lo[c]);
      const c = ranges.indexOf(Math.max(...ranges));
      const sorted = b.list.slice().sort((x, y) => comp(x, c) - comp(y, c));
      let acc = 0, cut = 1;
      for (let i = 0; i < sorted.length; i++) { acc += hist[sorted[i]]; if (acc >= b.n / 2) { cut = Math.min(sorted.length - 1, Math.max(1, i + 1)); break; } }
      boxes.splice(bi, 1, mkBox(sorted.slice(0, cut)), mkBox(sorted.slice(cut)));
    }
    // 상자 안 실제 색의 평균 (가중치 = 픽셀 수)
    return boxes.map(b => {
      let r = 0, g = 0, bl = 0;
      for (const k of b.list) { const w = hist[k]; r += ((k >> 10) * 8 + 4) * w; g += (((k >> 5) & 31) * 8 + 4) * w; bl += ((k & 31) * 8 + 4) * w; }
      return [Math.round(r / b.n), Math.round(g / b.n), Math.round(bl / b.n)];
    });
  }

  /* ---------- 색 → 팔레트 번호 (디더링) ---------- */
  function indexPixels(rgba, w, h, pal, dither) {
    const cache = new Int16Array(262144).fill(-1);   // 6비트 RGB 캐시
    const near = (r, g, b) => {
      const key = ((r >> 2) << 12) | ((g >> 2) << 6) | (b >> 2);
      let v = cache[key];
      if (v >= 0) return v;
      let bd = Infinity;
      for (let i = 0; i < pal.length; i++) {
        const p = pal[i], dr = p[0] - r, dg = p[1] - g, db = p[2] - b, d = dr * dr * 2 + dg * dg * 4 + db * db * 3;
        if (d < bd) { bd = d; v = i; }
      }
      cache[key] = v;
      return v;
    };
    const out = new Uint8Array(w * h);
    if (!dither) {
      for (let i = 0, p = 0; i < out.length; i++, p += 4) out[i] = near(rgba[p], rgba[p + 1], rgba[p + 2]);
      return out;
    }
    let cur = new Float32Array((w + 2) * 3), nxt = new Float32Array((w + 2) * 3);
    const cl = v => v < 0 ? 0 : v > 255 ? 255 : v;
    for (let y = 0; y < h; y++) {
      nxt.fill(0);
      for (let x = 0; x < w; x++) {
        const p = (y * w + x) * 4, e = (x + 1) * 3;
        const r = cl(rgba[p] + cur[e]), g = cl(rgba[p + 1] + cur[e + 1]), b = cl(rgba[p + 2] + cur[e + 2]);
        const idx = near(r | 0, g | 0, b | 0), q = pal[idx];
        out[y * w + x] = idx;
        const er = r - q[0], eg = g - q[1], eb = b - q[2];
        cur[e + 3] += er * 7 / 16; cur[e + 4] += eg * 7 / 16; cur[e + 5] += eb * 7 / 16;
        nxt[e - 3] += er * 3 / 16; nxt[e - 2] += eg * 3 / 16; nxt[e - 1] += eb * 3 / 16;
        nxt[e] += er * 5 / 16; nxt[e + 1] += eg * 5 / 16; nxt[e + 2] += eb * 5 / 16;
        nxt[e + 3] += er / 16; nxt[e + 4] += eg / 16; nxt[e + 5] += eb / 16;
      }
      const t = cur; cur = nxt; nxt = t;
    }
    return out;
  }

  /* ---------- 바이트 쓰기 ---------- */
  function Writer() { this.buf = new Uint8Array(1 << 20); this.n = 0; }
  Writer.prototype.byte = function (b) {
    if (this.n >= this.buf.length) { const nb = new Uint8Array(this.buf.length * 2); nb.set(this.buf); this.buf = nb; }
    this.buf[this.n++] = b;
  };
  Writer.prototype.u16 = function (v) { this.byte(v & 255); this.byte((v >> 8) & 255); };
  Writer.prototype.str = function (s) { for (let i = 0; i < s.length; i++) this.byte(s.charCodeAt(i)); };

  /* ---------- LZW (omggif 방식과 같은 코드 크기 규칙) ---------- */
  function lzw(out, idx, minCode) {
    out.byte(minCode);
    const clear = 1 << minCode, eoi = clear + 1;
    let size = minCode + 1, next = eoi + 1, table = new Map();
    let block = [], acc = 0, bits = 0;
    const flushBlock = () => { out.byte(block.length); for (const b of block) out.byte(b); block = []; };
    const emit = code => {
      acc |= code << bits; bits += size;
      while (bits >= 8) { block.push(acc & 255); acc >>>= 8; bits -= 8; if (block.length === 255) flushBlock(); }
    };
    emit(clear);
    let prefix = idx[0];
    for (let i = 1; i < idx.length; i++) {
      const k = idx[i], key = (prefix << 8) | k, code = table.get(key);
      if (code !== undefined) { prefix = code; continue; }
      emit(prefix);
      if (next === 4096) { emit(clear); next = eoi + 1; size = minCode + 1; table = new Map(); }
      else { if (next >= (1 << size)) size++; table.set(key, next++); }
      prefix = k;
    }
    emit(prefix); emit(eoi);
    if (bits > 0) { block.push(acc & 255); if (block.length === 255) flushBlock(); }
    if (block.length) flushBlock();
    out.byte(0);
  }

  function encode(frames, w, h, opts) {
    const o = opts || {}, out = new Writer();
    out.str('GIF89a'); out.u16(w); out.u16(h);
    out.byte(0x70); out.byte(0); out.byte(0);                        // 전역 팔레트 없음
    out.byte(0x21); out.byte(0xff); out.byte(11); out.str('NETSCAPE2.0');
    out.byte(3); out.byte(1); out.u16(o.loop ?? 0); out.byte(0);       // 0 = 무한 반복
    for (const f of frames) {
      const pal = palette(f.data, 256);
      while (pal.length < 256) pal.push([0, 0, 0]);
      const idx = indexPixels(f.data, w, h, pal, o.dither !== false);
      out.byte(0x21); out.byte(0xf9); out.byte(4); out.byte(0x04); out.u16(Math.max(2, Math.round(f.delay ?? 100))); out.byte(0); out.byte(0);
      out.byte(0x2c); out.u16(0); out.u16(0); out.u16(w); out.u16(h); out.byte(0x87);
      for (const c of pal) { out.byte(c[0]); out.byte(c[1]); out.byte(c[2]); }
      lzw(out, idx, 8);
    }
    out.byte(0x3b);
    return out.buf.slice(0, out.n);
  }
  return { encode, _internal: { palette, indexPixels } };
});
