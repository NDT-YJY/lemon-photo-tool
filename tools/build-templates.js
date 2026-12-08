// 템플릿 폴더의 PSD들을 프로그램에 내장할 데이터(템플릿데이터.js)로 변환합니다.
// 사용: node tools/build-templates.js   (또는 템플릿_갱신.bat 더블클릭)
const fs = require('fs'), path = require('path');
const { readPsd, initializeCanvas } = require('ag-psd');
// node에는 canvas가 없으니 ImageData만 흉내 냄 (useImageData 모드)
initializeCanvas(() => { throw new Error('canvas 없음'); }, undefined,
  (w, h) => ({ width: w, height: h, data: new Uint8ClampedArray(w * h * 4) }));
const { PNG } = require('pngjs');

const APP = path.join(__dirname, '..');
const SRC = path.join(APP, '템플릿');
const OUT = path.join(APP, '템플릿데이터.js');

function png(imageData) {
  const p = new PNG({ width: imageData.width, height: imageData.height });
  Buffer.from(imageData.data.buffer, imageData.data.byteOffset, imageData.data.byteLength).copy(p.data);
  return 'data:image/png;base64,' + PNG.sync.write(p, { deflateLevel: 9 }).toString('base64');
}
function layer(l) {
  const o = {
    name: l.name, hidden: !!l.hidden, opacity: l.opacity ?? 1, blendMode: l.blendMode || 'normal',
    clipping: !!l.clipping, left: l.left || 0, top: l.top || 0, right: l.right || 0, bottom: l.bottom || 0,
  };
  if (l.artboard) o.artboard = { rect: l.artboard.rect };
  if (l.text) o.text = { text: l.text.text, transform: l.text.transform, style: l.text.style, paragraphStyle: l.text.paragraphStyle };
  if (l.adjustment) o.adjustment = { type: l.adjustment.type };
  if (l.effects && !l.effects.disabled) {   // 그림자 · 색 채우기 · 선
    const e = {};
    for (const k of ['dropShadow', 'solidFill', 'stroke']) {
      const v = l.effects[k], arr = (Array.isArray(v) ? v : v ? [v] : []).filter(x => x && x.enabled);
      if (arr.length) e[k] = arr;
    }
    if (Object.keys(e).length) o.effects = e;
  }
  if (l.children) o.children = l.children.map(layer);
  else if (l.imageData && l.imageData.width && l.imageData.height) o.img = png(l.imageData);
  return o;
}

const files = fs.readdirSync(SRC).filter(f => /\.psd$/i.test(f)).sort();
if (!files.length) { console.log('템플릿 폴더에 PSD가 없어요.'); process.exit(1); }
const docs = [];
for (const f of files) {
  process.stdout.write(`변환 중: ${f} … `);
  const psd = readPsd(fs.readFileSync(path.join(SRC, f)), { useImageData: true, skipCompositeImageData: true, skipThumbnail: true });
  docs.push({ name: f, width: psd.width, height: psd.height, animations: psd.imageResources?.animations || null, children: (psd.children || []).map(layer) });
  console.log('완료');
}
fs.writeFileSync(OUT, '// 자동 생성 파일 — 직접 고치지 마세요. 템플릿_갱신.bat 로 다시 만듭니다.\nwindow.EMBEDDED_TEMPLATES = ' + JSON.stringify(docs) + ';\n');
console.log(`저장: ${OUT} (${(fs.statSync(OUT).size / 1048576).toFixed(1)}MB)`);
