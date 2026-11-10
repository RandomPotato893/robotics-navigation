// Converts the official BEST "Field.step" CAD into a lightweight GLB for the 3D viewer.
// Usage (from repo root):
//   npm install --prefix tools
//   unzip "resources/Byte to Bite Field CAD.zip" Field.step -d /tmp/field
//   node tools/export_field_glb.mjs /tmp/field/Field.step viewer/assets/field.glb
// Output stays in the CAD frame: inches, Z up, origin at field center.
import occtimportjs from 'occt-import-js';
import fs from 'fs';

const [stepPath, outPath] = process.argv.slice(2);
// Small hardware adds triangles but no visual value. Fiducials are drawn by the viewer itself.
const SKIP = /Screw|Washer|Nut|Velcro|Spacer|Magnet|Pin|Hinge|Strap|Fiducial|Plug|Cap$|Coupler|Pulley|Rope|Leaf/;

const occt = await occtimportjs();
const res = occt.ReadStepFile(new Uint8Array(fs.readFileSync(stepPath)), {
  linearUnit: 'inch', linearDeflectionType: 'bounding_box_ratio', linearDeflection: 0.002, angularDeflection: 0.6,
});
if (!res.success) throw new Error('STEP import failed');

// Merge meshes that share a color into one primitive each.
const groups = new Map();
for (const m of res.meshes) {
  if (SKIP.test(m.name)) continue;
  const color = (m.color ?? [0.6, 0.6, 0.6]).map((c) => Math.round(c * 100) / 100);
  const key = color.join(',');
  if (!groups.has(key)) groups.set(key, { color, pos: [], nrm: [], idx: [] });
  const g = groups.get(key);
  const base = g.pos.length / 3;
  g.pos.push(...m.attributes.position.array);
  g.nrm.push(...m.attributes.normal.array);
  for (const i of m.index.array) g.idx.push(base + i);
}

// Write a minimal glTF 2.0 binary.
const chunks = [];
let offset = 0;
const bufferViews = [], accessors = [], meshes = [], materials = [], nodes = [];
function addView(typed, target) {
  const bytes = Buffer.from(typed.buffer, typed.byteOffset, typed.byteLength);
  const pad = (4 - (bytes.length % 4)) % 4;
  chunks.push(bytes, Buffer.alloc(pad));
  bufferViews.push({ buffer: 0, byteOffset: offset, byteLength: bytes.length, target });
  offset += bytes.length + pad;
  return bufferViews.length - 1;
}
for (const g of groups.values()) {
  const pos = new Float32Array(g.pos), nrm = new Float32Array(g.nrm), idx = new Uint32Array(g.idx);
  const min = [Infinity, Infinity, Infinity], max = [-Infinity, -Infinity, -Infinity];
  for (let i = 0; i < pos.length; i += 3) for (let k = 0; k < 3; k++) { min[k] = Math.min(min[k], pos[i + k]); max[k] = Math.max(max[k], pos[i + k]); }
  const pa = accessors.push({ bufferView: addView(pos, 34962), componentType: 5126, count: pos.length / 3, type: 'VEC3', min, max }) - 1;
  const na = accessors.push({ bufferView: addView(nrm, 34962), componentType: 5126, count: nrm.length / 3, type: 'VEC3' }) - 1;
  const ia = accessors.push({ bufferView: addView(idx, 34963), componentType: 5125, count: idx.length, type: 'SCALAR' }) - 1;
  const mat = materials.push({ pbrMetallicRoughness: { baseColorFactor: [...g.color, 1], metallicFactor: 0, roughnessFactor: 0.9 }, doubleSided: true }) - 1;
  meshes.push({ primitives: [{ attributes: { POSITION: pa, NORMAL: na }, indices: ia, material: mat }] });
  nodes.push({ mesh: meshes.length - 1 });
}
const bin = Buffer.concat(chunks);
const json = Buffer.from(JSON.stringify({
  asset: { version: '2.0', generator: 'export_field_glb.mjs' },
  scene: 0, scenes: [{ nodes: nodes.map((_, i) => i) }], nodes, meshes, materials, accessors, bufferViews,
  buffers: [{ byteLength: bin.length }],
}));
const jsonPad = Buffer.alloc((4 - (json.length % 4)) % 4, 0x20);
const header = Buffer.alloc(12), jh = Buffer.alloc(8), bh = Buffer.alloc(8);
const jsonLen = json.length + jsonPad.length;
header.writeUInt32LE(0x46546c67, 0); header.writeUInt32LE(2, 4); header.writeUInt32LE(12 + 8 + jsonLen + 8 + bin.length, 8);
jh.writeUInt32LE(jsonLen, 0); jh.writeUInt32LE(0x4e4f534a, 4);
bh.writeUInt32LE(bin.length, 0); bh.writeUInt32LE(0x004e4942, 4);
fs.writeFileSync(outPath, Buffer.concat([header, jh, json, jsonPad, bh, bin]));
console.log(`wrote ${outPath}: ${groups.size} materials, ${(bin.length / 1e6).toFixed(1)} MB`);
