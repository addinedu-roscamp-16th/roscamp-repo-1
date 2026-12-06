// 브라우저 3D 뷰어: URDF(로봇·맵)를 three.js 로 그리고 관절 각도를 넣어 움직임
import * as THREE from 'three';
import { STLLoader } from '/vendor/STLLoader.js';
import { OrbitControls } from '/vendor/OrbitControls.js';

const stl = new STLLoader();
const meshCache = new Map();

function loadSTL(url) {
  if (!meshCache.has(url)) meshCache.set(url, new Promise((ok, bad) => stl.load(url, ok, undefined, bad)));
  return meshCache.get(url);
}

const TCP = new THREE.Vector3(0, 0.0077, 0.085);                    // 플랜지 좌표의 그립점 (손가락 끝 가운데, gripper_closed.stl)
const DROP = {xy: 0.03, z: 0.15};                                    // 놓을 때 원래 자리 위 수평 3cm·높이 15cm 안이면 원래 자리로 떨어짐
const nums = (s, d) => (s ? s.trim().split(/\s+/).map(Number) : d);

function originOf(el) {
  const o = el && el.querySelector(':scope > origin');
  const xyz = nums(o && o.getAttribute('xyz'), [0, 0, 0]);
  const rpy = nums(o && o.getAttribute('rpy'), [0, 0, 0]);
  const g = new THREE.Group();
  g.position.set(...xyz);
  g.rotation.copy(new THREE.Euler(rpy[0], rpy[1], rpy[2], 'ZYX'));   // URDF rpy = 고정축 X→Y→Z
  return g;
}

export class Viewer {
  constructor(canvas) {
    this.canvas = canvas;
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(40, 1, 0.01, 50);
    this.camera.up.set(0, 0, 1);                                      // ROS: Z 가 위
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8f99, 1.6));
    const sun = new THREE.DirectionalLight(0xffffff, 1.6);
    sun.position.set(1.5, -1, 3);
    this.scene.add(sun);
    const grid = new THREE.GridHelper(2, 40, 0x9aa1ab, 0xc6cbd2);
    grid.rotation.x = Math.PI / 2;
    this.scene.add(grid);
    this.joints = {};
    this.root = null;
    this.setBackground();
    new ResizeObserver(() => this.resize()).observe(canvas);
    const loop = () => { this.controls.update(); this.renderer.render(this.scene, this.camera); requestAnimationFrame(loop); };
    loop();
  }

  setBackground() {
    const dark = document.documentElement.dataset.theme === 'dark';
    this.scene.background = new THREE.Color(dark ? 0x23272e : 0xe9ecf0);
  }

  resize() {
    const w = this.canvas.clientWidth, h = this.canvas.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  // base: URDF 가 있는 폴더 URL (메시 상대 경로 기준)
  async load(urdfUrl, base, view, ver = '') {           // ver: 장면 내용 해시 → 바뀌면 URL 이 달라져 예전 캐시를 안 씀
    const q = ver ? `?v=${ver}` : '';
    const xml = new DOMParser().parseFromString(await (await fetch(urdfUrl + q)).text(), 'application/xml');
    const robot = xml.querySelector('robot');
    const namedMat = {};
    robot.querySelectorAll(':scope > material').forEach(m => {
      const c = m.querySelector('color'); if (c) namedMat[m.getAttribute('name')] = nums(c.getAttribute('rgba'));
    });
    const links = {}, childOf = new Set(), jointsXml = [...robot.querySelectorAll(':scope > joint')];
    const waits = [];
    robot.querySelectorAll(':scope > link').forEach(l => {
      const g = new THREE.Group(); g.name = l.getAttribute('name'); g.userData.vis = [];
      l.querySelectorAll(':scope > visual').forEach(v => {
        const vo = originOf(v); g.add(vo); g.userData.vis.push(vo);
        const geo = v.querySelector('geometry');
        const me = v.querySelector('material');
        let rgba = [0.8, 0.8, 0.82, 1];
        if (me) { const c = me.querySelector('color'); rgba = c ? nums(c.getAttribute('rgba')) : (namedMat[me.getAttribute('name')] || rgba); }
        const mat = new THREE.MeshStandardMaterial({ color: new THREE.Color(rgba[0], rgba[1], rgba[2]), roughness: 0.6, metalness: 0.05,
          transparent: rgba[3] < 1, opacity: rgba[3] });
        const box = geo.querySelector('box'), cyl = geo.querySelector('cylinder'), sph = geo.querySelector('sphere'), msh = geo.querySelector('mesh');
        if (box) { const s = nums(box.getAttribute('size')); vo.add(new THREE.Mesh(new THREE.BoxGeometry(...s), mat)); }
        else if (cyl) {
          const m = new THREE.Mesh(new THREE.CylinderGeometry(+cyl.getAttribute('radius'), +cyl.getAttribute('radius'), +cyl.getAttribute('length'), 40), mat);
          m.rotation.x = Math.PI / 2; vo.add(m);                    // URDF 원기둥 축 = Z
        } else if (sph) vo.add(new THREE.Mesh(new THREE.SphereGeometry(+sph.getAttribute('radius'), 32, 16), mat));
        else if (msh) {
          const sc = nums(msh.getAttribute('scale'), [1, 1, 1]);
          const url = base + msh.getAttribute('filename').replace(/^file:\/\//, '') + q;
          waits.push(loadSTL(url).then(geom => { const m = new THREE.Mesh(geom, mat); m.scale.set(...sc); vo.add(m); }).catch(() => {}));
        }
      });
      links[g.name] = g;
    });
    this.joints = {};
    this.links = links; this.moved = {};
    jointsXml.forEach(j => {
      const parent = links[j.querySelector('parent').getAttribute('link')], child = links[j.querySelector('child').getAttribute('link')];
      if (!parent || !child) return;
      childOf.add(child.name);
      const o = originOf(j); parent.add(o);
      const mover = new THREE.Group(); o.add(mover); mover.add(child);
      const type = j.getAttribute('type');
      if (type === 'revolute' || type === 'continuous') {
        const ax = nums(j.querySelector('axis') && j.querySelector('axis').getAttribute('xyz'), [1, 0, 0]);
        this.joints[j.getAttribute('name')] = { mover, axis: new THREE.Vector3(...ax).normalize() };
      }
    });
    if (this.root) this.scene.remove(this.root);
    this.root = new THREE.Group();
    Object.values(links).filter(l => !childOf.has(l.name)).forEach(l => this.root.add(l));
    this.scene.add(this.root);
    await Promise.all(waits);
    const v = view || { target: [0, 0, 0.15], eye: [0.55, -0.55, 0.45] };
    this.controls.target.set(...v.target);
    this.camera.position.set(...v.eye);
    this.resize();
  }

  // 움직이는 물체 (예: 주걱): 링크를 맵 좌표 [x, y, z, 롤, 피치, 요] 에 둠 (원래 붙은 곳에서 떼어 냄)
  setObject(name, v) {
    const l = this.links && this.links[name]; if (!l || !this.root) return;
    this.moved = this.moved || {};
    if (!this.moved[name]) this.moved[name] = { parent: l.parent, pos: l.position.clone(), quat: l.quaternion.clone() };
    if (l.parent !== this.root) this.root.add(l);
    l.position.set(v[0], v[1], v[2]);
    l.rotation.copy(new THREE.Euler(v[3], v[4], v[5], 'ZYX'));
  }

  // 움직인 물체를 원래 자리로
  resetObjects(keep = []) {
    Object.entries(this.moved || {}).forEach(([n, o]) => {
      if (keep.includes(n)) return;
      const l = this.links[n]; o.parent.add(l); l.position.copy(o.pos); l.quaternion.copy(o.quat); delete this.moved[n];
    });
  }

  // 링크 색 바꾸기 (예: 그리퍼 열림/닫힘 표시). rgb = [r, g, b] 0~1, null 이면 원래 색
  setLinkColor(name, rgb) {
    const l = this.links && this.links[name]; if (!l) return false;
    (l.userData.vis || []).forEach(vo => vo.traverse(o => {
      if (!o.isMesh) return;
      if (!o.userData.c0) o.userData.c0 = o.material.color.clone();
      o.material.color.copy(rgb ? new THREE.Color(...rgb) : o.userData.c0);
    }));
    return true;
  }

  // ── 그리퍼로 물체 들기 (2026-12-04) ──
  // objs: {링크이름: [잡는 점 x, y, z (그 링크 좌표, m)]}, evs: [{t, mount, v}] 그리퍼 명령 (v < 50 = 닫힘),
  // jointsAt(t) → {관절: 라디안}, key: 동작이 바뀌면 다른 값. 닫힐 때 그립점이 잡는 점에서 near(m) 안이면 붙여서 같이 움직이고, 열면 그 자리에 놓음.
  // 이 함수가 jointsAt(t) 로 관절도 맞춤. 돌려줌: {들고 있는 링크: 로봇 자리}
  carry(objs, evs, jointsAt, t, key, near = 0.05) {
    if (!this.root || !this.links) return {};
    const names = Object.keys(objs).filter(n => this.links[n]);
    if (!names.length) { this.setJoints(jointsAt(t)); return {}; }
    if (!this._cplan || this._cplan.key !== key || this._cplan.root !== this.root) {
      const home = {}; names.forEach(n => home[n] = this._homeW(n));
      let W = {...home}; const att = {}, steps = [];
      [...evs].sort((a, b) => a.t - b.t).forEach(e => {
        this.setJoints(jointsAt(e.t)); const F = this._flangeW(e.mount); if (!F) return;
        const tip = TCP.clone().applyMatrix4(F);
        if (e.v < 50) names.forEach(n => {
          if (att[n]) return;
          const g = new THREE.Vector3(...objs[n]).applyMatrix4(W[n]);
          if (g.distanceTo(tip) < near) att[n] = {mount: e.mount, rel: F.clone().invert().multiply(W[n])};
        });
        else names.forEach(n => {
          if (!att[n] || att[n].mount !== e.mount) return;
          let M = F.clone().multiply(att[n].rel);
          // 실제처럼 떨어뜨리기 (2026-12-04): 원래 자리(거치대) 바로 위에서 놓으면 원래 자리로 쏙 들어감
          //   잡는 점이 원래 잡는 점에서 수평 drop.xy(m) 안, 높이 0 ~ drop.z(m) 위
          const g0 = new THREE.Vector3(...objs[n]).applyMatrix4(home[n]), g1 = new THREE.Vector3(...objs[n]).applyMatrix4(M);
          if (Math.hypot(g1.x - g0.x, g1.y - g0.y) < DROP.xy && g1.z - g0.z > -0.01 && g1.z - g0.z < DROP.z) M = home[n].clone();
          W = {...W, [n]: M}; att[n] = null;
        });
        steps.push({t: e.t, W, att: {...att}});
      });
      this._cplan = {key, root: this.root, home, steps};
    }
    let st = {W: this._cplan.home, att: {}};
    for (const x of this._cplan.steps) { if (x.t <= t + 1e-6) st = x; else break; }
    this.setJoints(jointsAt(t));
    const held = {};
    names.forEach(n => {
      const a = st.att[n];
      let M = st.W[n];
      if (a) { const F = this._flangeW(a.mount); if (F) { M = F.multiply(a.rel); held[n] = a.mount; } }
      this._placeW(n, M);
    });
    return held;
  }
  _homeW(name) {                                    // 원래 붙은 곳 기준 맵 좌표
    const l = this.links[name], o = this.moved && this.moved[name];
    const parent = o ? o.parent : l.parent, pos = o ? o.pos : l.position, quat = o ? o.quat : l.quaternion;
    parent.updateMatrixWorld(true);
    return parent.matrixWorld.clone().multiply(new THREE.Matrix4().compose(pos, quat, new THREE.Vector3(1, 1, 1)));
  }
  _flangeW(mount) {
    const f = this.links[mount + '_joint6_flange']; if (!f) return null;
    this.root.updateMatrixWorld(true); return f.matrixWorld.clone();
  }
  _placeW(name, M) {
    const l = this.links[name];
    this.moved = this.moved || {};
    if (!this.moved[name]) this.moved[name] = { parent: l.parent, pos: l.position.clone(), quat: l.quaternion.clone() };
    if (l.parent !== this.root) this.root.add(l);
    M.decompose(l.position, l.quaternion, new THREE.Vector3());
  }

  // values: {관절이름: 라디안}
  setJoints(values) {
    for (const [n, a] of Object.entries(values)) {
      const j = this.joints[n]; if (j) j.mover.quaternion.setFromAxisAngle(j.axis, a);
    }
  }
}
