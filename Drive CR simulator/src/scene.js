// Drive CR 1.8 browser copy: scene builder. Draws the MuJoCo model (the same one the app loads) with three.js.
// UNVERIFIED for real-robot use. Private to the team.
import * as THREE from '../vendor/three/three.module.js';

THREE.ColorManagement.enabled = false;           // MuJoCo draws in plain (non-gamma) colour; so do we
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

const MJ = { plane: 0, hfield: 1, sphere: 2, capsule: 3, ellipsoid: 4, cylinder: 5, box: 6, mesh: 7 };

// ---- helpers ---------------------------------------------------------------------------------------------------
function quatMat(q) {                              // mujoco quat (w,x,y,z) -> THREE.Matrix4
  const m = new THREE.Matrix4();
  m.makeRotationFromQuaternion(new THREE.Quaternion(q[1], q[2], q[3], q[0]));
  return m;
}
function geomLocal(model, g) {
  const p = model.geom_pos, q = model.geom_quat;
  const m = quatMat([q[4 * g], q[4 * g + 1], q[4 * g + 2], q[4 * g + 3]]);
  m.setPosition(p[3 * g], p[3 * g + 1], p[3 * g + 2]);
  return m;
}

function primitiveGeometry(type, s) {
  switch (type) {
    case MJ.plane: {
      const g = new THREE.PlaneGeometry(2 * s[0], 2 * s[1], 1, 1);
      return g;
    }
    case MJ.sphere: return new THREE.SphereGeometry(s[0], 24, 16).rotateX(Math.PI / 2);
    case MJ.ellipsoid: return new THREE.SphereGeometry(1, 24, 16).rotateX(Math.PI / 2).scale(s[0], s[1], s[2]);
    case MJ.box: return new THREE.BoxGeometry(2 * s[0], 2 * s[1], 2 * s[2]);
    case MJ.cylinder: return new THREE.CylinderGeometry(s[0], s[0], 2 * s[1], 24).rotateX(Math.PI / 2);
    case MJ.capsule: return new THREE.CapsuleGeometry(s[0], 2 * s[1], 6, 16).rotateX(Math.PI / 2);
  }
  return null;
}

// merge geometries (already transformed) into one non-indexed BufferGeometry
function mergeInto(list) {
  let n = 0;
  for (const g of list) n += g.positions.length;
  const pos = new Float32Array(n), nor = new Float32Array(n), uv = new Float32Array((n / 3) * 2);
  let o = 0, ou = 0;
  for (const g of list) {
    pos.set(g.positions, o); nor.set(g.normals, o);
    if (g.uvs) uv.set(g.uvs, ou);
    o += g.positions.length; ou += (g.positions.length / 3) * 2;
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  geo.setAttribute('normal', new THREE.BufferAttribute(nor, 3));
  geo.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
  return geo;
}

function transformed(geo, m4, uvScale) {         // -> {positions, normals, uvs} non-indexed, transformed
  const g = geo.index ? geo.toNonIndexed() : geo;
  const p = g.getAttribute('position'), nrm = g.getAttribute('normal'), u = g.getAttribute('uv');
  const n = p.count;
  const positions = new Float32Array(n * 3), normals = new Float32Array(n * 3);
  const nm = new THREE.Matrix3().getNormalMatrix(m4);
  const v = new THREE.Vector3();
  for (let i = 0; i < n; i++) {
    v.fromBufferAttribute(p, i).applyMatrix4(m4); positions.set([v.x, v.y, v.z], i * 3);
    v.fromBufferAttribute(nrm, i).applyMatrix3(nm).normalize(); normals.set([v.x, v.y, v.z], i * 3);
  }
  let uvs = null;
  if (u) { uvs = new Float32Array(n * 2); for (let i = 0; i < n; i++) { uvs[2 * i] = u.getX(i); uvs[2 * i + 1] = u.getY(i); } }
  return { positions, normals, uvs };
}

function meshData(model, dataid, m4) {
  const va = model.mesh_vertadr[dataid], vn = model.mesh_vertnum[dataid];
  const fa = model.mesh_faceadr[dataid], fn = model.mesh_facenum[dataid];
  const na = model.mesh_normaladr[dataid], nn = model.mesh_normalnum[dataid];
  const V = model.mesh_vert, F = model.mesh_face, N = model.mesh_normal, FN = model.mesh_facenormal;
  const positions = new Float32Array(fn * 9), normals = new Float32Array(fn * 9);
  const nm = new THREE.Matrix3().getNormalMatrix(m4);
  const v = new THREE.Vector3(), a = new THREE.Vector3(), b = new THREE.Vector3(), c = new THREE.Vector3();
  for (let f = 0; f < fn; f++) {
    for (let k = 0; k < 3; k++) {
      const vi = F[3 * (fa + f) + k];
      v.set(V[3 * (va + vi)], V[3 * (va + vi) + 1], V[3 * (va + vi) + 2]).applyMatrix4(m4);
      positions[9 * f + 3 * k] = v.x; positions[9 * f + 3 * k + 1] = v.y; positions[9 * f + 3 * k + 2] = v.z;
      if (nn > 0) {
        const ni = FN[3 * (fa + f) + k];
        v.set(N[3 * (na + ni)], N[3 * (na + ni) + 1], N[3 * (na + ni) + 2]).applyMatrix3(nm).normalize();
        normals[9 * f + 3 * k] = v.x; normals[9 * f + 3 * k + 1] = v.y; normals[9 * f + 3 * k + 2] = v.z;
      }
    }
    if (nn === 0) {   // flat normal
      a.fromArray(positions, 9 * f); b.fromArray(positions, 9 * f + 3); c.fromArray(positions, 9 * f + 6);
      b.sub(a); c.sub(a); b.cross(c).normalize();
      for (let k = 0; k < 3; k++) { normals[9 * f + 3 * k] = b.x; normals[9 * f + 3 * k + 1] = b.y; normals[9 * f + 3 * k + 2] = b.z; }
    }
  }
  return { positions, normals, uvs: null };
}

// ---- parse the xml for what the model arrays do not give (lights, materials as the renderer needs them) -------
export function parseVisuals(xmlText) {
  const doc = new DOMParser().parseFromString(xmlText, 'text/xml');
  const num = (s, d) => (s == null ? d : s.trim().split(/\s+/).map(Number));
  const vis = { headlight: { ambient: [0.1, 0.1, 0.1], diffuse: [0.4, 0.4, 0.4], specular: [0.5, 0.5, 0.5] }, lights: [], mats: {} };
  const hl = doc.querySelector('visual > headlight');
  if (hl) for (const k of ['ambient', 'diffuse', 'specular']) if (hl.getAttribute(k)) vis.headlight[k] = num(hl.getAttribute(k));
  for (const l of doc.querySelectorAll('worldbody > light')) {
    vis.lights.push({
      name: l.getAttribute('name') || '', pos: num(l.getAttribute('pos'), [0, 0, 0]), dir: num(l.getAttribute('dir'), [0, 0, -1]),
      directional: l.getAttribute('type') === 'directional', cast: l.getAttribute('castshadow') !== 'false',
      diffuse: num(l.getAttribute('diffuse'), [0.7, 0.7, 0.7]), specular: num(l.getAttribute('specular'), [0.3, 0.3, 0.3]),
      cutoff: +(l.getAttribute('cutoff') || 45), exponent: +(l.getAttribute('exponent') || 10),
    });
  }
  for (const m of doc.querySelectorAll('asset > material')) {
    vis.mats[m.getAttribute('name')] = {
      rgba: num(m.getAttribute('rgba'), [1, 1, 1, 1]), specular: +(m.getAttribute('specular') ?? 0.5),
      shininess: +(m.getAttribute('shininess') ?? 0.5), reflectance: +(m.getAttribute('reflectance') ?? 0),
      texture: m.getAttribute('texture'), texrepeat: num(m.getAttribute('texrepeat'), [1, 1]),
    };
  }
  return vis;
}

// ---- build the three.js scene ----------------------------------------------------------------------------------
export class World3D {
  constructor(mj, model, vis, opts = {}) {
    this.mj = mj; this.model = model; this.vis = vis; this.opts = opts;
    this.scene = new THREE.Scene();
    this.bodyGroups = [];            // {body, mesh}
    this.floorTex = null;
    this.buildGeoms();
    this.buildLights();
    this.buildSky();
  }

  loadFloorTexture(url) {
    const loader = new THREE.TextureLoader();
    const tex = loader.load(url);
    tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
    tex.colorSpace = THREE.NoColorSpace;
    tex.anisotropy = 8;
    this.floorTex = tex;
    for (const m of this.texMats) { m.map = tex; m.needsUpdate = true; }
  }

  matName(g) {
    if (this.model.baked) return this.model.matNames[g] || null;
    const id = this.model.geom_matid[g];
    return id < 0 ? null : this.mj.mj_id2name(this.model, this.mj.mjtObj.mjOBJ_MATERIAL.value, id);
  }

  buildGeoms() {
    const model = this.model, mj = this.mj;
    const ngeom = model.ngeom;
    const groups = new Map();       // key body|colour|material -> {body, list, mat info}
    this.texMats = [];
    for (let g = 0; g < ngeom; g++) {
      const grp = model.geom_group[g];
      if (grp >= 3) continue;
      const type = model.geom_type[g];
      let rgba = [model.geom_rgba[4 * g], model.geom_rgba[4 * g + 1], model.geom_rgba[4 * g + 2], model.geom_rgba[4 * g + 3]];
      const mname = this.matName(g);
      const mat = mname ? this.vis.mats[mname] : null;
      const isDefault = Math.abs(rgba[0] - 0.5) < 1e-4 && Math.abs(rgba[1] - 0.5) < 1e-4 && Math.abs(rgba[2] - 0.5) < 1e-4 && rgba[3] === 1;
      if (mat && isDefault) rgba = mat.rgba.slice();
      if (rgba[3] <= 0) continue;
      const body = model.geom_bodyid[g];
      const size = [model.geom_size[3 * g], model.geom_size[3 * g + 1], model.geom_size[3 * g + 2]];
      const local = geomLocal(model, g);
      let data;
      if (type === MJ.mesh) {
        const did = model.geom_dataid[g];
        if (did < 0) continue;
        data = meshData(model, did, local);
      } else {
        const geo = primitiveGeometry(type, size);
        if (!geo) continue;
        data = transformed(geo, local);
        if (type === MJ.plane && mat && mat.texture) {
          // MuJoCo repeats a uniform texture per metre: u = x * repeat
          const rx = mat.texrepeat[0], ry = mat.texrepeat[1];
          const p = data.positions;
          const uv = new Float32Array((p.length / 3) * 2);
          // (the app draws one tile image per 2 / texrepeat m: 24-inch tiles, 6 across the field)
          for (let i = 0; i < p.length / 3; i++) { uv[2 * i] = p[3 * i] * rx * 0.5; uv[2 * i + 1] = p[3 * i + 1] * ry * 0.5; }
          data.uvs = uv;
        }
      }
      const key = `${body}|${rgba.map(x => x.toFixed(3)).join(',')}|${mname || ''}`;
      let e = groups.get(key);
      if (!e) { e = { body, rgba, mat, mname, list: [], textured: !!(mat && mat.texture) }; groups.set(key, e); }
      e.list.push(data);
    }
    this.meshCount = 0;
    for (const e of groups.values()) {
      const geo = mergeInto(e.list);
      const spec = e.mat ? e.mat.specular : 0.5, sh = e.mat ? e.mat.shininess : 0.5;
      const m = new THREE.MeshPhongMaterial({
        color: new THREE.Color(e.rgba[0], e.rgba[1], e.rgba[2]),
        specular: new THREE.Color().setScalar(spec * (e.mname ? 0.15 : 0.05)),   // (the app's field and robot CAD read matte)
        shininess: Math.max(1, sh * 128),
        transparent: e.rgba[3] < 1, opacity: e.rgba[3], depthWrite: e.rgba[3] >= 0.99,
        side: e.rgba[3] < 1 ? THREE.DoubleSide : THREE.FrontSide,
      });
      if (e.mname === 'pretty_venue') { this.venueLook(m, geo); }   // (the app's venue floor: spot-lit gradient around the field, field shadow band)
      if (e.mname === 'pretty_poly') { m.opacity *= 0.45; }   // (the app's polycarbonate walls read nearly clear)
      if (e.mname === 'pretty_pollen') { m.specular.multiplyScalar(0.35); m.shininess = 20; }   // (the app's POLLEN reads matte)
      if (e.textured) this.texMats.push(m);
      const mesh = new THREE.Mesh(geo, m);
      mesh.matrixAutoUpdate = false;
      mesh.castShadow = e.rgba[3] > 0 && !e.textured;
      mesh.receiveShadow = e.rgba[3] >= 0.99;   // (clear walls and cells: no shadow speckle on them, as in the app)
      mesh.frustumCulled = false;
      mesh.userData.body = e.body;
      mesh.renderOrder = e.rgba[3] < 1 ? 2 : 0;
      this.scene.add(mesh);
      this.bodyGroups.push({ body: e.body, mesh });
      this.meshCount++;
    }
  }

  // The venue floor as the app draws it: MuJoCo spot lights (cos^exponent falloff, no distance decay) give a bright
  // pool around the field that fades to dark; three.js spot lights fall off differently, so the pool is baked into
  // vertex colours on a finer grid, and a shadow-only layer on top keeps the field's shadow band.
  venueLook(m, geo) {
    const N = 96, S = 12, g = new THREE.PlaneGeometry(2 * S, 2 * S, N, N);
    g.translate(0, 0, -0.002);
    const pos = g.getAttribute('position'), col = new Float32Array(pos.count * 3);
    const base = [0.17, 0.18, 0.20], amb = this.vis.headlight.ambient, hd = this.vis.headlight.diffuse;
    for (let i = 0; i < pos.count; i++) {
      const x = pos.getX(i), y = pos.getY(i);
      const c = [amb[0] + hd[0] * 0.75, amb[1] + hd[1] * 0.75, amb[2] + hd[2] * 0.75];
      for (const L of this.vis.lights) {
        let k = 0;
        if (L.directional) k = Math.max(0, -L.dir[2] / Math.hypot(...L.dir));
        else {
          const lx = x - L.pos[0], ly = y - L.pos[1], lz = -L.pos[2], d = Math.hypot(lx, ly, lz);
          const dn = Math.hypot(...L.dir), cs = (lx * L.dir[0] + ly * L.dir[1] + lz * L.dir[2]) / (d * dn);
          const cut = Math.cos(L.cutoff * Math.PI / 180);
          if (cs > cut) k = Math.pow(cs, L.exponent) * (-lz / d) * Math.min(1, (cs - cut) / 0.08);
        }
        for (let j = 0; j < 3; j++) c[j] += L.diffuse[j] * k;
      }
      for (let j = 0; j < 3; j++) col[3 * i + j] = Math.min(1, base[j] * (0.35 + c[j]) * 1.25);
    }
    g.setAttribute('color', new THREE.BufferAttribute(col, 3));
    geo.copy(g);
    m.vertexColors = true; m.color.setScalar(0); m.specular.setScalar(0);
    m.emissive = new THREE.Color(1, 1, 1);
    m.onBeforeCompile = (sh) => { sh.fragmentShader = sh.fragmentShader.replace('vec3 totalEmissiveRadiance = emissive;', 'vec3 totalEmissiveRadiance = emissive * vColor.rgb;'); };
    const catcher = new THREE.Mesh(new THREE.PlaneGeometry(2 * S, 2 * S).translate(0, 0, -0.0015), new THREE.ShadowMaterial({ opacity: 0.32 }));
    catcher.receiveShadow = true; catcher.matrixAutoUpdate = false; catcher.renderOrder = 1;
    this.scene.add(catcher);
  }

  buildLights() {
    const v = this.vis, S = Math.PI;               // three.js r155+ lights are physical: x PI matches MuJoCo's plain Phong
    const hl = v.headlight;
    this.ambient = new THREE.AmbientLight(new THREE.Color(...hl.ambient), S);
    this.scene.add(this.ambient);
    this.head = new THREE.DirectionalLight(new THREE.Color(...hl.diffuse), S);
    this.head.castShadow = false;
    this.scene.add(this.head); this.scene.add(this.head.target);
    this.lights = [];
    for (const L of v.lights) {
      let light;
      const c = new THREE.Color(...L.diffuse);
      if (L.directional) {
        light = new THREE.DirectionalLight(c, S);
        const d = new THREE.Vector3(...L.dir).normalize();
        light.position.set(L.pos[0], L.pos[1], L.pos[2]);
        light.target.position.copy(light.position).add(d);
        if (L.pos.length === 3 && L.dir[2] === -1 && L.dir[0] === 0) light.target.position.set(L.pos[0], L.pos[1], 0);
        this.scene.add(light.target);
      } else {
        light = new THREE.SpotLight(c, S * 1.0, 0, THREE.MathUtils.degToRad(L.cutoff), 0.1, 0);
        light.position.set(...L.pos);
        const d = new THREE.Vector3(...L.dir).normalize();
        light.target.position.copy(light.position).add(d.multiplyScalar(5));
        this.scene.add(light.target);
      }
      light.castShadow = L.cast && this.opts.shadows !== false;
      if (light.castShadow) {
        light.shadow.mapSize.set(4096, 4096);   // (as the app's shadowsize)
        light.shadow.bias = -0.0008; light.shadow.normalBias = 0.008;
        if (L.directional) {
          const c = light.shadow.camera; c.left = -9; c.right = 9; c.top = 9; c.bottom = -9; c.near = 0.5; c.far = 12;   // (MuJoCo sizes this box from the whole scene: coarse, blocky shadows)
        } else {
          light.shadow.camera.near = 0.5; light.shadow.camera.far = 14;
        }
      }
      this.scene.add(light);
      this.lights.push({ light, L });
    }
  }

  buildSky() {
    // MuJoCo's gradient skybox: rgb1 straight up, rgb2 straight down, blended through the horizon
    const geo = new THREE.SphereGeometry(40, 32, 24);
    const mat = new THREE.ShaderMaterial({
      side: THREE.BackSide, depthWrite: false,
      uniforms: { top: { value: new THREE.Color(0.78, 0.84, 0.92) }, bot: { value: new THREE.Color(0.2, 0.22, 0.26) } },
      vertexShader: 'varying vec3 vd; void main(){ vd = normalize(position); gl_Position = projectionMatrix*modelViewMatrix*vec4(position,1.0);} ',
      fragmentShader: 'uniform vec3 top; uniform vec3 bot; varying vec3 vd; void main(){ float t = clamp(vd.z*0.5+0.5,0.0,1.0); gl_FragColor = vec4(mix(bot, top, t),1.0);} ',
    });
    this.sky = new THREE.Mesh(geo, mat);
    this.sky.renderOrder = -10; this.sky.frustumCulled = false;
    this.scene.add(this.sky);
  }

  // copy the physics poses to the drawn meshes
  sync(data) {
    const xp = data.xpos, xm = data.xmat;
    const m = new THREE.Matrix4();
    for (const { body, mesh } of this.bodyGroups) {
      const o = 9 * body, p = 3 * body;
      m.set(xm[o], xm[o + 1], xm[o + 2], xp[p], xm[o + 3], xm[o + 4], xm[o + 5], xp[p + 1], xm[o + 6], xm[o + 7], xm[o + 8], xp[p + 2], 0, 0, 0, 1);
      mesh.matrix.copy(m);
      mesh.matrixWorldNeedsUpdate = true;
    }
  }

  // the app's hide_parked: spare POLLEN and robots parked off the field are not drawn (looks only)
  hideParked(data) {
    const m = this.model, xp = data.xpos;
    if (!this._park) {
      this._park = this.bodyGroups.map(({ body, mesh }) => {
        const root = m.body_rootid[body];
        const free = root > 0 && m.body_jntnum[root] > 0 && m.jnt_type[m.body_jntadr[root]] === 0;
        return free ? { mesh, root } : null;
      }).filter(Boolean);
    }
    for (const { mesh, root } of this._park) {
      const x = xp[3 * root], y = xp[3 * root + 1];
      mesh.visible = !((y < -3.25) || (x < -4.0) || (x > 2.35 && y > 2.35));
    }
  }

  // free camera as MuJoCo has it: lookat, distance, azimuth, elevation (deg), fovy
  placeCamera(cam, c) {
    const az = THREE.MathUtils.degToRad(c.azimuth), el = THREE.MathUtils.degToRad(c.elevation);
    const f = new THREE.Vector3(Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el));
    const look = new THREE.Vector3(...c.lookat);
    cam.position.copy(look).addScaledVector(f, -c.distance);
    cam.up.set(0, 0, 1);
    cam.lookAt(look);
    cam.fov = cam.aspect < 1 ? 2 * Math.atan(Math.tan(c.fovy * Math.PI / 360) / Math.max(cam.aspect, 0.55)) * 180 / Math.PI : c.fovy;   // (a phone held upright: as wide a view as a square window)
    cam.updateProjectionMatrix();
    cam.updateMatrixWorld();
    // headlight follows the camera
    this.head.position.copy(cam.position);
    this.head.target.position.copy(cam.position).add(f);
    this.head.target.updateMatrixWorld();
    this.sky.position.copy(cam.position);
  }
}
